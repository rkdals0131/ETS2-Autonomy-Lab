#include "planning/zone_planner.hpp"

namespace planning {

ZoneWorld build_zone_world(const ZoneLane& lane,double s_from,double s_to,const ZoneWorldInput& in,const ZoneWorldSettings& st) {
    const auto t0=std::chrono::steady_clock::now();
    ZoneWorld zw;zw.s_from=s_from;zw.s_to=s_to;
    if(!lane.valid()) return zw;
    const double lo=s_from-st.pad_m,hi=s_to+st.pad_m;
    std::vector<YardXy> centre;
    for(double s=lo;s<hi;s+=1.0) centre.push_back(lane.extended(s));
    centre.push_back(lane.extended(hi));
    double ax=1e300,bx=-1e300,ay=1e300,by=-1e300;
    for(const auto& p:centre) {ax=std::min(ax,p[0]);bx=std::max(bx,p[0]);ay=std::min(ay,p[1]);by=std::max(by,p[1]);}
    const double grow=st.corridor_half_m+2,align=st.field_cell_m;
    auto& g=zw.world.grid;
    g.res=st.res_m;
    g.x0=std::floor((ax-grow)/align)*align;g.y0=std::floor((ay-grow)/align)*align;
    g.nx=int(std::ceil((bx+grow-g.x0)/g.res));g.ny=int(std::ceil((by+grow-g.y0)/g.res));
    std::vector<std::uint8_t> free(std::size_t(g.nx)*std::size_t(g.ny),0);
    for(std::size_t k=0;k+1<centre.size();++k) g.fill_segment(free,centre[k],centre[k+1],st.corridor_half_m,1);
    g.blocked.resize(free.size());
    for(std::size_t k=0;k<free.size();++k) g.blocked[k]=free[k]?0:1;
    if(in.map) {
        const double h=in.map->settings().cell_m/2;
        const double cx=(ax+bx)/2,cy=(ay+by)/2,r=std::hypot(bx-ax,by-ay)/2+grow;
        for(const auto& c:in.map->obstacles(in.t_s,cx,cy,r))
            g.fill({{c[0]-h,c[1]-h},{c[0]+h,c[1]-h},{c[0]+h,c[1]+h},{c[0]-h,c[1]+h}},1);
    }
    for(const auto& p:in.keep_free) g.fill(p,0);
    for(const auto& p:in.blocked) g.fill(p,1);
    g.compute_fields();
    // The field: lane s and lateral offset, and whether the map has seen the cell.
    auto& f=zw.field;
    f.cell=st.field_cell_m;f.x0=g.x0;f.y0=g.y0;
    f.nx=int(std::ceil(g.nx*g.res/f.cell));f.ny=int(std::ceil(g.ny*g.res/f.cell));
    const std::size_t n=std::size_t(f.nx)*std::size_t(f.ny);
    f.s.assign(n,std::numeric_limits<float>::quiet_NaN());f.lateral.assign(n,std::numeric_limits<float>::quiet_NaN());f.seen.assign(n,in.map?0:1);
    const auto first=lane.project(centre.front()[0],centre.front()[1]).segment,last=lane.project(centre.back()[0],centre.back()[1]).segment+1;
    for(int j=0;j<f.ny;++j) for(int i=0;i<f.nx;++i) {
        const double x=f.x0+(i+.5)*f.cell,y=f.y0+(j+.5)*f.cell;
        if(g.clearance(x,y)<=0 && g.is_blocked(x,y)) continue;
        const auto p=lane.project(x,y,first,last);
        const std::size_t k=std::size_t(j)*std::size_t(f.nx)+std::size_t(i);
        f.s[k]=float(p.s);f.lateral[k]=float(p.lateral);
        if(in.map) f.seen[k]=in.map->seen(x,y)?1:0;
    }
    zw.build_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
    return zw;
}

LaneSweep sweep_lane(const ZoneWorld& zw,const ZoneLane& lane,const control::RigModel& m,control::RigState s,double front,bool trailer,double length_m,double margin,double clear_run_m,const ZoneFollowSettings& f) {
    LaneSweep out;
    const auto gains=control::rig_gains(m);
    const yard_detail::Bodies bodies(m);
    std::size_t hint=lane.project(s.x,s.y).segment;
    const int n=int(std::lround(length_m/f.sub_m));
    for(int k=1;k<=n;++k) {
        const auto p=zone_detail::follow_step(s,front,lane,hint,m,gains.tractor_forward,f,trailer);
        out.swept_m=k*f.sub_m;
        if(k%2) continue;
        if(!yard_detail::collision_free(s,m,bodies,trailer,zw.world,margin)) {
            const auto b=control::base_pose(s,m);
            if(!out.hit) {out.hit=true;out.first_s=p.s;out.first_x=b.x;out.first_y=b.y;}
            out.last_s=p.s;
        } else if(out.hit && p.s-out.last_s>clear_run_m) break;
    }
    return out;
}

ZonePlan ZonePlanner::plan(const ZoneWorld& zw,const ZoneLane& lane,const YardStart& start,bool trailer,double goal_s,std::uint64_t plan_id,double block_from_s,double block_to_s) const {
    const auto t0=std::chrono::steady_clock::now();
    const auto elapsed=[&] {return std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count();};
    ZonePlan out;
    const auto& w=zw.world;
    const auto s0=control::state_from_base(start.x_m,start.y_m,start.yaw_rad,trailer?start.hitch_rad:0.0,m_);
    if(!yard_detail::collision_free(s0,m_,body_,trailer,w,0)) {out.why="start in collision";return out;}
    if(!(goal_s<lane.s_end())) {out.why="goal not on the lane";return out;}
    const double start_s=lane.project(s0.x,s0.y).s;
    ZoneFollowSettings fs;fs.sub_m=p_.sub_m;fs.rate_forward_per_m=p_.rate_forward_per_m;fs.front_fraction=p_.front_fraction;
    std::vector<std::pair<control::RigState,double>> tail;
    if(std::isfinite(block_from_s) && std::isfinite(block_to_s)) {
        const double d=std::max(8.0,block_from_s-start_s);
        for(const double o:offsets(zw,lane,block_from_s,block_to_s)) {
            for(const double fin:p_.shift_in_fraction) for(const double after:p_.shift_out_after_m) for(const double len:p_.shift_out_length_m) {
                const auto ref=shifted_lane(lane,start_s-5,goal_s+p_.settle_m+10,o,start_s,std::max(8.0,fin*d),block_to_s+after,len);
                ++out.rejoin_tries;
                if(!follow_to_goal(zw,ref,lane,s0,start.front_rad,trailer,goal_s,fs,tail)) continue;
                tail.insert(tail.begin(),{s0,start.front_rad});
                out.offset_m=o;
                return finish(out,tail,lane,trailer,plan_id,elapsed());
            }
        }
    }
    const double free_from_s=start_s,free_to_s=block_to_s;
    const auto goal=lane.at(goal_s);
    const auto guide=yard_detail::guide_2d(w.grid,goal.x,goal.y,p_.guide_clearance_m);
    const double amax=p_.front_fraction*m_.front_max();
    struct Node {control::RigState s;double front,front0;double g,f;int parent;bool start;};
    std::vector<Node> nodes;nodes.reserve(1<<15);
    std::unordered_map<std::uint64_t,int> best;
    std::unordered_set<std::uint64_t> tried;
    using Q=std::pair<double,int>;std::priority_queue<Q,std::vector<Q>,std::greater<>> open;
    const auto heur=[&](const control::RigState& s) {
        const double e=std::hypot(s.x-goal.x,s.y-goal.y);
        const double h=guide.at(s.x,s.y);
        return h>=1e5?e+20:std::max(h,e);
    };
    const auto key=[&](const control::RigState& s,double cell,double ybin,double hbin) {
        const auto ix=std::uint64_t(std::int64_t(std::floor((s.x-w.grid.x0)/cell))+32768)&0xFFFF,iy=std::uint64_t(std::int64_t(std::floor((s.y-w.grid.y0)/cell))+32768)&0xFFFF;
        const auto it=std::uint64_t(std::int64_t(std::floor((std::remainder(s.yaw,2*std::numbers::pi)+std::numbers::pi)/ybin)))&0xFF;
        const auto ib=std::uint64_t(std::int64_t(std::floor((s.hitch+std::numbers::pi)/hbin)))&0xFF;
        return ((ix<<16|iy)<<8|it)<<8|ib;
    };
    const auto field_at=[&](double x,double y,float& s,float& lat,bool& seen) {
        const auto k=zw.field.index(x,y);
        if(k<0) return false;
        s=zw.field.s[std::size_t(k)];lat=zw.field.lateral[std::size_t(k)];seen=zw.field.seen[std::size_t(k)]!=0;
        return std::isfinite(s);
    };
    nodes.push_back({s0,start.front_rad,start.front_rad,0,p_.h_weight*heur(s0),-1,true});
    open.push({nodes[0].f,0});
    const std::array<double,7> full{-1,-.66,-.33,0,.33,.66,1};
    const std::array<double,5> ramps{-1,-.5,0,.5,1};
    const int subs=int(std::lround(p_.step_m/p_.sub_m));
    int goal_node=-1;
    while(!open.empty()) {
        const auto [f,i]=open.top();open.pop();
        if(f>nodes[std::size_t(i)].f+1e-9) continue;
        if(++out.expansions>p_.max_expansions) {out.why="expansion limit";break;}
        if((out.expansions&127)==0 && elapsed()>p_.time_limit_s) {out.why="time limit";break;}
        const Node n=nodes[std::size_t(i)];
        // Closed-loop rejoin.
        {
            const auto pr=lane.project(n.s.x,n.s.y);
            const double eth=std::remainder(n.s.yaw-pr.heading,2*std::numbers::pi);
            if(pr.s<goal_s && goal_s-pr.s<=p_.rejoin_max_m && std::abs(pr.lateral)<=p_.rejoin_lat_m && std::abs(eth)<=p_.rejoin_yaw_rad
               && (!trailer || std::abs(n.s.hitch)<=p_.rejoin_hitch_rad) && tried.insert(key(n.s,2.0,15*std::numbers::pi/180,15*std::numbers::pi/180)).second) {
                ++out.rejoin_tries;
                if(follow_to_goal(zw,lane,lane,n.s,n.front,trailer,goal_s,fs,tail)) {goal_node=i;break;}
            }
        }
        std::vector<double> ends;
        if(n.start) for(const double a:full) ends.push_back(a*amax);
        else for(const double a:ramps) {
            const double e=std::clamp(n.front+a*p_.rate_forward_per_m*p_.step_m,-amax,amax);
            if(ends.empty() || std::abs(ends.back()-e)>1e-6) ends.push_back(e);
        }
        for(const double a1:ends) {
            const double a0=n.start?a1:n.front;
            control::RigState s=n.s;bool ok=true;double hitch_cost=0,extra=0;
            for(int k=1;k<=subs;++k) {
                const double a=a0+(a1-a0)*(k-.5)/subs;
                control::rig_step(s,1,a,p_.sub_m,m_,trailer);
                if(trailer && std::abs(s.hitch)>p_.hitch_max_rad) {ok=false;break;}
                hitch_cost+=std::abs(s.hitch)*p_.sub_m;
                if((k%2==0 || k==subs) && !yard_detail::collision_free(s,m_,body_,trailer,w,p_.margin_m)) {ok=false;break;}
                float fsv=0,lat=0;bool seen=true;
                if(field_at(s.x,s.y,fsv,lat,seen)) {
                    const bool beside=fsv>=free_from_s && fsv<=free_to_s;
                    extra+=p_.sub_m*((beside?p_.w_lane_beside:p_.w_lane)*std::max(0.0,std::abs(double(lat))-p_.lane_free_m)+(seen?0.0:p_.w_unknown));
                }
                else extra+=p_.sub_m*p_.w_lane*p_.rejoin_lat_m;
            }
            if(!ok) continue;
            const double g=n.g+p_.step_m+extra+p_.w_steer*std::abs(a1)/amax*p_.step_m+p_.w_dsteer*std::abs(a1-n.front)/amax+p_.w_hitch*hitch_cost;
            const auto k=key(s,p_.cell_m,p_.yaw_bin_rad,p_.hitch_bin_rad);
            const auto it=best.find(k);
            if(it!=best.end() && nodes[std::size_t(it->second)].g<=g) continue;
            nodes.push_back({s,a1,a0,g,g+p_.h_weight*heur(s),i,false});
            best[k]=int(nodes.size()-1);
            open.push({nodes.back().f,int(nodes.size()-1)});
        }
    }
    out.ms=elapsed()*1000;
    if(goal_node<0) {if(out.why.empty()) out.why="no path";return out;}
    // The points: each primitive rebuilt from its parent, then the rejoin.
    std::vector<int> chain;for(int k=goal_node;k>=0;k=nodes[std::size_t(k)].parent) chain.push_back(k);
    std::reverse(chain.begin(),chain.end());
    std::vector<std::pair<control::RigState,double>> pts;
    for(std::size_t c=1;c<chain.size();++c) {
        const auto& nd=nodes[std::size_t(chain[c])];control::RigState s=nodes[std::size_t(chain[c-1])].s;
        for(int k=1;k<=subs;++k) {const double a=nd.front0+(nd.front-nd.front0)*(k-.5)/subs;control::rig_step(s,1,a,p_.sub_m,m_,trailer);pts.push_back({s,a});}
    }
    for(const auto& q:tail) pts.push_back(q);
    const double first_front=pts.empty()?start.front_rad:pts.front().second;
    pts.insert(pts.begin(),{s0,first_front});
    return finish(out,pts,lane,trailer,plan_id,elapsed());
}

std::vector<double> ZonePlanner::offsets(const ZoneWorld& zw,const ZoneLane& lane,double from_s,double to_s) const {
    if(p_.max_offsets<=0) return {};
    const double need=std::max(m_.half_width_m,m_.trailer_half_width_m)+p_.margin_m,step=.25;
    const auto& g=zw.world.grid;
    std::vector<std::pair<double,double>> spans;
    double lo=NAN;
    const double reach=20;
    for(double v=-reach;v<=reach+1e-9;v+=step) {
        bool ok=true;
        for(double s=from_s;s<=to_s+1e-9 && ok;s+=.5) {
            const auto p=lane.at(s);
            const double x=p.x-v*std::sin(p.heading),y=p.y+v*std::cos(p.heading);
            ok=!g.is_blocked(x,y) && g.clearance(x,y)>=need;
        }
        if(ok && std::isnan(lo)) lo=v;
        if(!ok && std::isfinite(lo)) {spans.push_back({lo,v-step});lo=NAN;}
    }
    if(std::isfinite(lo)) spans.push_back({lo,reach});
    std::vector<double> mids,points;
    for(const auto& [a,b]:spans) {
        mids.push_back((a+b)/2);
        for(double v=std::ceil(a/p_.offset_step_m)*p_.offset_step_m;v<=b+1e-9;v+=p_.offset_step_m) if(std::abs(v)>1e-9) points.push_back(v);
    }
    const auto nearer=[](double a,double b) {return std::abs(a)<std::abs(b);};
    std::sort(mids.begin(),mids.end(),nearer);std::sort(points.begin(),points.end(),nearer);
    std::vector<double> out;
    const auto add=[&](double v) {
        if(std::abs(v)>1e-9 && std::none_of(out.begin(),out.end(),[&](double u) {return std::abs(u-v)<.2;})) out.push_back(v);
    };
    for(const double v:points) if(int(out.size())<p_.max_offsets) add(v);
    for(const double v:mids) add(v);
    std::sort(out.begin(),out.end(),nearer);
    return out;
}

ZoneLane ZonePlanner::shifted_lane(const ZoneLane& lane,double s0,double s1,double offset,double in_from,double in_len,double out_from,double out_len) {
    const auto step=[](double t) {t=std::clamp(t,0.0,1.0);return t*t*(3-2*t);};
    std::vector<std::array<double,2>> pts;
    for(double s=s0;s<=s1+1e-9;s+=1.0) {
        const double v=offset*(step((s-in_from)/in_len)-step((s-out_from)/out_len));
        const auto p=lane.extended(s);
        const double h=lane.at(s).heading;
        pts.push_back({p[0]-v*std::sin(h),p[1]+v*std::cos(h)});
    }
    return ZoneLane(pts,s0);
}

bool ZonePlanner::follow_to_goal(const ZoneWorld& zw,const ZoneLane& ref,const ZoneLane& lane,control::RigState s,double front,bool trailer,double goal_s,const ZoneFollowSettings& fs,std::vector<std::pair<control::RigState,double>>& tail) const {
    tail.clear();
    std::size_t hint=ref.project(s.x,s.y).segment;
    auto q=lane.project(s.x,s.y);
    std::size_t lh=q.segment;
    const int n=int(std::lround((goal_s-q.s+p_.settle_m+5)/fs.sub_m));
    for(int k=1;k<=n;++k) {
        zone_detail::follow_step(s,front,ref,hint,m_,gains_.tractor_forward,fs,trailer);
        if(trailer && std::abs(s.hitch)>p_.hitch_max_rad) return false;
        if(k%2==0 && !yard_detail::collision_free(s,m_,body_,trailer,zw.world,p_.margin_m)) return false;
        tail.push_back({s,front});
        q=lane.project(s.x,s.y,lh>3?lh-3:0,lh+40);lh=q.segment;
        if(q.s<goal_s) continue;
        if(q.s>goal_s+p_.settle_m) return false;
        const double eth=std::remainder(s.yaw-q.heading,2*std::numbers::pi);
        if(std::abs(q.lateral)<=p_.goal_lat_m && std::abs(eth)<=p_.goal_yaw_rad && (!trailer || std::abs(s.hitch)<=p_.goal_hitch_rad))
            return yard_detail::collision_free(s,m_,body_,trailer,zw.world,p_.margin_m);
    }
    return false;
}

ZonePlan ZonePlanner::finish(ZonePlan out,const std::vector<std::pair<control::RigState,double>>& pts,const ZoneLane& lane,bool trailer,std::uint64_t plan_id,double seconds) const {
    out.ms=seconds*1000;
    for(const auto& q:pts) out.max_lateral_m=std::max(out.max_lateral_m,std::abs(lane.project(q.first.x,q.first.y).lateral));
    out.trajectory=to_trajectory(pts,trailer,plan_id);
    out.length_m=out.trajectory.points.empty()?0:out.trajectory.points.back().s_m;
    out.ok=out.trajectory.points.size()>=2;
    if(!out.ok) out.why="empty path";
    return out;
}

control::Trajectory ZonePlanner::to_trajectory(const std::vector<std::pair<control::RigState,double>>& pts,bool trailer,std::uint64_t plan_id) const {
    control::Trajectory t;
    t.source=control::TrajectorySource::Rule;t.plan_id=plan_id;t.stop_at_end=true;t.goal_kind=control::TrajectoryGoal::None;t.model=m_;
    if(trailer) {t.hitch_offset_m=m_.hitch_offset_m;t.trailer_wheelbase_m=m_.trailer_wheelbase_m;}
    double s=0,px=0,py=0;bool have=false;
    for(const auto& [st,front]:pts) {
        const auto b=control::base_pose(st,m_);
        if(have) {
            const double d=std::hypot(b.x-px,b.y-py);
            if(d<1e-6) continue;
            s+=d;
        }
        px=b.x;py=b.y;have=true;
        control::TrajectoryPoint p;
        p.s_m=s;p.x_m=b.x;p.y_m=b.y;p.yaw_rad=control::wrap_angle(b.yaw);
        p.hitch_rad=trailer?control::wrap_angle(st.hitch):control::kTrajectoryNaN;
        p.steer_wheel_rad=front;p.curvature_per_m=m_.base_curvature(m_.curvature(front));p.direction=1;
        t.points.push_back(p);
    }
    if(t.points.empty()) return t;
    const double end_s=t.points.back().s_m;
    for(auto& p:t.points) {
        const double vs=std::sqrt(2*p_.a_stop_mps2*std::max(0.0,end_s-p.s_m));
        p.v_mps=std::min(p_.v_mps,vs);p.a_mps2=vs<p_.v_mps?-p_.a_stop_mps2:0.0;
    }
    t.points.back().v_mps=0;
    return t;
}

}  // namespace planning
