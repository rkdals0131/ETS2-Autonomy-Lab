#pragma once
// Local path through a low-speed zone (toll plaza, checkpoint, gate, yard or port entrance): the followed
// lane is the reference, the path runs through the observed free space within corridor_half_m of it.
// No ROS. Forward Hybrid A* over (x, y, tractor yaw, hitch) of the tractor's rear no-slip point P on the
// measured rig model, with the yard planner's collision test; a node is a goal when the lane follower,
// simulated from it to goal_s, stays collision free and ends on the lane. Output: one forward C5 segment.
#include "control/rig_model.hpp"
#include "control/trajectory.hpp"
#include "perception/local_map.hpp"
#include "planning/yard_map.hpp"
#include "planning/yard_planner.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace planning {

// The followed lane's centre line in travel order, s from s0 at its first point.
class ZoneLane {
public:
    struct Pose {double x=0,y=0,heading=0,curvature=0;};
    struct Projection {double s=0,lateral=0,heading=0,curvature=0,distance=0;std::size_t segment=0;};

    ZoneLane()=default;
    explicit ZoneLane(const std::vector<std::array<double,2>>& points,double s0=0,double smooth_m=3) {
        for(const auto& p:points) {
            if(!x_.empty() && std::hypot(p[0]-x_.back(),p[1]-y_.back())<1e-3) continue;
            if(!x_.empty()) s_.push_back(s_.back()+std::hypot(p[0]-x_.back(),p[1]-y_.back()));
            else s_.push_back(s0);
            x_.push_back(p[0]);y_.push_back(p[1]);
        }
        const std::size_t n=x_.size();
        h_.assign(n,0);k_.assign(n,0);
        if(n<2) return;
        for(std::size_t i=0;i+1<n;++i) h_[i]=std::atan2(y_[i+1]-y_[i],x_[i+1]-x_[i]);
        h_[n-1]=h_[n-2];
        // Curvature: the heading change over smooth_m either side.
        for(std::size_t i=0;i<n;++i) {
            std::size_t a=i,b=i;
            while(a>0 && s_[i]-s_[a]<smooth_m) --a;
            while(b+1<n && s_[b]-s_[i]<smooth_m) ++b;
            if(s_[b]>s_[a]) k_[i]=std::remainder(h_[b]-h_[a],2*std::numbers::pi)/(s_[b]-s_[a]);
        }
    }
    bool valid() const {return x_.size()>=2;}
    double s_begin() const {return s_.empty()?0:s_.front();}
    double s_end() const {return s_.empty()?0:s_.back();}
    std::size_t size() const {return x_.size();}
    std::array<double,2> point(std::size_t i) const {return {x_[i],y_[i]};}

    Pose at(double s) const {
        if(!valid()) return {};
        s=std::clamp(s,s_.front(),s_.back());
        const auto it=std::upper_bound(s_.begin(),s_.end(),s);
        const std::size_t i=std::min<std::size_t>(std::size_t(std::max<std::ptrdiff_t>(0,(it-s_.begin())-1)),x_.size()-2);
        const double l=s_[i+1]-s_[i],t=l>0?(s-s_[i])/l:0;
        return {x_[i]+t*(x_[i+1]-x_[i]),y_[i]+t*(y_[i+1]-y_[i]),h_[i],k_[i]+t*(k_[i+1]-k_[i])};
    }

    // On the line, continued straight beyond either end.
    std::array<double,2> extended(double s) const {
        const double a=std::clamp(s,s_begin(),s_end());
        const auto p=at(a);
        return {p.x+(s-a)*std::cos(p.heading),p.y+(s-a)*std::sin(p.heading)};
    }

    // Nearest point over the segments first..last (clamped); beyond the ends the line is extended.
    Projection project(double px,double py,std::size_t first=0,std::size_t last=std::numeric_limits<std::size_t>::max()) const {
        Projection r;
        if(!valid()) return r;
        last=std::min(last,x_.size()-2);first=std::min(first,last);
        double best=std::numeric_limits<double>::infinity();
        for(std::size_t i=first;i<=last;++i) {
            const double dx=x_[i+1]-x_[i],dy=y_[i+1]-y_[i],l2=dx*dx+dy*dy;
            double t=l2>0?((px-x_[i])*dx+(py-y_[i])*dy)/l2:0;
            const bool open_lo=i==0,open_hi=i==x_.size()-2;
            t=std::clamp(t,open_lo?-1e9:0.0,open_hi?1e9:1.0);
            const double qx=x_[i]+t*dx,qy=y_[i]+t*dy,d=std::hypot(px-qx,py-qy);
            if(d<best) {
                best=d;r.segment=i;r.distance=d;r.s=s_[i]+t*std::sqrt(l2);r.heading=h_[i];
                r.lateral=-(px-qx)*std::sin(h_[i])+(py-qy)*std::cos(h_[i]);
                const double tc=std::clamp(t,0.0,1.0);r.curvature=k_[i]+tc*(k_[i+1]-k_[i]);
            }
        }
        return r;
    }

private:
    std::vector<double> x_,y_,s_,h_,k_;
};

struct ZoneWorldSettings {
    double res_m=.25;
    double corridor_half_m=9;
    double field_cell_m=.5;
    double pad_m=10;              // the grid reaches this far before s_from and beyond s_to
};

struct ZoneWorldInput {
    const perception::LocalObstacleMap* map=nullptr;double t_s=0;
    std::vector<YardPolygon> blocked;      // static geometry and vehicles
    std::vector<YardPolygon> keep_free;    // the followed lane's own barrier arm
};

struct ZoneField {
    double x0=0,y0=0,cell=.5;int nx=0,ny=0;
    std::vector<float> s,lateral;
    std::vector<std::uint8_t> seen;
    long long index(double x,double y) const {
        const double fi=std::floor((x-x0)/cell),fj=std::floor((y-y0)/cell);
        if(!(fi>=0) || !(fj>=0) || fi>=nx || fj>=ny) return -1;
        return (long long)(fj)*nx+(long long)(fi);
    }
};

struct ZoneWorld {
    YardWorld world;
    ZoneField field;
    double s_from=0,s_to=0;
    double build_ms=0;
};

inline ZoneWorld build_zone_world(const ZoneLane& lane,double s_from,double s_to,const ZoneWorldInput& in,const ZoneWorldSettings& st={}) {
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

struct ZoneFollowSettings {
    double sub_m=.1,rate_forward_per_m=.24,front_fraction=.8;
};

namespace zone_detail {

// One sub-step of P following the lane: the lane curvature's front angle plus the tractor's forward LQR on
// [lateral, yaw], rate-limited. Returns the projection used.
inline ZoneLane::Projection follow_step(control::RigState& s,double& front,const ZoneLane& lane,std::size_t& hint,const control::RigModel& m,
                                        const control::LqrGain& K,const ZoneFollowSettings& f,bool trailer) {
    const std::size_t lo=hint>3?hint-3:0;
    const auto p=lane.project(s.x,s.y,lo,hint+40);
    hint=p.segment;
    const double amax=f.front_fraction*m.front_max();
    const double eth=std::remainder(s.yaw-p.heading,2*std::numbers::pi);
    const double cmd=std::clamp(m.front_for_curvature(p.curvature)-(K.k[0]*p.lateral+K.k[1]*eth),-amax,amax);
    const double rate=f.rate_forward_per_m*f.sub_m;
    front+=std::clamp(cmd-front,-rate,rate);
    control::rig_step(s,1,front,f.sub_m,m,trailer);
    return p;
}

} // namespace zone_detail

struct LaneSweep {
    bool hit=false;
    double first_s=std::numeric_limits<double>::quiet_NaN();   // P's lane s at the first contact
    double last_s=std::numeric_limits<double>::quiet_NaN();    // P's lane s at the last contact
    double first_x=0,first_y=0;                                // base_link there
    double swept_m=0;
};

// The rig from s (P, hitch) following the lane for up to length_m, or until clear_run_m past the last
// contact, checked every 0.2 m at margin.
inline LaneSweep sweep_lane(const ZoneWorld& zw,const ZoneLane& lane,const control::RigModel& m,control::RigState s,double front,bool trailer,
                            double length_m,double margin,double clear_run_m=20,const ZoneFollowSettings& f={}) {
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

struct ZonePlannerSettings {
    double cell_m=.5,yaw_bin_rad=7.5*std::numbers::pi/180,hitch_bin_rad=7.5*std::numbers::pi/180,step_m=1.0,sub_m=.1;
    double front_fraction=.8,rate_forward_per_m=.24;
    double hitch_max_rad=40*std::numbers::pi/180;
    double w_lane=.6,w_lane_beside=.1,lane_free_m=.3,w_unknown=.5,w_steer=.2,w_dsteer=.5,w_hitch=.5,h_weight=1.5;
    double margin_m=.15;
    double guide_clearance_m=1.3;
    int max_expansions=200000;double time_limit_s=3;
    double goal_lat_m=.3,goal_yaw_rad=3*std::numbers::pi/180,goal_hitch_rad=6*std::numbers::pi/180;
    double rejoin_lat_m=10,rejoin_yaw_rad=60*std::numbers::pi/180,rejoin_hitch_rad=35*std::numbers::pi/180,rejoin_max_m=60;
    double settle_m=30;                    // past goal_s the rig may take this long to settle on the lane
    // Shifted-lane tries before the search: the lane moved sideways to a free offset beside the stretch.
    int max_offsets=8;double offset_step_m=.5;
    std::array<double,3> shift_in_fraction{.4,.7,1.0};
    std::array<double,2> shift_out_after_m{0,8},shift_out_length_m{20,30};
    double v_mps=1.5,a_stop_mps2=.4;
};

struct ZonePlan {
    bool ok=false;
    std::string why;               // not ok: start in collision, goal not on the lane, time limit, expansion limit, no path
    control::Trajectory trajectory;
    double ms=0;int expansions=0,rejoin_tries=0;
    double offset_m=0;             // the shifted lane's offset when one was taken, else 0 (the search)
    double length_m=0,max_lateral_m=0;   // base_link path length; P's largest lateral offset from the lane
};

class ZonePlanner {
public:
    explicit ZonePlanner(const control::RigModel& model,const ZonePlannerSettings& settings={})
        :m_(model),p_(settings),gains_(control::rig_gains(model)),body_(model) {}
    const ZonePlannerSettings& settings() const {return p_;}

    // From a standstill at start (base_link pose, hitch ignored without a trailer) to the lane at goal_s or past it.
    // block_from_s..block_to_s: P's lane s where the rig following the lane touches (the sweep). Shifted-lane tries
    // first, then the search; beside the stretch from the start to block_to_s the lateral offset costs w_lane_beside.
    ZonePlan plan(const ZoneWorld& zw,const ZoneLane& lane,const YardStart& start,bool trailer,double goal_s,std::uint64_t plan_id=0,
                  double block_from_s=NAN,double block_to_s=NAN) const {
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

    // Lateral offsets (left +) where P keeps the wider body's half width plus margin_m from blocked cells over
    // P's lane s from_s..to_s: points offset_step_m apart (the max_offsets nearest the lane) and each free
    // interval's middle, nearest the lane first.
    std::vector<double> offsets(const ZoneWorld& zw,const ZoneLane& lane,double from_s,double to_s) const {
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

    // The lane moved sideways by offset times a smooth step up from in_from over in_len and back from out_from
    // over out_len, sampled every metre from s0 to s1.
    static ZoneLane shifted_lane(const ZoneLane& lane,double s0,double s1,double offset,double in_from,double in_len,double out_from,double out_len) {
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

private:
    // The lane follower on ref from s (front angle front) until P is at or past goal_s on lane and within the goal
    // tolerances, at most settle_m past it; collision free at margin_m every 0.2 m and within the hitch limit.
    bool follow_to_goal(const ZoneWorld& zw,const ZoneLane& ref,const ZoneLane& lane,control::RigState s,double front,bool trailer,double goal_s,
                        const ZoneFollowSettings& fs,std::vector<std::pair<control::RigState,double>>& tail) const {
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

    ZonePlan finish(ZonePlan out,const std::vector<std::pair<control::RigState,double>>& pts,const ZoneLane& lane,bool trailer,std::uint64_t plan_id,double seconds) const {
        out.ms=seconds*1000;
        for(const auto& q:pts) out.max_lateral_m=std::max(out.max_lateral_m,std::abs(lane.project(q.first.x,q.first.y).lateral));
        out.trajectory=to_trajectory(pts,trailer,plan_id);
        out.length_m=out.trajectory.points.empty()?0:out.trajectory.points.back().s_m;
        out.ok=out.trajectory.points.size()>=2;
        if(!out.ok) out.why="empty path";
        return out;
    }

    control::Trajectory to_trajectory(const std::vector<std::pair<control::RigState,double>>& pts,bool trailer,std::uint64_t plan_id) const {
        control::Trajectory t;
        t.source=control::TrajectorySource::Rule;t.plan_id=plan_id;t.stop_at_end=true;t.goal_kind=control::TrajectoryGoal::None;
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

    control::RigModel m_;ZonePlannerSettings p_;control::RigGains gains_;yard_detail::Bodies body_;
};

} // namespace planning
