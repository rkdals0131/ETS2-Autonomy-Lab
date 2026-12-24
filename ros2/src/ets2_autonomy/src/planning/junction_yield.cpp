#include "planning/junction_yield.hpp"

namespace planning {

OnApproach on_approach(const std::vector<std::array<double,2>>& line,double x,double y,double extend_m) {
    OnApproach out;
    if(line.size()<2) return out;
    double total=0;
    for(size_t i=0;i+1<line.size();++i) total+=std::hypot(line[i+1][0]-line[i][0],line[i+1][1]-line[i][1]);
    double along=0;
    for(size_t i=0;i+1<line.size();++i) {
        const double dx=line[i+1][0]-line[i][0],dy=line[i+1][1]-line[i][1],length=std::hypot(dx,dy);
        if(!(length>0)) continue;
        const bool last=i+2==line.size();
        const double t=std::clamp(((x-line[i][0])*dx+(y-line[i][1])*dy)/(length*length),0.0,last?1+extend_m/length:1.0);
        const double d=std::hypot(x-line[i][0]-t*dx,y-line[i][1]-t*dy);
        if(d<out.d) {out.d=d;out.left=total-(along+t*length);out.heading=std::atan2(dy,dx);}
        along+=length;
    }
    return out;
}

} // namespace planning

namespace planning::yield_detail {

std::vector<Box> boxes(const World& w) {
    std::vector<Box> out;
    std::unordered_map<uint64_t,size_t> index;
    for(size_t i=0;i<w.objects.size();++i) index.emplace(w.objects[i].id,i);
    std::vector<double> behind(w.objects.size(),0.0);
    for(const auto& o:w.objects) {
        uint64_t up=o.towed_by;
        for(int link=0;up && link<8;++link) {
            const auto it=index.find(up);
            if(it==index.end()) break;
            behind[it->second]+=o.length;up=w.objects[it->second].towed_by;
        }
    }
    const auto parked=[&w](uint64_t id) {return std::find(w.parked.begin(),w.parked.end(),id)!=w.parked.end();};
    const LanePath* lane=w.lane && w.lane->points.size()>=2?&*w.lane:nullptr;
    const double ego=lane?lane->project(w.x,w.y).s:0;
    for(size_t i=0;i<w.objects.size();++i) {
        const auto& o=w.objects[i];
        const uint64_t front=combination_of(w.objects,o.id);
        if(parked(o.id) || parked(front)) continue;
        Box b;b.o=&o;b.front=front;b.behind=behind[i];
        const auto it=index.find(front);
        b.speed=std::max(0.0,it!=index.end()?w.objects[it->second].speed:o.speed);
        b.accel=it!=index.end()?w.objects[it->second].accel:o.accel;
        if(lane) {
            const auto p=lane->project(o.x,o.y,std::max(0.0,ego-200),ego+400);
            if(p.segment+1<lane->points.size()) {
                const auto& A=lane->points[p.segment];const auto& B=lane->points[p.segment+1];
                b.lane_s=lane->start_s+p.s;b.lane_d=p.d;
                b.lane_along=std::cos(o.yaw-std::atan2(B.y-A.y,B.x-A.x))>std::cos(30*std::numbers::pi/180);
            }
        }
        out.push_back(b);
    }
    return out;
}

FlowLine flow_line(const LanePath* followed,const YieldSettings& s,const Conflict& c,const ConflictFlow& f) {
    FlowLine out;
    out.points=f.approach;out.extend_m=s.extend_m;
    if(out.points.size()<2) return out;
    // Short: back to approach_full_m.
    const double length=polyline_length(out.points);
    if(length<s.approach_full_m-1) {
        const auto& a=out.points[0];const auto& b=out.points[1];
        const double d=std::hypot(b[0]-a[0],b[1]-a[1]),back=s.approach_full_m-length;
        if(d>1e-6) out.points.insert(out.points.begin(),{a[0]-(b[0]-a[0])/d*back,a[1]-(b[1]-a[1])/d*back});
    }
    double at=polyline_length(out.points);
    if(std::isfinite(f.in_prefab_m)) out.entry_at=at-f.in_prefab_m;
    // The conflict point on the path.
    if(!followed || followed->points.size()<2) {out.conflict_at=at;return out;}
    const auto& lane=*followed;
    const double ls=c.s-lane.start_s;
    if(ls<0 || ls>lane.points.back().s) {out.conflict_at=at;return out;}
    const auto P=lane.at(ls);
    const auto& last=out.points.back();const auto& before=out.points[out.points.size()-2];
    const double gap=std::hypot(P.x-last[0],P.y-last[1]);
    if(gap>s.approach_join_m) {
        const double h_end=std::atan2(last[1]-before[1],last[0]-before[0]),h_chord=std::atan2(P.y-last[1],P.x-last[0]);
        const double phi=std::min(2*std::abs(std::remainder(h_chord-h_end,2*std::numbers::pi)),std::numbers::pi);
        out.bridge_from=at;out.points.push_back({P.x,P.y});at+=gap;out.bridge_to=at;
        out.bridge_lateral_m=gap/2*std::tan(phi/4);out.bridge_heading_deg=phi/2*180/std::numbers::pi;
    }
    out.conflict_at=at;
    if(c.kind=="merge") {
        // On along the truck's lane.
        const double to=std::min(ls+s.extend_m,lane.points.back().s);
        for(double x=ls+1.5;x<to+1e-9;x+=1.5) {const auto p=lane.at(std::min(x,to));out.points.push_back({p.x,p.y});}
        out.extend_m=0;
    }
    return out;
}

OnFlow on_flow(const FlowLine& f,double x,double y) {
    OnFlow out;
    const auto& line=f.points;
    if(line.size()<2) return out;
    double along=0;
    for(size_t i=0;i+1<line.size();++i) {
        const double dx=line[i+1][0]-line[i][0],dy=line[i+1][1]-line[i][1],length=std::hypot(dx,dy);
        if(!(length>0)) continue;
        const bool last=i+2==line.size();
        const double t=std::clamp(((x-line[i][0])*dx+(y-line[i][1])*dy)/(length*length),0.0,last?1+f.extend_m/length:1.0);
        const double d=std::hypot(x-line[i][0]-t*dx,y-line[i][1]-t*dy);
        if(d<out.d) {
            out.d=d;out.left=f.conflict_at-(along+t*length);out.heading=std::atan2(dy,dx);
            out.bridge=along>=f.bridge_from-1e-9 && along<f.bridge_to-1e-9;
        }
        along+=length;
    }
    return out;
}

std::optional<OnFlow> flow_match(const FlowLine& f,const YieldSettings& s,double x,double y,double yaw) {
    const auto p=on_flow(f,x,y);
    const double lateral=s.lateral_m+(p.bridge?f.bridge_lateral_m:0),heading=s.heading_deg+(p.bridge?f.bridge_heading_deg:0);
    if(!(p.d<=lateral) || std::cos(yaw-p.heading)<=std::cos(heading*std::numbers::pi/180)) return std::nullopt;
    return p;
}

bool can_follow(const YieldSettings& s,const MergeMotion& m,double front_m,double v,double* needed,double launch_mps2) {
    if(needed) *needed=NAN;
    const size_t k_in=m.reach(m.front_to_zone),k_clear=m.reach(m.rear_to_point);
    v=std::max(0.0,v);launch_mps2=std::max(0.0,launch_mps2);
    if(k_clear+1>=m.x.size() || !(v>0 || launch_mps2>0)) return false;
    const double t_in=k_in*m.dt,t_clear=k_clear*m.dt;
    // The truck's speed once its rear is past the point (over the next second, or what is left).
    const size_t k_after=std::min(m.x.size()-1,k_clear+size_t(std::lround(1/m.dt)));
    const double v_truck=(m.x[k_after]-m.x[k_clear])/((k_after-k_clear)*m.dt);
    // Until the truck's front reaches the zone: as predicted, margin_s further on (a launch margin_s earlier).
    const double tm=t_in+s.margin_s;
    const double x0=-front_m+v*tm+launch_mps2*tm*tm/2,v0=v+launch_mps2*tm;
    const double decel_max=std::isfinite(m.decel_mps2)?m.decel_mps2:s.follow_decel_mps2;
    for(double a=0;a<=decel_max+1e-9;a+=.05) {
        // At t_clear: its speed (it must not have stopped) and position.
        const double tc=t_clear-t_in,v1=v0-a*tc;
        if(!(v1>0)) continue;
        const double x1=x0+v0*tc-a*tc*tc/2;
        const double t2=v1>v_truck && a>0?(v1-v_truck)/a:0;   // braking on to the truck's speed
        bool ok=true;
        for(size_t k=k_in;k<m.x.size() && ok;++k) {
            const double t=k*m.dt;
            if(m.crossing && t>t_clear) break;   // the truck has left the zone
            double x_o,v_o;
            if(t<=t_clear) {const double tb=t-t_in;x_o=x0+v0*tb-a*tb*tb/2;v_o=v0-a*tb;}
            else {
                const double tb=t-t_clear;
                if(tb<t2) {x_o=x1+v1*tb-a*tb*tb/2;v_o=v1-a*tb;}
                else {const double v2=v1-a*t2;x_o=x1+v1*t2-a*t2*t2/2+v2*(tb-t2);v_o=v2;}
            }
            const double behind=m.crossing || t<t_clear?-m.zone_m/2:m.x[k]-m.rear_to_point;
            const double limit=behind-s.follow_gap_m-s.follow_headway_s*v_o;
            if(x_o>limit) ok=false;
        }
        if(ok) {if(needed) *needed=a;return true;}
    }
    return false;
}

bool flow_overlaps(const World& w,const YieldSettings& s,const Conflict& c,const ConflictFlow& f,bool equal,
                          const std::vector<Box>& traffic,double ours_in,double ours_out,YieldDecision& d,YieldTrace::Flow* trace,
                          const MergeMotion* merge,IntentMemory* memory,C9Cells* cells,bool defend,StillMemory* still) {
    const double r=c.radius_m,zone_start=c.s-r/2;
    const bool light_known=f.signal && f.signal_known && w.semaphores_age_s<=s.stale_s;
    const auto line=flow_line(w.lane?&*w.lane:nullptr,s,c,f);
    const bool intent=s.intent!=YieldSettings::Intent::Off && w.intents_known;
    const auto curves=intent?intent_curves(c,f):std::vector<int>{};
    std::unordered_map<uint64_t,Group> groups;
    for(const auto& b:traffic) {
        const auto& o=*b.o;
        if(other_level(o,w.z,w.grade,c.s-w.path_s)) continue;
        const auto on=flow_match(line,s,o.x,o.y,o.yaw);
        if(!on) continue;
        const auto& p=*on;
        // The truck's own flow: in its lane before the zone, nearer the lane than the approach line.
        if(b.lane_along && w.lane && b.lane_d<=w.lane->width/2 && b.lane_d<p.d && b.lane_s<zone_start) continue;
        // In its lane past the conflict point, going its way: ahead of the truck (its lead, the ACC's), unless the flow
        // line puts its front before the zone and is no farther than the lane: a flow that comes round to the point
        // again along the truck's lane.
        if(b.lane_along && w.lane && b.lane_d<=w.lane->width/2 && b.lane_s>=c.s && !(p.left-r/2-o.length/2>0 && p.d<=b.lane_d)) continue;
        auto& g=groups[b.front];
        if(const double in=p.left-r/2-o.length/2;in<g.in) {g.in=in;g.front_left=p.left;g.front_length=o.length;}
        g.out=std::max(g.out,p.left+r/2+o.length/2+b.behind);
        g.speed=b.speed;g.accel=b.accel;
    }
    bool found=false;
    for(const auto& [id,g]:groups) {
        IntentVerdict iv;bool kept=false,judged=false;
        const auto note=[&,id=id,speed=g.speed](double in,double out,const std::string& verdict) {
            if(!trace) return;
            YieldTrace::Vehicle v{id,in,out,speed,verdict};
            if(judged) {
                v.intent=exit_intent_name(iv.exit);v.intent_by=iv.by;v.intent_why=iv.why;
                v.intent_uid=exit_intent_name(iv.uid);v.intent_position=exit_intent_name(iv.position);v.intent_kept=kept;v.front_m=g.in;
            }
            trace->vehicles.push_back(std::move(v));
        };
        if(g.out<=0) {note(NAN,NAN,"out of the zone");continue;}  // out of the zone already
        // C9: a vehicle the creep confirmed yielding (interaction.hpp's Going) is left out.
        if(cells && std::find(cells->yielding.begin(),cells->yielding.end(),id)!=cells->yielding.end()) {note(NAN,NAN,"yields to the truck (creep confirmed)");continue;}
        // The exit intent of its front vehicle (the header's intent rule).
        if(intent) {
            IntentQuery q;q.prefab=c.prefab_uid;q.curves=curves;q.length_m=g.front_length;
            if(std::isfinite(line.entry_at) && std::isfinite(g.front_left)) q.to_entry_m=line.entry_at-(line.conflict_at-g.front_left);
            iv=exit_intent(intent_of(w,id),q,s.intent_match,s.intent_position_tol_m);judged=true;
            if(memory) hold_intent(w,s,id,c.prefab_uid,f.curve,iv,*memory);
            kept=iv.exit==ExitIntent::Leaves && g.in<=r/2+s.intent_keep_m;   // its front within r + keep_m of the point
            if(iv.exit==ExitIntent::Leaves && !kept && s.intent==YieldSettings::Intent::On) {note(NAN,NAN,"leaves before the conflict (intent)");continue;}
        }
        const auto intent_note=[&] {return judged?intent_text(iv)+(kept?", kept near the zone":""):std::string();};
        double in,out;bool standing=false;
        if(g.speed<s.stopped_mps) {
            if(defend) {note(NAN,NAN,"standing");continue;}   // a flow below ours: a standing one stays for the truck
            if(equal || g.in>s.waiting_m || (f.signal && !light_known)) {note(NAN,NAN,"waiting");continue;}   // waiting
            if(still) {
                const double stood=w.t-still->since(id,w.t);
                if(stood>=s.standing_timeout_s) {
                    char text[64];std::snprintf(text,sizeof text,"standing %.1f s: parked or yields",stood);
                    note(NAN,NAN,text);continue;
                }
            }
            in=g.in>0?std::sqrt(2*g.in/s.other_launch_mps2):0;out=std::sqrt(2*g.out/s.other_launch_mps2);standing=true;
        } else {in=std::max(0.0,g.in)/g.speed;out=g.out/g.speed;}
        if(equal && !(in<ours_in)) {note(in,out,"truck arrives first");continue;}   // the truck arrives first
        const double m=margin(s,in);
        const bool overlap=ours_in-m<out && in<ours_out+m;
        // C9: the group's cell (the header's rules).
        size_t cell=size_t(-1);
        if(cells) {
            prediction::StConflict k;
            k.actor=id;k.front=id;k.space=prediction::Space::Junction;
            k.source=standing?prediction::Source::Standing:judged && iv.exit==ExitIntent::Passes && s.intent==YieldSettings::Intent::On?prediction::Source::Intent:prediction::Source::Line;
            k.right=defend?prediction::Right::Ours:equal?prediction::Right::Equal:prediction::Right::Theirs;
            k.s_lo=zone_start-cells->front_m;k.s_hi=c.s+r/2+cells->rear_m;
            k.t_in=in;k.t_out=out;k.margin_s=m;
            cell=cells->cells.size();
            cells->cells.push_back(k);cells->front_left_m.push_back(g.in);
            cells->slack_s.push_back(std::max(in-m-ours_out,ours_in-(out+m)));
            cells->speed.push_back(g.speed);cells->accel.push_back(g.accel);
            if(standing) cells->standing_since(id,w.t);
        }
        if(defend) {
            // Defence: a vehicle below ours counts only when it cannot stop before the zone.
            const double need=g.in>0?g.speed*g.speed/(2*g.in):INFINITY;
            if(!(need>s.defend_decel_mps2)) {note(in,out,"can stop for the truck");continue;}
            if(cell!=size_t(-1)) cells->cells[cell].right=prediction::Right::Theirs;
            if(!overlap) {note(in,out,"cannot stop before the zone, clear");continue;}
            note(in,out,found?"cannot stop before the zone, overlaps":"cannot stop before the zone, given way to");
            if(!found) {d.vehicle=id;d.ours_in=ours_in;d.ours_out=ours_out;d.theirs_in=in;d.theirs_out=out;d.intent=intent_note();found=true;}
            continue;
        }
        if(overlap) {
            // A merge into a flow above ours, a vehicle that moves (the header's merge rule): ahead of
            // the truck when its rear leaves the conflict point before the truck's front reaches the zone
            // and the truck can follow it (truck_can_follow); behind it when it can follow (can_follow).
            // A crossing and a standing vehicle that starts: the same courtesy (cross_follow).
            if(merge && !equal) {
                const bool moving=g.speed>=s.stopped_mps;
                if(moving && !merge->crossing) {
                    const double rear_past=(g.out-r/2)/g.speed;
                    if(rear_past+margin(s,rear_past)<=ours_in && truck_can_follow(s,*merge,r,g.out-r/2,g.speed)) {
                        if(cell!=size_t(-1)) cells->cells[cell].yields=true;
                        note(in,out,"passes first");continue;
                    }
                }
                double needed=NAN;
                if(can_follow(s,*merge,g.in+r/2,moving?g.speed:0.0,&needed,moving?0.0:s.other_launch_mps2)) {
                    if(cell!=size_t(-1)) cells->cells[cell].yields=true;
                    char text[96];
                    std::snprintf(text,sizeof text,"%s (braking %.2f m/s^2, %.2f asked at most)",merge->crossing?"lets the truck through":"follows the truck",
                                  needed,std::isfinite(merge->decel_mps2)?merge->decel_mps2:s.follow_decel_mps2);
                    note(in,out,text);continue;
                }
            }
            note(in,out,found?"overlaps":"overlaps, given way to");
            if(!found) {d.vehicle=id;d.ours_in=ours_in;d.ours_out=ours_out;d.theirs_in=in;d.theirs_out=out;d.intent=intent_note();found=true;}
            if(!trace && !cells) return true;
            continue;
        }
        note(in,out,"clear");
    }
    return found;
}

std::optional<SlowChoice> c9_slow(const std::vector<prediction::StConflict>& cells,int deciding,const YieldProfile& profile,double s_now,double v0,
                                         double latest,bool line_rule,const prediction::SpeedSettings& set) {
    namespace pd=prediction::detail;
    if(v0<set.slow_min_mps-.2 || deciding<0 || size_t(deciding)>=cells.size()) return std::nullopt;
    std::vector<size_t> live;
    double s_end=s_now+1;
    for(size_t i=0;i<cells.size();++i) if(C9Cells::counts(cells[i])) {live.push_back(i);s_end=std::max(s_end,cells[i].s_hi+1);}
    const auto env=[&](double s) {return profile.cap(s-s_now);};
    const double horizon=30;
    const auto meets_any=[&](const pd::Profile& pr) {for(const size_t i:live) if(pd::meets(pr,cells[i])) return true;return false;};
    std::vector<double> speeds{std::max(set.slow_min_mps,v0)};
    for(const double f:set.slow_fraction) speeds.push_back(std::max(set.slow_min_mps,f*v0));
    speeds.push_back(set.slow_min_mps);
    std::sort(speeds.begin(),speeds.end(),std::greater<double>());
    speeds.erase(std::unique(speeds.begin(),speeds.end(),[](double a,double b){return std::abs(a-b)<.05;}),speeds.end());
    const auto& dc=cells[size_t(deciding)];
    if(dc.right!=prediction::Right::Theirs) return std::nullopt;   // the header's rule: by right only
    for(const double vk:speeds)
        for(const double ak:set.slow_decel_mps2) {
            const auto held=pd::drive(s_now,v0,horizon,set.dt_s,s_end,set.accel_mps2,ak,[&](double,double s){return std::min(vk,env(s));});
            if(meets_any(held)) continue;
            double release=0;
            for(const size_t i:live) if(held.reach(cells[i].s_lo)>cells[i].t_out+cells[i].margin_s) release=std::max(release,cells[i].t_out+cells[i].margin_s);
            const auto pr=pd::drive(s_now,v0,horizon,set.dt_s,s_end,set.accel_mps2,ak,[&](double t,double s){return t<release?std::min(vk,env(s)):env(s);});
            if(meets_any(pr)) continue;
            if(!(pr.reach(dc.s_lo)>dc.t_out+dc.margin_s)) continue;   // the deciding vehicle passes first
            if(line_rule && pr.reach(latest)<release-1e-6) continue;
            return SlowChoice{vk,release,pr.reach(dc.s_lo),pr.reach_past(dc.s_hi)};
        }
    return std::nullopt;
}

void other_facts(const World& w,const YieldDecision& d,uint64_t other,const prediction::InteractionSettings& is,prediction::InteractionInputs& in) {
    const Object* o=nullptr;
    for(const auto& q:w.objects) if(q.id==other) {o=&q;break;}
    in.other_seen=o!=nullptr;
    if(!o) return;
    in.other_speed=o->speed;in.other_accel=o->accel;
    in.other_space_m=INFINITY;
    for(size_t i=0;i<d.cells.size();++i) if(d.cells[i].front==other) in.other_space_m=std::min(in.other_space_m,std::max(0.0,d.cell_front_m[i]));
    in.other_stopped_s=0;
    if(std::isfinite(o->speed) && o->speed<is.moving_mps) {
        in.other_stopped_s=1e-3;
        for(const auto& [id,since]:d.standing) if(id==other) in.other_stopped_s=std::max(1e-3,w.t-since);
    }
    const double c=std::cos(o->yaw),sn=std::sin(o->yaw);
    in.other_held=false;
    for(const auto& b:w.objects) {
        if(b.id==o->id || combination_of(w.objects,b.id)==o->id || (std::isfinite(b.speed) && b.speed>=is.moving_mps)) continue;
        if(std::find(w.parked.begin(),w.parked.end(),b.id)!=w.parked.end()) continue;
        const double dx=b.x-o->x,dy=b.y-o->y,ahead=dx*c+dy*sn,lateral=std::abs(-dx*sn+dy*c);
        if(ahead>0 && ahead-o->length/2-b.length/2<=is.ahead_clear_m && lateral<=std::max(o->width,b.width)) {in.other_held=true;break;}
    }
}

} // namespace planning::yield_detail

namespace planning {

YieldDecision junction_yield(const World& w,const YieldSettings& settings,const YieldDecision& previous,YieldTrace* trace) {
    using prediction::Interaction;
    // A heavier rig (World::brake_factor below 1): the truck's own stop decelerations scaled. defend_decel_mps2
    // is the other vehicles'; follow_decel_mps2 (theirs and the truck's) stays.
    const double factor=rig_brake_share(w.brake_factor);
    std::optional<YieldSettings> heavy;
    if(factor<1) {heavy=settings;heavy->decel_mps2*=factor;heavy->c9_speed=prediction::with_brake_factor(settings.c9_speed,factor);}
    const YieldSettings& s=heavy?*heavy:settings;
    const bool interact=s.c9 && s.c9_creep;
    auto met=previous.interaction;
    met.forget_moved([&](uint64_t id) {
        for(const auto& o:w.objects) if(o.id==id) return met.moves(o.speed,o.accel,s.c9_speed.interaction);
        return true;
    });
    const auto run=[&](const std::vector<uint64_t>& y,uint64_t prefab) {
        yield_detail::IntentMemory memory;memory.previous=&previous.intent_memo;
        yield_detail::StillMemory still;still.previous=&previous.still_since;
        auto d=yield_detail::decide(w,s,previous,trace,s.intent!=YieldSettings::Intent::Off?&memory:nullptr,y,prefab,&still);
        d.intent_memo=std::move(memory.now);
        // A vehicle not timed this tick (a decision ends at its first yield) keeps its time while it stands.
        for(const auto& [id,since]:previous.still_since) {
            if(std::any_of(still.now.begin(),still.now.end(),[id=id](const auto& e) {return e.first==id;})) continue;
            for(const auto& o:w.objects)
                if(o.id==id) {if(std::isfinite(o.speed) && o.speed<s.stopped_mps) still.now.emplace_back(id,since);break;}
        }
        d.still_since=std::move(still.now);
        return d;
    };
    auto d=run(interact?met.yielded:std::vector<uint64_t>{},previous.interaction_prefab);
    if(!interact || !d.junction) return d;
    // The interaction (interaction.hpp) on the junction decided; another junction starts over.
    const auto& is=s.c9_speed.interaction;
    Interaction ia=previous.interaction_prefab==d.prefab_uid?met:Interaction{};
    const double fm=w.gap_front_m,v=std::max(0.0,w.speed);
    const double wait_ref=d.junction_stop_s-fm-s.stop_margin_m;   // the reference point at the yield line
    const auto line_of=[&](double ref) {return ref+fm+s.stop_margin_m;};
    prediction::SpeedDecision last;
    last.plan=d.stop?prediction::Plan::Wait:d.plan;last.conflicts=d.cells;last.deciding=d.deciding;last.wait_s=wait_ref;
    last.key=d.stop?"wait":"go";
    double first_zone=INFINITY;
    for(const auto& c:d.cells) first_zone=std::min(first_zone,c.s_lo);
    last.inside=std::isfinite(first_zone) && w.path_s>=first_zone-.5;   // the front at the space: on (interaction.hpp's Going)
    prediction::InteractionInputs ii;
    ii.t=w.t;ii.ego_speed=v;ii.s_now=w.path_s;
    ii.creep_to_s=std::min((std::isfinite(ia.wait_s)?ia.wait_s:wait_ref)+is.creep_max_m,first_zone-is.creep_leave_m);
    const uint64_t deciding=d.deciding>=0 && size_t(d.deciding)<d.cells.size()?d.cells[size_t(d.deciding)].front:0;
    const uint64_t other=ia.phase!=Interaction::None?ia.other:deciding;
    if(other) yield_detail::other_facts(w,d,other,is,ii);
    const auto before=ia.phase;const int deadlocks_before=ia.deadlocks;
    ia.update(last,prediction::Prediction{},ii,is);
    if(ia.phase==Interaction::Going && before!=Interaction::Going) {
        // Confirmed now: decided again with that vehicle yielding (from the next decision on as well).
        auto again=run(ia.yielded,d.prefab_uid);
        if(again.junction && again.prefab_uid==d.prefab_uid) d=std::move(again);
    }
    char text[200];
    switch(ia.phase) {
    case Interaction::Creeping:
    case Interaction::Confirming:
        d.stop=true;d.plan=prediction::Plan::Creep;d.cap_mps=is.creep_mps;d.approach=false;d.change="creep";
        d.s=line_of(ia.creep_to_s);d.distance_m=d.s-(w.path_s+fm);
        if(ia.phase==Interaction::Creeping) {std::snprintf(text,sizeof text,": creeping to s %.0f at %.1f m/s",d.s,is.creep_mps);d.reason=ia.why+text;}
        else d.reason=ia.why;
        break;
    case Interaction::Waiting:
    case Interaction::Deadlock:
        if(before==Interaction::Creeping || before==Interaction::Confirming || before==Interaction::Going) {
            // The interaction stopped the truck: where it is, as soon as it can.
            ia.wait_s=std::max(std::isfinite(ia.wait_s)?ia.wait_s:wait_ref,w.path_s+v*v/(2*s.c9_speed.wait_max_decel_mps2));
            d.stop=true;d.plan=prediction::Plan::Wait;d.cap_mps=INFINITY;d.approach=false;d.change="creep";
            d.s=line_of(ia.wait_s);d.distance_m=d.s-(w.path_s+fm);d.reason=ia.why;
        } else if(!d.stop) ia.reset();   // released (the yield's own release_s held it)
        else {
            if(std::isfinite(ia.wait_s) && ia.wait_s>wait_ref+.01) {d.s=line_of(ia.wait_s);d.distance_m=d.s-(w.path_s+fm);}   // where the creep stopped
            if(ia.phase==Interaction::Deadlock) {
                std::snprintf(text,sizeof text," (deadlock: %d creeps broken off, waiting on)",ia.creeps);d.reason+=text;d.change="deadlock";
            } else if(ia.deadlock_noted) {
                d.reason=ia.why+": "+d.reason;
                if(ia.deadlocks>deadlocks_before || d.change.empty()) d.change="deadlock";
            }
        }
        break;
    case Interaction::Going:
        if(!d.stop) {d.reason=ia.why;d.change="creep";}
        break;
    default: break;
    }
    d.interaction=std::move(ia);d.interaction_prefab=d.prefab_uid;
    return d;
}

YieldDecision yield_detail::decide(const World& w,const YieldSettings& s,const YieldDecision& previous,YieldTrace* trace,IntentMemory* memory,
                                          const std::vector<uint64_t>& yielded,uint64_t yielded_prefab,StillMemory* still) {
    YieldDecision out;
    if(!w.lane || w.lane->points.size()<2 || w.conflicts.empty()) return out;
    const auto& lane=*w.lane;
    // C9 with c9_rear: the body's real rear (the header's rules); else the planner's gap rear.
    const double rear_m=s.c9 && s.c9_rear && std::isfinite(w.body_rear_m)?w.body_rear_m:w.gap_rear_m;
    const double front=w.path_s+w.gap_front_m,rear=w.path_s-rear_m,v=std::max(0.0,w.speed);
    std::vector<const Junction*> order;
    for(const auto& j:w.junctions) order.push_back(&j);
    std::stable_sort(order.begin(),order.end(),[](const Junction* a,const Junction* b) {return a->stop_s()<b->stop_s();});
    std::vector<yield_detail::Box> traffic;bool traffic_read=false;
    const bool traffic_known=w.traffic_age_s<=s.traffic_stale_s;
    if(trace) trace->traffic_known=traffic_known;
    std::optional<YieldDecision> first;   // the nearest junction watched, for a go
    // C9: the first junction with a Slow (decided before a go at another junction), and the Slow or approach
    // cap of the junctions before the one decided (the lowest).
    std::optional<YieldDecision> slowed;
    double carried_cap=INFINITY;bool carried_approach=false;
    for(const auto* j:order) {
        const double stop=j->stop_s();
        // C9: a junction whose line the interaction moved on (a creep, or where a creep stopped) is committed
        // only past that line; during a creep and after it (Going) only with the front at the space (the creep's
        // end + creep_leave_m): the other moving before that stops the truck (interaction.hpp).
        double commit_at=stop;
        if(s.c9 && previous.interaction_prefab==j->prefab_uid && std::isfinite(previous.junction_stop_s) && std::abs(previous.junction_stop_s-stop)<s.match_m) {
            if(previous.stop && previous.s>stop) commit_at=previous.s;
            const auto& ia=previous.interaction;
            if((ia.phase==prediction::Interaction::Creeping || ia.phase==prediction::Interaction::Confirming || ia.phase==prediction::Interaction::Going)
               && std::isfinite(ia.creep_to_s))
                commit_at=std::max(commit_at,ia.creep_to_s+w.gap_front_m+s.c9_speed.interaction.creep_leave_m);
        }
        // Past that point the truck is committed only once it can no longer stop (stopping_m: the reaction, then
        // decel_mps2) before the junction's first conflict zone (not before its stop position).
        double zone_first=INFINITY;
        for(const auto& c:w.conflicts)
            if(c.prefab_uid==j->prefab_uid && c.s>=j->s-s.match_m && c.s<=j->s_end+s.match_m && !yield_detail::on_ramp_merge(lane,*j,c,s))
                zone_first=std::min(zone_first,c.s-c.radius_m/2);
        // The entry line is behind a truck leaving a toll booth. Yield at
        // the first remaining conflict, without chasing the bumper each tick.
        const bool leaving_booth=zone_first>front && std::isfinite(zone_first) &&
            std::any_of(w.barriers.begin(),w.barriers.end(),[&](const auto& b) {
                return b.prefab_uid==j->prefab_uid && b.s>=j->s && b.s<=j->s_end && b.s<front &&
                       (b.semaphore_type=="BarrierManualTimed" || b.semaphore_type=="BarrierAutomatic");
            });
        const double braking=yield_detail::stopping_m(s,v);
        const bool stops_before_zone=front+braking<=std::max(stop,zone_first);
        if(front>commit_at && !stops_before_zone) continue;   // committed
        // Past its stop position a standing vehicle of the other flows short of the zone waits for the truck,
        // whose front is in its way: not counted (waiting_m 0), or both would wait for good.
        std::optional<YieldSettings> past;
        if(front>stop) {past=s;past->waiting_m=0;}
        const YieldSettings& fs=past?*past:s;
        YieldDecision d;
        d.junction=true;d.s=stop;d.junction_stop_s=stop;d.prefab_uid=j->prefab_uid;d.distance_m=stop-front;
        YieldProfile profile;
        profile.v0=v;profile.accel=s.launch_mps2;profile.curve_decel=s.curve_decel_mps2;
        // The truck standing at this junction's yield: since when (the impatience), kept while the yield holds and
        // through a go the truck has not moved off in (below stopped_mps), so a yield taken again goes on from it.
        const bool here=previous.prefab_uid==j->prefab_uid &&
                        std::abs((std::isfinite(previous.junction_stop_s)?previous.junction_stop_s:previous.s)-stop)<s.match_m;
        const bool yielding_here=previous.stop && here;
        const bool still_standing=here && std::isfinite(previous.waiting_since) && (previous.stop || v<s.stopped_mps);
        const double waiting_since=still_standing?previous.waiting_since:yielding_here && v<s.stopped_mps?w.t:NAN;
        const double asked=courtesy_decel(s,std::isfinite(waiting_since)?w.t-waiting_since:NAN);
        // Standing, released by a go here: the launch delay counts from that go.
        const bool released=here && !previous.stop && std::isfinite(previous.released_at) && v<s.stopped_mps;
        profile.delay=v<s.stopped_mps?std::max(0.0,s.launch_delay_s-(released?w.t-previous.released_at:0.0)):0;
        // The cruise speed: the set speed, or the speed when higher; none (no cap) standing without one.
        const double cruise=std::max(w.set_speed,v);
        profile.cruise=cruise>.5?cruise:INFINITY;
        profile.curve_from=j->s-w.path_s;profile.curve_to=j->s_end-w.path_s;
        // Junctions beyond range have no conflict watched: the passing speed is not needed there.
        profile.v_curve=j->s-s.match_m-front>s.range_m?INFINITY:s.passing_fraction*yield_detail::passing_speed(lane,*j,s);
        std::vector<double> positions;   // the merge rule's (MergeMotion), once per junction
        YieldTrace::JunctionTrace* jt=nullptr;
        if(trace) {
            trace->junctions.push_back({j->prefab_uid,stop,d.distance_m,profile.cruise,profile.v_curve,"",{}});
            jt=&trace->junctions.back();
        }
        // C9: this junction's cells (every group timed; the decision stays the first overlap's).
        std::optional<C9Cells> cells9;
        if(s.c9) {
            cells9.emplace();cells9->front_m=w.gap_front_m;cells9->rear_m=rear_m;cells9->standing_before=&previous.standing;
            if(yielded_prefab==j->prefab_uid) cells9->yielding=yielded;
        }
        // watched: a conflict of this junction in range; yielding: a flow not below the truck's
        // priority (the reason for a go is then "clear", else "our priority"); wants: one overlaps
        // (plain: by the rule above; defended: C9's defence alone); unknown: the traffic is.
        bool watched=false,yielding=false,wants=false,defended=false,unknown=false;
        YieldDecision scratch,defence;   // C9: later overlaps (their cells only) and the defence's first
        for(const auto& c:w.conflicts) {
            if(unknown || (wants && !s.c9)) break;
            if(c.prefab_uid!=j->prefab_uid || c.s<j->s-s.match_m || c.s>j->s_end+s.match_m) continue;
            YieldTrace::ConflictTrace* ct=nullptr;
            if(jt) {jt->conflicts.push_back({c.s,c.kind,c.radius_m,c.own_priority,"",NAN,NAN,{}});ct=&jt->conflicts.back();}
            if(c.s-front>s.range_m) {if(ct) ct->skip="beyond range";continue;}
            if(yield_detail::on_ramp_merge(lane,*j,c,s)) {if(ct) ct->skip="motorway merge";continue;}
            const double zone_in=c.s-c.radius_m/2,zone_out=c.s+c.radius_m/2;
            if(zone_out-rear<=0) {if(ct) ct->skip="passed";continue;}   // the truck is through
            watched=true;
            const double ours_in=profile.time_to(zone_in-front),ours_out=profile.time_to(zone_out-rear);
            if(ct) {ct->ours_in=ours_in;ct->ours_out=ours_out;}
            // The merge rule's motion (a merge, the rule on).
            std::optional<yield_detail::MergeMotion> merge;
            if(s.merge_follow && c.kind=="merge") {
                if(positions.empty()) positions=profile.positions(s.follow_horizon_s,.1);
                merge=yield_detail::MergeMotion{positions,.1,zone_in-front,c.s-rear};
                merge->zone_m=c.radius_m;
            } else if(s.cross_follow && c.kind!="merge") {
                if(positions.empty()) positions=profile.positions(s.follow_horizon_s,.1);
                merge=yield_detail::MergeMotion{positions,.1,zone_in-front,zone_out-rear};
                merge->crossing=true;merge->zone_m=c.radius_m;
            }
            if(merge) merge->decel_mps2=asked;
            for(const auto& f:c.others) {
                YieldTrace::Flow* ft=nullptr;
                if(ct) {
                    ct->flows.push_back({f.priority,f.signal,f.signal_prefab_uid,f.signal_number,f.signal_known,f.signal_state,"",{},f.curve});
                    ft=&ct->flows.back();
                }
                if(f.priority<c.own_priority) {
                    // C9's defence: a moving vehicle below ours that cannot stop before the zone.
                    if(s.c9 && s.c9_defend && traffic_known) {
                        if(!traffic_read) {traffic=yield_detail::boxes(w);traffic_read=true;}
                        if(ft) ft->skip="lower priority (defence: only one that cannot stop)";
                        auto& into=defended?scratch:defence;
                        // No intent memory here (nor for the overlaps after the first): the rule's own memory stays as it was.
                        if(yield_detail::flow_overlaps(w,fs,c,f,false,traffic,ours_in,ours_out,into,ft,nullptr,nullptr,&*cells9,true,still) && !defended) {
                            char text[160];
                            std::snprintf(text,sizeof text,"a vehicle with priority %d under our %d that cannot stop before the zone",f.priority,c.own_priority);
                            defence.reason=text;defended=true;
                        }
                        continue;
                    }
                    if(ft) ft->skip="lower priority";continue;
                }
                yielding=true;
                if(f.signal && f.signal_known && w.semaphores_age_s<=s.stale_s &&
                   (f.signal_state==signal_state::red || f.signal_state==signal_state::amber_to_green)) {if(ft) ft->skip="its light is red";continue;}
                if(!traffic_known) {d.reason="traffic unknown";d.traffic_unknown=true;wants=true;unknown=true;if(ft) ft->skip="traffic unknown";break;}
                if(!traffic_read) {traffic=yield_detail::boxes(w);traffic_read=true;}
                // A give way sign: an equal flow has priority over the truck (the header's rule).
                const bool equal=f.priority==c.own_priority,first_come=equal && !j->give_way_sign;
                auto& into=wants?scratch:d;
                if(yield_detail::flow_overlaps(w,fs,c,f,first_come,traffic,ours_in,ours_out,into,ft,merge?&*merge:nullptr,wants?nullptr:memory,cells9?&*cells9:nullptr,false,still) && !wants) {
                    d.reason=first_come?"a vehicle that arrives first, equal priority "+std::to_string(f.priority):
                             equal?"a vehicle with equal priority "+std::to_string(f.priority)+" (give way sign)":
                             "a vehicle with priority "+std::to_string(f.priority)+" over our "+std::to_string(c.own_priority);
                    wants=true;
                    if(!s.c9) break;
                }
            }
        }
        const auto result=[&jt](const std::string& r) {if(jt) jt->result=r;};
        if(!watched) {result("not watched");continue;}
        // C9: the defence's yield where the rule alone would go.
        if(defended && !wants) {
            d.reason=defence.reason;d.vehicle=defence.vehicle;d.ours_in=defence.ours_in;d.ours_out=defence.ours_out;
            d.theirs_in=defence.theirs_in;d.theirs_out=defence.theirs_out;d.intent=defence.intent;d.change="defend";wants=true;
        }
        // C9: the cells into the decision, the deciding one (the vehicle given way to), the line.
        const double latest=stop-w.gap_front_m-s.stop_margin_m;   // the reference point at the yield line
        const double stopping=v*v/(2*s.c9_speed.wait_max_decel_mps2);
        const bool can_stop=!(w.path_s+stopping>latest+1e-6 && v>.3);
        if(cells9) {
            d.cells=std::move(cells9->cells);d.cell_front_m=std::move(cells9->front_left_m);d.cell_slack_s=std::move(cells9->slack_s);d.standing=std::move(cells9->standing);
            if(d.vehicle) for(size_t i=0;i<d.cells.size();++i) if(d.cells[i].front==d.vehicle && C9Cells::counts(d.cells[i])) {d.deciding=int(i);break;}
        }
        // C9: the approach cap (the header's rule) with the slack of the cells that count.
        const auto approach_cap=[&]()->double {
            if(!s.c9 || !s.c9_approach || !can_stop || !(w.path_s<latest)) return INFINITY;
            bool soon=false;
            for(size_t i=0;i<d.cells.size();++i) if(C9Cells::counts(d.cells[i]) && d.cell_slack_s[i]<s.c9_speed.approach_window_s) {soon=true;break;}
            if(!soon) return INFINITY;
            const auto& a=s.c9_speed;
            const double at=w.path_s+v*a.approach_lookahead_s;
            const double cap=std::sqrt(a.approach_floor_mps*a.approach_floor_mps+2*a.approach_decel_mps2*std::max(0.0,latest-at));
            return cap<profile.cap(0)?cap:INFINITY;
        };
        const auto slow=[&](bool line_rule)->bool {
            if(!s.c9 || !s.c9_slow || d.traffic_unknown) return false;
            const auto k=yield_detail::c9_slow(d.cells,d.deciding,profile,w.path_s,v,latest,line_rule,s.c9_speed);
            if(!k) return false;
            const auto& c=d.cells[size_t(d.deciding)];
            const double cap=approach_cap();
            d.plan=prediction::Plan::Slow;d.cap_mps=std::min(k->v,cap);d.approach=cap<k->v;d.ego_in=k->ego_in;d.ego_out=k->ego_out;d.slow_line=line_rule;
            if(d.change.empty()) d.change="slow";
            char text[200];
            std::snprintf(text,sizeof text,"slow to %.1f m/s so vehicle %llu passes first (%s, in %.1f-%.1f s, margin %.1f s)",k->v,(unsigned long long)c.front,
                          prediction::source_name(c.source),c.t_in,c.t_out,c.margin_s);
            d.reason=text;
            return true;
        };
        const bool held=previous.stop && previous.prefab_uid==j->prefab_uid &&
                        std::abs((std::isfinite(previous.junction_stop_s)?previous.junction_stop_s:previous.s)-stop)<s.match_m;
        // C9: a Slow here last tick in place of a yield (with the line's condition) gave way already, as a held
        // yield: one that no longer holds turns into the wait (as the rule alone, which held its yield there),
        // not into a go for being too close to stop. The "too close to stop" Slow (the rule alone went) does not.
        const bool slowed_here=s.c9 && previous.plan==prediction::Plan::Slow && previous.slow_line && previous.prefab_uid==j->prefab_uid &&
                               std::isfinite(previous.junction_stop_s) && std::abs(previous.junction_stop_s-stop)<s.match_m;
        // The line of a new yield the truck cannot make at its stop position (stopping_m): where it can, with
        // stop_margin_m. A held one keeps its line; past the stop position, where the truck stops now if farther.
        const auto place_line=[&](YieldDecision& y,bool kept) {
            if(!stops_before_zone) return;
            if(leaving_booth && front+braking+s.stop_margin_m<=zone_first) {
                y.s=zone_first;y.distance_m=zone_first-front;
                return;
            }
            double line=stop;
            if(kept) {
                if(std::isfinite(previous.s)) line=std::max(line,previous.s);
                if(front>stop) line=std::max(line,front+braking);
            } else if(yield_detail::stop_decel_after_reaction(s,v,stop-front)>s.decel_mps2) line=front+braking+s.stop_margin_m;
            if(line>stop+1e-9) {y.s=line;y.distance_m=line-front;}
        };
        if(wants) {
            // C9: a Slow instead of the yield (only one that reaches the line after the cells it lets pass), also
            // where the rule alone goes for being too close to stop (then without that condition).
            if(!held && !slowed_here) place_line(d,false);
            const double decel=yield_detail::stop_decel_after_reaction(s,v,d.distance_m)*(1-1e-9);
            const bool too_close=!held && !slowed_here && decel>s.decel_mps2;
            if(slow(!too_close)) {
                result("slow: "+d.reason);
                if(!slowed) slowed=d;
                carried_cap=std::min(carried_cap,d.cap_mps);carried_approach|=d.approach;
                continue;
            }
            if(too_close) {
                d.reason="too close to stop";d.vehicle=0;d.ours_in=d.ours_out=d.theirs_in=d.theirs_out=NAN;d.traffic_unknown=false;d.intent.clear();d.change.clear();
                result("go: too close to stop");
                if(!first) first=d;
                continue;
            }
            d.stop=true;d.plan=prediction::Plan::Wait;d.waiting_since=waiting_since;
            if(held || slowed_here) place_line(d,true);
            // C9: the cell given way to, in the decision's words (the record explains itself).
            if(s.c9 && d.deciding>=0) {
                const auto& c=d.cells[size_t(d.deciding)];
                char text[200];
                std::snprintf(text,sizeof text,": vehicle %llu (%s, in %.1f-%.1f s, margin %.1f s, the truck there %.1f-%.1f s)",(unsigned long long)c.front,
                              prediction::source_name(c.source),c.t_in,c.t_out,c.margin_s,d.ours_in,d.ours_out);
                d.reason+=text;
            }
            if(carried_cap<d.cap_mps) {d.cap_mps=carried_cap;d.approach=carried_approach;}
            result("yield: "+d.reason);
            return d;
        }
        // A held yield for unknown traffic is released at once: nothing was seen to clear. C9: nor one the creep
        // ended (the vehicle given way to yields: confirmed already).
        if(held && !previous.traffic_unknown && !(!yielded.empty() && yielded_prefab==j->prefab_uid)) {
            d.clear_since=std::isfinite(previous.clear_since)?previous.clear_since:w.t;
            if(w.t-d.clear_since<(v<s.stopped_mps?s.release_s:s.release_moving_s)) {
                d.stop=true;d.plan=prediction::Plan::Wait;d.reason="clearing";d.waiting_since=waiting_since;place_line(d,true);
                if(carried_cap<d.cap_mps) {d.cap_mps=carried_cap;d.approach=carried_approach;}
                result("yield: clearing");return d;
            }
            d.clear_since=NAN;
        }
        d.reason=yielding?"clear":"our priority";
        if(v<s.stopped_mps) {d.waiting_since=waiting_since;d.released_at=released?previous.released_at:w.t;}
        // C9: after a Slow, a go needs slow_keep_s of slack to every cell that counts (no slow-go-slow).
        if(s.c9 && previous.plan==prediction::Plan::Slow && previous.prefab_uid==j->prefab_uid) {
            int nearest=-1;
            for(size_t i=0;i<d.cells.size();++i)
                if(C9Cells::counts(d.cells[i]) && d.cell_slack_s[i]<s.c9_speed.slow_keep_s && (nearest<0 || d.cell_slack_s[i]<d.cell_slack_s[size_t(nearest)])) nearest=int(i);
            if(nearest>=0) {
                d.deciding=nearest;
                if(slow(can_stop)) {
                    d.slow_line=d.slow_line && previous.slow_line;   // still the kind of Slow it was
                    result("slow: "+d.reason);
                    if(!slowed) slowed=d;
                    carried_cap=std::min(carried_cap,d.cap_mps);carried_approach|=d.approach;
                    continue;
                }
                d.deciding=-1;
            }
        }
        // C9: the approach cap on a go.
        if(const double cap=approach_cap();std::isfinite(cap)) {
            d.cap_mps=cap;d.approach=true;
            char text[96];std::snprintf(text,sizeof text,", approaching the yield line at %.1f m/s",cap);
            d.reason+=text;
            carried_cap=std::min(carried_cap,cap);carried_approach=true;
        }
        result("go: "+d.reason);
        if(!first) first=d;
    }
    // C9: a Slow comes before a go (it acts); either with the lowest cap of the junctions before it.
    auto& chosen=slowed?slowed:first;
    if(!chosen) return out;
    if(carried_cap<chosen->cap_mps) {chosen->cap_mps=carried_cap;chosen->approach=carried_approach;}
    return *chosen;
}

std::vector<SideStopLine> yield_side_stop_lines(const World& w,const YieldDecision& d,const YieldSettings& settings) {
    std::vector<SideStopLine> out;
    if(!d.stop || !w.lane || !std::isfinite(d.s)) return out;
    const auto line=w.lane->at(d.s-w.lane->start_s);
    for(const int side:{-1,1}) {
        const auto& lane=w.side(side);
        if(!lane || lane->path_id==w.lane->path_id) continue;
        double nearest=INFINITY,best_s=NAN;
        for(const auto& j:w.side_junctions(side)) {
            if(j.prefab_uid!=d.prefab_uid || !std::isfinite(j.stop_s())) continue;
            const auto p=lane->at(j.stop_s()-lane->start_s);
            const double distance=std::hypot(p.x-line.x,p.y-line.y);
            if(distance<nearest) {nearest=distance;best_s=j.stop_s();}
        }
        if(nearest<=settings.side_match_m) out.push_back({uint64_t(lane->path_id),best_s,side,0});
    }
    return out;
}

} // namespace planning
