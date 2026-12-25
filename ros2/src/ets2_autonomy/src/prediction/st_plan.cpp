#include "prediction/st_plan.hpp"
#include "control/standstill.hpp"
#include "control/stop_point.hpp"
#include <utility>

namespace prediction::detail {

Envelope envelope(const SpeedInputs& in,double s1,double decel,double stop_s,double stop_decel) {
    Envelope e;e.s0=in.s_now;
    const auto n=std::size_t(std::max(2.0,std::ceil((s1-in.s_now)/e.ds)+2));
    const double fallback=std::max(std::isfinite(in.speed)?in.speed:0.0,30/3.6);
    e.v.assign(n,fallback);
    if(!in.caps.empty()) {
        auto caps=in.caps;std::stable_sort(caps.begin(),caps.end(),[](const auto& a,const auto& b){return a[0]<b[0];});
        for(std::size_t i=0;i<n;++i) {
            const double s=e.s0+double(i)*e.ds;double v=caps.front()[1];
            for(const auto& c:caps) if(c[0]<=s+1e-6) v=c[1];
            e.v[i]=std::max(0.0,v);
        }
    }
    for(std::size_t i=n-1;i-->0;) e.v[i]=std::min(e.v[i],std::sqrt(e.v[i+1]*e.v[i+1]+2*decel*e.ds));
    if(std::isfinite(stop_s)) for(std::size_t i=0;i<n;++i) e.v[i]=std::min(e.v[i],std::sqrt(2*stop_decel*std::max(0.0,stop_s-(e.s0+double(i)*e.ds))));
    return e;
}

} // namespace prediction::detail

namespace prediction {

Right right_at(const PointRights& rights,std::uint64_t front,double lo,double hi,const EgoSweep& sweep,bool buffer_only) {
    struct Priority {
        Right known=Right::Ours,unknown=Right::Ours;
        bool matched=false,overlap=false;
        void include(const PointRight& point,std::uint64_t id) {
            overlap=true;
            if(const auto it=point.actors.find(id);it!=point.actors.end()) {
                known=stronger(known,it->second);
                matched=true;
            } else unknown=stronger(unknown,point.unmatched);
        }
    };
    Priority direct,body;
    for(const auto& [_,point]:rights) {
        if(point.to<lo-sweep.rear_m || point.from>hi+sweep.front_m) continue;
        body.include(point,front);
        if(point.to>=lo && point.from<=hi) direct.include(point,front);
    }
    if(direct.matched) return direct.known;
    // Only a map zone can confer priority through bumper or trailer contact.
    // A swing into another lane can overlap a nearby zone without following its flow.
    if(!body.overlap) return Right::Theirs;
    for(const auto& st:sweep.stations)
        if(lo<=st.s && st.s<=hi && !st.zone && others(st.space)) return direct.overlap?direct.unknown:Right::Theirs;
    if(!direct.overlap && body.matched) return body.known;
    if(buffer_only && !body.matched && std::any_of(rights.begin(),rights.end(),[&](const auto& item){
        return item.second.actors.contains(front);
    })) return Right::Ours;
    return direct.overlap?direct.unknown:body.unknown;
}

std::vector<StConflict> st_conflicts(const EgoSweep& w,const Prediction& p,const PointRights* rights,double contact_margin_m,
                                            const EgoNow* now,double follower_cos) {
    std::vector<StConflict> out;
    const double alongside_cos=std::cos(SceneSpace::aligned_deg*std::numbers::pi/180);
    struct Body {std::size_t i;detail::Obb tractor,trailer;bool trailer_ok;double x0,y0,x1,y1;};
    std::vector<Body> bodies;
    double x0=INFINITY,y0=INFINITY,x1=-INFINITY,y1=-INFINITY;
    for(std::size_t i=0;i<w.stations.size();++i) {
        const auto& st=w.stations[i];
        if(!others(st.space)) continue;
        Body b{i,detail::obb(st.tractor,w.tractor_margin_m),{},std::isfinite(st.trailer[0][0]),INFINITY,INFINITY,-INFINITY,-INFINITY};
        if(b.trailer_ok) b.trailer=detail::obb(st.trailer,0);
        for(const auto* c:{&st.tractor,&st.trailer}) for(const auto& q:*c) if(std::isfinite(q[0])) {
            b.x0=std::min(b.x0,q[0]-w.tractor_margin_m);b.y0=std::min(b.y0,q[1]-w.tractor_margin_m);
            b.x1=std::max(b.x1,q[0]+w.tractor_margin_m);b.y1=std::max(b.y1,q[1]+w.tractor_margin_m);
        }
        x0=std::min(x0,b.x0);y0=std::min(y0,b.y0);x1=std::max(x1,b.x1);y1=std::max(y1,b.y1);
        bodies.push_back(b);
    }
    if(bodies.empty()) return out;
    // A grid of the bodies' boxes (4 m cells).
    constexpr double cell=4;
    const int nx=std::max(1,int(std::ceil((x1-x0)/cell))),ny=std::max(1,int(std::ceil((y1-y0)/cell)));
    std::vector<std::vector<std::uint32_t>> grid(std::size_t(nx)*std::size_t(ny));
    const auto cx=[&](double x){return std::clamp(int(std::floor((x-x0)/cell)),0,nx-1);};
    const auto cy=[&](double y){return std::clamp(int(std::floor((y-y0)/cell)),0,ny-1);};
    for(std::uint32_t k=0;k<bodies.size();++k)
        for(int j=cy(bodies[k].y0);j<=cy(bodies[k].y1);++j) for(int i=cx(bodies[k].x0);i<=cx(bodies[k].x1);++i)
            grid[std::size_t(j)*std::size_t(nx)+std::size_t(i)].push_back(k);
    std::vector<std::uint32_t> stamp(bodies.size(),0);std::uint32_t visit=0;
    for(std::size_t hi=0;hi<p.hypotheses.size();++hi) {
        const auto& h=p.hypotheses[hi];
        const Actor* a=p.actor(h.actor);
        if(!a) continue;
        const double hl=a->length/2+p.grow_along_m,hw=a->width/2+p.grow_side_m,r=std::hypot(hl,hw);
        bool open=false,contact=false;StConflict c;double last_t=0;detail::Obb first{};
        const auto close=[&] {
            if(!open) return;
            c.t_out=last_t;
            if(rights) c.right=right_at(*rights,c.front,c.s_lo,c.s_hi,w,!contact);
            out.push_back(c);open=false;contact=false;
        };
        const bool moving=h.source!=Source::Standing && now && now->valid;
        // Queued behind the truck in its own lane: in the own band behind the body's rear end, going the own lane's way.
        if(moving && !h.boxes.empty()) {
            const auto& b0=h.boxes.front();
            const auto [off,ko]=w.own_offset(b0.x,b0.y,w.own_hint.empty()?0:w.own_hint.front());
            const detail::Obb& rear=now->trailer_ok?now->trailer:now->tractor;
            const double along=(b0.x-rear.cx)*rear.ux+(b0.y-rear.cy)*rear.uy;
            if(std::isfinite(off) && !(w.own_cut && ko==0) && std::abs(off)+a->width/2<=w.own_half_m && along<-rear.hl && std::cos(double(b0.yaw)-w.own[ko][2])>=follower_cos) continue;
        }
        for(const auto& box:h.boxes) {
            // Behind the truck, or held by it: its own box meets the truck's body now first (the header's rule).
            if(moving) {
                const double cb=std::cos(double(box.yaw)),sb=std::sin(double(box.yaw));
                const detail::Obb own{box.x,box.y,cb,sb,a->length/2,a->width/2};
                const auto behind=[&](const detail::Obb& part) {
                    if(std::hypot(own.cx-part.cx,own.cy-part.cy)>std::hypot(own.hl,own.hw)+std::hypot(part.hl,part.hw)) return false;
                    return detail::overlap(own,part) && (a->stopped_s>0 || cb*part.ux+sb*part.uy>=follower_cos);
                };
                if(behind(now->tractor) || (now->trailer_ok && behind(now->trailer))) {open=false;break;}
            }
            bool hit=false;double lo=INFINITY,hi_s=-INFINITY,along=0;const Body* at=nullptr;Space space=Space::Unknown;
            if(box.x+r>=x0 && box.x-r<=x1 && box.y+r>=y0 && box.y-r<=y1) {
                const detail::Obb ob{box.x,box.y,std::cos(double(box.yaw)),std::sin(double(box.yaw)),hl,hw};
                ++visit;
                for(int j=cy(box.y-r);j<=cy(box.y+r);++j) for(int i=cx(box.x-r);i<=cx(box.x+r);++i)
                    for(const auto k:grid[std::size_t(j)*std::size_t(nx)+std::size_t(i)]) {
                        if(stamp[k]==visit) continue;
                        stamp[k]=visit;
                        const auto& b=bodies[k];
                        if(box.x+r<b.x0 || box.x-r>b.x1 || box.y+r<b.y0 || box.y-r>b.y1) continue;
                        if(!detail::overlap(ob,b.tractor) && !(b.trailer_ok && detail::overlap(ob,b.trailer))) continue;
                        // The box (not grown) reaches out of the own band: not a lead in the own lane.
                        const auto [off,ko]=w.own_offset(box.x,box.y,w.own_hint.size()>b.i?w.own_hint[b.i]:0);
                        const auto& st=w.stations[b.i];
                        if(std::isfinite(off)) {
                            const double phi=double(box.yaw)-w.own[ko][2];
                            const double ext=std::abs(std::sin(phi))*a->length/2+std::abs(std::cos(phi))*a->width/2;
                            if(std::abs(off)+ext<=w.own_half_m) continue;
                            // A lane of the same direction: only a box going the own lane's way is alongside.
                            if(st.space==Space::SameWay && !(std::cos(phi)>alongside_cos)) continue;
                        }
                        if(!contact && rights) {
                            const detail::Obb exact{ob.cx,ob.cy,ob.ux,ob.uy,a->length/2+contact_margin_m,a->width/2+contact_margin_m};
                            contact=detail::overlap(exact,b.tractor) || (b.trailer_ok && detail::overlap(exact,b.trailer));
                        }
                        if(!hit) space=st.space;
                        if(st.s<lo) {along=ob.ux*b.tractor.ux+ob.uy*b.tractor.uy;at=&b;}
                        hit=true;lo=std::min(lo,st.s);hi_s=std::max(hi_s,st.s);
                    }
            }
            if(hit) {
                const bool lower=!open || lo<c.s_lo;
                if(!open) {
                    first={box.x,box.y,std::cos(double(box.yaw)),std::sin(double(box.yaw)),a->length/2,a->width/2};
                    c=StConflict{};c.actor=h.actor;c.hypothesis=int(hi);c.source=h.source;c.space=space;
                    c.front=a->front?a->front:a->id;c.s_lo=lo;c.s_hi=hi_s;c.t_in=box.t;c.arrival_mps=std::isfinite(box.speed)?box.speed:a->speed;c.along=along;open=true;
                } else {c.s_lo=std::min(c.s_lo,lo);c.s_hi=std::max(c.s_hi,hi_s);}
                if(lower) {
                    const auto& rear=at->trailer_ok?at->trailer:at->tractor;
                    const double length=(first.cx+first.ux*first.hl-rear.cx)*rear.ux+(first.cy+first.uy*first.hl-rear.cy)*rear.uy+rear.hl;
                    c.behind_m=std::max(0.,length)*std::max(0.,first.ux*rear.ux+first.uy*rear.uy);
                }
                last_t=box.t;
            } else close();
        }
        // Still overlapping at the hypothesis' last box: standing there, it stays (t_out infinite; where its box itself,
        // grown by contact_margin_m only, touches the body: contact_s); moving, the cell ends at the horizon.
        const auto stands=[&] {
            if(h.source==Source::Standing) return true;
            const auto n=h.boxes.size();
            return n>=2 && std::hypot(h.boxes[n-1].x-h.boxes[n-2].x,h.boxes[n-1].y-h.boxes[n-2].y)<1e-3;
        };
        if(open && stands() && h.source!=Source::Standing && c.space==Space::SameWay) {
            // A lane of the same direction: the cell ends where the vehicle comes to a stand in it.
            std::size_t k=h.boxes.size()-1;
            while(k>0 && std::hypot(h.boxes[k-1].x-h.boxes.back().x,h.boxes[k-1].y-h.boxes.back().y)<1e-3) --k;
            last_t=std::max(c.t_in,double(h.boxes[k].t));
        } else if(open && stands()) {
            last_t=INFINITY;
            if(!h.boxes.empty()) {
                const auto& box=h.boxes.back();
                const detail::Obb ob{box.x,box.y,std::cos(double(box.yaw)),std::sin(double(box.yaw)),a->length/2+contact_margin_m,a->width/2+contact_margin_m};
                for(const auto& b:bodies) {
                    if(!detail::overlap(ob,b.tractor) && !(b.trailer_ok && detail::overlap(ob,b.trailer))) continue;
                    c.contact_s=w.stations[b.i].s;
                    break;
                }
            }
        }
        close();
    }
    return out;
}

// The least braking that keeps the other vehicle off the truck: a stop before the overlap, or falling in behind the rig,
// UN R79 5.6.4.7 solved for the braking: S = dv*t_B + dv^2/(2a) + v_truck*t_G, with the truck's speed and length taken
// along the other's heading. S: from the other's front to the rig's
// rear end when the other sees the truck; of a truck still to enter, where one ahead at that speed would be then.
static double required_braking(const StConflict& cell,const Prediction& p,double seen,double enter,double truck_mps,const SpeedSettings& set) {
    if(seen>=cell.t_in || cell.hypothesis<0) return INFINITY;
    const auto& boxes=p.hypotheses[std::size_t(cell.hypothesis)].boxes;
    double distance=0,speed=cell.arrival_mps;
    for(std::size_t i=1;i<boxes.size() && boxes[i].t<=cell.t_in;++i) {
        const auto& a=boxes[i-1];
        const auto& b=boxes[i];
        if(b.t<=seen) continue;
        const double part=std::min(1.,(b.t-seen)/(b.t-a.t));
        distance+=part*std::hypot(b.x-a.x,b.y-a.y);
        if(a.t<=seen && std::isfinite(a.speed) && std::isfinite(b.speed))
            speed=b.speed+part*(a.speed-b.speed);
    }
    const double ahead=truck_mps*std::max(0.,cell.along),closing=std::max(0.,speed-ahead);
    const double gap=distance-cell.behind_m-ahead*std::max(0.,enter-seen);
    const auto braking=[](double dv,double room){return room>0?dv*dv/(2*room):INFINITY;};
    return std::min(braking(speed,distance-speed*set.reaction_s),braking(closing,gap-closing*set.reaction_s-ahead*set.gap_s));
}

Occupancy occupancy(const StConflict& cell,const Prediction& p,const detail::Profile& path,
                    bool inside,const SpeedSettings& set,double delay_s) {
    const double enter=path.reach(cell.s_lo)+delay_s;
    const double seen=inside || cell.right==Right::Ours?0:enter;
    return {enter,path.reach_past(cell.s_hi)+delay_s,required_braking(cell,p,seen,enter,path.speed_at(cell.t_in-delay_s),set)};
}

double yield_accel(double distance,double speed,double enter_s) {
    if(enter_s<=0) return INFINITY;
    if(distance<=0) return speed>0?-INFINITY:0;
    if(std::isfinite(enter_s) && distance>speed*enter_s/2)
        return 2*(distance-speed*enter_s)/(enter_s*enter_s);
    return -stop_line_decel(speed,distance,0);
}

SpeedDecision decide(const EgoSweep& w,const Prediction& p,const SpeedInputs& in,const SpeedSettings& set) {
    SpeedDecision d;
    const double here=in.s_now,v=std::max(0.,in.speed);
    const double stop=here+braking_distance_m(v,set.wait_max_decel_mps2);
    const auto now=ego_now(w,here);
    d.conflicts=st_conflicts(w,p,in.rights,set.contact_margin_m,&now,std::cos(set.follower_heading_deg*std::numbers::pi/180));
    struct Place {double begin,end,wait;};
    std::vector<Place> places;
    for(const auto& st:w.stations) {
        const bool open=!places.empty() && !std::isfinite(places.back().end);
        if(!others(st.space)) {
            if(open) places.back().end=st.s;
        } else if(!open) {
            double wait=st.s-set.blocked_back_m;
            if(!places.empty()) wait=std::max(wait,places.back().end);
            else if(w.wait_s+in.stop_margin_m>=here) wait=std::min(wait,w.wait_s);
            places.push_back({st.s,INFINITY,wait});
        }
    }
    const auto limit=[&](Plan plan,double at,double enter,int index,std::uint64_t id) {
        const double wait=std::max(stop,at);
        const double cap=std::max(-set.wait_max_decel_mps2,yield_accel(wait-here,v,enter));
        if(cap>=d.accel_cap_mps2) return;
        d.accel_cap_mps2=cap;d.enter_s=enter;d.deciding=index;
        d.ego_in=d.ego_out=NAN;
        d.plan=plan;
        d.wait_s=wait;
        d.wait_line_s=w.path_s_at(d.wait_s+w.front_m+in.stop_margin_m);
        d.key=std::string(plan_name(plan))+" "+std::to_string(id);
        d.text=in.what+": "+d.key+" at s "+std::to_string(d.wait_line_s);
    };
    auto blocked=in.blocked_by;
    double contact=in.blocked_s;
    const double bumper=std::isfinite(in.stop_line_s)?w.s_at_path(in.stop_line_s)-w.front_m:NAN;
    const double line=bumper>=here?std::max(here,bumper-in.stop_margin_m):NAN;
    int obstacle=-1;
    for(int i=0;i<int(d.conflicts.size());++i) {
        auto& cell=d.conflicts[std::size_t(i)];
        cell.margin_s=set.gap_s;
        if(cell.source==Source::Standing && cell.s_hi>=here && std::isfinite(cell.contact_s)
           && (!blocked || cell.contact_s<contact)) {
            blocked=cell.front;contact=cell.contact_s;obstacle=i;
        }
    }
    const double end=w.stations.empty()?here:w.stations.back().s+w.step_m;
    const auto env=detail::envelope(in,end,set.cap_decel_mps2,line,set.stop_decel_mps2);
    const auto path=detail::drive(here,v,p.horizon_s,set.dt_s,end,set.accel_mps2,in.speed_down_mps2,in.accel_now_mps2,
                                  [&](double,double s){return env.at(s);});
    for(const auto& place:places) {
        if(place.end<=here) continue;
        const bool inside=here>=place.begin;
        if(!std::isfinite(d.entry_s)) {d.entry_s=place.begin;d.inside=inside;}
        if(blocked && contact<place.end) {
            if(!inside && stop<place.begin) contact=std::min(contact,place.wait+set.blocked_back_m);
            break;
        }
        if(stop>=place.begin) continue;
        const double first=path.reach(place.begin);
        if(!std::isfinite(first)) continue;
        // 한 차량을 보낸 뒤 같은 자리의 나머지 차량과 다시 대조한다.
        double delay=0;
        int deciding=-1;
        while(first+delay<=p.horizon_s) {
            double next=delay;
            for(int i=0;i<int(d.conflicts.size());++i) {
                const auto& cell=d.conflicts[std::size_t(i)];
                if(cell.source==Source::Standing || cell.s_hi<place.begin
                   || cell.s_lo>=place.end || cell.s_lo>=line) continue;
                const auto t=occupancy(cell,p,path,inside,set,delay);
                if(!t.yields(cell,set)) continue;
                const double after=cell.t_out+set.gap_s-path.reach(cell.s_lo);
                if(after>next) {next=after;deciding=i;}
            }
            if(next==delay) break;
            delay=next;
        }
        if(deciding<0) continue;
        const auto& cell=d.conflicts[std::size_t(deciding)];
        limit(Plan::Wait,place.wait,first+delay<=p.horizon_s?first+delay:INFINITY,deciding,cell.front);
        if(d.deciding==deciding) {
            d.ego_in=path.reach(cell.s_lo);
            d.ego_out=path.reach_past(cell.s_hi);
        }
    }
    if(blocked) limit(Plan::Blocked,contact-set.blocked_back_m,INFINITY,obstacle,blocked);
    return d;
}

} // namespace prediction
