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
        bool open=false,contact=false;StConflict c;double last_t=0;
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
            bool hit=false;double lo=INFINITY,hi_s=-INFINITY;Space space=Space::Unknown;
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
                        hit=true;lo=std::min(lo,st.s);hi_s=std::max(hi_s,st.s);
                    }
            }
            if(hit) {
                if(!open) {
                    c=StConflict{};c.actor=h.actor;c.hypothesis=int(hi);c.source=h.source;c.space=space;
                    c.front=a->front?a->front:a->id;c.s_lo=lo;c.s_hi=hi_s;c.t_in=box.t;c.arrival_mps=std::isfinite(box.speed)?box.speed:a->speed;open=true;
                } else {c.s_lo=std::min(c.s_lo,lo);c.s_hi=std::max(c.s_hi,hi_s);}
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

struct Crossing {
    double begin,end,wait;
};

static std::vector<Crossing> crossings(const EgoSweep& w,const PointRights* rights,double back) {
    std::vector<Crossing> result;
    if(!rights) return result;
    for(const auto& [_,point]:*rights) {
        const double begin=point.from-w.front_m,end=point.to+w.rear_m;
        if(result.empty()) {
            result.push_back({begin,end,begin-back});
            continue;
        }
        auto& prev=result.back();
        const auto free=std::find_if(w.stations.begin(),w.stations.end(),[&](const auto& st) {
            return prev.end<=st.s && st.s<=begin && st.space==Space::Own;
        });
        if(free==w.stations.end()) {
            prev.begin=std::min(prev.begin,begin);
            prev.end=std::max(prev.end,end);
        } else {
            prev.end=free->s;
            double wait=free->s;
            for(auto i=free;i!=w.stations.end() && i->s<=begin-back;++i)
                if(i->space==Space::Own) wait=i->s;
            result.push_back({begin,end,wait});
        }
    }
    return result;
}

bool may_enter(const StConflict& cell,double arrival_s,const SpeedSettings& set) {
    if(arrival_s>=cell.t_out+set.gap_s) return true;
    const double available=cell.right==Right::Ours?cell.t_in:cell.t_in-arrival_s-set.reaction_s;
    return available>=cell.arrival_mps/(2*set.yield_decel_mps2);
}

SpeedDecision decide(const EgoSweep& w,const Prediction& p,const SpeedInputs& in,const SpeedSettings& set) {
    SpeedDecision d;
    const double here=in.s_now,v=std::max(0.,in.speed);
    const double stop=here+braking_distance_m(v,set.wait_max_decel_mps2);
    const auto now=ego_now(w,here);
    d.conflicts=st_conflicts(w,p,in.rights,set.contact_margin_m,&now,std::cos(set.follower_heading_deg*std::numbers::pi/180));
    const auto spans=crossings(w,in.rights,set.blocked_back_m);
    const auto first=std::find_if(spans.begin(),spans.end(),[&](const auto& a){return here<a.end;});
    const bool mapped=first!=spans.end();
    d.entry_s=mapped?first->begin:w.leave_s;
    if(!mapped && std::isfinite(w.back_s) && here>=w.back_s) return d;
    d.inside=here>=d.entry_s;
    double wait=mapped?first->wait:w.wait_s;
    if(mapped && first==spans.begin() && w.wait_s+in.stop_margin_m>=here) wait=std::min(wait,w.wait_s);
    const auto next=mapped?std::next(first):spans.end();
    const auto last=d.inside && next!=spans.end()?next:first;
    const auto halt=[&](Plan plan,double at,std::uint64_t id) {
        d.plan=plan;
        d.wait_s=std::max(stop,at);
        d.wait_line_s=w.path_s_at(d.wait_s+w.front_m+in.stop_margin_m);
        d.cap_mps=INFINITY;
        d.key=std::string(plan_name(plan))+" "+std::to_string(id);
        d.text=in.what+": "+d.key+" at s "+std::to_string(d.wait_line_s);
    };
    auto blocked=in.blocked_by;
    double contact=in.blocked_s;
    const double bumper=std::isfinite(in.stop_line_s)?w.s_at_path(in.stop_line_s)-w.front_m:NAN;
    const double line=bumper>=here?std::max(here,bumper-in.stop_margin_m):NAN;
    std::vector<int> cells;
    double end=here;
    for(int i=0;i<int(d.conflicts.size());++i) {
        auto& c=d.conflicts[std::size_t(i)];
        c.margin_s=set.gap_s;
        if(c.s_hi<here) continue;
        if(c.source==Source::Standing) {
            if(std::isfinite(c.contact_s) && (!blocked || c.contact_s<contact)) {
                blocked=c.front;contact=c.contact_s;d.deciding=i;
            }
            continue;
        }
        if(c.s_lo<=stop || c.s_lo>=line || (mapped && c.s_lo>=last->end)) continue;
        cells.push_back(i);
        end=std::max(end,c.s_hi);
    }
    if(blocked) {
        double at=contact-set.blocked_back_m;
        if(!d.inside && std::isfinite(wait)) at=std::min(at,wait);
        if(v<standstill::junction_wait) at=here;
        halt(Plan::Blocked,at,blocked);
        return d;
    }
    if(cells.empty() || !std::isfinite(d.entry_s)) return d;
    const auto cell=[&](int i)->const StConflict& {return d.conflicts[std::size_t(i)];};
    std::stable_sort(cells.begin(),cells.end(),[&](int i,int j){return cell(i).s_lo<cell(j).s_lo;});
    const auto env=detail::envelope(in,end+w.step_m,set.cap_decel_mps2,line,set.stop_decel_mps2);
    const auto run=[&](double cap) {
        return detail::drive(here,v,p.horizon_s,set.dt_s,end+w.step_m,set.accel_mps2,in.speed_down_mps2,
                             [&](double,double s){return std::min(cap,env.at(s));});
    };
    auto path=run(INFINITY);
    for(;;) {
        const auto hit=std::find_if(cells.begin(),cells.end(),[&](int i) {
            const auto& c=cell(i);
            const double t=path.reach(c.s_lo);
            return std::isfinite(t) && !may_enter(c,t,set);
        });
        if(hit==cells.end()) return d;
        const auto& c=cell(*hit);
        const double clear=c.t_out+set.gap_s;
        if(v>standstill::junction_wait && clear<=p.horizon_s) {
            const double average=(c.s_lo-here)/clear;
            const double target=std::min(average,2*average-v);
            if(target>standstill::junction_wait && target<d.cap_mps) {
                auto delayed=run(target);
                if(delayed.reach(c.s_lo)>=clear) {
                    d.deciding=*hit;
                    d.plan=Plan::Slow;d.cap_mps=target;
                    path=std::move(delayed);
                    d.ego_in=path.reach(c.s_lo);d.ego_out=path.reach_past(c.s_hi);
                    d.key="slow "+std::to_string(c.front);
                    d.text=in.what+": "+d.key+" until "+std::to_string(clear)+" s";
                    continue;
                }
            }
        }
        const bool ahead=last!=first && c.s_lo>=first->end;
        const double before=std::min(c.s_lo,ahead?last->begin:d.entry_s);
        const double target=std::min(ahead?last->wait:wait,c.s_lo-set.blocked_back_m);
        double at=NAN;
        for(const auto& st:w.stations) {
            if(st.s>=before) break;
            if(st.s<stop || st.space!=Space::Own) continue;
            at=st.s;
            if(at>=target) break;
        }
        if(!std::isfinite(at)) {
            cells.erase(hit);
            continue;
        }
        d.deciding=*hit;
        d.ego_in=path.reach(c.s_lo);
        d.ego_out=path.reach_past(c.s_hi);
        halt(Plan::Wait,at,c.front);
        return d;
    }
}

} // namespace prediction
