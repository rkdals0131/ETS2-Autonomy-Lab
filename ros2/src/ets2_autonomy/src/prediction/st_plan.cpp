#include "prediction/st_plan.hpp"
#include "control/standstill.hpp"
#include "control/stop_point.hpp"
#include <cstring>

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
    // A prediction margin reaching an unrelated flow does not give a vehicle on
    // another mapped approach that flow's priority. Keep actual contact conservative.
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
            c.t_out=last_t;c.margin_s=std::min(p.margin_max_s,p.margin_s+p.margin_per_s*c.t_in);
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
                    c.front=a->front?a->front:a->id;c.yields=h.yields;c.s_lo=lo;c.s_hi=hi_s;c.t_in=box.t;c.arrival_mps=std::isfinite(box.speed)?box.speed:a->speed;open=true;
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

// Split only where the whole rig fits in its own lane between swept conflict zones.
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

SpeedDecision decide(const EgoSweep& w,const Prediction& p,const SpeedInputs& in,const SpeedSettings& set) {
    SpeedDecision d;
    const auto now=ego_now(w,in.s_now);
    d.conflicts=st_conflicts(w,p,in.rights,set.contact_margin_m,&now,std::cos(set.follower_heading_deg*std::numbers::pi/180));
    const std::string head=in.what.empty()?std::string():in.what+": ";
    char text[320];
    const double v0=std::max(0.0,std::isfinite(in.speed)?in.speed:0.0);
    const auto line_of=[&](double s){return w.path_s_at(s+w.front_m+in.stop_margin_m);};
    const double stopping=braking_distance_m(v0,set.wait_max_decel_mps2);   // the hardest stop a Wait asks for
    // Which cells count: not those of poses the truck has passed (a sweep that starts behind it), Ours
    // only where its vehicle could not stop for it. A vehicle staying where it stands (its Standing box) counts
    // only where its own box touches the path (contact_s): where it stands is known, the prediction's growth is
    // for vehicles that move (its launch is a hypothesis of its own); touching, it counts even when it yields
    // (it yields, but it is in the way).
    for(auto& c:d.conflicts) if(c.s_lo<in.s_now && c.s_hi>=in.s_now) {c.s_lo=in.s_now;if(c.contact_s<in.s_now) c.contact_s=in.s_now;}
    const auto staying=[](const StConflict& c) {return c.source==Source::Standing && !std::isfinite(c.t_out);};
    std::vector<int> live;
    for(int i=0;i<int(d.conflicts.size());++i) {
        const auto& c=d.conflicts[std::size_t(i)];
        if(c.s_hi<in.s_now) continue;
        if(staying(c)) {if(!std::isfinite(c.contact_s)) continue;}
        else if(c.yields) continue;
        if(c.right==Right::Ours) {
            const Actor* a=p.actor(c.actor);
            const double v=a?std::max(0.0,a->speed):0.0;
            if(c.t_in>0 && v/(2*c.t_in)<=set.wait_max_decel_mps2) continue;
        }
        if(c.right==Right::Equal && !staying(c)) {
            const Actor* a=p.actor(c.actor);
            if(a && !(a->speed>set.interaction.moving_mps)) continue;
        }
        live.push_back(i);
    }
    d.live=live;
    // A moving vehicle, not accelerating, that could still stop before its cell (one with an end) at first_yield_decel_mps2
    // lets a truck already in the cell's range go first (the header's first_by).
    const double courtesy=set.first_yield_decel_mps2>0?set.courtesy_mps2(in.waited_s):0;
    if(courtesy>0) for(const int i:live) {
        auto& c=d.conflicts[std::size_t(i)];
        const Actor* a=p.actor(c.actor);
        if(!a || c.source==Source::Standing || !std::isfinite(c.t_out) || !(a->speed>set.interaction.moving_mps)
           || !(a->accel<=set.interaction.moving_accel_mps2)) continue;
        c.first_by=c.t_in-c.margin_s-c.arrival_mps/(2*courtesy)-set.launch_delay_s;
    }
    const auto goes_first=[&](const detail::Profile& pr,const StConflict& c) {return pr.reach(c.s_lo)<=c.first_by;};
    const auto spans=crossings(w,in.rights,set.blocked_back_m);
    auto entry=std::find_if(spans.begin(),spans.end(),[&](const auto& a){return in.s_now<a.end;});
    const bool mapped=entry!=spans.end();
    double leave=w.leave_s,wait_at=w.wait_s;
    if(mapped) {
        leave=entry->begin;
        wait_at=entry->wait;
        if(entry==spans.begin() && w.wait_s+in.stop_margin_m>=in.s_now) wait_at=std::min(wait_at,w.wait_s);
    }
    const bool has_leave=std::isfinite(leave);
    const bool past=!mapped && has_leave && std::isfinite(w.back_s) && in.s_now>=w.back_s;
    const bool in_space=has_leave && !past && in.s_now>=leave-set.inside_m;
    d.inside=in_space;d.entry_s=leave;
    // In the space, a truck that was stopping and slid at most hold_in_m in still stops, as soon as it can.
    const bool stopping_before=in.last==Plan::Wait || in.last==Plan::Blocked || in.last==Plan::Creep;
    const bool stopping_inside=in.previous && in.previous->inside && in.previous->wait_s>leave;
    const bool hold=in_space && stopping_before && !stopping_inside && in.s_now<leave-set.inside_m+set.hold_in_m;
    // A standing vehicle no path goes around: stage 1's (blocked_by), or a parked one, or one standing
    // standing_s, whose own box touches the path ahead (contact_s). In the space too: the truck stops before it
    // where it would rather not, not into it (a truck that slid in while stopping: where it can).
    std::uint64_t blocked_by=in.blocked_by;double blocked_s=in.blocked_s;
    if(!blocked_by) for(const int i:live) {
        const auto& c=d.conflicts[std::size_t(i)];
        const Actor* a=p.actor(c.actor);
        if(!staying(c) || !a || !(c.contact_s>=in.s_now)) continue;
        // In the space, at once: there the ACC does not see a vehicle on another curve (drive4-rb: it stopped in the
        // swing and the truck ran into it before it had stood standing_s).
        if(a->kind!=ParkedKind && a->stopped_s<set.interaction.standing_s && !in_space) continue;
        if(!blocked_by || c.contact_s<blocked_s) {blocked_by=c.front;blocked_s=c.contact_s;d.deciding=i;}
    }
    if(blocked_by && !past) {
        double wait=std::isfinite(blocked_s)?blocked_s-set.blocked_back_m:in_space?NAN:wait_at;
        if(std::isfinite(wait_at) && !in_space) wait=std::isfinite(wait)?std::min(wait,wait_at):wait_at;
        if(hold) wait=in.s_now+stopping;
        if(std::isfinite(wait) && wait<in.s_now) wait=in.s_now+stopping;
        // A truck (nearly) standing short of the line stays where it stands: nearer, it cannot pass that vehicle
        // either, and it may close that vehicle's own way out (drive4-rb, drive4-road2: the truck crawled the last
        // metres to the line into the path of the car standing for it, which then held for good).
        if(v0<set.blocked_still_mps && std::isfinite(wait) && wait>in.s_now) wait=in.s_now;
        d.plan=Plan::Blocked;d.wait_s=wait;d.wait_line_s=std::isfinite(wait)?line_of(wait):NAN;
        d.key="blocked "+std::to_string(blocked_by);
        std::snprintf(text,sizeof text,in_space?"inside the space: stopping before standing vehicle %llu; no path around it"
                                               :"blocked by standing vehicle %llu inside the space; no path around it",(unsigned long long)blocked_by);
        d.text=head+text;
        return d;
    }
    if(!has_leave) {d.key="clear";d.text=head+"the path stays in its lane";return d;}
    if(past) {d.key="passed";d.text="";return d;}
    // In the space: on (it does not stop there), unless the truck was stopping and slid at most hold_in_m in (hold:
    // it still stops, as soon as it can), or the path meets a vehicle ahead with no margin at all, far enough to
    // stop before it (below).
    // The envelope and the profiles.
    double s_end=in.s_now+1;
    for(const int i:live) s_end=std::max(s_end,d.conflicts[std::size_t(i)].s_hi+1);
    const double stop_s=std::isfinite(in.stop_line_s)?w.s_at_path(in.stop_line_s)-w.front_m-in.stop_margin_m:NAN;
    const double stop_ref=std::isfinite(stop_s) && stop_s>=in.s_now-.5?stop_s:NAN;
    const auto env=detail::envelope(in,s_end+5,set.cap_decel_mps2,stop_ref,set.stop_decel_mps2);
    const double horizon=p.horizon_s>0?p.horizon_s:30;
    auto go=detail::drive(in.s_now,v0,horizon,set.dt_s,s_end,set.accel_mps2,INFINITY,[&](double,double s){return env.at(s);});
    // In the order of arrival the truck, there first, goes first.
    std::erase_if(live,[&](int i) {
        const auto& c=d.conflicts[std::size_t(i)];
        return c.right==Right::Equal && std::isfinite(c.t_out) && !(c.t_in<go.reach(c.s_lo));
    });
    d.live=live;
    if(in.previous && in_space) {
        for(auto& c:d.conflicts)
            c.clearing=std::any_of(in.previous->conflicts.begin(),in.previous->conflicts.end(),
                                   [&](const auto& old){return old.clearing && old.front==c.front;});
    }
    const auto next=mapped?std::next(entry):spans.end();
    const bool can_wait_ahead=next!=spans.end() && in.s_now+stopping<=next->wait;
    if(in_space && !hold) {
        // A vehicle the path meets with no margin at all (grown boxes, no time margin), far enough ahead to stop
        // before it: stop before it, as soon as it can.
        int hit=-1;
        for(const int i:live) {
            const auto& c=d.conflicts[std::size_t(i)];
            if(c.s_lo<in.s_now+stopping+set.blocked_back_m) continue;
            if(can_wait_ahead && c.right!=Right::Ours && c.s_lo>=entry->end) continue;
            // Only a vehicle coming on (moving): one standing may be standing for the truck, and the truck stopping
            // for its launch in the space leaves both standing; one that stays is Blocked's, by contact. Of one
            // braking (it may be stopping for the truck) only its stop, and a stop (a cell without an end) only where
            // the vehicle's own box there touches the path (contact_s): its grown box ahead of the truck is no reason
            // to stop in the space (drive4-road3: both stood), its stop in the swing is (drive4-rb: it stopped there
            // and the truck ran into it).
            const Actor* a=p.actor(c.actor);
            if(!a) continue;
            const bool crossing=c.clearing && c.source!=Source::Standing && a->speed>0;
            if(!crossing && !(a->speed>=set.inside_moving_mps)) continue;
            const bool braking=std::isfinite(a->accel) && a->accel<-set.inside_braking_mps2;
            if(!crossing && set.inside_yield_decel_mps2>0 && std::isfinite(c.t_in) && c.t_in>0 && a->speed*a->speed/(2*a->speed*c.t_in)<=set.inside_yield_decel_mps2) continue;
            if(v0>=set.interaction.moving_mps && braking && !crossing && c.space!=Space::SameWay && std::isfinite(c.t_out) && c.hypothesis>=0) {
                const auto& stop=p.hypotheses[std::size_t(c.hypothesis)].emergency_stop;
                if(std::isfinite(stop.t) && go.reach_past(c.s_hi)>=c.t_in) {
                    const detail::Obb ob{stop.x,stop.y,std::cos(double(stop.yaw)),std::sin(double(stop.yaw)),
                                         a->length/2+set.contact_margin_m,a->width/2+set.contact_margin_m};
                    for(const auto& st:w.stations) {
                        if(st.s<c.s_lo || st.s>c.s_hi || !others(st.space)) continue;
                        if(!detail::overlap(ob,detail::obb(st.tractor,w.tractor_margin_m)) &&
                           !(std::isfinite(st.trailer[0][0]) && detail::overlap(ob,detail::obb(st.trailer,0)))) continue;
                        if(hit<0 || c.s_lo<d.conflicts[std::size_t(hit)].s_lo) hit=i;
                        break;
                    }
                }
            }
            if(std::isfinite(c.t_out)?(braking && !crossing):!std::isfinite(c.contact_s)) continue;
            const double t0=go.reach(c.s_lo),t1=go.reach_past(c.s_hi);
            const bool meets=std::isfinite(t0)?t0<=c.t_out && t1>=c.t_in:!std::isfinite(c.t_out);
            if(meets && (hit<0 || c.s_lo<d.conflicts[std::size_t(hit)].s_lo)) hit=i;
        }
        if(hit>=0) {
            const auto& c=d.conflicts[std::size_t(hit)];
            d.plan=Plan::Wait;d.deciding=hit;d.wait_s=std::max(in.s_now+stopping,c.s_lo-set.blocked_back_m);d.wait_line_s=line_of(d.wait_s);
            d.go_ego_in=go.reach(c.s_lo);d.go_ego_out=go.reach_past(c.s_hi);
            d.key="inside wait "+std::to_string(c.front);
            std::snprintf(text,sizeof text,"inside the space: stopping at s %.0f, vehicle %llu meets the path ahead (in %.1f-%.1f s; the truck there %.1f-%.1f s)",
                          d.wait_line_s,(unsigned long long)c.front,c.t_in,c.t_out,d.go_ego_in,d.go_ego_out);
            d.text=head+text;
            return d;
        }
        if(!can_wait_ahead) {
            d.key="inside";d.text=head+"inside the space: going on (the ACC acts on what comes)";
            return d;
        }
        entry=next;
        leave=entry->begin;
        d.entry_s=leave;
        wait_at=entry->wait;
    }
    if(mapped) {
        std::erase_if(live,[&](int i) {
            const auto& c=d.conflicts[std::size_t(i)];
            return c.right==Right::Ours || c.s_lo>=entry->end ||
                (entry!=spans.begin() && c.s_hi<std::prev(entry)->end);
        });
        d.live=live;
    }
    // The approach cap: with a cell close in time to the truck's passage (approach_window_s) the truck comes
    // to the wait at approach_floor_mps at most, slowing from approach_decel_mps2 before it, so that a wait decided
    // late (a vehicle stopping for the truck in its path) is still one it can make at the wait.
    bool approach=false;
    if((!in_space || can_wait_ahead) && std::isfinite(wait_at) && in.s_now<wait_at)
        for(const int i:live) {
            const auto& c=d.conflicts[std::size_t(i)];
            if(goes_first(go,c)) continue;
            const double t0=go.reach(c.s_lo),t1=go.reach_past(c.s_hi);
            const double before=c.t_in-c.margin_s-t1,after=std::isfinite(t0)?t0-(c.t_out+c.margin_s):std::isfinite(c.t_out)?INFINITY:-INFINITY;
            if(std::max(before,after)<set.approach_window_s) {approach=true;break;}
        }
    // Slowing can put the truck in the next crossing's time window. Keep its normal profile
    // if earlier traffic clears before the wait and the whole rig clears before the rest.
    if(approach && (mapped || w.leave_space==Space::Junction) && v0>=set.interaction.moving_mps) {
        const double at_wait=go.reach(wait_at);
        bool before=false;
        for(const int i:live) {
            const auto& c=d.conflicts[std::size_t(i)];
            if(c.space!=Space::Junction) {before=false;break;}
            if(at_wait>c.t_out+c.margin_s) continue;
            before=go.reach_past(c.s_hi)<c.t_in-c.margin_s;
            if(!before) break;
        }
        if(before) approach=false;
    }
    const auto approach_at=[&](double s) {
        return approach && s<wait_at?std::sqrt(set.approach_floor_mps*set.approach_floor_mps+2*set.approach_decel_mps2*(wait_at-s)):INFINITY;
    };
    const auto env_at=[&](double s) {return std::min(env.at(s),approach_at(s));};
    if(approach) go=detail::drive(in.s_now,v0,horizon,set.dt_s,s_end,set.accel_mps2,set.cap_decel_mps2,[&](double,double s){return env_at(s);});
    const double approach_cap=approach_at(in.s_now+v0*set.approach_lookahead_s);
    const auto sample=[&](const detail::Profile& pr) {
        std::vector<std::array<float,2>> out;double next=in.s_now;
        for(std::size_t k=0;k<pr.s.size();++k) if(pr.s[k]>=next-1e-6) {out.push_back({pr.s[k],pr.v[k]});next=pr.s[k]+1;}
        return out;
    };
    const auto describe_cell=[&](const StConflict& c) {
        char cell[320],when[48];   // its own buffers: the callers' text is still in use
        if(std::isfinite(c.t_out)) std::snprintf(when,sizeof when,"in %.1f-%.1f s",c.t_in,c.t_out);
        else std::snprintf(when,sizeof when,"in from %.1f s on",c.t_in);
        std::snprintf(cell,sizeof cell,"vehicle %llu (%s, %s, %s, margin %.1f s",(unsigned long long)c.front,space_words(c.space),
                      p.hypotheses.size()>std::size_t(c.hypothesis) && c.hypothesis>=0?p.hypotheses[std::size_t(c.hypothesis)].why.c_str():source_name(c.source),
                      when,c.margin_s);
        return std::string(cell);
    };
    // The last point before the space; a truck that was stopping and slid a little in (hold): where it can stop.
    const double latest=hold?in.s_now+stopping:leave-set.inside_m;
    const bool can_stop=hold || !(in.s_now+stopping>latest+1e-6 && v0>standstill::junction_wait);
    const bool crossing_entry=(mapped || w.leave_space==Space::Junction);
    const auto forbidden_departures=[&](const detail::Profile& pr,const StConflict& c,bool reserve) {
        const double tin=pr.reach(c.s_lo),tout=pr.reach_past(c.s_hi);
        if(!std::isfinite(tin)) return std::pair<double,double>{-INFINITY,std::isfinite(c.t_out)?-INFINITY:INFINITY};
        const double before=std::max(c.t_in-c.margin_s-tout,c.first_by-tin);
        double commit=tin;
        if(reserve && can_stop && std::isfinite(c.t_out)) {
            const double limit=c.s_lo-set.blocked_back_m;
            const double enter=pr.reach(latest);
            for(std::size_t k=0;k<pr.s.size();++k) {
                const double v=pr.v[k];
                if(pr.s[k]+braking_distance_m(v,set.wait_max_decel_mps2)<limit) continue;
                commit=std::min(tin,crossing_entry?std::max(enter,double(pr.t[k?k-1:0])):enter);
                break;
            }
        }
        return std::pair{before,c.t_out+c.margin_s-commit};
    };
    const auto first_meeting=[&](const detail::Profile& pr,bool reserve) {
        for(const int i:live) {
            const auto& c=d.conflicts[std::size_t(i)];
            const auto [before,after]=forbidden_departures(pr,c,reserve);
            if(before<0 && after>=0) return i;
        }
        return -1;
    };
    int go_hit=first_meeting(go,approach);
    // The nearest cell's slack (the log; a Slow before keeps on below slow_keep_s).
    double slack=INFINITY;int nearest=-1,first=-1;
    if(go_hit<0) for(const int i:live) {
        const auto& c=d.conflicts[std::size_t(i)];
        if(goes_first(go,c)) {if(first<0 || c.t_in<d.conflicts[std::size_t(first)].t_in) first=i;continue;}
        const double in_t=go.reach(c.s_lo),out_t=go.reach_past(c.s_hi);
        const double before=c.t_in-c.margin_s-out_t,after=in_t-(c.t_out+c.margin_s);
        const double sl=std::max(before,after);
        if(sl<slack) {slack=sl;nearest=i;}
    }
    const auto watch_crossings=[&](const detail::Profile& pr) {
        const double entry=pr.reach(latest);
        for(const int i:live) {
            auto& c=d.conflicts[std::size_t(i)];
            const double end=c.t_out+c.margin_s;
            c.clearing=entry<end && pr.reach(c.s_lo)>end;
        }
    };
    const auto go_decision=[&] {
        if(crossing_entry && can_stop) watch_crossings(go);
        d.plan=Plan::Go;d.profile=sample(go);d.key="go";
        if(std::isfinite(approach_cap) && approach_cap<env.at(in.s_now)) {d.cap_mps=approach_cap;d.approach=true;}
        char cap[160]="";
        if(d.approach) std::snprintf(cap,sizeof cap,", approaching the wait at %.1f m/s",approach_cap);
        if(first>=0) {
            const auto& c=d.conflicts[std::size_t(first)];
            const Actor* a=p.actor(c.actor);
            const std::size_t used=std::strlen(cap);
            std::snprintf(cap+used,sizeof cap-used,"; first before vehicle %llu (in %.1f s, it can stop at %.1f m/s^2)",(unsigned long long)c.front,c.t_in,
                          a && c.t_in>0?c.arrival_mps/(2*c.t_in):0.0);
        }
        if(nearest<0 && first>=0) {
            d.key="go first "+std::to_string(d.conflicts[std::size_t(first)].front);
            d.deciding=first;d.ego_in=go.reach(d.conflicts[std::size_t(first)].s_lo);d.ego_out=go.reach_past(d.conflicts[std::size_t(first)].s_hi);
            d.text=head+"go"+std::string(cap).substr(1);
            return d;
        }
        if(nearest>=0) {
            const auto& c=d.conflicts[std::size_t(nearest)];
            d.key="go "+std::to_string(c.front);   // a line when the vehicle it goes before or after changes
            d.deciding=nearest;d.ego_in=go.reach(c.s_lo);d.ego_out=go.reach_past(c.s_hi);
            std::snprintf(text,sizeof text,"go (vehicle %llu clear by %.1f s%s)",(unsigned long long)c.front,slack,cap);
            d.text=head+text;
        } else d.text=head+"go (no vehicle meets the path)";
        return d;
    };
    const bool go_ok=go_hit<0;
    if(go_ok && in.last==Plan::Slow && nearest>=0 && slack<set.slow_keep_s && v0>=set.slow_min_mps-.2) go_hit=nearest;
    if(go_hit<0) return go_decision();
    const auto& gc=d.conflicts[std::size_t(go_hit)];
    d.go_ego_in=go.reach(gc.s_lo);d.go_ego_out=go.reach_past(gc.s_hi);
    // Slow (a moving truck only: standing it waits): the faster first; holding the present speed first, so
    // a truck already slowed keeps its Slow instead of turning to Wait at the next decision.
    std::vector<double> speeds;
    if(v0>=set.slow_min_mps-.2) {
        speeds.push_back(std::max(set.slow_min_mps,v0));
        for(const double f:set.slow_fraction) speeds.push_back(std::max(set.slow_min_mps,f*v0));
        speeds.push_back(set.slow_min_mps);
    }
    std::sort(speeds.begin(),speeds.end(),std::greater<double>());
    speeds.erase(std::unique(speeds.begin(),speeds.end(),[](double a,double b){return std::abs(a-b)<.05;}),speeds.end());
    for(const double vk:speeds) {
        for(const double ak:set.slow_decel_mps2) {
            const auto held=detail::drive(in.s_now,v0,horizon,set.dt_s,s_end,set.accel_mps2,ak,[&](double,double s){return std::min(vk,env_at(s));});
            if(first_meeting(held,true)>=0) continue;
            double release=0;
            for(const int i:live) {
                const auto& c=d.conflicts[std::size_t(i)];
                if(held.reach(c.s_lo)>c.t_out+c.margin_s) release=std::max(release,c.t_out+c.margin_s);
            }
            const auto pr=detail::drive(in.s_now,v0,horizon,set.dt_s,s_end,set.accel_mps2,ak,
                                        [&](double t,double s){return t<release?std::min(vk,env_at(s)):env_at(s);});
            if(first_meeting(pr,true)>=0) continue;
            if(crossing_entry && can_stop) watch_crossings(pr);
            d.plan=Plan::Slow;d.cap_mps=std::min(vk,approach_cap);d.approach=approach_cap<vk;d.profile=sample(pr);d.deciding=go_hit;
            d.ego_in=pr.reach(gc.s_lo);d.ego_out=pr.reach_past(gc.s_hi);
            d.key="slow "+std::to_string(gc.front);
            std::snprintf(text,sizeof text,"slow to %.1f m/s, vehicle %llu passes first (in %.1f-%.1f s)",vk,(unsigned long long)gc.front,gc.t_in,gc.t_out);
            d.text=head+text;
            return d;
        }
    }
    if(go_ok) {d.go_ego_in=d.go_ego_out=NAN;return go_decision();}   // the Slow kept on found nothing: Go
    // Wait: at the wait, or as soon as the truck can before leave_s (an ACC that brakes late near the line
    // stops a little past it).
    double wait=std::isfinite(wait_at)?wait_at:latest;
    // A new wait (the truck was not stopping for one) of a moving truck: where it stops at approach_decel_mps2 if
    // that is before the space; else as hard as wait_max_decel_mps2 lets it, before the space. A line the front
    // bumper has already reached is not taken.
    const bool new_wait=!stopping_before && !hold && v0>standstill::junction_wait;
    const double line_ahead=wait+in.stop_margin_m-in.s_now;
    const bool line_passed=new_wait && line_ahead<=0;
    if(new_wait && !line_passed) {
        const double gentle=in.s_now+braking_distance_m(v0,set.approach_decel_mps2);
        if(gentle>wait && gentle<=latest) wait=gentle;
    }
    if(wait<in.s_now+stopping) wait=std::min(latest,in.s_now+stopping);
    if(!can_stop || line_passed) {
        d.plan=Plan::Go;d.profile=sample(go);d.deciding=go_hit;d.ego_in=d.go_ego_in;d.ego_out=d.go_ego_out;d.key="late";
        if(can_stop) std::snprintf(text,sizeof text,"the wait line is %.1f m behind the front bumper: going on; ",-line_ahead);
        else std::snprintf(text,sizeof text,"too close to stop before the space (%.1f m/s^2 needed): going on; ",
                           v0*v0/(2*std::max(.01,latest-in.s_now)));
        d.text=head+text;d.text+=describe_cell(gc)+")";
        return d;
    }
    d.plan=Plan::Wait;d.wait_s=wait;d.wait_line_s=line_of(wait);
    // Arrival at the wait, then the earliest launch on the grid that meets no cell.
    const double a_stop=std::max(set.stop_decel_mps2,wait>in.s_now+.01?v0*v0/(2*(wait-in.s_now)):set.stop_decel_mps2);
    const auto to_wait=detail::drive(in.s_now,v0,horizon,set.dt_s,wait+.01,set.accel_mps2,INFINITY,
                                     [&](double,double s){return std::min(env.at(s),std::sqrt(2*a_stop*std::max(0.0,wait-s)));});
    double arrive=to_wait.t.back();
    for(std::size_t k=0;k<to_wait.t.size();++k) if(to_wait.v[k]<=standstill::stop_profile && k>0) {arrive=to_wait.t[k];break;}
    const auto launch=detail::drive(wait,0,horizon+5,set.dt_s,s_end,set.accel_mps2,INFINITY,
                                    [&](double t,double s){return t<set.launch_delay_s?0.0:env.at(s);});
    // launch from rest: the delay is the profile's first launch_delay_s (target 0).
    std::vector<std::pair<double,double>> forbidden;
    for(const int i:live) forbidden.push_back(forbidden_departures(launch,d.conflicts[std::size_t(i)],approach));
    double go_at=NAN;int blocking=go_hit;
    for(double T=std::ceil(arrive/set.grid_s)*set.grid_s;T<=horizon+1e-9;T+=set.grid_s) {
        bool ok=true;
        for(std::size_t k=0;k<forbidden.size();++k) if(T>forbidden[k].first && T<=forbidden[k].second) {ok=false;break;}
        if(ok) {go_at=T;break;}
    }
    // The cell that pushed the launch latest; the decision's cell is the one that blocked the Go.
    if(std::isfinite(go_at)) {
        double latest_end=-INFINITY;
        for(std::size_t k=0;k<forbidden.size();++k) if(forbidden[k].second<=go_at+1e-9 && forbidden[k].second>latest_end && forbidden[k].second>arrive) {latest_end=forbidden[k].second;blocking=live[k];}
    }
    d.go_in_s=go_at;d.deciding=go_hit;
    d.ego_in=std::isfinite(go_at)?go_at+launch.reach(gc.s_lo):INFINITY;d.ego_out=std::isfinite(go_at)?go_at+launch.reach_past(gc.s_hi):INFINITY;
    d.profile=sample(to_wait);
    const auto& bc=d.conflicts[std::size_t(blocking)];
    if(!std::isfinite(go_at)) {
        d.key="wait nogap "+std::to_string(gc.front);
        std::snprintf(text,sizeof text,"wait at s %.0f, no gap within %.0f s: ",d.wait_line_s,horizon);
        d.text=head+text;d.text+=describe_cell(gc)+")";
        if(blocking!=go_hit) d.text+="; latest vehicle "+std::to_string(bc.front);
    } else {
        d.key="wait "+std::to_string(gc.front);
        std::snprintf(text,sizeof text,"wait at s %.0f for ",d.wait_line_s);
        char ego[160];std::snprintf(ego,sizeof ego,"; the truck there %.1f-%.1f s); leaving in %.1f s",d.go_ego_in,d.go_ego_out,go_at);
        d.text=head+text+describe_cell(gc)+ego;
        if(blocking!=go_hit) d.text+=" after vehicle "+std::to_string(bc.front);
    }
    return d;
}

} // namespace prediction
