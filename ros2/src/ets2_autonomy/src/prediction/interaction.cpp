#include "prediction/interaction.hpp"
#include "control/stop_point.hpp"

namespace prediction {

void Interaction::update(const SpeedDecision& last,const Prediction&,const InteractionInputs& in,const InteractionSettings& s) {
    const bool waiting=last.plan==Plan::Wait || last.plan==Plan::Blocked;
    const std::uint64_t deciding=last.deciding>=0 && std::size_t(last.deciding)<last.conflicts.size()?last.conflicts[std::size_t(last.deciding)].front:0;
    const bool moving=in.other_seen && moves(in.other_speed,in.other_accel,s);
    const bool standing=in.other_seen && !moving;
    const auto enter=[&](Phase p,const std::string& w){phase=p;since=in.t;why=w;};
    const auto stop_here=[&](const char* what) {
        ++creeps;std::erase(yielded,other);
        char text[160];
        if(creeps>=s.max_creeps) {
            ++deadlocks;
            std::snprintf(text,sizeof text,"vehicle %llu moved %s: waiting on (creep %d of %d; deadlock)",(unsigned long long)other,what,creeps,s.max_creeps);
            enter(Deadlock,text);
        } else {
            std::snprintf(text,sizeof text,"vehicle %llu moved %s: waiting again (creep %d of %d)",(unsigned long long)other,what,creeps,s.max_creeps);
            enter(Waiting,text);
        }
        ego_waiting_since=NAN;wait_s=in.s_now;
    };
    // The truck standing at the wait.
    const bool at_wait=std::isfinite(wait_s) && std::abs(in.s_now-wait_s)<=s.at_line_m && in.ego_speed<s.standing_ego_mps;
    // The other's standing time.
    if(other) {
        if(standing && in.other_stopped_s>0) {if(!std::isfinite(other_standing_since)) other_standing_since=in.t-in.other_stopped_s;}
        else if(!standing) other_standing_since=NAN;
    }
    switch(phase) {
    case None: {
        const bool near_released=std::isfinite(wait_s) && std::abs(in.s_now-wait_s)<=s.at_line_m;
        if(waiting && deciding) {
            const bool same_wait=near_released && std::isfinite(last.wait_s) && std::abs(last.wait_s-wait_s)<=s.at_line_m;
            other=deciding;wait_s=last.wait_s;other_standing_since=NAN;clear_since=NAN;deadlock_noted=false;
            if(!same_wait) ego_waiting_since=NAN;
            enter(Waiting,"waiting for vehicle "+std::to_string(other));
        } else if(!near_released) {
            wait_s=NAN;ego_waiting_since=NAN;
        }
        break;
    }
    case Waiting:
    case Deadlock: {
        if(!waiting) {
            if(!std::isfinite(clear_since)) clear_since=in.t;
            break;   // plan_speed holds release_s, then resets
        }
        clear_since=NAN;
        if(std::isfinite(last.wait_s)) wait_s=last.wait_s;
        if(deciding && deciding!=other) {
            // Another vehicle to wait for: the truck's own wait and the creeps go on (they are the turn's;
            // counted per vehicle they started over whenever the deciding vehicle changed, and no creep came).
            other=deciding;other_standing_since=NAN;deadlock_noted=false;
            if(phase==Waiting) enter(Waiting,"waiting for vehicle "+std::to_string(other));
            else why="waiting for vehicle "+std::to_string(other);
        }
        if(at_wait) {if(!std::isfinite(ego_waiting_since)) ego_waiting_since=in.t;}
        else if(!(std::isfinite(wait_s) && std::abs(in.s_now-wait_s)<=s.at_line_m)) ego_waiting_since=NAN;
        // Both standing (not a Blocked: that vehicle stands in the space, it is not waiting for the truck).
        const bool both=last.plan==Plan::Wait && waited(in.t)>=s.deadlock_s && standing && other_standing(in.t)>=s.deadlock_s
                        && in.other_space_m<=s.near_m && !in.other_held;
        if(both && !deadlock_noted) {
            ++deadlocks;deadlock_noted=true;
            char text[160];std::snprintf(text,sizeof text,"deadlock with vehicle %llu (standing %.1f s, waiting for the truck)",(unsigned long long)other,other_standing(in.t));
            why=text;
        }
        const bool can_creep=last.plan==Plan::Wait && phase==Waiting && creeps<s.max_creeps && !in.must_stop
                             && std::isfinite(in.creep_to_s) && in.creep_to_s>in.s_now+.3;
        if(can_creep && waited(in.t)>=s.creep_after_s && standing && other_standing(in.t)>=s.standing_s
           && in.other_space_m<=s.near_m && !in.other_held) {
            creep_to_s=in.creep_to_s;
            char text[200];
            std::snprintf(text,sizeof text,"vehicle %llu standing %.1f s %.0f m before the space, nothing ahead of it",
                          (unsigned long long)other,other_standing(in.t),in.other_space_m);
            enter(Creeping,text);
        }
        break;
    }
    case Creeping:
        if(moving) {stop_here("during the creep");break;}
        if(in.s_now>=creep_to_s-.3 && in.ego_speed<s.standing_ego_mps) {
            enter(Confirming,"at the creep's end, vehicle "+std::to_string(other)+" still standing");
        }
        break;
    case Confirming:
        if(moving) {stop_here("during the creep");break;}
        if(in.t-since>=s.creep_confirm_s) {
            if(std::find(yielded.begin(),yielded.end(),other)==yielded.end()) yielded.push_back(other);
            char text[160];std::snprintf(text,sizeof text,"vehicle %llu stayed standing %.1f s after the creep: it yields, going",(unsigned long long)other,in.t-since);
            enter(Going,text);
        }
        break;
    case Going:
        if((last.inside && last.plan==Plan::Go) || last.key=="passed") break;   // in the space: on (the ACC acts on what comes)
        if(moving) {stop_here("before the truck was in the space");break;}
        if(waiting && deciding && deciding!=other) {
            other=deciding;ego_waiting_since=NAN;other_standing_since=NAN;wait_s=last.wait_s;deadlock_noted=false;
            enter(Waiting,"waiting for vehicle "+std::to_string(other));
        }
        break;
    }
}

} // namespace prediction

namespace prediction::detail {

void other_facts(const EgoSweep& w,const Prediction& p,std::uint64_t other,const InteractionSettings& s,InteractionInputs& in) {
    const Actor* a=p.actor(other);
    in.other_seen=a!=nullptr;
    if(!a) return;
    in.other_speed=a->speed;in.other_accel=a->accel;in.other_stopped_s=a->stopped_s;
    double d=INFINITY;
    for(const auto& st:w.stations) if(others(st.space)) {
        for(const auto* c:{&st.tractor,&st.trailer}) for(const auto& q:*c) if(std::isfinite(q[0])) d=std::min(d,std::hypot(q[0]-a->x,q[1]-a->y));
    }
    in.other_space_m=std::max(0.0,d-a->length/2);
    const double c=std::cos(a->yaw),sn=std::sin(a->yaw);
    in.other_held=false;
    for(const auto& b:p.actors) {
        if(b.id==a->id || b.front==a->id || (std::isfinite(b.speed) && b.speed>=s.moving_mps)) continue;
        const double dx=b.x-a->x,dy=b.y-a->y,ahead=dx*c+dy*sn,lateral=std::abs(-dx*sn+dy*c);
        const double gap=ahead-a->length/2-b.length/2;
        if(ahead>0 && gap<=s.ahead_clear_m && lateral<=std::max(a->width,b.width)) {in.other_held=true;break;}
    }
}

} // namespace prediction::detail

namespace prediction {

SpeedDecision plan_speed(const EgoSweep& w,const Prediction& p,const SpeedInputs& in,Interaction& ia,const SpeedSettings& set) {
    auto d=decide(w,p,in,set);
    const auto& is=set.interaction;
    InteractionInputs ii;
    ii.t=in.t;ii.ego_speed=std::max(0.0,std::isfinite(in.speed)?in.speed:0.0);ii.s_now=in.s_now;ii.must_stop=in.must_stop;
    if(std::isfinite(w.leave_s)) {
        const double from=std::isfinite(ia.wait_s)?ia.wait_s:d.wait_s;
        ii.creep_to_s=std::min(from+is.creep_max_m,w.leave_s-is.creep_leave_m);
    }
    const std::uint64_t waited_for=ia.phase!=Interaction::None?ia.other:0;
    if(waited_for && std::isfinite(w.leave_s) && !(ii.creep_to_s>in.s_now+is.creep_room_m) && !(in.s_now>=w.back_s)) {
        bool only_other=!d.live.empty();
        for(const int i:d.live) only_other&=d.conflicts[std::size_t(i)].front==waited_for;
        if(only_other) ii.creep_to_s=in.s_now+is.creep_max_m;
    }
    const std::uint64_t deciding=d.deciding>=0 && std::size_t(d.deciding)<d.conflicts.size()?d.conflicts[std::size_t(d.deciding)].front:0;
    const std::uint64_t other=ia.phase!=Interaction::None?ia.other:deciding;
    if(other) detail::other_facts(w,p,other,is,ii);
    const auto before=ia.phase;const int deadlocks_before=ia.deadlocks;
    const double held_wait=ia.wait_s;
    ia.update(d,p,ii,is);
    if(ia.phase==Interaction::Going && before!=Interaction::Going) {
        // Confirmed now: decide again as from the next decision on (PredictContext::yielding: the yielding
        // vehicle's hypotheses yield; kept in place, so the cells' hypothesis numbers stay those of p).
        Prediction q=p;
        for(auto& h:q.hypotheses) {const Actor* a=p.actor(h.actor);if(a && (a->front==ia.other || a->id==ia.other)) h.yields=true;}
        d=decide(w,q,in,set);
    }
    const std::string head=in.what.empty()?std::string():in.what+": ";
    const auto line_of=[&](double s){return w.path_s_at(s+w.front_m+in.stop_margin_m);};
    // The wait does not move on while the truck waits there, unless the truck itself went past it (then where
    // it stops). The sweep again from the truck moves leave_s by a metre or so, and the truck crawled after it into
    // the space (drive4-rb: into the path of a car that then stood there for it).
    const auto waits=[](Interaction::Phase ph){return ph==Interaction::Waiting || ph==Interaction::Deadlock;};
    if(waits(before) && waits(ia.phase) && (d.plan==Plan::Wait || d.plan==Plan::Blocked) && !d.inside
       && std::isfinite(held_wait) && std::isfinite(d.wait_s) && d.wait_s>held_wait) {
        const double v=ii.ego_speed;
        d.wait_s=std::max(held_wait,std::min(d.wait_s,in.s_now+braking_distance_m(v,set.wait_max_decel_mps2)));
        d.wait_line_s=line_of(d.wait_s);ia.wait_s=d.wait_s;
    }
    char text[240];
    switch(ia.phase) {
    case Interaction::Creeping:
    case Interaction::Confirming: {
        d.plan=Plan::Creep;d.cap_mps=is.creep_mps;d.wait_s=ia.creep_to_s;d.wait_line_s=line_of(ia.creep_to_s);
        d.key=std::string(ia.phase==Interaction::Creeping?"creep ":"confirm ")+std::to_string(ia.other);
        if(ia.phase==Interaction::Creeping) std::snprintf(text,sizeof text,": creeping to s %.0f at %.1f m/s",d.wait_line_s,is.creep_mps);
        else text[0]=0;
        d.text=head+ia.why+text;
        break;
    }
    case Interaction::Waiting:
    case Interaction::Deadlock:
        if(before==Interaction::Creeping || before==Interaction::Confirming || before==Interaction::Going) {
            // The interaction stopped the truck: where it is, as soon as it can.
            const double v=ii.ego_speed,stop=in.s_now+braking_distance_m(v,set.wait_max_decel_mps2);
            ia.wait_s=std::max(ia.wait_s,stop);
            d.plan=Plan::Wait;d.cap_mps=INFINITY;d.wait_s=ia.wait_s;d.wait_line_s=line_of(ia.wait_s);d.go_in_s=NAN;
            d.key="again "+std::to_string(ia.other)+" "+std::to_string(ia.creeps);
            d.text=head+ia.why;
        } else if(d.plan==Plan::Go || d.plan==Plan::Slow) {
            // Released: hold release_s, then go.
            const double release=in.speed>=set.interaction.moving_mps?set.release_moving_s:set.release_s;
            if(std::isfinite(ia.clear_since) && in.t-ia.clear_since<release && std::isfinite(ia.wait_s) && !d.inside) {
                const double waited=ia.waited(in.t);
                d.plan=Plan::Wait;d.wait_s=ia.wait_s;d.wait_line_s=line_of(ia.wait_s);d.cap_mps=INFINITY;
                d.key="wait "+std::to_string(ia.other);   // the wait's key: no new line for the release
                std::snprintf(text,sizeof text,"vehicle %llu gone, leaving in %.1f s (waited %.1f s)",(unsigned long long)ia.other,release-(in.t-ia.clear_since),waited);
                d.text=head+text;
            } else {
                const double waited=ia.waited(in.t);
                if(waited>0 && !d.text.empty()) {std::snprintf(text,sizeof text,", waited %.1f s",waited);d.text+=text;}
                ia.release();
            }
        } else if(ia.phase==Interaction::Deadlock) {
            d.key+=" deadlock";
            std::snprintf(text,sizeof text," (deadlock: %d creeps broken off, waiting on)",ia.creeps);
            d.text+=text;
        } else if(ia.deadlock_noted) {
            // Both standing deadlock_s: said once (the key keeps it for the rest of the wait).
            d.key+=" deadlock";
            if(ia.deadlocks>deadlocks_before && d.text.size()>=head.size()) d.text=head+ia.why+"; "+d.text.substr(head.size());
        }
        break;
    case Interaction::Going:
        if(d.plan==Plan::Go && d.key!="passed" && !d.inside) {
            d.key="go yielded "+std::to_string(ia.other);
            d.text=head+ia.why;
        }
        if(d.key=="passed") ia.reset();
        break;
    default: break;
    }
    if(d.inside && d.plan==Plan::Go && ia.phase!=Interaction::None && ia.phase!=Interaction::Going) ia.reset();
    if(d.key=="passed" || d.key=="clear") {if(ia.phase!=Interaction::None) ia.reset();}
    return d;
}

} // namespace prediction
