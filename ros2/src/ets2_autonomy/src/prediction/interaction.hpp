#pragma once
// Showing the truck's intent and reading the other's (docs/43 contract C9-4, section on interaction). No ROS.
//
// Interaction follows one wait (one conflict): the vehicle the wait is for (its combination's front:
// "the other"), how long the truck has stood at the wait and the other has stood, and the creeps. The
// truck's waiting time and the creeps are the turn's (43-1b): another vehicle to wait for keeps them.
//   Waiting     the decision is Wait (or Blocked). The truck stands at the wait (within at_line_m, below
//               standing_ego_mps) from ego_waiting_since. The wait does not move on while the truck waits
//               (43-1b; plan_speed), unless the truck went past it.
//   Creeping    started when (all): the truck has stood at the wait creep_after_s (4 s), the other below
//               moving_mps for standing_s (2 s) within near_m (15 m) of the space, no standing vehicle
//               within ahead_clear_m (10 m) ahead of it, no stop the truck keeps on its side
//               (InteractionInputs::must_stop), fewer than max_creeps creeps. The truck goes at creep_mps
//               (1 m/s) to creep_to_s (the wait + creep_max_m 3 m, for turns at most leave_s -
//               creep_leave_m 0.5 m; 43-1b: a truck standing with no room for that before the space, and no
//               cell counting but the other's, creeps creep_max_m on from where it stands, into the space:
//               shown there, its intent is what the other waits for). The other moving (faster than
//               moving_mps or accelerating more than moving_accel_mps2): the truck stops where it is,
//               Waiting, one creep counted.
//   Confirming  at the creep's end, standing: the other still standing after creep_confirm_s (1.5 s): it
//               yields (Going), else as above.
//   Going       the other yields: the caller's next prediction gives it one Standing hypothesis with
//               yields (PredictContext::yielding = yielding()), which the decision skips (plan_speed decides
//               again at once with its hypotheses yielding, so no wait is given that step). The other moving
//               before the truck is in the space: the truck stops (Waiting, one creep counted); in the
//               space it goes on (the ACC and its emergency act).
//   Deadlock    max_creeps creeps broken off: the truck waits on (the driver can start it with the
//               accelerator, the HOLD rule). Both standing deadlock_s (6 s) at a Wait (not a Blocked: that
//               vehicle stands in the space) with the other near the space and nothing ahead of it is
//               recorded (deadlocks, one log line); the creep's own rule (4 s) has started a creep by then
//               wherever one can start.
// A wait released (the decision Go or Slow) holds release_s (0.5 s) more, then None.
#include "prediction/st_plan.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace prediction {

struct InteractionInputs {
    double t=0,ego_speed=0,s_now=0;  // the truck; s_now on the EgoSweep
    bool must_stop=false;            // a stop the truck keeps on its side: no creep
    double creep_to_s=NAN;           // where a creep ends (EgoSweep s)
    // The other (filled by plan_speed from the prediction):
    double other_speed=NAN,other_accel=NAN,other_stopped_s=0;
    double other_space_m=INFINITY;   // its distance to the space (the sweep's stations in someone else's space)
    bool other_held=false;           // a standing vehicle within ahead_clear_m ahead of it (it waits for that one)
    bool other_seen=true;            // it is in the traffic
};

struct Interaction {
    enum Phase : std::uint8_t {None,Waiting,Creeping,Confirming,Going,Deadlock} phase=None;
    std::uint64_t other=0;       // the other (its combination's front)
    double since=NAN;            // when this phase began
    double ego_waiting_since=NAN,other_standing_since=NAN;
    int creeps=0;                // creeps in this turn (43-1b; docs/43: in this conflict)
    std::string why;
    // Beyond docs/43:
    double wait_s=NAN;           // the wait the truck holds (EgoSweep s)
    double creep_to_s=NAN;       // the creep's end
    double clear_since=NAN;      // the decision released the wait at
    int deadlocks=0;             // times the deadlock rule held (both standing deadlock_s, or max_creeps)
    bool deadlock_noted=false;   // the both-standing rule counted for this other
    std::uint64_t yielded=0;     // the other confirmed yielding (Going)
    std::string said;            // the last event logged (plan_speed's)

    static const char* phase_name(Phase p) {
        switch(p) {
        case None: return "none";case Waiting: return "waiting";case Creeping: return "creeping";case Confirming: return "confirming";
        case Going: return "going";default: return "deadlock";
        }
    }
    // The fronts the prediction gives a yielding hypothesis (PredictContext::yielding).
    std::vector<std::uint64_t> yielding() const {return yielded?std::vector<std::uint64_t>{yielded}:std::vector<std::uint64_t>{};}
    double waited(double t) const {return std::isfinite(ego_waiting_since)?t-ego_waiting_since:0.0;}
    double other_standing(double t) const {return std::isfinite(other_standing_since)?t-other_standing_since:0.0;}
    // A new wait starts here; the creeps are the turn's and stay (43-1b).
    void reset() {const int c=creeps;*this=Interaction{};creeps=c;}

    void update(const SpeedDecision& last,const Prediction&,const InteractionInputs& in,const InteractionSettings& s) {
        const bool waiting=last.plan==Plan::Wait || last.plan==Plan::Blocked;
        const std::uint64_t deciding=last.deciding>=0 && std::size_t(last.deciding)<last.conflicts.size()?last.conflicts[std::size_t(last.deciding)].front:0;
        const bool moving=in.other_seen && ((std::isfinite(in.other_speed) && in.other_speed>s.moving_mps)
                                            || (std::isfinite(in.other_accel) && in.other_accel>s.moving_accel_mps2));
        const bool standing=in.other_seen && !moving;
        const auto enter=[&](Phase p,const std::string& w){phase=p;since=in.t;why=w;};
        const auto stop_here=[&](const char* what) {
            ++creeps;yielded=0;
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
        case None:
            if(waiting && deciding) {
                other=deciding;yielded=0;wait_s=last.wait_s;ego_waiting_since=NAN;other_standing_since=NAN;clear_since=NAN;deadlock_noted=false;
                enter(Waiting,"waiting for vehicle "+std::to_string(other));
            }
            break;
        case Waiting:
        case Deadlock: {
            if(!waiting) {
                if(!std::isfinite(clear_since)) clear_since=in.t;
                break;   // plan_speed holds release_s, then resets
            }
            clear_since=NAN;
            if(std::isfinite(last.wait_s)) wait_s=last.wait_s;
            if(deciding && deciding!=other) {
                // Another vehicle to wait for: the truck's own wait and the creeps go on (43-1b: they are the turn's;
                // counted per vehicle they started over whenever the deciding vehicle changed, and no creep came).
                other=deciding;other_standing_since=NAN;deadlock_noted=false;
                if(phase==Waiting) enter(Waiting,"waiting for vehicle "+std::to_string(other));
                else why="waiting for vehicle "+std::to_string(other);
            }
            if(at_wait) {if(!std::isfinite(ego_waiting_since)) ego_waiting_since=in.t;}
            else ego_waiting_since=NAN;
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
                yielded=other;
                char text[160];std::snprintf(text,sizeof text,"vehicle %llu stayed standing %.1f s after the creep: it yields, going",(unsigned long long)other,in.t-since);
                enter(Going,text);
            }
            break;
        case Going:
            if((last.inside && last.plan==Plan::Go) || last.key=="passed") break;   // in the space: on (the ACC acts on what comes)
            if(moving) {stop_here("before the truck was in the space");break;}
            if(waiting && deciding && deciding!=other) {
                other=deciding;yielded=0;ego_waiting_since=NAN;other_standing_since=NAN;wait_s=last.wait_s;deadlock_noted=false;
                enter(Waiting,"waiting for vehicle "+std::to_string(other));
            }
            break;
        }
    }
};

namespace detail {
// The other's distance to the space and whether a standing vehicle stands just ahead of it.
inline void other_facts(const EgoSweep& w,const Prediction& p,std::uint64_t other,const InteractionSettings& s,InteractionInputs& in) {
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
} // namespace detail

// The decision with the interaction (stage 4 with C9-4): decide(), then the Interaction's phase on top:
// Creeping and Confirming give Creep to creep_to_s at creep_mps, a released wait holds release_s.
// p: built with PredictContext::yielding = ia.yielding().
inline SpeedDecision plan_speed(const EgoSweep& w,const Prediction& p,const SpeedInputs& in,Interaction& ia,const SpeedSettings& set) {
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
    if(ia.phase==Interaction::Going && before!=Interaction::Going && ia.yielded) {
        // Confirmed now: decide again as from the next decision on (PredictContext::yielding: the yielding
        // vehicle's hypotheses yield; kept in place, so the cells' hypothesis numbers stay those of p).
        Prediction q=p;
        for(auto& h:q.hypotheses) {const Actor* a=p.actor(h.actor);if(a && (a->front==ia.yielded || a->id==ia.yielded)) h.yields=true;}
        d=decide(w,q,in,set);
    }
    const std::string head=in.what.empty()?std::string():in.what+": ";
    const auto line_of=[&](double s){return w.path_s_at(s+w.front_m+in.stop_margin_m);};
    // 43-1b: the wait does not move on while the truck waits there, unless the truck itself went past it (then where
    // it stops). The sweep again from the truck moves leave_s by a metre or so, and the truck crawled after it into
    // the space (drive4-rb: into the path of a car that then stood there for it).
    const auto waits=[](Interaction::Phase ph){return ph==Interaction::Waiting || ph==Interaction::Deadlock;};
    if(waits(before) && waits(ia.phase) && (d.plan==Plan::Wait || d.plan==Plan::Blocked) && !d.inside
       && std::isfinite(held_wait) && std::isfinite(d.wait_s) && d.wait_s>held_wait) {
        const double v=ii.ego_speed;
        d.wait_s=std::max(held_wait,std::min(d.wait_s,in.s_now+v*v/(2*set.wait_max_decel_mps2)));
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
            const double v=ii.ego_speed,stop=in.s_now+v*v/(2*set.wait_max_decel_mps2);
            ia.wait_s=std::max(ia.wait_s,stop);
            d.plan=Plan::Wait;d.cap_mps=INFINITY;d.wait_s=ia.wait_s;d.wait_line_s=line_of(ia.wait_s);d.go_in_s=NAN;
            d.key="again "+std::to_string(ia.other)+" "+std::to_string(ia.creeps);
            d.text=head+ia.why;
        } else if(d.plan==Plan::Go || d.plan==Plan::Slow) {
            // Released: hold release_s, then go.
            if(std::isfinite(ia.clear_since) && in.t-ia.clear_since<set.release_s && std::isfinite(ia.wait_s) && !d.inside) {
                const double waited=ia.waited(in.t);
                d.plan=Plan::Wait;d.wait_s=ia.wait_s;d.wait_line_s=line_of(ia.wait_s);d.cap_mps=INFINITY;
                d.key="wait "+std::to_string(ia.other);   // the wait's key: no new line for the release
                std::snprintf(text,sizeof text,"vehicle %llu gone, leaving in %.1f s (waited %.1f s)",(unsigned long long)ia.other,set.release_s-(in.t-ia.clear_since),waited);
                d.text=head+text;
            } else {
                const double waited=ia.waited(in.t);
                if(waited>0 && !d.text.empty()) {std::snprintf(text,sizeof text,", waited %.1f s",waited);d.text+=text;}
                ia.reset();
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
