#pragma once
// Whether to stop at the next barrier on the followed lane: toll gate booths, level crossings and
// the other barrier kinds the provider gives as toll_gate events, joined with the game's barrier
// entries (world.hpp's join_barriers), and the game's gates without an event (add_gate_barriers).
// A function of the world model, the settings and the previous tick's decision, as signal_stop.hpp.
// No ROS here.
//
// A gate opens only when the truck comes near (the game's trigger), so the truck drives up to the
// stop line, stands there until the gate is open and then passes. The stop line below puts the
// truck within that trigger.
//
// The stop line is line_before_m before the barrier itself (s_locator, s when the file has none);
// drive_speed stops the front bumper its stop_margin_m (2 m) before a stop line, so the bumper ends
// 3 m before the arm. For the nearest barrier ahead within range_m whose stop line is not more than
// passed_m behind the front bumper:
//   open (state 3, an entry joined, the topic fresh): go. Opening (2) is no go: a gate opens for
//     about 5 s and the arm is in the way meanwhile.
//   not in the game, as signal_stop.hpp's lights: a fresh topic without an entry joined, the stop
//     line within absent_near_m of the front bumper and within the topic's reach (the barrier at
//     most the front bumper's offset plus listing_margin_m beyond the stop line, nearer than
//     World::semaphores_reach_m), the barrier not listed before on this approach (listed), and no
//     barrier entry of the game within absent_clear_m of it (Barrier::entry_near_m; one the join
//     missed would stand there): no stop, also ending a stop held for it. The game lists its
//     barriers from about 400 m, well beyond range_m.
//   anything else (closed, closing, opening, unknown, a stale topic, a barrier that was listed and
//     is not any more): stop. There is no "too close to stop" exception as for a light: the arm is
//     a physical obstacle.
// A go decided with the stop line within hold_within_m of the front bumper holds for that barrier
// until its line is passed, whatever the state does after: the arm starts to close while the truck
// is under it. Farther away a go is decided anew every tick (a barrier that opened for a vehicle
// ahead closes again before the truck gets there). A stop ends as soon as the barrier is open.
// Paying at a manual booth while held at its barrier: toll_activate.hpp.
#include "planning/signal_stop.hpp"
#include "planning/world.hpp"
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace planning {

struct BarrierStopSettings {
    double range_m=150,line_before_m=1.0,passed_m=2,stale_s=.5,match_m=6;
    // A go holds once decided with the stop line this close to the front bumper, m.
    double hold_within_m=15;
    // barrier_side_stop_lines: a barrier on a lane file beside is the same stop within this
    // distance, m (stop line to stop line, plan view), as SignalStopSettings::side_match_m.
    double side_match_m=25;
    GateMatch gate;
    // The not-in-the-game rule above, m.
    double absent_near_m=150,listing_margin_m=30,absent_clear_m=30;
};

namespace barrier_state {
inline constexpr uint32_t closing=0,closed=1,opening=2,open=3,unknown=4;
}

struct BarrierStopDecision {
    bool stop=false;
    bool barrier=false;             // a barrier ahead within range (the fields below are its)
    double s=NAN;                   // its stop line (provider arc length)
    uint64_t prefab_uid=0;uint32_t number=0;
    double distance_m=NAN;          // front bumper to the stop line
    std::string reason;             // why, short; "" without a barrier
    bool go_held=false;             // a go that holds until the line is passed
    bool listed=false;              // an entry was joined to it on this approach
    // The barrier itself (s_locator, else s; provider arc length), its semaphore type (the lane
    // file's: BarrierManualTimed for a manual booth) and its state when fresh (an entry joined, the
    // topic not older than stale_s), else unknown; unknown also while a go is held. For the toll
    // booth's payment (toll_activate.hpp).
    double barrier_s=NAN;
    std::string semaphore_type;
    uint32_t state=barrier_state::unknown;
    // A gate (Barrier::gate) and its place (ROS world): gates share the key 0:0.
    bool gate=false;double x=NAN,y=NAN;
};

// The same barrier as the previous decision's: the key, and for a gate its place within match_m.
inline bool same_barrier(const BarrierStopDecision& d,const Barrier& b,double match_m) {
    if(d.prefab_uid!=b.prefab_uid || d.number!=b.number || d.gate!=b.gate) return false;
    return !b.gate || std::hypot(d.x-b.x,d.y-b.y)<=match_m;
}

// A barrier's stop line (provider arc length).
inline double barrier_line(const Barrier& b,double line_before_m) {
    return (std::isfinite(b.s_locator)?b.s_locator:b.s)-line_before_m;
}

inline BarrierStopDecision barrier_stop(const World& w,const BarrierStopSettings& s,const BarrierStopDecision& previous) {
    using namespace barrier_state;
    BarrierStopDecision out;
    if(!w.lane) return out;
    const double front=w.path_s+w.gap_front_m;
    const Barrier* next=nullptr;double next_line=INFINITY;
    for(const auto& barrier:w.barriers) {
        const double line=barrier_line(barrier,s.line_before_m);
        const double ahead=line-front;
        if(!std::isfinite(line) || ahead<-s.passed_m || ahead>s.range_m) continue;
        if(line<next_line) {next=&barrier;next_line=line;}
    }
    if(!next) return out;
    const auto& barrier=*next;
    out.barrier=true;out.s=next_line;out.prefab_uid=barrier.prefab_uid;out.number=barrier.number;
    out.distance_m=next_line-front;
    out.barrier_s=next_line+s.line_before_m;out.semaphore_type=barrier.semaphore_type;
    out.gate=barrier.gate;out.x=barrier.x;out.y=barrier.y;
    if(previous.go_held && same_barrier(previous,barrier,s.match_m)) {
        out.go_held=true;out.reason="barrier open, passing";
        return out;
    }
    const bool topic=w.semaphores_age_s<=s.stale_s,fresh=barrier.known && topic;
    if(fresh) out.state=barrier.state;
    out.listed=fresh || (previous.barrier && same_barrier(previous,barrier,s.match_m) && previous.listed);
    if(topic && !barrier.known && !out.listed && out.distance_m<=s.absent_near_m && barrier.entry_near_m>s.absent_clear_m &&
       out.distance_m+w.gap_front_m+s.listing_margin_m<w.semaphores_reach_m) {
        out.reason="barrier not in the game";
        return out;
    }
    if(fresh && barrier.state==open) {
        out.go_held=out.distance_m<=s.hold_within_m;
        out.reason="barrier open";
        return out;
    }
    out.stop=true;
    out.reason=!fresh?"barrier state unknown":barrier.state==closed?"barrier closed":barrier.state==closing?"barrier closing":
               barrier.state==opening?"barrier opening":"barrier state unknown";
    if(barrier.semaphore_type=="BarrierManualTimed") out.reason+=" (manual booth)";
    if(barrier.gate) out.reason+=" (gate)";
    return out;
}

// The decided barrier stop on the lane files beside the followed one (none for a gate), by signal_stop.hpp's
// side_stop_lines rule: a barrier of the same prefab whose stop line, in plan view, is the nearest
// of that prefab's barriers on that lane to the decided one and within side_match_m of it (the
// number is not compared: the booths side by side carry different numbers). Empty without a stop.
inline std::vector<SideStopLine> barrier_side_stop_lines(const World& w,const BarrierStopDecision& d,const BarrierStopSettings& settings) {
    std::vector<SideStopLine> out;
    if(!d.stop || d.gate || !w.lane || !std::isfinite(d.s)) return out;
    const auto line=w.lane->at(d.s-w.lane->start_s);
    for(const int side:{-1,1}) {
        const auto& lane=w.side(side);
        if(!lane || lane->path_id==w.lane->path_id) continue;
        const Barrier* best=nullptr;double nearest=INFINITY,best_s=NAN;
        for(const auto& barrier:w.side_barriers(side)) {
            const double s=barrier_line(barrier,settings.line_before_m);
            if(barrier.prefab_uid!=d.prefab_uid || !std::isfinite(s)) continue;
            const auto p=lane->at(s-lane->start_s);
            const double distance=std::hypot(p.x-line.x,p.y-line.y);
            if(distance<nearest) {nearest=distance;best=&barrier;best_s=s;}
        }
        if(best && nearest<=settings.side_match_m) out.push_back({uint64_t(lane->path_id),best_s,side,best->number});
    }
    return out;
}

} // namespace planning
