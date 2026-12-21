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
// 3 m before the arm. A barrier first met with the front bumper already past its arm is not one to
// pass: the truck came beside it (a lane change into another booth's lane abreast of its arm, the lane
// followed switched there). The barrier of the previous decision (approached from before its arm: the
// one the truck passes under, or stands against) stays until its stop line is passed_m behind the front
// bumper. For the nearest barrier ahead within range_m that is left:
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
// while the truck drives on (faster than passing_mps) until its line is passed: the arm starts to
// close while the truck is under it. The game closes a barrier it opened for the vehicle ahead once
// that vehicle is through, also with the truck following it a few metres behind; so a held go ends
// in a stop when the arm is closing or closed (fresh) while the front bumper is still before the arm
// itself, however hard that stop is (the arm is in the way either way); only a front bumper under or
// past the arm keeps passing. A truck that stands is not passing and the go is decided anew, as it is
// every tick farther away. A stop ends as soon as the barrier is open.
// Paying at a manual booth while held at its barrier: toll_activate.hpp.
#include "planning/signal_stop.hpp"
#include "planning/world.hpp"
#include <cmath>
#include <cstdint>
#include <optional>
#include <algorithm>
#include <string>
#include <vector>

namespace planning {

struct BarrierStopSettings {
    double range_m=150,line_before_m=1.0,passed_m=2,stale_s=.5,match_m=6;
    // A go holds once decided with the stop line this close to the front bumper, m, while the truck
    // is faster than passing_mps, m/s.
    double hold_within_m=15,passing_mps=.5;
    // barrier_side_stop_lines: a barrier on a lane file beside is the same stop within this
    // distance, m (stop line to stop line, plan view), as SignalStopSettings::side_match_m.
    double side_match_m=25;
    GateMatch gate;
    // The not-in-the-game rule above, m.
    double absent_near_m=150,listing_margin_m=30,absent_clear_m=30;
};

namespace barrier_state=perception::barrier_state;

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
    bool usable=true;
    uint32_t state=barrier_state::unknown;
    // A gate (Barrier::gate) and its place (ROS world): gates share the key 0:0.
    bool gate=false;double x=NAN,y=NAN;
};

// The same barrier as the previous decision's: the key, and for a gate its place within match_m.
inline bool same_barrier(const BarrierStopDecision& d,const Barrier& b,double match_m) {
    if(d.prefab_uid!=b.prefab_uid || d.number!=b.number || d.gate!=b.gate) return false;
    return !b.gate || std::hypot(d.x-b.x,d.y-b.y)<=match_m;
}

// A vehicle on the followed lane (not parked, on the truck's level, within half the lane's and half its
// own width of the lane) whose box along the lane overlaps from to to (provider arc length): its id,
// none.
inline std::optional<uint64_t> vehicle_on_lane_between(const World& w,double from,double to) {
    if(!w.lane || w.lane->points.size()<2 || !(to>=from)) return std::nullopt;
    const auto& lane=*w.lane;
    for(const auto& o:w.objects) {
        if(std::find(w.parked.begin(),w.parked.end(),o.id)!=w.parked.end()) continue;
        const auto p=lane.project(o.x,o.y,std::max(0.0,from-lane.start_s-50),to-lane.start_s+50);
        const double s=lane.start_s+p.s;
        if(!(p.d<=(lane.width+o.width)/2) || other_level(o,w.z,w.grade,s-w.path_s)) continue;
        if(s+o.length/2>=from && s-o.length/2<=to) return o.id;
    }
    return std::nullopt;
}

// A barrier's stop line (provider arc length).
inline double barrier_line(const Barrier& b,double line_before_m) {
    return (std::isfinite(b.s_locator)?b.s_locator:b.s)-line_before_m;
}

BarrierStopDecision barrier_stop(const World& w,const BarrierStopSettings& s,const BarrierStopDecision& previous);

// The decided barrier stop on the lane files beside the followed one (none for a gate), by signal_stop.hpp's
// side_stop_lines rule: a barrier of the same prefab whose stop line, in plan view, is the nearest
// of that prefab's barriers on that lane to the decided one and within side_match_m of it (the
// number is not compared: the booths side by side carry different numbers). Empty without a stop.
std::vector<SideStopLine> barrier_side_stop_lines(const World& w,const BarrierStopDecision& d,const BarrierStopSettings& settings);

} // namespace planning
