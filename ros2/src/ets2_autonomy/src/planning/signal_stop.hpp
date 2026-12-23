#pragma once
// Whether to stop at the next traffic light on the followed lane: a function of the
// world model (planning/world.hpp: the lights from the provider's events joined with the game's
// state), the settings and the previous tick's decision. No ROS here.
//
// For the nearest light ahead within range_m, with d the distance from the front bumper
// (path_s + gap_front_m) to the stop line less stop_margin_m, v the truck's speed and d' that d less
// the reaction distance (reaction_s at v; none below stop_line_precise_mps, control/stop_point.hpp):
//   red (2), amber to green (4): stop if v^2 / (2 d) <= red_decel_mps2, else go ("red, too close
//     to stop", "red-amber, too close to stop").
//   amber to red (1): stop if v^2 / (2 d') <= amber_decel_mps2.
//   녹색을 마지막으로 본 뒤 황색으로 바뀌면, 지금의 감속을 이어 갈 때 남은 시간에 정지선을
//   여유 거리만큼 통과하기 어려울 때 반응 거리까지 포함해 적색 제동 한계 안에서 정지한다.
//   green (8): go.
//   asleep (32), off (0): no stop.
//   not in the game: a fresh topic (not older than stale_s) without an entry with the key, the stop
//     line within absent_near_m of the front bumper and within the topic's reach (the light head,
//     at most the front bumper's offset plus listing_margin_m beyond the stop line, nearer than
//     World::semaphores_reach_m), and the light not listed before on this approach (listed): no
//     stop, also ending a stop held for it.
//   no fresh state otherwise (the topic older than stale_s; a light not in a fresh topic beyond
//     absent_near_m or beyond its reach; a light that was listed and is not any more): stop if
//     v^2 / (2 d') <= unknown_decel_mps2, else go; but farther than unknown_wait_far_m with
//     v^2 / (2 d') below unknown_wait_decel_mps2, no stop yet (not needed yet).
// A stop once decided holds until that light turns green (no flip-flopping between ticks). Asleep
// or off also ends it. A stop line more than passed_m behind the front bumper is passed.
//
// When the game lists a light (game 1.62, measured from /ets2/ground_truth/semaphores and the
// lane files of three drive recordings): every light the game has was listed
// while the truck was 402 m or more from its head (34 lights newly listed while driving, 402-1541 m
// straight; at the topic's first message the list already reached 614-808 m), and the lights of the
// followed lane that were listed were in the list before the planner's 250 m range reached them
// (419.6 and 919.7 m along the lane when listed). The list held at most 40 entries (the limit is
// 64). Lights of the followed lane that were never listed (4cd14de47826a1d4/0, 4cd14de4d9269cbf/1:
// passed without an entry) are lights the game does not have. Hence absent_near_m 250 m, the
// planner's whole range.
#include "control/stop_point.hpp"
#include "planning/world.hpp"
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>

namespace planning {

// The deceleration a stop needs (the stop rules' "too close to stop": this light's, the yield's, the
// stop sign's), for a stop position distance m ahead of the front bumper at speed v: to margin m before
// it (where drive_speed stops), v^2 / (2 (distance - margin)). Below 1 m/s (P1-12) to the stop position
// itself: there the ACC stops within centimetres (GO goes back to STOP for a stopped lead below 1 m/s,
// STOP applies no throttle within 3 m of its gap), and with the margin a truck creeping to its stop
// inside the margin needed an infinite deceleration: the city simulator's truck, stopped at a stop sign
// and creeping at 0.19 m/s, read "too close to stop", went, and was hit by a vehicle with priority
// (de-start seed 4). Past it while moving: infinite; standing (below 0.1 m/s): 0. drive_speed brakes
// for the stop point by the same (control/stop_point.hpp's StopPointBrake).
inline double stop_decel_mps2(double v,double distance,double margin) {return stop_line_decel(v,distance,margin);}

// Each deceleration limit below is for a rig up to 44 t and times World::brake_factor for a heavier one.
// Unknown lights use 2.5 m/s^2 below the ACC emergency threshold of 3.2 m/s^2.
// red_decel_mps2: 3.2, that emergency threshold itself. Below it the ACC brakes for the stop point in
// its normal modes (C.mpc.a_min_comf 3.0 m/s^2); a stop needing more is one the ACC makes only in
// EMERGENCY (up to C.mpc.a_min_emerg 6 m/s^2), and the truck stands in or past the junction's mouth.
// A red first seen that late (the replay's 01:09:23.8: 3.8 m ahead at 32 km/h, 21.9 m/s^2, the lane
// file had just switched to the street the driver took) is passed, as amber's "too close to stop";
// red gets more than amber's 2.5 because running a red is worse than a hard normal stop.
// reaction_s: the amber and unknown rules' reaction (control/stop_point.hpp's stop_reaction_s, the yield's
// too; the planner sets both from one parameter). Without it a stop line where the truck needs exactly
// amber_decel_mps2 gives the stop point's virtual lead a TTC of v/5 + 5/v, 2.0 s at 5 m/s: the generated
// ACC's EMERGENCY condition (relative speed over 3 m/s and TTC under 2.0 s). Red and red-amber have no
// reaction: a reaction distance there turns stops into red runs, and a red is stopped for even when the
// ACC goes to EMERGENCY for it.
struct SignalStopSettings {
    double range_m=250,stop_margin_m=2,amber_decel_mps2=2.5,unknown_decel_mps2=2.5;
    double red_decel_mps2=3.2;
    double reaction_s=stop_reaction_s;
    double stale_s=.5,passed_m=2;
    // side_stop_lines: a light on a lane file beside is the same stop within this distance, m
    // (stop line to stop line, plan view).
    double side_match_m=25;
    // A light without an entry in a fresh SemaphoreState whose stop line is within absent_near_m of
    // the front bumper (and within the topic's reach) is not in the game: no stop, also releasing one
    // held for it. 250 m: the game lists its lights from 400 m and more (the header's measurement).
    double absent_near_m=250;
    // The reach check: the light's head is taken as up to this far beyond the stop line, m.
    double listing_margin_m=30;
    // A light without a fresh state and no stop held for it, farther than unknown_wait_far_m: below
    // unknown_wait_decel_mps2 no stop yet (it may be asleep or green once known); from it up to
    // unknown_decel_mps2 the unknown rule stops. unknown_wait_far_m 30 m keeps the rule as it was
    // when it shared absent_near_m's 30 m (a stale topic decides as before P1-8).
    double unknown_wait_decel_mps2=1.0,unknown_wait_far_m=30;
};

struct SignalStopDecision {
    bool stop=false;
    bool light=false;               // a light ahead within range (the fields below are its)
    double s=NAN;                   // its stop line (provider arc length)
    uint64_t prefab_uid=0;uint32_t number=0;
    double distance_m=NAN;          // front bumper to the stop line
    double decel_mps2=NAN;          // v^2 / (2 d), infinite when d <= 0 while moving
    double reaction_decel_mps2=NAN; // v^2 / (2 d'), the amber and unknown rules'
    std::string reason;             // why, short; "" without a light
    // The game listed this light (a fresh entry with its key) on this approach: its absence later is
    // an unknown state, not a light the game does not have.
    bool listed=false;
    double green_at_s=NAN;         // 직전 판단이 신선한 녹색 관측이었을 때만 유효하다.
};

namespace signal_state {
inline constexpr uint32_t off=0,amber_to_red=1,red=2,amber_to_green=4,green=8,asleep=32;
}

SignalStopDecision signal_stop(const World& w,const SignalStopSettings& s,const SignalStopDecision& previous);

// The decided stop on the lane files beside the followed one (drive_speed follows one of them after
// a lane change until the provider restarts the main path, and needs the stop there in that
// file's path_id and s). The same stop on a side lane: a traffic_light event of the same prefab
// (the junction) whose stop line, in plan view, is the nearest of that prefab's events on that
// lane to the decided one's and within side_match_m of it. The semaphore number is not compared:
// lanes of one approach can carry different SemaphoreIds (the provider README's toll gate: 10 and 1
// side by side). A prefab's lights for other approaches are tens of metres away and a side lane
// goes the same way as the followed one, so the distance keeps them apart. Empty without a stop.
struct SideStopLine {uint64_t path_id=0;double s=NAN;int side=0;uint32_t number=0;};
std::vector<SideStopLine> side_stop_lines(const World& w,const SignalStopDecision& d,const SignalStopSettings& settings);

} // namespace planning
