#pragma once
// Whether to give way at a junction ahead on the followed lane (docs/39, the planner's entry decision, P2-5c),
// and the turn signal for a junction's turn. Inputs: the lane file's junction and conflict events
// (contract C3; world.hpp's Junction, Conflict), the traffic ground truth (World::objects; the parked
// ones, World::parked, are not traffic) and the game's traffic lights (join_conflict_signals). A
// function of the world model, the settings and the previous tick's decision, as signal_stop.hpp. No
// ROS here.
//
// Which conflicts: within range_m (150 m) ahead of the front bumper, of a junction whose stop position
// (Junction::stop_s: its stop_line_s, else before its first conflict point, else its s, where the path
// enters the prefab) the front bumper
// has not passed, or that the truck can still stop before: the front bumper plus its stopping distance
// (stopping_m, below) not past the junction's first conflict zone (the zones of its conflicts, below; its stop
// position when that is later). Past both the truck is committed to that junction: none of its
// conflicts stops the truck again (a yield held for it ends too). A conflict belongs to the junction of
// its prefab whose span (s to s_end, match_m either side) holds it; one without such a junction has no
// stop position and is not watched. Skipped: a motorway merge (an acceleration lane, two motorway
// lanes joining; no stop: speed and a lane change, the lane_end event's matter): a merge in a junction
// that turns less than merge_straight_deg (20 degrees) either way, through which the path winds less
// than merge_winding_deg (45 degrees: the sum of the lane's heading changes, 2 m apart), and that has a
// turn signal span on the path (an acceleration lane's: left in right-hand traffic) or a zone of
// merge_long_m (30 m) radius or more. docs/39 has the first condition only; on the map (2026-12-01,
// map_lane_provider's self-test lanes and four junctions, 116 merges) it also takes a route straight
// through a roundabout (turn 0, winding 120 to 176 degrees) and a minor road straight across a main
// road where the main road's turn merges into the exit (turn 0, winding 0, no turn signal, radius 12.8
// to 22.8 m, the other flow 10 or 11 over our 6). The motorway merges there: acceleration lanes (winding
// 14 to 16 degrees, a left turn signal, radius 39.3 m) and equal-priority lane merges (radius 33.8 to
// 60.7 m).
// Per other flow of a conflict:
//   its priority below own_priority: the truck goes first; not watched.
//   above: the truck gives way when the intervals below overlap.
//   equal: the truck gives way when they overlap and the other arrives first (it enters the zone
//     before the truck). Its stopped vehicles are not counted (waiting for the truck, or for one
//     that came first): two that both wait would never go.
//     At a junction with a give way sign facing the path (Junction::give_way_sign, contract C4) an
//     equal flow counts as above (P2-8): the truck gives way when they overlap, whoever arrives first,
//     and that flow's stopped vehicles near the zone count as below. A stop sign alone does not change
//     this (stop_sign.hpp: the truck stops first, then this rule decides).
//   its traffic light red or red-amber (a fresh state, SemaphoreState not older than stale_s): the
//     flow is empty.
// The zone: the conflict point +- radius_m / 2 along each path (the record's radius, given for the
// path curve; taken for the other flow too).
//   The truck's interval: from its front bumper reaching the zone's start to its rear end (gap_rear_m
//     behind (x, y): 15 m with a trailer, 3 m without, the planner's lane change rear; the trailer's
//     real length is not published) leaving the zone's end, along a speed profile (YieldProfile):
//     standing still launch_delay_s (0.75 s) when it stands (below stopped_mps; after a go at this junction
//     with the truck still standing, what is left of it since that go: YieldDecision::released_at), then from the current
//     speed accelerating at launch_mps2 up to the cruise speed (the set speed, or the
//     current speed when higher), and slowing on drive_speed's curve speed rule (lateral_accel_mps2,
//     curve_decel_mps2: its driving style, apply_style) to passing_fraction (0.94) of the junction's
//     passing speed sqrt(lateral_accel_mps2 / the largest |curvature| over the junction's span, 10 m
//     mean) while the truck's reference point is in the junction. With junction_speed_cap (the
//     planner's yield_junction_speed_cap; the launcher sets it with drive_speed's junction_speed_cap)
//     the passing speed is at most drive_speed's junction cap too (control/junction_speed.hpp: max(8
//     km/h, sqrt(a(R) R)), R the lane's unblended radius over the span, spans under 30 m only), which is
//     the profile drive_speed then drives: the same span, the same reference point, the same 0.45 m/s^2
//     before it. R here is the lane file's; the path through a turn (drive_speed's junction_paths) has a larger
//     radius and so passes no slower than this assumes. Without it the old model (the curve rule
//     alone). The launch (P1-13): in the fourth drive (2026-12-01) the truck with its trailer covered 2,
//     5, 10, 20, 30 and 40 m in about 3.0, 4.3, 6.2, 9.4, 12.5 and 15.5 s from a yield's release (four
//     releases, the junction cap 3.3-3.7 m/s); 0.75 s, 0.7 m/s^2 and 94 % of the cap fit them within
//     0.3 s (least squares over the four). The old profile (0.8 m/s^2 from the release, the whole cap)
//     was 0.75-1.7 s early, so the truck needed longer than the planner thought.
//   The other's: each vehicle within lateral_m (2.5 m) of the flow's line (yield_detail::flow_line: the
//     approach, extended back to 80 m when short, bridged to the conflict point when it ends before it,
//     on past the conflict point by extend_m along the truck's lane for a merge and straight for a
//     crossing, for one that straddles it), heading within heading_deg (30 degrees) of it and on the
//     truck's level; a vehicle in the truck's lane past the conflict point going its way is the truck's
//     lead and not counted, unless the flow line puts its front before the zone and is no farther from it than
//     the truck's lane (a roundabout whose circle flow comes round to the point again along the truck's lane; one
//     leaving the circle by the truck's exit is nearer the exit lane). Its distance left to the conflict point and its speed
//     (held) give when its front reaches the zone's start and its rear end leaves the zone's end. An
//     AI trailer is no flow of its own: it moves with its tractor (combination_of; the tractor's
//     speed), and the combination's rear end counts the trailers behind each box. Stopped (below
//     stopped_mps 0.5 m/s): farther than waiting_m (15 m) from the zone it waits and is ignored, as is
//     any stopped vehicle of a flow with a traffic light whose state is not known (it waits at the
//     light); nearer, it enters as if it started now at other_launch_mps2 (1.5 m/s^2), until it has stood
//     standing_timeout_s (3 s): then it is parked or yields and is not counted until it moves again. A vehicle in
//     the truck's own lane before the zone (going its way, nearer its centre than the approach line)
//     is the truck's own flow and not counted.
//   Overlap: [truck in - m, truck out + m] against [other in, other out], m = margin_s (1 s) +
//     margin_per_s (0.2) * the other's in, at most margin_max_s (2 s). The other's arrival predicted at a
//     constant speed against when it came (the fourth drive's give-way flows, vehicles that did not stop
//     on the way): earlier by at most 0.17 / 0.40 / 0.67 / 1.23 / 2.15 s (5th percentile) at 2 / 3 / 5
//     / 6 / 8 s ahead, about 0.13-0.27 s per second; later by 0.1-0.4 s typically (the AI slows into the
//     roundabout). The truck's own profile is within 0.3 s (above); with the old one the flat 2 s left
//     0.3-1.25 s after its 0.75-1.7 s error at a launch.
//   Merges into a flow above ours (P1-13, merge_follow): a moving vehicle that overlaps is no reason to
//     give way when either
//     it passes first: its rear end leaves the conflict point, with the margin at that time, before the
//       truck's front reaches the zone's start, and the truck can then follow it, slowing to its speed
//       at most follow_decel_mps2 (1 m/s^2) over the gap less follow_gap_m (3 m) (truck_can_follow;
//       the ACC follows it from there);
//     or it can come behind the truck (can_follow): taken margin_s (1 s) of its travel further along
//       than predicted (its comfort is at stake, not a collision: the AI stops for a vehicle in its way), it
//       keeps its speed until the truck's front enters the zone, then brakes at most follow_decel_mps2
//       without stopping until the truck's rear is past the point, and keeps follow_gap_m +
//       follow_headway_s (1 s) * its speed short of the zone until then (the truck's rear is still on its
//       own road, as at a crossing), behind the truck's rear after it (projected onto its line by the
//       distance to the point, as a merging vehicle is seen by the one behind). The gap to the rear
//       projected from the truck's entry on would be due before any braking (the truck with its trailer
//       some 20 m before the point at a launch from the line) and no deceleration asked could meet it.
//     1 m/s^2: the AI on the circle slowed at 0.8-1.2 m/s^2 when it stopped for the truck (21:22:45-53).
//     Without the intent below a vehicle on the circle before an exit is taken to come on to the point
//     until it leaves the flow's line (2.5 m, 30 degrees); in the fourth drive 8 of the 18 vehicles given
//     way to at the roundabouts left by the exit before the truck's entry. A standing vehicle near the
//     zone is taken to start now at other_launch_mps2 and may come behind the truck the same way.
//   Crossings (cross_follow): a vehicle that overlaps is no reason to give way when it can stay follow_gap_m +
//     follow_headway_s * its speed short of the zone, braking from the truck's entry without stopping, until the
//     truck's rear has left the zone. The deceleration asked (both rules) rises from follow_decel_mps2 to
//     follow_decel_max_mps2 between impatience_from_s and impatience_to_s of the truck standing at the yield
//     (YieldDecision::waiting_since; a go the truck does not move off in, below stopped_mps, does not end it: a yield
//     taken again goes on from it; moving off or another junction does). An equal flow (first come) keeps the overlap rule.
//   The AI's exit intent (YieldSettings::intent; the planner's yield_use_intent, default on):
//     for each vehicle group timed, junction_intent.hpp's verdict from the game's plan for its front
//     vehicle (passes the conflict / leaves the prefab before it / unknown). shadow: judged and put in the
//     trace, the decision as without it (the planner node decides the other way too, behavior.hpp's
//     yield_other, for the record). on: a vehicle that leaves is no one to give way to, unless its front
//     is within the slot's span or near it: within radius_m + intent_keep_m (3 m) of the conflict point
//     (the zone's start + r/2 + 3 m), or in the zone. The game's slot for a merge or a crossing spans the
//     record's radius before the point (docs/34: +0x4C = max(0, position - radius), 48/48), and when it
//     drops a passed slot was not measured: inside that span a missing slot may be one already passed. The
//     front is the earliest any reference point of the vehicle can be there; 3 m: the ground truth and the
//     flow line along the line (about 1 m) and one 10 Hz tick at 15 m/s (1.5 m). unknown: as without it.
//     The hold (YieldDecision::intent_memo, from the previous decision): a vehicle once judged to pass a
//     conflict stays so whatever a later verdict says; one judged to leave stays so through unknown verdicts
//     for intent_hold_s (3 s) after its last definite one. In the city simulator (which drops a slot at the
//     earliest moment, its span's start) a leaving vehicle's verdict turned unknown at the prefab's entry
//     (no slot left on its part) and the truck, already going, stopped late for it (1.6 s, 2.1 m/s^2).
// The decision, junctions in the order of their stop positions: the first with a conflict to give way
// at is the stop, at its stop position. The truck's stopping distance (stopping_m) is reaction_s (0.6 s)
// at its speed, then decel_mps2 (2.5 m/s^2); below 1 m/s the reaction is left out. A new yield whose
// stop position is nearer than that plus stop_margin_m (it needs more than decel_mps2 after the
// reaction: v^2 / (2 d), d the distance from the front bumper to the stop position less the reaction
// distance and stop_margin_m, as SignalStop's amber and unknown rules) stops
// stop_margin_m past where that stopping distance ends, when that is before the first conflict zone;
// else it is not taken: the truck goes through, as SignalStop's "too close to stop" (a vehicle that
// comes anyway is left to the emergency branch and the ACC). A yield once taken holds while the overlap
// lasts and release_s (0.5 s; release_moving_s, 1.5 s, with the truck moving) after it went (a vehicle at the edge of the margins does not flip it every
// tick); then it is released and the junction is decided anew every tick, until the truck is committed.
// A held yield keeps its line; with the front bumper past its stop position (the truck rolled past) it
// stops where the truck can at decel_mps2 when that is farther. Past the stop position a standing vehicle
// short of the zone is waiting for the truck (waiting_m taken as 0): only one moving or in the zone holds it.
// Traffic unknown (2026-12-01): with the traffic older than traffic_stale_s (0.5 s; World::traffic_age_s,
// planner yield_traffic_stale_s) a flow the truck would have to check (priority not below ours, not
// emptied by a fresh red or red-amber light) counts as one to give way to, reason "traffic unknown"
// (no vehicle, no intervals): a stale traffic is no empty road. The same rules as above: a new one
// that needs more than decel_mps2 is not taken ("too close to stop"), one taken holds. It is released
// as soon as fresh traffic arrives and the rule above says go (no release_s: nothing was seen to
// clear).
// The turn signal (junction_blinker): from the front bumper being max(before_m, before_s * speed)
// before a blinker span's start until the truck's reference point (x, y: the drive axle) passes the
// span's end. before_m 30 m (docs/39: about 3 s at town speed), before_s 3 s (P1-8): 30 m alone was
// 1.3 s at 85 km/h before an exit (the 2026-12-01 drive's replay); 3 s there is 71 m. Not before a
// stretch of the lane that turns more than 15 degrees against the signal (blinker_start, P1-12). JunctionSignal
// holds a span's signal once on until that end, so a truck slowing down (the lead shrinks with the
// speed) does not turn it off and on again.
// Stop positions: Junction::stop_s(), the same function for the yield and the stop sign
// (stop_sign.hpp): the stop line, else before the first conflict point (world.hpp's
// junction_conflict_stops, P1-8; P1-13: where the game's AI waits, its radius and 3 m before it, and the
// front corners clear of the other lanes), else the prefab entry.
// C9 (YieldSettings::c9, the planner's junction_c9, default off: all of this is skipped and the decision is
// the one above). Each timed vehicle group is a cell (prediction::StConflict): the reference point's s range
// [zone start - front, zone end + rear] (the front bumper at the zone's start to the rear end out of it), its
// [in, out] and margin from the rules above, source line (standing: a launch from standing; intent: a vehicle
// the AI's plan says passes, with the intent on), right theirs (a flow above ours, or equal with a give way
// sign), equal (first come) or ours (defence below). A cell the merge rule let pass ("passes first",
// "follows the truck") yields. The decision:
//   The overlap rule above decides first: no overlap is a go. With c9_rear the rear is the body's real one
//     (World::body_rear_m: junction_geometry::Vehicle's hitch + trailer rear, its cab's rear without a trailer;
//     EgoSweep's rear_m) instead of gap_rear_m; unknown: gap_rear_m.
//   Slow (c9_slow; a moving truck, at least slow_min_mps - 0.2): where the rule wants a yield, the truck
//     slows instead when one of st_plan.hpp's Slow profiles (the present speed held, or down at slow_decel_mps2
//     to the slow_fraction parts of it, at least slow_min_mps; the faster first) meets no cell that counts
//     (theirs or equal, not yielding) and reaches the yield line only after the cells it comes after are over
//     (t_out + margin): a vehicle that does not come as predicted still finds the truck before the line. A
//     truck already past the line it could stop at gets the rule's wait, not a Slow. The profiles cap the
//     speed as the yield's own (YieldProfile's cruise and curve speed). A truck too close to stop at the line
//     (the "too close to stop" rule) takes a Slow without the line's condition before it goes on at its
//     speed. A Slow with the line's condition last tick counts as a held yield for that rule: one that no
//     longer holds (the truck slower to slow than its profile) is the wait at the line, not a go; after the
//     "too close" Slow the rule stays as it is. After a Slow, a go needs slow_keep_s of slack to every cell.
//     Only for a vehicle given way to by right (a theirs cell): with equal priority the game's AI decides by
//     arrival and takes the truck's as accelerating unless it brakes harder than 1 m/s^2 (ETS2 1.62.3.3
//     0x12BE100): a truck slowing gently looks earlier than it is, and the AI may wait for it.
//   The approach cap (c9_approach): going (or slowing) with a cell that counts within approach_window_s of
//     the truck's passage (its slack), the truck comes to the yield line at approach_floor_mps at most,
//     rising at approach_decel_mps2 before it, approach_lookahead_s ahead: a yield decided late is one the
//     truck can still make there (st_plan.hpp's rule with the line as the wait).
//   Defence (c9_defend): a moving vehicle of a flow below ours that cannot stop before the zone at
//     defend_decel_mps2 (its speed^2 / (2 its front's distance to the zone's start); in the zone: cannot)
//     and overlaps is given way to as one above ours; one that can stop is an ours cell, not counted.
//     Standing ones are not.
//   Creep and deadlock (c9_creep): prediction::Interaction (interaction.hpp) on the junction decided: the
//     truck has stood at the yield line creep_after_s, the vehicle given way to has stood standing_s within
//     near_m of the zone with no standing vehicle within ahead_clear_m ahead of it: the yield line moves up
//     to creep_max_m on (not past creep_leave_m before the first zone) at creep_mps (the speed cap;
//     drive_speed crawls there); at its end, the vehicle still standing creep_confirm_s: it yields (its cells
//     are left out) and the truck goes; it moving: the truck stops where it is, one creep counted, max_creeps
//     broken off is a deadlock (waits on). Both standing deadlock_s is recorded as a deadlock. Any other
//     junction: the interaction starts over.
// The speed cap (YieldDecision::cap_mps: Slow's speed, the approach cap, the creep's speed) goes to
// drive_speed on /ets2/planning/speed_cap when the planner acts on the yield.
#include "control/driving_style.hpp"
#include "control/junction_speed.hpp"
#include "planning/junction_intent.hpp"
#include "planning/signal_stop.hpp"
#include "planning/world.hpp"
#include "prediction/st_plan.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace planning {

struct YieldSettings {
    // The margin either side of the intervals (the header's overlap rule, P1-13): margin_s plus
    // margin_per_s per second until the other vehicle's predicted arrival.
    double range_m=150,margin_s=1,margin_per_s=.2;
    double lateral_m=2.5,heading_deg=30,extend_m=20;
    // The flow's line (yield_detail::flow_line, P1-12 D): contract C3's approach length, and how far
    // its last point may be from the conflict point on the path before it is bridged to it.
    double approach_full_m=80,approach_join_m=1;
    double stopped_mps=.5,waiting_m=15,other_launch_mps2=1.5;
    // The truck's motion (YieldProfile, P1-13: drive_speed's launches after a yield in the fourth drive):
    // from standstill launch_delay_s before it moves, then launch_mps2 (also when moving) up to the
    // cruise speed; through a junction passing_fraction of its passing speed (the ACC holds below the cap).
    double launch_mps2=driving_style::relaxed.launch_mps2,launch_delay_s=.75,passing_fraction=.94;
    double lateral_accel_mps2=driving_style::relaxed.curve_lateral_mps2,curve_decel_mps2=driving_style::relaxed.curve_deceleration_mps2;
    // A merge into a flow above ours (P1-13, the header's merge rule): a vehicle that would overlap may
    // still come behind the truck when it can follow it braking at most follow_decel_mps2, without
    // stopping, keeping follow_gap_m + follow_headway_s * its speed; and one ahead of the truck only has
    // to leave the conflict point in time and be followed by the truck braking at most follow_decel_mps2
    // (it is then the ACC's lead). merge_follow false: the overlap rule alone.
    bool merge_follow=true;
    double follow_decel_mps2=1,follow_gap_m=3,follow_headway_s=1,follow_horizon_s=30;
    // The user's choice (2026-12-11), so that the truck no longer stands for minutes waiting for a gap no
    // priority vehicle has to brake for:
    //   cross_follow: the same rule for crossings (the other keeps out of the zone, with follow_gap_m +
    //     follow_headway_s * its speed, until the truck's rear has left it) and for a standing vehicle
    //     about to start (it launches at other_launch_mps2).
    //   The deceleration asked of the other rises from follow_decel_mps2 to follow_decel_max_mps2 between
    //     impatience_from_s and impatience_to_s of the truck standing at this yield (a driver who has
    //     waited asks more of the others); the gap and the no-stop condition stay.
    //   standing_timeout_s: a vehicle standing near the zone this long is parked or yields, not starting now.
    //   margin_max_s: the overlap margin's cap, so vehicles 100-170 m away no longer block a 7 s window.
    bool cross_follow=true;
    double follow_decel_max_mps2=2,impatience_from_s=5,impatience_to_s=15;
    double standing_timeout_s=3,margin_max_s=2;
    double merge_straight_deg=junction_straight_deg,merge_winding_deg=45,merge_long_m=30;
    double decel_mps2=2.5,stop_margin_m=2;
    // The truck's stopping distance for a yield is reaction_s * v + v^2 / (2 decel_mps2) (control/stop_point.hpp's
    // stop_reaction_s; the planner sets it and SignalStopSettings::reaction_s from one parameter).
    double reaction_s=stop_reaction_s;
    // A distant vehicle drops off its flow line for up to 0.8 s at a time (game recording): a moving truck
    // waits longer than that before it speeds up again.
    double release_s=.5,release_moving_s=1.5,stale_s=.5;
    // The traffic (World::traffic_age_s) older than this is unknown: the header's last rule.
    double traffic_stale_s=.5;
    double match_m=1;
    // yield_side_stop_lines: a junction on a lane file beside is the same stop within this distance,
    // m (stop position to stop position, plan view), as SignalStopSettings::side_match_m.
    double side_match_m=25;
    // drive_speed's junction speed cap in the passing speed (the header's rule); off: the old model.
    bool junction_speed_cap=false;
    JunctionCapSettings junction_cap;
    // The AI's exit intent (the header's rule, junction_intent.hpp): off (not looked at; the default here,
    // the planner node's yield_use_intent defaults to on), shadow (judged and traced, the decision as
    // off) or on (a vehicle that leaves before the conflict is no one to give way to, unless its front is
    // within radius_m + intent_keep_m of the conflict point). intent_match: how the vehicle's part in the
    // prefab is found; intent_position_tol_m: the position way's tolerance.
    enum class Intent {Off,Shadow,On};
    Intent intent=Intent::Off;
    IntentMatch intent_match=IntentMatch::Auto;
    double intent_keep_m=3,intent_position_tol_m=3;
    // The hold (the header's rule): a vehicle judged to leave stays so through unknown verdicts for this
    // long after its last definite one; one judged to pass stays so.
    double intent_hold_s=3;
    // C9 (the header's rules): off (the planner's junction_c9, default), none of it is looked at. Its
    // parts, each only with c9 (off: as the rule above; for comparing them one by one): the body's real rear,
    // Slow, the approach cap, the creep and deadlock, the defence. c9_speed: st_plan.hpp's values (Slow's
    // speeds and decelerations, slow_keep_s, wait_max_decel_mps2, the approach cap's, the interaction's).
    bool c9=false;
    bool c9_rear=true,c9_slow=true,c9_approach=true,c9_creep=true,c9_defend=true;
    prediction::SpeedSettings c9_speed;
    double defend_decel_mps2=2.5;
    // The predictor named in the record: "line" (the flow lines; the exit intent as intent says) or
    // "intent" (the planner's junction_c9_predictor: the flow lines narrowed by the AI's plan, the intent
    // rule on; the planner node sets intent On with it).
    std::string c9_predictor="line";
};

// drive_speed's driving style (control/driving_style.hpp) in the truck's motion: the curve rule with a trailer,
// the junction cap and the launch.
inline void apply_style(YieldSettings& s,const driving_style::Values& v) {
    s.lateral_accel_mps2=v.curve_lateral_mps2;s.curve_decel_mps2=v.curve_deceleration_mps2;s.launch_mps2=v.launch_mps2;
    s.junction_cap=driving_style::junction_cap(v,s.junction_cap);
}
// World::body_rear_m for a truck with or without a trailer (junction_geometry::Vehicle's values, as EgoSweep's rear_m).
inline double body_rear_m(bool trailer) {const junction_geometry::Vehicle v;return trailer?v.hitch+v.trailer_rear:v.cab_rear;}
inline const char* intent_use_name(YieldSettings::Intent i) {return i==YieldSettings::Intent::On?"on":i==YieldSettings::Intent::Shadow?"shadow":"off";}
inline std::optional<YieldSettings::Intent> intent_use_from(const std::string& s) {
    if(s=="off") return YieldSettings::Intent::Off;
    if(s=="shadow") return YieldSettings::Intent::Shadow;
    if(s=="on") return YieldSettings::Intent::On;
    return std::nullopt;
}

struct YieldDecision {
    bool stop=false;
    bool junction=false;            // a junction with a conflict watched (the fields below are its)
    double s=NAN;                   // its stop position (provider arc length)
    uint64_t prefab_uid=0;
    double distance_m=NAN;          // front bumper to the stop position
    std::string reason;             // why, short; "" without a junction
    // The vehicle given way to (its combination's front vehicle) and the two intervals (s from now)
    // that overlap; 0 and NaN without a yield (also while clearing).
    uint64_t vehicle=0;
    double ours_in=NAN,ours_out=NAN,theirs_in=NAN,theirs_out=NAN;
    double clear_since=NAN;         // a held yield whose overlap went: since when (World::t)
    bool traffic_unknown=false;     // the yield is for a flow whose traffic is unknown (stale)
    // The vehicle's exit intent (junction_intent.hpp's intent_text, ", kept near the zone" when it leaves
    // but is near the zone); "" with the intent off or not in the traffic.
    std::string intent;
    // The definite intents judged in this decision, per vehicle, prefab and flow curve (the header's hold
    // rule; the next decision gets it back as previous): the verdict and, for leaves, since when it holds.
    struct IntentMemo {uint64_t vehicle=0,prefab=0;int curve=-1;ExitIntent exit=ExitIntent::Unknown;double since=0;};
    std::vector<IntentMemo> intent_memo;
    // C9 (the header's rules; with c9 off: plan Go or Wait as stop says, the rest empty).
    // junction_stop_s: the junction's stop position (s is the line given: a creep moves it on).
    double junction_stop_s=NAN;
    prediction::Plan plan=prediction::Plan::Go;
    double cap_mps=INFINITY;        // the speed cap now (Slow, the approach cap, the creep); INFINITY none
    bool approach=false;            // cap_mps is the approach cap
    bool slow_line=false;           // a Slow with the line's condition (in place of a yield; not the "too close to stop" one)
    std::string change;             // what C9 did that the rule alone would not: "slow", "creep", "defend", "deadlock", ""
    // The cells of the junction decided, each one's vehicle front to the zone's start along
    // its flow line (m) and slack to the truck going now (s, negative: they overlap); the deciding cell (-1
    // none) and the chosen profile's time in and out of it.
    std::vector<prediction::StConflict> cells;std::vector<double> cell_front_m,cell_slack_s;
    int deciding=-1;double ego_in=NAN,ego_out=NAN;
    // The interaction on that junction and the vehicles of its cells standing since (World::t).
    prediction::Interaction interaction;uint64_t interaction_prefab=0;
    std::vector<std::pair<uint64_t,double>> standing;
    // Since when the truck has stood at this yield (World::t; NaN: not standing at one; kept on a go while it stands), and since when each
    // timed vehicle has stood (the header's impatience and standing timeout).
    double waiting_since=NAN;
    std::vector<std::pair<uint64_t,double>> still_since;
    // A go with the truck standing: since when it has been released (World::t; the launch delay counts from it).
    double released_at=NAN;
};

// The decision's word: "yield" (a stop: Wait, a creep), "slow" (C9's Slow), "go".
inline const char* yield_words(const YieldDecision& d) {return d.stop?"yield":d.plan==prediction::Plan::Slow?"slow":"go";}

// What junction_yield looked at in one decision, for the planner's debug record (planner_debug.hpp,
// P1-10), when it is given one: each junction in stop position order up to the one decided, its
// conflicts (skipped ones with why), each conflict's flows (skipped ones with why) and each vehicle
// group of a flow it timed: the group's front vehicle, when it enters and leaves the zone (s from now,
// NaN when not timed), its speed and the verdict. Only what the decision evaluated: a yield ends the
// search (later junctions, conflicts and flows are not looked at), but every group of a flow it timed is.
// With the intent looked at (YieldSettings::intent shadow or on, the traffic with intent arrays): each
// timed vehicle's exit intent (junction_intent.hpp: the verdict, the way that gave it, why, each way's own
// verdict) and whether it leaves but was kept as near the zone; intent "" otherwise.
struct YieldTrace {
    struct Vehicle {
        uint64_t id=0;double in=NAN,out=NAN,speed=0;std::string verdict;
        std::string intent,intent_by,intent_why,intent_uid,intent_position;bool intent_kept=false;
        double front_m=NAN;   // judged: its front to the zone's start along the flow line (negative: in the zone)
    };
    struct Flow {
        int priority=0;
        bool signal=false;uint64_t signal_prefab_uid=0;uint32_t signal_number=0;bool signal_known=false;uint32_t signal_state=0;
        std::string skip;std::vector<Vehicle> vehicles;
        int curve=-1;   // the flow's record curve (ConflictFlow::curve), -1 unknown
    };
    struct ConflictTrace {double s=0;std::string kind;double radius_m=0;int own_priority=0;std::string skip;double ours_in=NAN,ours_out=NAN;std::vector<Flow> flows;};
    struct JunctionTrace {uint64_t prefab_uid=0;double stop_s=NAN,distance_m=NAN,cruise=NAN,v_curve=NAN;std::string result;std::vector<ConflictTrace> conflicts;};
    std::vector<JunctionTrace> junctions;
    bool traffic_known=true;
    void clear() {junctions.clear();traffic_known=true;}
};

// The truck's motion ahead for the timing: positions are its displacement from now (m). Standing
// still for delay s (a launch from standstill: drive_speed takes that long to move after the stop is
// released), then from v0 accelerating at accel up to cruise; before curve_from slowing on a
// curve_decel ramp to v_curve, held through curve_to.
struct YieldProfile {
    double v0=0,accel=.8,cruise=INFINITY,delay=0;
    double curve_from=INFINITY,curve_to=-INFINITY,v_curve=INFINITY,curve_decel=.45;
    double cap(double x) const {
        double c=cruise;
        if(x<curve_from) c=std::min(c,std::sqrt(v_curve*v_curve+2*curve_decel*(curve_from-x)));
        else if(x<=curve_to) c=std::min(c,v_curve);
        return c;
    }
    // Seconds to cover d (0 for d <= 0), in steps of 0.5 m (each at constant acceleration).
    double time_to(double d) const {
        double t=d>0?delay:0,v=std::max(0.0,v0),x=0;
        while(x<d) {
            const double dx=std::min(.5,d-x);
            const double next=std::min(std::sqrt(v*v+2*accel*dx),cap(x+dx));
            const double mean=(v+next)/2;
            if(!(mean>1e-9)) return INFINITY;
            t+=dx/mean;v=next;x+=dx;
        }
        return t;
    }
    // The displacement at times 0, dt, 2 dt, ... up to horizon (the same motion as time_to: the
    // displacement where time_to reaches t).
    std::vector<double> positions(double horizon,double dt) const {
        std::vector<double> out;
        constexpr double step=.25;
        // The step from (t, x) to (t_next, x + step) at its mean speed; t_next infinite when it stops.
        double t=delay,x=0,v=std::max(0.0,v0),t_next=t;
        const auto advance=[&] {
            const double next=std::min(std::sqrt(v*v+2*accel*step),cap(x+step)),mean=(v+next)/2;
            t_next=mean>1e-9?t+step/mean:INFINITY;v=next;
        };
        advance();
        for(int k=0;k*dt<=horizon+1e-9;++k) {
            const double at=k*dt;
            while(t_next<=at) {t=t_next;x+=step;advance();}
            out.push_back(at<=t || !std::isfinite(t_next)?x:x+step*(at-t)/(t_next-t));
        }
        return out;
    }
};

// (x, y) against a line towards its last point, extended straight past it by extend_m: the length
// left along the line to its last point (negative past it), the distance from the line and the
// line's heading there.
struct OnApproach {double left=NAN,d=INFINITY,heading=0;};
OnApproach on_approach(const std::vector<std::array<double,2>>& line,double x,double y,double extend_m);

// Where a blinker span's signal may start (provider s): lead m before the span, but not before a stretch
// of the followed lane that turns against the signal (P1-12 E): walking back from the span's start in
// 2 m steps, the lane's turning the other way is summed, and the signal starts where that sum passes
// opposite_deg (15 degrees, the drive audit's "nearly straight"). The third drive (11:09:49-11:10:06,
// roundabout 57be5087aeb0000): the exit's right turn signal span is the last 21 m of the junction (the
// game's curve flag, right); 30 m before it the truck was still going round the circle to the left (45
// degrees in 12 m), so the planner signalled right while turning left, the audit's "turn signal against
// the turn". The provider's span was right; the planner's lead reached into the circle.
inline double blinker_start(const World& w,const JunctionBlinker& b,double lead,double opposite_deg=15) {
    double start=b.s-lead;
    if(!w.lane || w.lane->points.size()<2) return start;
    const auto& lane=*w.lane;
    const double toward=b.side<0?1:-1,limit=opposite_deg*std::numbers::pi/180;
    double against=0;
    for(double s=b.s;s-2>=start-1e-9;s-=2) {
        const double a=s-2-lane.start_s,e=s-lane.start_s;
        if(a<0 || e>lane.points.back().s) break;
        against+=std::max(0.0,-toward*std::remainder(lane.heading(e)-lane.heading(a),2*std::numbers::pi));
        if(against>limit) return s;
    }
    return start;
}

// The turn signal for a junction's turn (-1 left, 1 right, 0 none): the first blinker span, in path
// order, from when the front bumper is max(before_m, before_s * speed) before its start (blinker_start)
// until the truck's reference point passes its end. span: that span, when given.
inline int junction_blinker(const World& w,double before_m=30,double before_s=3,JunctionBlinker* span=nullptr,double opposite_deg=15) {
    const double front=w.path_s+w.gap_front_m;
    const double lead=std::max(before_m,before_s*(std::isfinite(w.speed)?std::max(0.0,w.speed):0.0));
    for(const auto& j:w.junctions)
        for(const auto& b:j.blinkers)
            if(front>=b.s-lead && w.path_s<=b.s_end && front>=blinker_start(w,b,lead,opposite_deg)) {
                if(span) *span=b;
                return b.side;
            }
    return 0;
}

// junction_blinker with the hold: a span whose signal went on keeps it until the reference point
// passes its end (the span found again in the lane file by its ends and side within match_m: a new
// path from the provider moves s and drops the hold), then the window rule decides again. update()
// once per tick (Context::begin).
struct JunctionSignal {
    double before_m=30,before_s=3,match_m=1,opposite_deg=15;
    int side=0;JunctionBlinker span;
    int update(const World& w) {
        if(side!=0)
            for(const auto& j:w.junctions)
                for(const auto& b:j.blinkers)
                    if(b.side==side && std::abs(b.s-span.s)<=match_m && std::abs(b.s_end-span.s_end)<=match_m && w.path_s<=b.s_end) {
                        span=b;
                        // A span nearer in path order whose window is open comes first.
                        JunctionBlinker first;
                        if(const int other=junction_blinker(w,before_m,before_s,&first,opposite_deg);other!=0 && first.s<b.s-match_m) {side=other;span=first;}
                        return side;
                    }
        side=junction_blinker(w,before_m,before_s,&span,opposite_deg);
        return side;
    }
};

namespace yield_detail {
// The traffic as the yield sees it, once per decision: per object its combination's front vehicle
// (the tractor of an AI trailer, combination_of), that vehicle's speed, the length of the boxes towed
// behind it and whether it is parked; and where it is against the truck's lane (for the own flow).
struct Box {
    const Object* o=nullptr;
    uint64_t front=0;double speed=0,behind=0;
    double lane_s=NAN,lane_d=INFINITY;bool lane_along=false;   // on the followed lane (provider s), going its way
    double accel=NAN;                                          // the front vehicle's acceleration (C9's interaction)
};
std::vector<Box> boxes(const World& w);

// A combination's interval at a conflict: the distance of its first box's front to the zone's start
// and of its last box's rear end past the zone's end, and its speed; that first box's centre along the
// flow line (OnFlow::left) and its length (the exit intent's question).
struct Group {double in=INFINITY,out=-INFINITY,speed=0,front_left=NAN,front_length=0,accel=NAN;};

// The line a flow's vehicles are matched on (P1-12 D): the approach of contract C3 with three changes.
//   Short (under approach_full_m, 80 m: the provider stops at a road end or a prefab without curves): its
//     first segment extended straight back to 80 m, so a vehicle on the road before it is seen (39 of 260
//     flows in the recorded and simulated lane files, mostly 10-30 m).
//   Not ending at the conflict point (contract C3 says it does: 0.03 m; prefab 4cd14de47826a1d4's merge
//     bundle ends two flows 7.5 m before it, at the start of the curve that joins, and 4cd14de4a96693a6's
//     13.8 m): bridged with a straight segment to the conflict point on the path, with the lateral and
//     heading tolerances widened by the bow of a circular arc that leaves the approach tangentially and
//     reaches that point (sagitta chord/2 tan(phi/4), half the arc's turn phi). Before, the approach was
//     extended straight past its end and a vehicle turning along the joining curve fell outside it: the
//     planner said "go (clear)" and the city simulator's truck was hit (de-start seeds 1 and 2).
//   Past the conflict point: a merge's flow goes on along the truck's own lane (extend_m), a crossing
//     flow straight on (extend_m), for a vehicle that straddles the point.
struct FlowLine {
    std::vector<std::array<double,2>> points;
    double conflict_at=0;                         // arc length of the conflict point along points
    double extend_m=0;                            // straight past the last point
    double bridge_from=INFINITY,bridge_to=-INFINITY;   // the bridge's arc span, none when empty
    double bridge_lateral_m=0,bridge_heading_deg=0;     // added to the tolerances on it
    // Arc length of the prefab's entry along points: the approach's last point less the flow's
    // in_prefab_m (P1-17, the position way of junction_intent.hpp); NaN without in_prefab_m. Negative or
    // before the first point: the whole line is in the prefab.
    double entry_at=NAN;
};
inline double polyline_length(const std::vector<std::array<double,2>>& line) {
    double total=0;
    for(size_t i=0;i+1<line.size();++i) total+=std::hypot(line[i+1][0]-line[i][0],line[i+1][1]-line[i][1]);
    return total;
}
FlowLine flow_line(const LanePath* followed,const YieldSettings& s,const Conflict& c,const ConflictFlow& f);
// (x, y) against a flow line: the length left along it to the conflict point (negative past it), the
// distance from it, its heading there and whether that is on the bridge.
struct OnFlow {double left=NAN,d=INFINITY,heading=0;bool bridge=false;};
OnFlow on_flow(const FlowLine& f,double x,double y);
// The same for a vehicle heading yaw; none when it is not on the flow (lateral_m, heading_deg, more on the bridge).
std::optional<OnFlow> flow_match(const FlowLine& f,const YieldSettings& s,double x,double y,double yaw);

// The truck's stopping distance at speed v: reaction_s at v (control/stop_point.hpp's stop_reaction_m: none
// below stop_line_precise_mps), then decel_mps2.
inline double reaction_m(const YieldSettings& s,double v) {return stop_reaction_m(v,s.reaction_s);}
inline double stopping_m(const YieldSettings& s,double v) {
    v=std::isfinite(v)?std::max(0.0,v):0.0;
    return reaction_m(s,v)+v*v/(2*s.decel_mps2);
}
// The deceleration a stop position distance m ahead of the front bumper needs after the reaction distance:
// over decel_mps2 exactly when stopping_m and stop_margin_m do not fit before it.
inline double stop_decel_after_reaction(const YieldSettings& s,double v,double distance) {
    return stop_line_decel_after_reaction(v,distance,s.stop_margin_m,s.reaction_s);
}

// The overlap rule's margin for a vehicle predicted to arrive in t s (the header's rule).
inline double margin(const YieldSettings& s,double t) {
    return std::min(s.margin_s+s.margin_per_s*std::max(0.0,std::isfinite(t)?t:0.0),s.margin_max_s);
}
// The deceleration asked of a vehicle that lets the truck through, after the truck has stood waited_s at
// the yield (NaN: not standing there).
inline double courtesy_decel(const YieldSettings& s,double waited_s) {
    if(!(waited_s>s.impatience_from_s)) return s.follow_decel_mps2;
    const double span=s.impatience_to_s-s.impatience_from_s;
    const double f=span>0?std::clamp((waited_s-s.impatience_from_s)/span,0.0,1.0):1.0;
    return s.follow_decel_mps2+f*std::max(0.0,s.follow_decel_max_mps2-s.follow_decel_mps2);
}

// The truck going now at a merge or a crossing (the header's merge rule): its displacement every dt s
// (YieldProfile::positions), the distance of its front to the zone's start and of its rear to the point it
// must pass (a merge: the conflict point; a crossing: the zone's end), the zone's length, and the deceleration
// asked of the other.
struct MergeMotion {
    std::vector<double> x;double dt=.1;
    double front_to_zone=0,rear_to_point=0;
    bool crossing=false;double zone_m=0,decel_mps2=NAN;
    // The first sample at or past distance d (x.size() when none).
    size_t reach(double d) const {size_t k=0;while(k<x.size() && x[k]<d) ++k;return k;}
    // The speed at sample k (over the next sample).
    double speed(size_t k) const {return k+1<x.size()?(x[k+1]-x[k])/dt:k>0 && k<x.size()?(x[k]-x[k-1])/dt:0;}
};
// Whether the truck can follow a vehicle that passes the merge first: when the truck's front reaches the
// zone (-r / 2) the vehicle's rear, rear_m before the conflict point now at speed v, is past the point,
// and the truck slows from its speed then to v braking at most follow_decel_mps2 while keeping
// follow_gap_m (the ACC follows it from there). r: the zone's length.
inline bool truck_can_follow(const YieldSettings& s,const MergeMotion& m,double r,double rear_m,double v) {
    const size_t k_in=m.reach(m.front_to_zone);
    if(k_in>=m.x.size()) return true;   // the truck does not reach the zone within the horizon
    const double t_in=k_in*m.dt,past=v*t_in-rear_m;
    if(past<0) return false;
    const double v_truck=m.speed(k_in),gap=past+r/2-s.follow_gap_m;
    if(v_truck<=v) return gap>=0;
    return gap>0 && (v_truck-v)*(v_truck-v)/(2*gap)<=s.follow_decel_mps2;
}
// Whether a vehicle of the flow, its front front_m before the conflict point along its line at speed v,
// can come behind the truck (the header's merge rule). Positions are along each one's own line, 0 at
// the conflict point (the truck's rear projected onto the flow by its distance to the point, as a
// vehicle merging is seen by the one behind). The vehicle is taken margin_s further along than
// predicted. It keeps v until the truck's front reaches the zone, then brakes at a constant rate (the
// least that works, at most follow_decel_mps2) without stopping until the truck's rear is past the
// conflict point, then holds its speed then (or brakes on to the truck's speed when faster). From the
// truck's entry until its rear is past the point its front stays follow_gap_m + follow_headway_s * its
// speed short of the zone's start (m.zone_m / 2 before the point), after that as far behind the truck's rear.
// A crossing (m.crossing): it keeps that gap to the zone's start until the truck's rear has left the zone,
// and is free after it. launch_mps2: a standing vehicle (v 0) taken to start
// at that acceleration (and margin_s earlier than now). The deceleration at most m.decel_mps2 when given,
// else follow_decel_mps2. *needed: the deceleration that works (NaN none).
bool can_follow(const YieldSettings& s,const MergeMotion& m,double front_m,double v,double* needed=nullptr,double launch_mps2=0);

// The record curves of a conflict's other flows for the exit intent: empty when the asking flow's own
// curve is not in the lane file (its intent is then unknown).
inline std::vector<int> intent_curves(const Conflict& c,const ConflictFlow& f) {
    std::vector<int> out;
    if(f.curve<0) return out;
    for(const auto& o:c.others) if(o.curve>=0 && std::find(out.begin(),out.end(),o.curve)==out.end()) out.push_back(o.curve);
    return out;
}

// The first vehicle of a flow whose interval overlaps the truck's (ours_in, ours_out) with the margin;
// equal: the flow's priority is the truck's (first come). merge: the truck going now at a merge into a
// flow above it (the header's merge rule; none: the overlap rule alone). Writes the intervals into d.
// With a trace, every group is timed and put in it with its verdict (the answer and d stay the first
// overlap's). With the intent looked at (s.intent shadow or on and w.intents_known) each group's front
// vehicle is judged (the header's intent rule); on: one that leaves is passed over.
// The intents of the previous decision and the ones judged now (the header's hold rule).
struct IntentMemory {
    const std::vector<YieldDecision::IntentMemo>* previous=nullptr;
    std::vector<YieldDecision::IntentMemo> now;
    const YieldDecision::IntentMemo* find(uint64_t vehicle,uint64_t prefab,int curve) const {
        if(previous) for(const auto& m:*previous) if(m.vehicle==vehicle && m.prefab==prefab && m.curve==curve) return &m;
        return nullptr;
    }
};
// The hold on a verdict: one judged to pass before stays so (the vehicle is coming whatever a later
// verdict says); one judged to leave stays so through unknown verdicts for intent_hold_s after its last
// definite one. Records the definite verdict in memory.
inline void hold_intent(const World& w,const YieldSettings& s,uint64_t id,uint64_t prefab,int curve,IntentVerdict& v,IntentMemory& memory) {
    const auto* p=memory.find(id,prefab,curve);
    double since=w.t;
    if(p && p->exit==ExitIntent::Passes && v.exit!=ExitIntent::Passes) {
        v.why="held: it was judged to pass (now "+std::string(exit_intent_name(v.exit))+": "+v.why+")";v.exit=ExitIntent::Passes;v.by="held";
    } else if(p && p->exit==ExitIntent::Leaves && v.exit==ExitIntent::Unknown && w.t-p->since<=s.intent_hold_s) {
        char text[64];std::snprintf(text,sizeof text,"held %.1f s: it was judged to leave (now unknown: ",w.t-p->since);
        v.why=text+v.why+")";v.exit=ExitIntent::Leaves;v.by="held";since=p->since;
    } else if(p && p->exit==v.exit) since=p->since;
    if(v.exit==ExitIntent::Leaves && v.by!="held") since=w.t;
    if(v.exit!=ExitIntent::Unknown) memory.now.push_back({id,prefab,curve,v.exit,since});
}

// C9 (the header's rules): the cells of one junction as flow_overlaps times its vehicle groups, with
// each one's front to the zone's start, its slack to the truck going now, its speed and acceleration; the
// truck's front and rear (m from its reference point) for the cells' s range; the vehicles the creep
// confirmed (left out) and the standing times (since when, World::t) before and now.
struct C9Cells {
    double front_m=0,rear_m=0;
    std::vector<prediction::StConflict> cells;
    std::vector<double> front_left_m,slack_s,speed,accel;
    std::vector<uint64_t> yielding;
    const std::vector<std::pair<uint64_t,double>>* standing_before=nullptr;
    std::vector<std::pair<uint64_t,double>> standing;
    // A cell counts (Slow, the approach cap): theirs or equal, not yielding (a merge the rule let pass).
    static bool counts(const prediction::StConflict& c) {return !c.yields && c.right!=prediction::Right::Ours;}
    double standing_since(uint64_t id,double t) {
        for(const auto& [v,since]:standing) if(v==id) return since;
        double since=t;
        if(standing_before) for(const auto& [v,at]:*standing_before) if(v==id) {since=at;break;}
        standing.emplace_back(id,since);
        return since;
    }
};

// Since when each vehicle (a group's front) has stood below stopped_mps, from the previous decision and now
// (the header's standing timeout).
struct StillMemory {
    const std::vector<std::pair<uint64_t,double>>* previous=nullptr;
    std::vector<std::pair<uint64_t,double>> now;
    double since(uint64_t id,double t) {
        for(const auto& [v,at]:now) if(v==id) return at;
        double at=t;
        if(previous) for(const auto& [v,before]:*previous) if(v==id) {at=before;break;}
        now.emplace_back(id,at);
        return at;
    }
};

// The overlap rule for one flow (above). defend: a flow below ours (the header's defence rule, c9_defend):
// only moving vehicles that cannot stop before the zone at defend_decel_mps2 count. cells: the C9 cells
// of every group timed (and no early return: every group is timed). still: the standing times (none: the
// standing timeout is not applied).
bool flow_overlaps(const World& w,const YieldSettings& s,const Conflict& c,const ConflictFlow& f,bool equal,
                          const std::vector<Box>& traffic,double ours_in,double ours_out,YieldDecision& d,YieldTrace::Flow* trace=nullptr,
                          const MergeMotion* merge=nullptr,IntentMemory* memory=nullptr,C9Cells* cells=nullptr,bool defend=false,
                          StillMemory* still=nullptr);

// The junction's passing speed on the followed lane (the curve speed rule), infinite when straight.
inline double passing_speed(const LanePath& lane,const Junction& j,double lateral_accel) {
    double k=0;
    for(double s=j.s;s<=j.s_end;s+=2) k=std::max(k,std::abs(lane.curvature(s-lane.start_s,10)));
    k=std::max(k,std::abs(lane.curvature(j.s_end-lane.start_s,10)));
    return k>1e-6?std::sqrt(lateral_accel/k):INFINITY;
}
// The passing speed of the yield's profile: the curve rule's, with junction_speed_cap also drive_speed's
// junction cap (control/junction_speed.hpp) on the lane's unblended radius over the span.
inline double passing_speed(const LanePath& lane,const Junction& j,const YieldSettings& s) {
    const double v=passing_speed(lane,j,s.lateral_accel_mps2);
    if(!s.junction_speed_cap) return v;
    return std::min(v,junction_cap(junction_radius(lane,j.s-lane.start_s,j.s_end-lane.start_s),s.junction_cap));
}

// How much the followed lane winds through the junction: the sum of its heading changes 2 m apart
// over the junction's span, degrees.
inline double winding_deg(const LanePath& lane,const Junction& j) {
    double total=0,previous=NAN;
    for(double s=j.s;s<=j.s_end+1e-9;s+=2) {
        const double h=lane.heading(s-lane.start_s);
        if(std::isfinite(previous)) total+=std::abs(h-previous);
        previous=h;
    }
    return total*180/std::numbers::pi;
}
// A motorway merge (not a stop; the header's rule): a merge in a junction that turns little, through
// which the path winds little (a roundabout straight through turns 0 but winds), with a turn signal
// span on the path or a long zone.
inline bool on_ramp_merge(const LanePath& lane,const Junction& j,const Conflict& c,const YieldSettings& s) {
    return c.kind=="merge" && std::abs(j.turn_deg)<s.merge_straight_deg && (!j.blinkers.empty() || c.radius_m>=s.merge_long_m) &&
           winding_deg(lane,j)<s.merge_winding_deg;
}
// C9's Slow (the header's rules; st_plan.hpp's Slow on the yield's cells): the profiles from the
// reference point s_now at v0 under the yield profile's caps (YieldProfile::cap: cruise and curve speed),
// the faster first; one that meets no cell that counts, lets the deciding cell pass first (it reaches that
// cell's s range after its end with the margin) and, with line_rule (where the rule alone would stop), reaches
// latest (the reference point at the line) only after the cells it comes after are over (past it: at once, none).
struct SlowChoice {double v=NAN,release=NAN,ego_in=NAN,ego_out=NAN;};
std::optional<SlowChoice> c9_slow(const std::vector<prediction::StConflict>& cells,int deciding,const YieldProfile& profile,double s_now,double v0,
                                         double latest,bool line_rule,const prediction::SpeedSettings& set);

// The interaction's facts about the other (interaction.hpp's other_facts for the yield): its speed and
// acceleration, how long it has stood, its front's distance to its zone, whether a standing vehicle stands
// within ahead_clear_m ahead of it (it waits for that one), whether it is in the traffic.
// Who waits for whom (the game's intersection slot entries) is not wired here: "the other waits for the
// truck" is judged from its standing alone.
void other_facts(const World& w,const YieldDecision& d,uint64_t other,const prediction::InteractionSettings& is,prediction::InteractionInputs& in);

// The decision (junction_yield below) with the intents judged going to memory; yielded: the vehicles the
// creep confirmed yielding at junction yielded_prefab (C9's interaction; its cells are left out).
YieldDecision decide(const World& w,const YieldSettings& s,const YieldDecision& previous,YieldTrace* trace,IntentMemory* memory,
                            const std::vector<uint64_t>& yielded={},uint64_t yielded_prefab=0,StillMemory* still=nullptr);
} // namespace yield_detail

// The decision (the header's rules), with this decision's intents in intent_memo for the next one; with
// c9 and c9_creep the interaction on the junction decided (the header's rules).
YieldDecision junction_yield(const World& w,const YieldSettings& settings,const YieldDecision& previous,YieldTrace* trace=nullptr);


// The decided yield on the lane files beside the followed one, by signal_stop.hpp's side_stop_lines
// rule: a junction of the same prefab whose stop position, in plan view, is the nearest of that
// prefab's to the decided one and within side_match_m of it. Empty without a stop.
std::vector<SideStopLine> yield_side_stop_lines(const World& w,const YieldDecision& d,const YieldSettings& settings);

} // namespace planning
