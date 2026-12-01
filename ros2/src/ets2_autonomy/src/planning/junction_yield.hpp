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
// has not passed. Once the bumper is past it the truck is committed to that junction: none of its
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
//     standing still launch_delay_s (0.75 s) when it stands (below stopped_mps), then from the current
//     speed accelerating at launch_mps2 (0.7 m/s^2) up to the cruise speed (the set speed, or the
//     current speed when higher), and slowing on drive_speed's curve speed rule (lateral_accel_mps2 2,
//     curve_decel_mps2 0.45: parameters.hpp's defaults) to passing_fraction (0.94) of the junction's
//     passing speed sqrt(lateral_accel_mps2 / the largest |curvature| over the junction's span, 10 m
//     mean) while the truck's reference point is in the junction. With junction_speed_cap (the
//     planner's yield_junction_speed_cap; the launcher sets it with drive_speed's junction_speed_cap)
//     the passing speed is at most drive_speed's junction cap too (control/junction_speed.hpp: max(8
//     km/h, sqrt(a(R) R)), R the lane's unblended radius over the span, spans under 30 m only), which is
//     the profile drive_speed then drives: the same span, the same reference point, the same 0.45 m/s^2
//     before it. R here is the lane file's; a wide turn (drive_speed's junction_paths) drives a larger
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
//     lead and not counted. Its distance left to the conflict point and its speed
//     (held) give when its front reaches the zone's start and its rear end leaves the zone's end. An
//     AI trailer is no flow of its own: it moves with its tractor (combination_of; the tractor's
//     speed), and the combination's rear end counts the trailers behind each box. Stopped (below
//     stopped_mps 0.5 m/s): farther than waiting_m (15 m) from the zone it waits and is ignored, as is
//     any stopped vehicle of a flow with a traffic light whose state is not known (it waits at the
//     light); nearer, it enters as if it started now at other_launch_mps2 (1.5 m/s^2). A vehicle in
//     the truck's own lane before the zone (going its way, nearer its centre than the approach line)
//     is the truck's own flow and not counted.
//   Overlap: [truck in - m, truck out + m] against [other in, other out], m = margin_s (1 s) +
//     margin_per_s (0.2) * the other's in (P1-13; it was 2 s flat). The other's arrival predicted at a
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
//       follow_headway_s (1 s) * its speed behind the truck's rear (projected onto its line by the
//       distance to the point, as a merging vehicle is seen by the one behind).
//     1 m/s^2: the AI on the circle slowed at 0.8-1.2 m/s^2 when it stopped for the truck (21:22:45-53).
//     Without the intent below a vehicle on the circle before an exit is taken to come on to the point
//     until it leaves the flow's line (2.5 m, 30 degrees); in the fourth drive 8 of the 18 vehicles given
//     way to at the roundabouts left by the exit before the truck's entry. A standing vehicle near the
//     zone keeps the overlap rule (it may start now); an equal flow (first come) and crossings keep it too.
//   The AI's exit intent (P1-17, YieldSettings::intent; the planner's yield_use_intent, default shadow):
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
// at is the stop, at its stop position. A new yield that needs more than decel_mps2 (2.5 m/s^2:
// v^2 / (2 d), d the distance from the front bumper to the stop position less stop_margin_m, as
// SignalStop's amber and unknown rules) is not taken: the truck goes through, as SignalStop's "too
// close to stop" (a vehicle that comes anyway is left to the emergency branch and the ACC). A yield
// once taken holds while the overlap lasts and release_s (0.5 s) after it went (a vehicle at the edge
// of the margins does not flip it every tick); then it is released and the junction is decided anew
// every tick, until the bumper passes its stop position.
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
#include "control/junction_speed.hpp"
#include "planning/junction_intent.hpp"
#include "planning/signal_stop.hpp"
#include "planning/world.hpp"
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
    double launch_mps2=.7,launch_delay_s=.75,passing_fraction=.94;
    double lateral_accel_mps2=2,curve_decel_mps2=.45;
    // A merge into a flow above ours (P1-13, the header's merge rule): a vehicle that would overlap may
    // still come behind the truck when it can follow it braking at most follow_decel_mps2, without
    // stopping, keeping follow_gap_m + follow_headway_s * its speed; and one ahead of the truck only has
    // to leave the conflict point in time and be followed by the truck braking at most follow_decel_mps2
    // (it is then the ACC's lead). merge_follow false: the overlap rule alone.
    bool merge_follow=true;
    double follow_decel_mps2=1,follow_gap_m=3,follow_headway_s=1,follow_horizon_s=30;
    double merge_straight_deg=20,merge_winding_deg=45,merge_long_m=30;
    double decel_mps2=2.5,stop_margin_m=2;
    double release_s=.5,stale_s=.5;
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
    // the planner node's yield_use_intent defaults to shadow), shadow (judged and traced, the decision as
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
};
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
};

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
inline OnApproach on_approach(const std::vector<std::array<double,2>>& line,double x,double y,double extend_m) {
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
};
inline std::vector<Box> boxes(const World& w) {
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

// A combination's interval at a conflict: the distance of its first box's front to the zone's start
// and of its last box's rear end past the zone's end, and its speed; that first box's centre along the
// flow line (OnFlow::left) and its length (the exit intent's question).
struct Group {double in=INFINITY,out=-INFINITY,speed=0,front_left=NAN,front_length=0;};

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
inline FlowLine flow_line(const World& w,const YieldSettings& s,const Conflict& c,const ConflictFlow& f) {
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
    if(!w.lane || w.lane->points.size()<2) {out.conflict_at=at;return out;}
    const auto& lane=*w.lane;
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
// (x, y) against a flow line: the length left along it to the conflict point (negative past it), the
// distance from it, its heading there and whether that is on the bridge.
struct OnFlow {double left=NAN,d=INFINITY,heading=0;bool bridge=false;};
inline OnFlow on_flow(const FlowLine& f,double x,double y) {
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

// The overlap rule's margin for a vehicle predicted to arrive in t s (the header's rule).
inline double margin(const YieldSettings& s,double t) {return s.margin_s+s.margin_per_s*std::max(0.0,std::isfinite(t)?t:0.0);}

// The truck going now at a merge (the header's merge rule): its displacement every dt s (YieldProfile::
// positions), the distance of its front to the zone's start and of its rear to the conflict point.
struct MergeMotion {
    std::vector<double> x;double dt=.1;
    double front_to_zone=0,rear_to_point=0;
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
// truck's entry on, its front stays follow_gap_m + follow_headway_s * its speed behind the truck's rear.
// *needed: the deceleration that works (NaN none).
inline bool can_follow(const YieldSettings& s,const MergeMotion& m,double front_m,double v,double* needed=nullptr) {
    if(needed) *needed=NAN;
    const size_t k_in=m.reach(m.front_to_zone),k_clear=m.reach(m.rear_to_point);
    if(k_clear+1>=m.x.size() || !(v>0)) return false;
    const double t_in=k_in*m.dt,t_clear=k_clear*m.dt;
    // The truck's speed once its rear is past the point (over the next second, or what is left).
    const size_t k_after=std::min(m.x.size()-1,k_clear+size_t(std::lround(1/m.dt)));
    const double v_truck=(m.x[k_after]-m.x[k_clear])/((k_after-k_clear)*m.dt);
    const double start=-(front_m-v*s.margin_s);
    for(double a=0;a<=s.follow_decel_mps2+1e-9;a+=.05) {
        // At t_clear: its speed (it must not have stopped) and position.
        const double tc=t_clear-t_in,v1=v-a*tc;
        if(!(v1>0)) continue;
        const double x1=start+v*t_in+v*tc-a*tc*tc/2;
        const double t2=v1>v_truck && a>0?(v1-v_truck)/a:0;   // braking on to the truck's speed
        bool ok=true;
        for(size_t k=k_in;k<m.x.size() && ok;++k) {
            const double t=k*m.dt;
            double x_o,v_o;
            if(t<=t_clear) {const double tb=t-t_in;x_o=start+v*t_in+v*tb-a*tb*tb/2;v_o=v-a*tb;}
            else {
                const double tb=t-t_clear;
                if(tb<t2) {x_o=x1+v1*tb-a*tb*tb/2;v_o=v1-a*tb;}
                else {const double v2=v1-a*t2;x_o=x1+v1*t2-a*t2*t2/2+v2*(tb-t2);v_o=v2;}
            }
            const double limit=m.x[k]-m.rear_to_point-s.follow_gap_m-s.follow_headway_s*v_o;
            if(x_o>limit) ok=false;
        }
        if(ok) {if(needed) *needed=a;return true;}
    }
    return false;
}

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

inline bool flow_overlaps(const World& w,const YieldSettings& s,const Conflict& c,const ConflictFlow& f,bool equal,
                          const std::vector<Box>& traffic,double ours_in,double ours_out,YieldDecision& d,YieldTrace::Flow* trace=nullptr,
                          const MergeMotion* merge=nullptr,IntentMemory* memory=nullptr) {
    const double r=c.radius_m,zone_start=c.s-r/2;
    const bool light_known=f.signal && f.signal_known && w.semaphores_age_s<=s.stale_s;
    const auto line=flow_line(w,s,c,f);
    const bool intent=s.intent!=YieldSettings::Intent::Off && w.intents_known;
    const auto curves=intent?intent_curves(c,f):std::vector<int>{};
    std::unordered_map<uint64_t,Group> groups;
    for(const auto& b:traffic) {
        const auto& o=*b.o;
        if(other_level(o,w.z,w.grade,c.s-w.path_s)) continue;
        const auto p=on_flow(line,o.x,o.y);
        const double lateral=s.lateral_m+(p.bridge?line.bridge_lateral_m:0),heading=s.heading_deg+(p.bridge?line.bridge_heading_deg:0);
        if(!(p.d<=lateral) || std::cos(o.yaw-p.heading)<=std::cos(heading*std::numbers::pi/180)) continue;
        // The truck's own flow: in its lane before the zone, nearer the lane than the approach line.
        if(b.lane_along && w.lane && b.lane_d<=w.lane->width/2 && b.lane_d<p.d && b.lane_s<zone_start) continue;
        // In its lane past the conflict point, going its way: ahead of the truck (its lead, the ACC's).
        if(b.lane_along && w.lane && b.lane_d<=w.lane->width/2 && b.lane_s>=c.s) continue;
        auto& g=groups[b.front];
        if(const double in=p.left-r/2-o.length/2;in<g.in) {g.in=in;g.front_left=p.left;g.front_length=o.length;}
        g.out=std::max(g.out,p.left+r/2+o.length/2+b.behind);
        g.speed=b.speed;
    }
    bool found=false;
    for(const auto& [id,g]:groups) {
        IntentVerdict iv;bool kept=false,judged=false;
        const auto note=[&,id=id,speed=g.speed](double in,double out,const char* verdict) {
            if(!trace) return;
            YieldTrace::Vehicle v{id,in,out,speed,verdict};
            if(judged) {
                v.intent=exit_intent_name(iv.exit);v.intent_by=iv.by;v.intent_why=iv.why;
                v.intent_uid=exit_intent_name(iv.uid);v.intent_position=exit_intent_name(iv.position);v.intent_kept=kept;v.front_m=g.in;
            }
            trace->vehicles.push_back(std::move(v));
        };
        if(g.out<=0) {note(NAN,NAN,"out of the zone");continue;}  // out of the zone already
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
        double in,out;
        if(g.speed<s.stopped_mps) {
            if(equal || g.in>s.waiting_m || (f.signal && !light_known)) {note(NAN,NAN,"waiting");continue;}   // waiting
            in=g.in>0?std::sqrt(2*g.in/s.other_launch_mps2):0;out=std::sqrt(2*g.out/s.other_launch_mps2);
        } else {in=std::max(0.0,g.in)/g.speed;out=g.out/g.speed;}
        if(equal && !(in<ours_in)) {note(in,out,"truck arrives first");continue;}   // the truck arrives first
        const double m=margin(s,in);
        if(ours_in-m<out && in<ours_out+m) {
            // A merge into a flow above ours, a vehicle that moves (the header's merge rule): ahead of
            // the truck when its rear leaves the conflict point before the truck's front reaches the zone
            // and the truck can follow it (truck_can_follow); behind it when it can follow (can_follow).
            if(merge && !equal && g.speed>=s.stopped_mps) {
                const double rear_past=(g.out-r/2)/g.speed;
                if(rear_past+margin(s,rear_past)<=ours_in && truck_can_follow(s,*merge,r,g.out-r/2,g.speed)) {note(in,out,"passes first");continue;}
                if(can_follow(s,*merge,g.in+r/2,g.speed)) {note(in,out,"follows the truck");continue;}
            }
            note(in,out,found?"overlaps":"overlaps, given way to");
            if(!found) {d.vehicle=id;d.ours_in=ours_in;d.ours_out=ours_out;d.theirs_in=in;d.theirs_out=out;d.intent=intent_note();found=true;}
            if(!trace) return true;
            continue;
        }
        note(in,out,"clear");
    }
    return found;
}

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
// The decision (junction_yield below) with the intents judged going to memory.
inline YieldDecision decide(const World& w,const YieldSettings& s,const YieldDecision& previous,YieldTrace* trace,IntentMemory* memory);
} // namespace yield_detail

// The decision (the header's rules), with this decision's intents in intent_memo for the next one.
inline YieldDecision junction_yield(const World& w,const YieldSettings& s,const YieldDecision& previous,YieldTrace* trace=nullptr) {
    yield_detail::IntentMemory memory;memory.previous=&previous.intent_memo;
    auto d=yield_detail::decide(w,s,previous,trace,s.intent!=YieldSettings::Intent::Off?&memory:nullptr);
    d.intent_memo=std::move(memory.now);
    return d;
}

inline YieldDecision yield_detail::decide(const World& w,const YieldSettings& s,const YieldDecision& previous,YieldTrace* trace,IntentMemory* memory) {
    YieldDecision out;
    if(!w.lane || w.lane->points.size()<2 || w.conflicts.empty()) return out;
    const auto& lane=*w.lane;
    const double front=w.path_s+w.gap_front_m,rear=w.path_s-w.gap_rear_m,v=std::max(0.0,w.speed);
    std::vector<const Junction*> order;
    for(const auto& j:w.junctions) order.push_back(&j);
    std::stable_sort(order.begin(),order.end(),[](const Junction* a,const Junction* b) {return a->stop_s()<b->stop_s();});
    std::vector<yield_detail::Box> traffic;bool traffic_read=false;
    const bool traffic_known=w.traffic_age_s<=s.traffic_stale_s;
    if(trace) trace->traffic_known=traffic_known;
    std::optional<YieldDecision> first;   // the nearest junction watched, for a go
    for(const auto* j:order) {
        const double stop=j->stop_s();
        if(front>stop) continue;                                 // committed
        YieldDecision d;
        d.junction=true;d.s=stop;d.prefab_uid=j->prefab_uid;d.distance_m=stop-front;
        YieldProfile profile;
        profile.v0=v;profile.accel=s.launch_mps2;profile.curve_decel=s.curve_decel_mps2;
        profile.delay=v<s.stopped_mps?s.launch_delay_s:0;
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
        // watched: a conflict of this junction in range; yielding: a flow not below the truck's
        // priority (the reason for a go is then "clear", else "our priority"); wants: one overlaps.
        bool watched=false,yielding=false,wants=false;
        for(const auto& c:w.conflicts) {
            if(wants) break;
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
            }
            for(const auto& f:c.others) {
                YieldTrace::Flow* ft=nullptr;
                if(ct) {
                    ct->flows.push_back({f.priority,f.signal,f.signal_prefab_uid,f.signal_number,f.signal_known,f.signal_state,"",{},f.curve});
                    ft=&ct->flows.back();
                }
                if(f.priority<c.own_priority) {if(ft) ft->skip="lower priority";continue;}
                yielding=true;
                if(f.signal && f.signal_known && w.semaphores_age_s<=s.stale_s &&
                   (f.signal_state==signal_state::red || f.signal_state==signal_state::amber_to_green)) {if(ft) ft->skip="its light is red";continue;}
                if(!traffic_known) {d.reason="traffic unknown";d.traffic_unknown=true;wants=true;if(ft) ft->skip="traffic unknown";break;}
                if(!traffic_read) {traffic=yield_detail::boxes(w);traffic_read=true;}
                // A give way sign: an equal flow has priority over the truck (the header's rule).
                const bool equal=f.priority==c.own_priority,first_come=equal && !j->give_way_sign;
                if(yield_detail::flow_overlaps(w,s,c,f,first_come,traffic,ours_in,ours_out,d,ft,merge?&*merge:nullptr,memory)) {
                    d.reason=first_come?"a vehicle that arrives first, equal priority "+std::to_string(f.priority):
                             equal?"a vehicle with equal priority "+std::to_string(f.priority)+" (give way sign)":
                             "a vehicle with priority "+std::to_string(f.priority)+" over our "+std::to_string(c.own_priority);
                    wants=true;break;
                }
            }
        }
        const auto result=[&jt](const std::string& r) {if(jt) jt->result=r;};
        if(!watched) {result("not watched");continue;}
        const bool held=previous.stop && previous.prefab_uid==j->prefab_uid && std::abs(previous.s-stop)<s.match_m;
        if(wants) {
            if(!held) {
                const double decel=stop_decel_mps2(v,d.distance_m,s.stop_margin_m);
                if(decel>s.decel_mps2) {
                    d.reason="too close to stop";d.vehicle=0;d.ours_in=d.ours_out=d.theirs_in=d.theirs_out=NAN;d.traffic_unknown=false;d.intent.clear();
                    result("go: too close to stop");
                    if(!first) first=d;
                    continue;
                }
            }
            d.stop=true;
            result("yield: "+d.reason);
            return d;
        }
        // A held yield for unknown traffic is released at once: nothing was seen to clear.
        if(held && !previous.traffic_unknown) {
            d.clear_since=std::isfinite(previous.clear_since)?previous.clear_since:w.t;
            if(w.t-d.clear_since<s.release_s) {d.stop=true;d.reason="clearing";result("yield: clearing");return d;}
            d.clear_since=NAN;
        }
        d.reason=yielding?"clear":"our priority";
        result("go: "+d.reason);
        if(!first) first=d;
    }
    return first?*first:out;
}

// The decided yield on the lane files beside the followed one, by signal_stop.hpp's side_stop_lines
// rule: a junction of the same prefab whose stop position, in plan view, is the nearest of that
// prefab's to the decided one and within side_match_m of it. Empty without a stop.
inline std::vector<SideStopLine> yield_side_stop_lines(const World& w,const YieldDecision& d,const YieldSettings& settings) {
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
