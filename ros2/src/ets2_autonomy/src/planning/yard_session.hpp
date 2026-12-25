#pragma once
#include "control/standstill.hpp"
// The yard session (S38, P2-11f): what the truck does in a company yard, as a state machine over the
// game's job, the yard library (planning/yard_library.hpp, C8) and the maneuver's report
// (control/maneuver.hpp). No ROS: S43's node feeds YardSessionInput each frame, runs run_yard_plan() on
// a worker thread when the output asks for a plan and hands the result back (on_plan), passes the output
// trajectory to the maneuver (drive_speed, C5 /ets2/planning/yard_path; empty = cancel) and publishes
// the status JSON (/ets2/planning/yard_status).
//
// Tasks (status "task"):
//   couple  reverse the tractor under the job's trailer and press attach. Starts on the start request
//           when: a job (JobTarget.job), its trailer not coupled, the trailer's pose known, the truck
//           standing in the trailer's yard (the yard of the job's source spot, else of the trailer's
//           position, equal to the yard of the truck's position). Then exit (exit_after_couple).
//   exit    drive the coupled rig out onto a lane outside the yard and hand over to the autopilot.
//           Starts on the start request (or right after coupling) when: coupled, not on a lane (LCC's
//           lane_fit, lcc_state.hpp), in a yard (by position). The goal: on one lanes_out branch (C8)
//           exit_distance_m (20 m, kept within 15-30 m and the branch) from the entrance, along the lane,
//           tolerances exit_tol_* (lateral 0.6 m: inside LCC's settled band of a 3.5 m lane, yaw 0.08 rad
//           < LCC's 0.1). Branches on the route (its lane ids, or within route_near_m of its polyline)
//           are planned first; among the ones planned the shortest plan wins. Without lanes_out:
//           exit_fallback_m (18 m) out on the entrance axis (no lane: the autopilot may not take it).
//           After the maneuver: on a lane -> done with autopilot_ready; else wait exit_lane_wait_s (3 s).
//   park    reverse the trailer into the spot the player chose. Starts when the autopilot ended
//           destination_arrived (input arrived) or the truck stands in the destination yard (the yard of
//           the job's drop spots) with the job and the trailer coupled. Then waits for the choice:
//           selected_target from NONE to 0-3 (or already 0-3 when the park task starts). The choice
//           screen opens when the player presses Enter with the company's marker (the prefab's comp_off
//           locator, the C6 file's marker since S45) under the tractor below 1.5 m/s; yard triggers and
//           company_point play no part (S41, research/job_target 9.4). The start request while waiting
//           drives over the marker (S48, below). The session presses activate (Enter) only there, with
//           press_enter_at_marker: within 35 m of the spot Enter starts the game's automatic parking (9.2,
//           9.5). For skip_window_s (4 s) after the choice the skip ("autopark" button, only with the job
//           trailer coupled; sets 0, moves the rig into the spot, drops the trailer and delivers: 9.5) is
//           told apart by any of: the job's auto_park_used (job flags, S48), the job gone, the trailer moved
//           over trailer_jump_m (3 m) in one reading, a job.delivered with auto.park.used true. Not skipped:
//           auto_start_parking (true) plans at once, else waits for the start request. The goal is the selected JobTarget spot, its C6 spot by the pairing rule (0.05 m,
//           0.5 deg) when there is one; the plan's end tolerances park_target_m 0.5 m and park_target_rad
//           3 deg (the maneuver plans again outside them).
//           The game's check (9.1): the last trailer's rear end (JobTarget.parking_reference_*) within
//           1.2 m of the spot horizontally, every trailer of the chain within 10 deg of the spot's
//           direction (the same direction only); stopping, the engine and the brakes play no part. After the
//           maneuver: the check point within park_accept_m 0.9 m and every trailer within park_accept_rad
//           7 deg (with the marker read, S48: the parking marker green instead, its colour given
//           marker_settle_s 1 s after the stop): Uncoupling (output uncouple: the node calls
//           Maneuver::uncouple()); a company trailer is
//           delivered when its drop ends inside the check (9.3), so then WaitDelivery up to deliver_wait_s
//           (30 s; cutscene companies deliver later; also when the maneuver did not see the trailer come off). Outside: park again (park_retries, 1), then fail
//           without dropping (a drop outside the check leaves the job running). The player's own trailer
//           (JobTarget.company_trailer false: engine off and Enter, 9.3 B): done standing, the driver ends it.
//           The delivery (S48): job.delivered or the job gone (delivered_spot, job flags, as a help); with
//           the coupling read, the drop over (state none, connected false) and the job still running
//           deliver_grace_s (5 s) later: failed, only dropped (a later job.delivered within deliver_wait_s:
//           done).
// The game's runtime values (JobTarget, core 0.71.0; S48; meanings from static analysis, not seen in the
// game: inputs, never facts the session scores): each group used only with its *_read, else the rules
// above. HUD activation (14 the choice screen's Enter, 13 the adviser's automatic parking offer), the
// parking marker, the coupling state (control/maneuver.hpp judges the couple and the drop by it), the job
// flags. The status's "runtime" has the values as read (null unread) and "judged" what each judgment
// (skip, marker, couple, drop, delivery) went by.
// The drive over the company's marker (S48, park task, waiting for the choice, the yard file's marker
// not under the tractor, marker_drive): the start request plans the rig straight with the marker on the
// tractor box's middle (marker_candidates), within marker_time_limit_s (8 s) a candidate; driven, the
// trajectory without a goal check; at its end the marker at least marker_inside_m / 2 inside the box
// (else once more, then the human); standing at it (at_marker): HUD activation 14 -> with
// press_enter_at_marker one activate press (output press_activate), else the player's Enter; another
// activation for marker_wait_s (2 s) or the HUD unread -> back to the choice, the reason (the marker's
// distance and source: company_point is no comp_off locator) in the status and the log. Failures there
// go back to the choice, never end the task.
// Pre-plans (S48): while the park waits for the choice (standing preplan_standing_s, or from the marker
// drive's end while it drives) the job's valid spots are planned one at a time, easy first (output
// preplan, run like a plan; on_plan keeps them by plan id). The chosen spot: its pre-plan driven at once
// when the truck stands within preplan_reuse_* (0.3 m, 3 deg, hitch 4 deg) of where it was planned
// from; still running from there: the park waits for it (preplan_wait_s 25 s, then plans itself); failed
// from there among the same vehicles: refused at once with the reason; else
// its world and guides reused within preplan_guides_m (3 m). A started park plan is kept the same way.
//   free_park  without a job, standing (below moved_on_mps) in a known yard, or at the route's end there
//           (input arrived) also coupled: park in a free spot of the yard file. Not in the yard where a
//           job just ended (delivered or gone there) until the truck has been elsewhere. Coupled and off a lane
//           without the arrival the exit comes first. Starts on the start request. The spots: the
//           yard file's Unload spots (Load spots hold job trailers, A5), ranked by base_link's distance
//           to the spot point plus free_park_difficulty_m per difficulty step (easy 0, medium 1, hard 2,
//           rigid 3); a spot is taken when a traffic box (traffic_boxes, below) overlaps its box (the
//           spot point to trailer_length_m, 13.6 m when unlimited, ahead; the world's trailer half
//           width) or free_park_min_cells LiDAR cells lie in it. The first free_park_candidates free
//           ones are planned in that order and the first plan found is driven (YardPlanRequest::first_ok);
//           the log says which spot and why the ones ranked before it were not. The goal: coupled, the
//           trailer's check point on the spot point as the park; a bare tractor, its rear end on the spot
//           point along the spot's yaw (planned as the tractor alone: a kingpin goal rear_m -
//           fifth_wheel_behind_base_m - couple_fifth_wheel_ahead_m ahead of the spot point), its
//           trajectory without a goal check (the session checks it). After the maneuver: the
//           check point (or the rear end) within park_accept_m and park_accept_rad: done; else again
//           (park_retries), then failed. The trailer stays coupled.
// LiDAR cells (input lidar_cells, the node's obstacle map of the near grid): blocked in every plan's world
// (blocking_cells) and counted for the free spots. What no scan has shown is taken as free, so the way still
// to drive is checked against the cells and the traffic at every update while a plan is driven
// (watch_path): a new plan is made from a point ahead on the driven one and joined to it, the truck
// standing there until it comes; too near for that, from where it stands. On the frame the trailer
// becomes coupled the cells inside couple_box are left out and output as forget_cells for the memory to drop.
// States (status "state"): idle, ready (waiting for the start request), wait_choice, skip_check,
// planning, executing, replanning, uncoupling, wait_delivery, wait_lane, done, failed, aborted, cancelled,
// at_marker.
// A plan failing (time, no path), the maneuver failing, the driver intervening (the maneuver's abort)
// and the cancel request end the task; when the maneuver was driving the session sends the empty
// trajectory (cancel) and the maneuver stops and sets the parking brake. The reason stays in the
// status. A start request in a final state starts the same task again when its conditions hold; the
// task's conditions gone (the job, the yard) bring the session back to idle.
//
// Obstacles for a plan: the yard file's (outside the outlines, obstacle polygons, A5 trailers on Load
// spots: assume_load_trailers) plus the traffic GT (docs/34): every parked_vehicle / parked_trailer and
// any other entry slower than traffic_standing_mps (0.3 m/s), within traffic_radius_m (150 m) of the
// truck, as boxes grown by traffic_margin_m (0.3 m). Left out: what overlaps the trailer to couple
// (and couple_keep_free_ahead_m, 1 m, before its nose: the way to the kingpin) or the rig itself.
// The lanes at the entrances are free bands (yard_map.hpp), so a start on the road at a lane's end or a
// goal on a lane outside the outline can be planned.
#include "control/maneuver.hpp"
#include "control/rig_model.hpp"
#include "control/trajectory.hpp"
#include "planning/yard_guard.hpp"
#include "planning/yard_library.hpp"
#include "planning/yard_map.hpp"
#include "planning/yard_planner.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace planning {

inline constexpr std::uint32_t kYardSelectedNone=0xFFFFFFFFu;
inline constexpr double kYardNaN=std::numeric_limits<double>::quiet_NaN();

enum class YardTask : std::uint8_t {None=0,Couple=1,Exit=2,Park=3,FreePark=4};
enum class YardPlanKind : std::uint8_t {Couple=0,Exit=1,Park=2,Marker=3,FreePark=4};
enum class YardSessionState : std::uint8_t {Idle,Ready,WaitChoice,SkipCheck,Planning,Executing,Replanning,Uncoupling,WaitDelivery,WaitLane,Done,Failed,Aborted,Cancelled,AtMarker};

inline const char* to_string(YardTask t) {
    switch(t) {case YardTask::None: return "none";case YardTask::Couple: return "couple";case YardTask::Exit: return "exit";case YardTask::Park: return "park";
               case YardTask::FreePark: return "free_park";}
    return "?";
}
inline const char* to_string(YardPlanKind k) {
    switch(k) {case YardPlanKind::Couple: return "couple";case YardPlanKind::Exit: return "exit";case YardPlanKind::Park: return "park";case YardPlanKind::Marker: return "marker";
               case YardPlanKind::FreePark: return "free_park";}
    return "?";
}
inline const char* to_string(YardSessionState s) {
    switch(s) {
    case YardSessionState::Idle: return "idle";case YardSessionState::Ready: return "ready";case YardSessionState::WaitChoice: return "wait_choice";
    case YardSessionState::SkipCheck: return "skip_check";case YardSessionState::Planning: return "planning";case YardSessionState::Executing: return "executing";
    case YardSessionState::Replanning: return "replanning";case YardSessionState::Uncoupling: return "uncoupling";
    case YardSessionState::WaitDelivery: return "wait_delivery";case YardSessionState::WaitLane: return "wait_lane";
    case YardSessionState::Done: return "done";case YardSessionState::Failed: return "failed";case YardSessionState::Aborted: return "aborted";
    case YardSessionState::Cancelled: return "cancelled";case YardSessionState::AtMarker: return "at_marker";
    }
    return "?";
}
inline const char* selected_name(std::uint32_t s) {
    switch(s) {case 0: return "easy";case 1: return "medium";case 2: return "hard";case 3: return "rigid";case kYardSelectedNone: return "none";}
    return "unknown";
}
// JobTarget's runtime values (core 0.71.0, ets2_msgs 0.10.0) by their message constants' names.
inline constexpr std::uint32_t kYardUnknown=0xFFFFFFFFu;
inline constexpr std::uint32_t kActivationAutoparkOffer=13,kActivationJobDelivery=14;
inline constexpr std::uint8_t kMarkerUnknown=0,kMarkerWhite=1,kMarkerGreen=2,kMarkerOther=3;
inline constexpr std::uint32_t kCouplingNone=0,kCouplingUncoupling=1,kCouplingUncoupleRequested=2,kCouplingCoupledLegsDown=3,kCouplingCoupling=4,kCouplingCoupled=5;
inline const char* activation_name(std::uint32_t a) {
    switch(a) {case 13: return "autopark_offer";case 14: return "job_delivery";case 19: return "load";case 20: return "unload";case 23: return "autoload_offer";
               case kYardUnknown: return "unknown";}
    return "unnamed";
}
inline const char* marker_name(std::uint8_t m) {
    switch(m) {case kMarkerWhite: return "white";case kMarkerGreen: return "green";case kMarkerOther: return "other";}
    return "unknown";
}
inline const char* coupling_name(std::uint32_t c) {
    switch(c) {case 0: return "none";case 1: return "uncoupling";case 2: return "uncouple_requested";case 3: return "coupled_legs_down";case 4: return "coupling";
               case 5: return "coupled";}
    return "unknown";
}

// ---- Inputs (one frame).
struct YardJobSpot {bool valid=false;double x=kYardNaN,y=kYardNaN,yaw=kYardNaN;};
// ets2_msgs/JobTarget, as the session reads it.
struct YardJobTarget {
    bool available=false,economy=false,job=false;
    std::string source_company_id,target_company_id;
    std::array<YardJobSpot,4> spots{};          // easy, medium, hard, rigid
    YardJobSpot source_spot;
    std::uint32_t selected=kYardSelectedNone;
    bool company_trailer=true;                  // the job provides the trailer (else the player's own)
    bool trailer_present=false,trailer_coupled=false;
    double trailer_x=kYardNaN,trailer_y=kYardNaN,trailer_yaw=kYardNaN;      // the trailer object's origin and nose yaw
    double park_ref_x=kYardNaN,park_ref_y=kYardNaN,park_ref_yaw=kYardNaN;   // the game's parking check point
    // Runtime values (core 0.71.0; meanings from static analysis, not seen in the game yet: inputs, the
    // header's fallbacks when a group's *_read is false).
    bool hud_read=false;std::uint32_t hud_activation=kYardUnknown;
    bool marker_read=false;std::uint8_t parking_marker=kMarkerUnknown;
    bool coupling_read=false;std::uint32_t coupling_state=kYardUnknown;double legs_fraction=kYardNaN;bool attach_disabled=false,detach_disabled=false;
    bool job_flags_read=false,auto_park_used=false,auto_park_not_placed=false;std::uint32_t delivered_spot=0;
};
// One /ets2/game/events entry (game_events.hpp's JSON).
struct YardGameEvent {std::string id;std::optional<bool> auto_park_used;};
YardGameEvent parse_game_event(const std::string& text);
// One ets2_msgs/TrafficState entry (docs/34): centre, yaw, size, speed, kind.
struct YardTrafficBox {std::uint64_t id=0;double x=0,y=0,yaw=0,length_m=0,width_m=0,speed_mps=0;std::string kind;};
struct YardRoute {std::vector<std::string> lane_ids;std::vector<YardXy> polyline;};

// The trailer's kingpin in the world: its SDK placement (TrailerStatus position, its yaw) and its SDK
// hook.position (TrailerConfiguration hook_position_m: the trailer's frame, x forward, y left).
inline std::array<double,2> trailer_kingpin(double x,double y,double yaw,double hook_x,double hook_y) {
    const double c=std::cos(yaw),s=std::sin(yaw);
    return {x+hook_x*c-hook_y*s,y+hook_x*s+hook_y*c};
}

struct YardSessionInput {
    double t_s=0;                               // monotonic s
    YardJobTarget job;
    std::vector<YardGameEvent> events;          // the game events since the previous frame
    double x_m=0,y_m=0,yaw_rad=0,speed_mps=0;   // base_link, world; speed signed
    double hitch_rad=kYardNaN;                  // tractor - trailer yaw while coupled
    std::vector<double> trailer_yaws;           // every trailer's nose yaw (TrailerState); empty: parking_reference_yaw
    double steer_applied=0;
    std::optional<bool> coupled;                // SDK trailer.0.connected; none: JobTarget.trailer_coupled
    double kingpin_x_m=kYardNaN,kingpin_y_m=kYardNaN;  // the job trailer's kingpin (trailer_kingpin); NaN: trailer origin + kingpin_ahead_m
    bool on_lane=false;                         // LCC's lane_fit settled on a lane here
    bool arrived=false;                         // the autopilot ended destination_arrived (this job's company)
    bool start=false,cancel=false;              // the requests, true on the frame they come
    std::string cancel_why;                     // the cancel's reason for the status ("" : cancelled by request)
    YardRoute route;
    std::vector<YardTrafficBox> traffic;
    std::vector<YardXy> lidar_cells;            // LiDAR obstacle cell centres
    double lidar_cell_m=.25;
    control::ManeuverReport maneuver;           // the maneuver's last report
    control::FollowingHitches following_hitches{};
    std::optional<control::RigPose> park_point;
    bool chain_ready=true;
};

struct YardSessionSettings {
    bool auto_start_parking=true,exit_after_couple=true;
    double skip_window_s=4,skip_before_s=.5,trailer_jump_m=3,trailer_jump_age_s=2;
    double standing_mps=standstill::yard_session,moved_on_mps=standstill::yard_departure;
    double kingpin_ahead_m=control::kBoxTrailerKingpinAheadOfOriginM;   // trailer origin to kingpin
    double exit_distance_m=20,exit_min_m=15,exit_max_m=30,exit_fallback_m=18;
    double exit_tol_long_m=3,exit_tol_lat_m=.6,exit_tol_yaw_rad=.08,exit_lane_wait_s=3,route_near_m=3;
    double in_spot_m=1.2,in_spot_rad=10*std::numbers::pi/180;          // the game's check (status in_spot)
    double park_target_m=.5,park_target_rad=3*std::numbers::pi/180;    // the park plan's end tolerances
    double park_accept_m=.9,park_accept_rad=7*std::numbers::pi/180;    // drop the trailer within these
    int park_retries=1;double deliver_wait_s=30;
    double traffic_margin_m=.3,traffic_standing_mps=standstill::yard_traffic,traffic_radius_m=150;
    double couple_keep_free_ahead_m=1.0,couple_keep_free_side_m=.3;
    bool assume_load_trailers=true;
    double same_spot_m=.05,same_spot_rad=.5*std::numbers::pi/180;
    // Delivery by the runtime values (S48, the header): the marker's colour after the park settles for
    // marker_settle_s; a drop finished (coupling none) with the job still running deliver_grace_s later:
    // only dropped.
    double marker_settle_s=1.0,deliver_grace_s=5;
    // The drive to the company's marker (S48, the header).
    bool marker_drive=true,press_enter_at_marker=false;
    double marker_inside_m=.5;                  // the drive's goal: the marker on the box's middle; its end: at least half this inside
    double marker_wait_s=2;                     // standing at the marker: activation 14 within this, else the human
    double marker_time_limit_s=8;               // per goal candidate
    double marker_road_m=10;                    // a yard road within this of the marker gives a goal direction
    // Pre-plans (S48, the header).
    bool preplan=true;double preplan_standing_s=1.5,preplan_wait_s=25;   // wait: the chosen spot's running pre-plan at most
    double preplan_reuse_m=.3,preplan_reuse_rad=3*std::numbers::pi/180,preplan_reuse_hitch_rad=4*std::numbers::pi/180,preplan_guides_m=3;
    // The free park (the header).
    bool free_park=true;double free_park_difficulty_m=25;int free_park_candidates=3,free_park_min_cells=2;
    // The way still to drive (watch_path): stand stop_gap_m before a contact; the next plan starts as far
    // ahead as the truck gets in plan_ahead_s; stuck without a plan for blocked_wait_s: the driver's.
    double stop_gap_m=1.0,plan_ahead_s=3,replan_every_s=2,blocked_wait_s=30;
    double crossing_s=3;                        // moving traffic crossing the way within this
    YardGridSettings grid;YardWorldSettings world;YardPlannerSettings planner;
};

// ---- The plan request and the worker.
struct YardPlanCandidate {
    YardGoal goal;
    YardSpot world_target;                      // build_yard_world's target (the cleared box; coupling: the trailer's rear end)
    bool clear_target=true;
    bool on_route=false;
    std::string label;                          // "spot 1 medium", "lane L (entrance 0)", "entrance 0 axis", "kingpin", "marker ..."
    std::string lane;
    double tol_long_m=kYardNaN,tol_lat_m=kYardNaN,tol_yaw_rad=kYardNaN;   // finite: replaces the planner's
    std::uint32_t selected=kYardSelectedNone;   // park: the job spot (0-3) it is
    std::shared_ptr<const YardPlanner> prepared;   // a pre-plan's planner (world and guides): plan() only
};
struct YardPlanRequest {
    std::uint64_t plan_id=0;
    YardPlanKind kind=YardPlanKind::Park;
    bool replan=false;
    YardStart start;
    std::shared_ptr<const YardMap> map;
    std::vector<YardPlanCandidate> candidates;
    YardWorldExtras extras;
    control::RigModel model;
    YardGridSettings grid;YardWorldSettings world;YardPlannerSettings planner;
    bool preplan=false;                         // keep every candidate's result and planner (YardPlanResult::each)
    bool first_ok=false;                        // the first candidate planned wins (in their order), not the shortest
};
// One candidate's outcome in a pre-plan.
struct YardCandidateResult {
    std::uint32_t selected=kYardSelectedNone;std::string label;
    bool ok=false;std::string why;YardPlan plan;double ms=0;
    std::shared_ptr<const YardPlanner> prepared;
};
struct YardPlanResult {
    std::uint64_t plan_id=0;
    bool ok=false;
    std::string why;
    int chosen=-1;std::string label;
    YardPlan plan;                              // the chosen plan (its trajectory carries plan_id)
    double ms=0;                                // wall time of the whole request (grid, worlds, guides, searches)
    std::vector<std::string> notes;             // per candidate tried
    std::vector<YardCandidateResult> each;      // preplan: every candidate
};

namespace yard_session_detail {
inline double point_on(const std::vector<YardXy>& pts,double s,double& yaw) {
    // Returns the clamped arc length; fills yaw with the direction over +-2 m around it.
    double total=0;std::vector<double> cum{0};
    for(std::size_t k=1;k<pts.size();++k) {total+=std::hypot(pts[k][0]-pts[k-1][0],pts[k][1]-pts[k-1][1]);cum.push_back(total);}
    s=std::clamp(s,0.0,total);
    const auto at=[&](double q) {
        q=std::clamp(q,0.0,total);
        std::size_t k=1;while(k+1<pts.size() && cum[k]<q) ++k;
        const double l=cum[k]-cum[k-1],f=l>0?(q-cum[k-1])/l:0;
        return YardXy{pts[k-1][0]+f*(pts[k][0]-pts[k-1][0]),pts[k-1][1]+f*(pts[k][1]-pts[k-1][1])};
    };
    const auto a=at(s-2),b=at(s+2);
    yaw=std::atan2(b[1]-a[1],b[0]-a[0]);
    return s;
}
inline YardXy point_at(const std::vector<YardXy>& pts,double s) {
    double total=0;
    for(std::size_t k=1;k<pts.size();++k) {
        const double l=std::hypot(pts[k][0]-pts[k-1][0],pts[k][1]-pts[k-1][1]);
        if(total+l>=s || k+1==pts.size()) {const double f=l>0?std::clamp((s-total)/l,0.0,1.0):0;return {pts[k-1][0]+f*(pts[k][0]-pts[k-1][0]),pts[k-1][1]+f*(pts[k][1]-pts[k-1][1])};}
        total+=l;
    }
    return pts.empty()?YardXy{0,0}:pts.front();
}
inline double polyline_length(const std::vector<YardXy>& pts) {
    double t=0;for(std::size_t k=1;k<pts.size();++k) t+=std::hypot(pts[k][0]-pts[k-1][0],pts[k][1]-pts[k-1][1]);return t;
}
inline double distance_to(const std::vector<YardXy>& line,double x,double y) {
    double best=std::numeric_limits<double>::infinity();
    if(line.size()==1) return std::hypot(x-line[0][0],y-line[0][1]);
    for(std::size_t k=0;k+1<line.size();++k) {
        const double dx=line[k+1][0]-line[k][0],dy=line[k+1][1]-line[k][1],l2=dx*dx+dy*dy;
        const double t=l2>0?std::clamp(((x-line[k][0])*dx+(y-line[k][1])*dy)/l2,0.0,1.0):0.0;
        best=std::min(best,std::hypot(x-line[k][0]-t*dx,y-line[k][1]-t*dy));
    }
    return best;
}
} // namespace yard_session_detail


// The worker (blocking: up to time_limit_s per candidate). Plans the on-route candidates first; among
// the successful ones of the first group that has any, the shortest. A candidate with a prepared planner
// (a pre-plan's) skips the world and the guides. Exit plans carry the source yard_exit (C5, S48). A
// pre-plan (r.preplan) plans every candidate and keeps each result with its planner (each).
YardPlanResult run_yard_plan(const YardPlanRequest& r);

// ---- The session.
struct YardSessionOutput {
    YardTask task=YardTask::None;
    YardSessionState state=YardSessionState::Idle;
    std::string reason;
    std::optional<YardPlanRequest> plan;        // run run_yard_plan(), then on_plan()
    std::optional<YardPlanRequest> preplan;     // a pre-plan: run_yard_plan() on a thread too, then on_plan()
    std::optional<control::Trajectory> trajectory;   // for the maneuver (C5): a plan to drive, or empty points = cancel
    bool take_over=false;                       // the trajectory begins on the driven one: Maneuver::take_over()
    std::uint64_t driven_plan=0;std::optional<std::size_t> stop_point;   // Maneuver::stop_at() every frame
    bool autopilot_ready=false;                 // exit done on a lane: the autopilot may start
    bool refused=false;                         // the start request asked for a path just found not to exist (reason)
    bool in_spot=false;                         // park: the game's check holds (in_spot_m, in_spot_rad)
    bool uncouple=false;                        // drop the trailer: call Maneuver::uncouple() this frame
    bool press_activate=false;                  // press activate (Enter) once this frame (press_enter_at_marker)
    bool marker_drive=false;                    // the start request would drive to the company's marker now
    // The trailer just coupled (couple_box): remove the LiDAR memory's cells whose centre is inside it.
    std::vector<YardBox> forget_cells;
    nlohmann::json status;
    std::vector<std::string> log;
};

class YardSession {
public:
    YardSession(const YardLibrary* library,const control::RigModel& model,const YardSessionSettings& settings={})
        :lib_(library),m_(model),s_(settings) {}

    // A finished plan; a pre-plan's result goes to the pre-plan store (and is the pending plan when the
    // session waits for it: the spot chosen while its pre-plan ran).
    void on_plan(YardPlanResult result);
    // drive_speed's autopilot takes the truck (S43): a task that waited or ended is dropped (a pending plan's
    // result is ignored when it comes); the job tracking stays. Nothing while a plan is driven (executing,
    // replanning, uncoupling): cancel that first. The next update() looks for a task again.
    void to_idle(const std::string& why);
    // The rig model of the next plans (the tractor's tag axle); a change drops the pre-plans made with the other.
    void set_model(const control::RigModel& m) {if(m==m_) return;m_=m;clear_preplans();}
    const control::RigModel& model() const {return m_;}
    YardTask task() const {return task_;}
    YardSessionState state() const {return state_;}
    const std::string& reason() const {return reason_;}

    YardSessionOutput update(const YardSessionInput& in);

private:
    // ---- What happened since the last frame.
    void observe(const YardSessionInput& in);

    // ---- Conditions (the header's rules).
    bool standing(const YardSessionInput& in) const {return std::abs(in.speed_mps)<s_.standing_mps;}
    bool coupled(const YardSessionInput& in) const {return in.coupled?*in.coupled:in.job.trailer_coupled;}
    YardFind dest_yard(const YardSessionInput& in) const;
    YardFind source_yard(const YardSessionInput& in) const;
    struct Want {YardTask task=YardTask::None;YardFind yard;std::string why;};
    Want want(const YardSessionInput& in) const;

    void enter(YardSessionState s,const std::string& why={});
    void begin_task(const Want& w,const YardSessionInput& in);

    void step(const YardSessionInput& in,YardSessionOutput& out);

    // The start request in Ready: plan the task.
    void start(const YardSessionInput& in,YardSessionOutput& out);

    // The skip (S48): the job's auto_park_used (job flags) first; the job gone, the trailer moving at once and
    // job.delivered with auto.park.used as before (also when the job flags are unread).
    const char* skip_cue(const YardSessionInput& in) const;
    // The delivery's end (S48): job.delivered (the SDK event) or the job gone; delivered_spot written (job
    // flags) as a help. nullopt while none since the plan.
    std::optional<std::string> delivered(const YardSessionInput& in) const;

    // ---- The company's marker (S48).
    // The marker in the tractor's frame: ahead of base_link, left of it.
    std::optional<std::array<double,2>> marker_local(const YardSessionInput& in) const;
    // Inside the tractor's box (the model's front_m, rear_m, half_width_m: the game's check is the model's bbox),
    // margin inside it.
    bool marker_inside(const YardSessionInput& in,double margin=0) const {
        const auto p=marker_local(in);
        return p && (*p)[0]>=-m_.rear_m+margin && (*p)[0]<=m_.front_m-margin && std::abs((*p)[1])<=m_.half_width_m-margin;
    }
    bool can_drive_to_marker(const YardSessionInput& in) const;
    std::string marker_refusal(const YardSessionInput& in) const;
    void at_marker(const YardSessionInput& in,YardSessionOutput& out);

    // ---- Pre-plans (S48): the job's valid spots planned before the choice, one at a time (easy first) on a
    // worker thread, from where the choice is expected (the marker drive's end, else where the truck stands).
    // The chosen spot: its pre-plan driven at once when the truck stands within preplan_reuse_* of that start;
    // still running: the session waits for it; else its world and guides reused within preplan_guides_m.
    struct PrePlan {bool have=false,ok=false;YardStart start;YardPlan plan;std::string why,label;std::shared_ptr<const YardPlanner> prepared;double t=0,ms=0;std::vector<YardBox> vehicles;};
    void clear_preplans() {preplans_={};preplan_id_=0;preplan_sel_=kYardSelectedNone;preplan_queue_.clear();preplan_start_.reset();unfinished_id_=0;}
    // Nothing planned ahead any more; what was found out stays for the same yard and spots.
    void stop_preplans() {preplan_queue_.clear();preplan_start_.reset();}
    void preplans_for(const Want& w,const YardSessionInput& in);
    static double angle_diff(double a,double b) {return std::abs(std::remainder(a-b,2*std::numbers::pi));}
    YardStart start_of(const YardSessionInput& in) const {
        return {in.x_m,in.y_m,in.yaw_rad,std::isfinite(in.hitch_rad)?in.hitch_rad:0.0,in.steer_applied*m_.front_per_unit,in.following_hitches};
    }
    bool near_start(const YardStart& a,const YardStart& b) const;
    void maybe_preplan(const YardSessionInput& in,YardSessionOutput& out);
    void queue_preplans(const YardSessionInput& in,const YardStart& from,const std::string& why);
    void next_preplan(const YardSessionInput& in,YardSessionOutput& out);
    void store_preplan(YardPlanResult r);
    // A park plan's result, also one that comes after a cancel, kept for the next request from the same place.
    void keep_result(const YardPlanResult& r);
    static bool same_vehicles(const std::vector<YardBox>& a,const std::vector<YardBox>& b);
    // Which of the job's spots have a path from here: "easy 128 m; medium calculating; hard no path found".
    std::string spots_text(const YardSessionInput& in) const;

    // ---- Plans.
    control::RigState rig_state(const YardSessionInput& in) const {
        return control::state_from_base(in.x_m,in.y_m,in.yaw_rad,std::isfinite(in.hitch_rad)?in.hitch_rad:0.0,m_,in.following_hitches);
    }
    void rig_keep_free(const control::RigState& st,bool trailer,YardWorldExtras& x) const;
    std::array<double,3> kingpin(const YardSessionInput& in) const;
    // The job trailer's box at its kingpin with the couple plan's margins (none: its pose unknown).
    std::optional<YardBox> couple_box(const YardSessionInput& in) const;
    // The couple box on the frame the trailer becomes coupled, else none.
    std::optional<YardBox> just_coupled(const YardSessionInput& in);
    std::optional<YardBox> traffic_box(const YardSessionInput& in,const YardTrafficBox& b) const;   // the header's rule; none: not an obstacle
    void obstacles(const YardSessionInput& in,bool trailer,YardWorldExtras& x) const;   // the rig's own place, traffic, LiDAR cells
    bool with_trailer(const YardSessionInput& in,YardPlanKind kind) const {return kind==YardPlanKind::FreePark?coupled(in):kind!=YardPlanKind::Couple;}

    // Executing: what stands on the way still to drive; the truck stops before it and a new plan is made
    // from a point ahead on the driven one (from where it stands when that is too near).
    void drive(control::Trajectory t,double cell_m);
    void watch_path(const YardSessionInput& in,YardSessionOutput& out);
    void plan_around(const YardSessionInput& in,YardSessionOutput& out,std::optional<std::size_t> at);
    void take_detour(const YardPlanResult& r,const YardSessionInput& in,YardSessionOutput& out);

    void request(const YardSessionInput& in,YardSessionOutput& out,YardPlanKind kind,bool replan);

    std::string couple_candidate(const YardSessionInput& in,YardPlanRequest& r);

    // The C6 spot of a job spot by the pairing rule (nullptr: none).
    const YardSpot* c6_spot(const YardJobSpot& js) const;
    // A job spot as a park candidate (the C6 spot, else the job's own values).
    bool spot_candidate(const YardSessionInput& in,std::uint32_t sel,YardPlanCandidate& c,bool say);
    std::string park_candidate(const YardSessionInput& in,YardPlanRequest& r,std::optional<YardPlanResult>& ready,bool& wait,bool& refused);

    std::string exit_candidates(const YardSessionInput& in,YardPlanRequest& r);

    // The free park (the header): the ranked free spots as candidates; the rig coupled or not.
    std::string free_park_candidates(const YardSessionInput& in,YardPlanRequest& r);
    // The check point (coupled) or the tractor's rear end to the free spot: distance and yaw error.
    std::optional<std::array<double,2>> free_spot_error(const YardSessionInput& in) const;

    // The drive over the company's marker (S48): the rig straight, the marker on the tractor box's middle
    // (base_link (front_m - rear_m) / 2 behind it), headings: toward the marker from the truck, the truck's,
    // and along the nearest yard road within marker_road_m (its sense nearer the first). The planner's goal is
    // the trailer's check point behind that (as the exit's lanes); the trajectory has no goal check (C5 goal
    // None): at its end the session checks the marker marker_inside_m inside the tractor's box itself.
    std::string marker_candidates(const YardSessionInput& in,YardPlanRequest& r);

    void take_result(const YardPlanResult& r,const YardSessionInput& in,YardSessionOutput& out);
    void take_free_spot(const YardPlanResult& r);   // free park: the spot of the chosen candidate

    void track_maneuver(const YardSessionInput& in,YardSessionOutput& out);

    void maneuver_done(const YardSessionInput& in,YardSessionOutput& out);

    void cancel(const YardSessionInput& in,YardSessionOutput& out,YardSessionState to,const std::string& why);

    // Park: the check point's distance and the largest trailer yaw error to the chosen spot (signed).
    std::optional<std::array<double,2>> spot_error(const YardSessionInput& in) const;

    nlohmann::json status(const YardSessionInput& in) const;

    static std::string fmt(double v) {char b[32];std::snprintf(b,sizeof b,"%.1f",v);return b;}

    const YardLibrary* lib_;control::RigModel m_;YardSessionSettings s_;
    YardTask task_=YardTask::None;YardSessionState state_=YardSessionState::Idle;std::string reason_;double t_=0,since_=0;
    YardFind yard_find_;std::shared_ptr<const YardMap> yard_;std::string yard_file_;
    // Job tracking.
    std::uint32_t prev_selected_=kYardSelectedNone;bool prev_job_=false;std::array<double,2> prev_trailer_{kYardNaN,kYardNaN};double prev_trailer_t_=-1e18;
    double job_gone_t_=-1e18,trailer_jump_t_=-1e18,delivered_t_=-1e18,job_cancelled_t_=-1e18;bool delivered_auto_=false;
    double auto_park_t_=-1e18,delivered_spot_t_=-1e18;bool prev_auto_park_=false;std::uint32_t prev_delivered_spot_=0;
    std::uint32_t prev_activation_=kYardUnknown,prev_coupling_=kYardUnknown;std::uint8_t prev_marker_=kMarkerUnknown;
    std::optional<bool> prev_coupled_;
    double choice_t_=-1;int reparks_=0;
    // Plans.
    std::uint64_t plan_id_=0,pending_id_=0,active_plan_id_=0;YardPlanKind plan_kind_=YardPlanKind::Park;double plan_t_=-1e18;
    std::optional<YardPlanResult> result_;YardPlanRequest last_request_;int last_chosen_=-1;
    // The marker, the pre-plans, the delivery.
    struct Detour {std::uint64_t plan_id=0;std::optional<std::size_t> at;std::size_t hold=0;};
    control::Trajectory driven_;std::optional<YardSweep> sweep_;YardPlanCandidate driven_goal_;
    std::optional<Detour> detour_;double detour_t_=-1e18,stuck_since_=-1;bool path_blocked_=false;std::string detour_why_;
    nlohmann::json path_info_;
    int marker_tries_=0;bool pressed_enter_=false;
    std::array<PrePlan,4> preplans_{};std::uint64_t preplan_id_=0;std::uint32_t preplan_sel_=kYardSelectedNone;std::vector<std::uint32_t> preplan_queue_;
    std::optional<YardStart> preplan_start_;YardPlanRequest preplan_req_;std::uint64_t unfinished_id_=0;std::string spots_said_;
    std::string preplans_yard_;std::array<YardJobSpot,4> preplans_spots_{};
    double done_since_=-1;std::uint64_t done_plan_=0;bool only_dropped_=false;double only_dropped_t_=-1e18;std::string drop_where_;
    std::optional<YardSpot> free_spot_;std::vector<std::string> free_skipped_;
    int job_end_yard_=-1;                       // the yard where the job ended, until the truck is elsewhere
    // Status.
    bool autopilot_ready_=false,in_spot_=false;double in_spot_since_=-1;
    nlohmann::json target_,plan_info_,exec_,judged_,at_marker_info_;
    std::vector<std::string> log_;
};

} // namespace planning
