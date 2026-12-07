#pragma once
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
// from; still running from there: the park waits for it (preplan_wait_s 25 s, then plans itself); else
// its world and guides reused within preplan_guides_m (3 m).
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

enum class YardTask : std::uint8_t {None=0,Couple=1,Exit=2,Park=3};
enum class YardPlanKind : std::uint8_t {Couple=0,Exit=1,Park=2,Marker=3};
enum class YardSessionState : std::uint8_t {Idle,Ready,WaitChoice,SkipCheck,Planning,Executing,Replanning,Uncoupling,WaitDelivery,WaitLane,Done,Failed,Aborted,Cancelled,AtMarker};

inline const char* to_string(YardTask t) {
    switch(t) {case YardTask::None: return "none";case YardTask::Couple: return "couple";case YardTask::Exit: return "exit";case YardTask::Park: return "park";}
    return "?";
}
inline const char* to_string(YardPlanKind k) {
    switch(k) {case YardPlanKind::Couple: return "couple";case YardPlanKind::Exit: return "exit";case YardPlanKind::Park: return "park";case YardPlanKind::Marker: return "marker";}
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
inline YardGameEvent parse_game_event(const std::string& text) {
    YardGameEvent e;
    try {
        const auto j=nlohmann::json::parse(text);
        e.id=j.value("id","");
        if(const auto a=j.find("attributes");a!=j.end() && a->is_object()) {
            if(const auto u=a->find("auto.park.used");u!=a->end() && u->is_boolean()) e.auto_park_used=u->get<bool>();
        }
    } catch(const std::exception&) {}
    return e;
}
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
    control::ManeuverReport maneuver;           // the maneuver's last report
};

struct YardSessionSettings {
    bool auto_start_parking=true,exit_after_couple=true;
    double skip_window_s=4,skip_before_s=.5,trailer_jump_m=3,trailer_jump_age_s=2;
    double standing_mps=.1,moved_on_mps=1.0;
    double kingpin_ahead_m=5.066;               // trailer origin to kingpin (research/job_target: box trailer hook 5.066 m)
    double exit_distance_m=20,exit_min_m=15,exit_max_m=30,exit_fallback_m=18;
    double exit_tol_long_m=3,exit_tol_lat_m=.6,exit_tol_yaw_rad=.08,exit_lane_wait_s=3,route_near_m=3;
    double in_spot_m=1.2,in_spot_rad=10*std::numbers::pi/180;          // the game's check (status in_spot)
    double park_target_m=.5,park_target_rad=3*std::numbers::pi/180;    // the park plan's end tolerances
    double park_accept_m=.9,park_accept_rad=7*std::numbers::pi/180;    // drop the trailer within these
    int park_retries=1;double deliver_wait_s=30;
    double traffic_margin_m=.3,traffic_standing_mps=.3,traffic_radius_m=150;
    double couple_keep_free_ahead_m=1.0;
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
inline YardPlanResult run_yard_plan(const YardPlanRequest& r) {
    const auto t0=std::chrono::steady_clock::now();
    YardPlanResult res;res.plan_id=r.plan_id;
    const auto elapsed=[&] {return std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();};
    if(!r.map) {res.why="no yard file";res.ms=elapsed();return res;}
    if(r.candidates.empty()) {res.why="no goal";res.ms=elapsed();return res;}
    const bool all_prepared=std::all_of(r.candidates.begin(),r.candidates.end(),[](const YardPlanCandidate& c) {return c.prepared!=nullptr;});
    YardGrid grid;
    if(!all_prepared) {
        grid=build_yard_grid(*r.map,r.grid);
        if(grid.nx<=0 || grid.ny<=0) {res.why="the yard has no outline";res.ms=elapsed();return res;}
    }
    const bool trailer=r.kind!=YardPlanKind::Couple;
    for(const bool route_pass:{true,false}) {
        double best=std::numeric_limits<double>::infinity();
        for(std::size_t k=0;k<r.candidates.size();++k) {
            const auto& c=r.candidates[k];
            const bool first_group=std::any_of(r.candidates.begin(),r.candidates.end(),[](const YardPlanCandidate& q) {return q.on_route;});
            if(route_pass?!c.on_route:(first_group && c.on_route)) continue;
            const auto tc=std::chrono::steady_clock::now();
            std::shared_ptr<const YardPlanner> planner=c.prepared;
            double guides_ms=0;
            if(!planner) {
                auto ws=r.world;ws.clear_target=c.clear_target;
                auto world=std::make_shared<YardWorld>(build_yard_world(grid,*r.map,c.world_target,!trailer,r.model.trailer_rear_m,ws,r.extras));
                auto fresh=std::make_shared<YardPlanner>(r.model,r.planner);
                fresh->prepare(world,c.goal);
                guides_ms=fresh->prepare_ms();
                planner=fresh;
            }
            auto p=planner->plan(r.start,r.replan,r.plan_id);
            if(p.ok && r.kind==YardPlanKind::Exit) p.trajectory.source=control::TrajectorySource::YardExit;
            if(p.ok && r.kind==YardPlanKind::Marker) p.trajectory.goal_kind=control::TrajectoryGoal::None;   // the session checks the marker itself
            if(p.ok) {
                if(std::isfinite(c.tol_long_m)) p.trajectory.tol_long_m=c.tol_long_m;
                if(std::isfinite(c.tol_lat_m)) p.trajectory.tol_lat_m=c.tol_lat_m;
                if(std::isfinite(c.tol_yaw_rad)) p.trajectory.tol_yaw_rad=c.tol_yaw_rad;
            }
            char note[300];
            std::snprintf(note,sizeof note,"%s: %s, %.0f ms (%s), %.1f m, %d change(s) of direction%s",c.label.c_str(),p.ok?"ok":p.why.c_str(),p.ms,
                          c.prepared?"guides from the pre-plan":("guides "+std::to_string(int(std::lround(guides_ms)))+" ms").c_str(),p.length_m,p.cusps,p.stage==3?", two stages":"");
            res.notes.push_back(note);
            if(r.preplan) {
                YardCandidateResult e;e.selected=c.selected;e.label=c.label;e.ok=p.ok;e.why=p.why;e.plan=p;e.prepared=planner;
                e.ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-tc).count();
                res.each.push_back(std::move(e));
            }
            if(p.ok && p.length_m<best) {
                best=p.length_m;
                res.plan=std::move(p);res.chosen=int(k);res.label=c.label;res.ok=true;
            } else if(!p.ok && res.why.empty()) res.why=p.why;
        }
        if(res.ok && !r.preplan) break;
    }
    if(res.ok) res.why.clear();
    else if(res.why.empty()) res.why="no plan";
    res.ms=elapsed();
    return res;
}

// ---- The session.
struct YardSessionOutput {
    YardTask task=YardTask::None;
    YardSessionState state=YardSessionState::Idle;
    std::string reason;
    std::optional<YardPlanRequest> plan;        // run run_yard_plan(), then on_plan()
    std::optional<YardPlanRequest> preplan;     // a pre-plan: run_yard_plan() on a thread too, then on_plan()
    std::optional<control::Trajectory> trajectory;   // for the maneuver (C5): a plan to drive, or empty points = cancel
    bool autopilot_ready=false;                 // exit done on a lane: the autopilot may start
    bool in_spot=false;                         // park: the game's check holds (in_spot_m, in_spot_rad)
    bool uncouple=false;                        // drop the trailer: call Maneuver::uncouple() this frame
    bool press_activate=false;                  // press activate (Enter) once this frame (press_enter_at_marker)
    bool marker_drive=false;                    // the start request would drive to the company's marker now
    nlohmann::json status;
    std::vector<std::string> log;
};

class YardSession {
public:
    YardSession(const YardLibrary* library,const control::RigModel& model,const YardSessionSettings& settings={})
        :lib_(library),m_(model),s_(settings) {}

    // A finished plan; a pre-plan's result goes to the pre-plan store (and is the pending plan when the
    // session waits for it: the spot chosen while its pre-plan ran).
    void on_plan(YardPlanResult result) {
        if(result.plan_id!=0 && result.plan_id==preplan_id_) {
            if(result.plan_id==pending_id_) result_=result;
            store_preplan(std::move(result));
            return;
        }
        result_=std::move(result);
    }
    // drive_speed's autopilot takes the truck (S43): a task that waited or ended is dropped (a pending plan's
    // result is ignored when it comes); the job tracking stays. Nothing while a plan is driven (executing,
    // replanning, uncoupling): cancel that first. The next update() looks for a task again.
    void to_idle(const std::string& why) {
        if(state_==YardSessionState::Executing || state_==YardSessionState::Replanning || state_==YardSessionState::Uncoupling) return;
        if(state_!=YardSessionState::Idle) enter(YardSessionState::Idle,why);
        task_=YardTask::None;pending_id_=0;autopilot_ready_=false;in_spot_=false;in_spot_since_=-1;clear_preplans();
    }
    YardTask task() const {return task_;}
    YardSessionState state() const {return state_;}
    const std::string& reason() const {return reason_;}

    YardSessionOutput update(const YardSessionInput& in) {
        YardSessionOutput out;
        t_=in.t_s;
        observe(in);
        if(result_) {auto r=std::move(*result_);result_.reset();take_result(r,in,out);}
        track_maneuver(in,out);
        if(in.cancel) cancel(in,out,YardSessionState::Cancelled,in.cancel_why.empty()?std::string("cancelled by request"):in.cancel_why);
        step(in,out);
        maybe_preplan(in,out);
        prev_selected_=in.job.selected;prev_job_=in.job.available && in.job.job;
        out.task=task_;out.state=state_;out.reason=reason_;out.autopilot_ready=autopilot_ready_;out.in_spot=in_spot_;
        out.marker_drive=can_drive_to_marker(in);
        out.status=status(in);
        for(auto& l:log_) out.log.push_back(std::move(l));
        log_.clear();
        return out;
    }

private:
    // ---- What happened since the last frame.
    void observe(const YardSessionInput& in) {
        const bool job=in.job.available && in.job.job;
        if(prev_job_ && !job) job_gone_t_=t_;
        for(const auto& e:in.events) {
            if(e.id=="job.delivered") {delivered_t_=t_;delivered_auto_=e.auto_park_used.value_or(false);log_.push_back(std::string("Yard: job.delivered (auto.park.used ")+(e.auto_park_used?(*e.auto_park_used?"true":"false"):"unknown")+")");}
            else if(e.id=="job.cancelled") {job_cancelled_t_=t_;log_.push_back("Yard: job.cancelled");}
        }
        if(std::isfinite(in.job.trailer_x) && std::isfinite(in.job.trailer_y)) {
            // A reading older than trailer_jump_age_s (the pose was unknown meanwhile) is no comparison.
            if(std::isfinite(prev_trailer_[0]) && t_-prev_trailer_t_<=s_.trailer_jump_age_s &&
               std::hypot(in.job.trailer_x-prev_trailer_[0],in.job.trailer_y-prev_trailer_[1])>s_.trailer_jump_m) {
                trailer_jump_t_=t_;
                if(task_!=YardTask::None)
                    log_.push_back("Yard: the trailer moved "+fmt(std::hypot(in.job.trailer_x-prev_trailer_[0],in.job.trailer_y-prev_trailer_[1]))+" m in one reading");
            }
            prev_trailer_={in.job.trailer_x,in.job.trailer_y};prev_trailer_t_=t_;
        }
        // The runtime values (S48): the job's auto_park_used going true, delivered_spot written, and the
        // changes of the values the judgments use (drive.log tells why without the recording).
        const auto& j=in.job;
        if(j.job_flags_read && job) {
            if(j.auto_park_used && !prev_auto_park_) {auto_park_t_=t_;log_.push_back("Yard: the job's auto_park_used is set (the game's automatic parking)");}
            if(j.delivered_spot!=0 && j.delivered_spot!=prev_delivered_spot_) {delivered_spot_t_=t_;log_.push_back("Yard: the job's delivered_spot is "+std::to_string(j.delivered_spot));}
            prev_auto_park_=j.auto_park_used;prev_delivered_spot_=j.delivered_spot;
        } else if(!job) {prev_auto_park_=false;prev_delivered_spot_=0;}
        const std::uint32_t act=j.hud_read?j.hud_activation:kYardUnknown;
        if(act!=prev_activation_) {
            if(task_==YardTask::Park) log_.push_back(std::string("Yard: HUD activation ")+(j.hud_read?std::to_string(act)+" ("+activation_name(act)+")":"unknown"));
            prev_activation_=act;
        }
        const std::uint8_t mk=j.marker_read?j.parking_marker:kMarkerUnknown;
        if(mk!=prev_marker_ && task_==YardTask::Park) log_.push_back(std::string("Yard: the parking marker is ")+marker_name(mk));
        prev_marker_=mk;
        const std::uint32_t cs=j.coupling_read?j.coupling_state:kYardUnknown;
        if(cs!=prev_coupling_ && task_!=YardTask::None) log_.push_back(std::string("Yard: coupling state ")+coupling_name(cs));
        prev_coupling_=cs;
    }

    // ---- Conditions (the header's rules).
    bool standing(const YardSessionInput& in) const {return std::abs(in.speed_mps)<s_.standing_mps;}
    bool coupled(const YardSessionInput& in) const {return in.coupled?*in.coupled:in.job.trailer_coupled;}
    YardFind dest_yard(const YardSessionInput& in) const {
        std::vector<YardPose> poses;
        for(const auto& s:in.job.spots) if(s.valid) poses.push_back({s.x,s.y,s.yaw});
        if(poses.empty()) return {-1,-1,"the job has no drop spot"};
        return lib_->find_by_spots(poses,in.job.target_company_id);
    }
    YardFind source_yard(const YardSessionInput& in) const {
        if(in.job.source_spot.valid) {
            auto f=lib_->find_by_spot({in.job.source_spot.x,in.job.source_spot.y,in.job.source_spot.yaw},in.job.source_company_id);
            if(f.found()) return f;
        }
        if(std::isfinite(in.job.trailer_x)) return lib_->find_by_position(in.job.trailer_x,in.job.trailer_y);
        return {-1,-1,"the trailer's pose is unknown"};
    }
    struct Want {YardTask task=YardTask::None;YardFind yard;std::string why;};
    Want want(const YardSessionInput& in) const {
        Want w;
        if(!lib_ || lib_->yards().empty()) {w.why="no yard library";return w;}
        const auto here=lib_->find_by_position(in.x_m,in.y_m);
        const bool job=in.job.available && in.job.job;
        const bool cpl=coupled(in);
        if(job && cpl) {
            const auto dest=dest_yard(in);
            if(dest.found() && (in.arrived || (standing(in) && here.yard==dest.yard))) {w.task=YardTask::Park;w.yard=dest;return w;}
        }
        if(job && !cpl && in.job.trailer_present && std::isfinite(in.job.trailer_x) && std::isfinite(in.job.trailer_yaw)) {
            const auto src=source_yard(in);
            if(src.found() && here.found() && here.yard==src.yard) {w.task=YardTask::Couple;w.yard=src;return w;}
            w.why=src.found()?"the truck is not in the trailer's yard":"the trailer's yard: "+src.why;
        }
        if(cpl && !in.on_lane && here.found()) {w.task=YardTask::Exit;w.yard=here;return w;}
        if(w.why.empty()) w.why=!here.found()?here.why:cpl?(in.on_lane?"on a lane":"nothing to do"):(job?"nothing to do":"no job");
        return w;
    }

    void enter(YardSessionState s,const std::string& why={}) {
        if(s!=state_) log_.push_back(std::string("Yard ")+to_string(task_)+": "+to_string(state_)+" -> "+to_string(s)+(why.empty()?"":" ("+why+")"));
        state_=s;since_=t_;reason_=why;
    }
    void begin_task(const Want& w,const YardSessionInput& in) {
        task_=w.task;yard_find_=w.yard;
        std::string error;
        yard_=lib_->map(w.yard.yard,&error);
        yard_file_=lib_->yards()[std::size_t(w.yard.yard)].file;
        autopilot_ready_=false;in_spot_=false;in_spot_since_=-1;reparks_=0;target_={};plan_info_={};judged_={};only_dropped_=false;
        clear_preplans();marker_tries_=0;at_marker_info_={};
        if(!yard_) {enter(YardSessionState::Failed,"yard file: "+error);return;}
        if(task_==YardTask::Park) {
            choice_t_=-1;
            if(in.job.selected!=kYardSelectedNone) choice_t_=t_;   // chosen already (a preset difficulty)
            enter(choice_t_>=0?YardSessionState::SkipCheck:YardSessionState::WaitChoice);
        } else enter(YardSessionState::Ready);
    }

    void step(const YardSessionInput& in,YardSessionOutput& out) {
        switch(state_) {
        case YardSessionState::Idle: {
            const auto w=want(in);
            if(w.task!=YardTask::None) {begin_task(w,in);if(state_==YardSessionState::Ready && in.start) start(in,out);}
            else {task_=YardTask::None;reason_=w.why;}
            break;
        }
        case YardSessionState::Ready: {
            const auto w=want(in);
            if(w.task!=task_) {enter(YardSessionState::Idle,"the "+std::string(to_string(task_))+" conditions are gone");task_=YardTask::None;break;}
            if(in.start) start(in,out);
            break;
        }
        case YardSessionState::WaitChoice: {
            const bool job=in.job.available && in.job.job;
            if(!job) {enter(YardSessionState::Idle,"the job is gone");task_=YardTask::None;break;}
            // NONE -> 0-3 (the player pressed Enter at the company's marker and chose).
            if(in.job.selected!=kYardSelectedNone) {
                choice_t_=t_;
                enter(YardSessionState::SkipCheck,std::string("chose ")+selected_name(in.job.selected)+
                      (in.job.hud_read?" (HUD activation "+std::to_string(in.job.hud_activation)+" before)":""));
                break;
            }
            // The start request: drive over the company's marker (S48).
            if(in.start) {
                if(can_drive_to_marker(in)) {request(in,out,YardPlanKind::Marker,false);break;}
                reason_=marker_refusal(in);
            }
            break;
        }
        case YardSessionState::AtMarker:
            at_marker(in,out);
            break;
        case YardSessionState::SkipCheck: {
            const char* cue=skip_cue(in);
            if(cue) {judged_["skip"]={{"skipped",true},{"by",cue},{"t",t_}};enter(YardSessionState::Done,std::string("skipped (")+cue+")");break;}
            if(delivered_t_>=choice_t_-s_.skip_before_s && !delivered_auto_) {enter(YardSessionState::Done,"delivered");break;}
            if(t_-choice_t_<s_.skip_window_s) break;
            judged_["skip"]={{"skipped",false},{"by",in.job.job_flags_read?"auto_park_used false (job flags) and no other cue":"no cue (job flags unread: the job, the trailer's pose, job.delivered)"},{"t",t_}};
            if(s_.auto_start_parking) request(in,out,YardPlanKind::Park,false);
            else enter(YardSessionState::Ready,"waiting for the start request");
            break;
        }
        case YardSessionState::Planning:case YardSessionState::Replanning:
            // Waiting for the chosen spot's pre-plan longer than preplan_wait_s (its result lost): plan here.
            if(state_==YardSessionState::Planning && pending_id_!=0 && pending_id_==preplan_id_ && t_-since_>s_.preplan_wait_s) {
                log_.push_back("Yard park: no pre-plan result within "+fmt(s_.preplan_wait_s)+" s: planning the spot now");
                preplan_id_=0;preplan_sel_=kYardSelectedNone;pending_id_=0;
                request(in,out,YardPlanKind::Park,false);
            }
            break;
        case YardSessionState::Executing:
            if(task_==YardTask::Park && plan_kind_==YardPlanKind::Park) {
                if(delivered_t_>=plan_t_ && !delivered_auto_) {cancel(in,out,YardSessionState::Done,"delivered");break;}
                if(job_gone_t_>=plan_t_) {cancel(in,out,YardSessionState::Done,"the job is gone");break;}
            }
            if(task_==YardTask::Couple && (job_gone_t_>=plan_t_ || job_cancelled_t_>=plan_t_)) cancel(in,out,YardSessionState::Cancelled,"the job is gone");
            break;
        case YardSessionState::Uncoupling:case YardSessionState::WaitDelivery: {
            if(const auto d=delivered(in)) {judged_["delivery"]={{"delivered",true},{"by",*d},{"t",t_}};enter(YardSessionState::Done,*d);break;}
            // The drop finished by the game's own coupling state with the job still running (S48): only dropped.
            if(state_==YardSessionState::WaitDelivery && in.job.coupling_read && in.job.coupling_state==kCouplingNone && !coupled(in) && t_-since_>s_.deliver_grace_s) {
                only_dropped_=true;only_dropped_t_=t_;
                judged_["delivery"]={{"delivered",false},{"by","coupling state none (the drop ended) and the job still runs "+fmt(s_.deliver_grace_s)+" s later"},{"t",t_}};
                enter(YardSessionState::Failed,"the trailer is down but the job still runs: only dropped, not delivered (parking marker "+
                      std::string(marker_name(in.job.marker_read?in.job.parking_marker:kMarkerUnknown))+drop_where_+")");
                break;
            }
            if(t_-since_>s_.deliver_wait_s)
                enter(YardSessionState::Failed,state_==YardSessionState::Uncoupling?"the trailer was not dropped within "+fmt(s_.deliver_wait_s)+" s":
                                                                               "dropped in the spot, not delivered within "+fmt(s_.deliver_wait_s)+" s");
            break;
        }
        case YardSessionState::WaitLane:
            if(in.on_lane) {autopilot_ready_=true;enter(YardSessionState::Done,"on the lane: the autopilot may start");break;}
            if(t_-since_>s_.exit_lane_wait_s) enter(YardSessionState::Failed,"not on a lane after the exit");
            break;
        case YardSessionState::Done:case YardSessionState::Failed:case YardSessionState::Aborted:case YardSessionState::Cancelled: {
            if(state_==YardSessionState::Done && task_==YardTask::Exit) {
                if(std::abs(in.speed_mps)>s_.moved_on_mps || !lib_->find_by_position(in.x_m,in.y_m).found()) {autopilot_ready_=false;enter(YardSessionState::Idle,"left the yard");task_=YardTask::None;}
                break;
            }
            // Only dropped: failed, but delivered after all within deliver_wait_s (a late delivery): done. The
            // session stays failed that long (not the couple task the dropped trailer offers).
            if(state_==YardSessionState::Failed && only_dropped_ && task_==YardTask::Park) {
                if(const auto d=delivered(in)) {
                    only_dropped_=false;judged_["delivery"]={{"delivered",true},{"by",*d+" (late)"},{"t",t_}};
                    enter(YardSessionState::Done,*d+", "+fmt(t_-only_dropped_t_)+" s after the only-dropped verdict");break;
                }
                if(t_-only_dropped_t_<=s_.deliver_wait_s && !in.start) break;
                only_dropped_=false;
            }
            const auto w=want(in);
            if(w.task==YardTask::None || w.task!=task_) {
                // Done parking: the job ends; done coupling without the exit: the exit task next.
                if(state_!=YardSessionState::Done || w.task!=YardTask::Park) {enter(YardSessionState::Idle,w.task==YardTask::None?w.why:"a new task");task_=YardTask::None;autopilot_ready_=false;}
                break;
            }
            if(in.start) {
                log_.push_back(std::string("Yard ")+to_string(task_)+": started again");
                reparks_=0;
                if(task_==YardTask::Park) {
                    if(in.job.selected==kYardSelectedNone) enter(YardSessionState::WaitChoice);
                    else request(in,out,YardPlanKind::Park,false);
                } else start(in,out);
            }
            break;
        }
        }
        // Parking status.
        if(task_==YardTask::Park) {
            in_spot_=false;
            const auto e=spot_error(in);
            if(e) in_spot_=(*e)[0]<=s_.in_spot_m && std::abs((*e)[1])<=s_.in_spot_rad;
            if(in_spot_ && in_spot_since_<0) in_spot_since_=t_;
            if(!in_spot_) in_spot_since_=-1;
        }
    }

    // The start request in Ready: plan the task.
    void start(const YardSessionInput& in,YardSessionOutput& out) {
        if(!standing(in)) {reason_="stop the truck first";return;}
        switch(task_) {
        case YardTask::Couple: request(in,out,YardPlanKind::Couple,false);break;
        case YardTask::Exit: request(in,out,YardPlanKind::Exit,false);break;
        case YardTask::Park: request(in,out,YardPlanKind::Park,false);break;
        case YardTask::None: break;
        }
    }

    // The skip (S48): the job's auto_park_used (job flags) first; the job gone, the trailer moving at once and
    // job.delivered with auto.park.used as before (also when the job flags are unread).
    const char* skip_cue(const YardSessionInput& in) const {
        const double from=choice_t_-s_.skip_before_s;
        if(in.job.job_flags_read && in.job.auto_park_used) return "auto_park_used (job flags)";
        if(auto_park_t_>=from) return "auto_park_used (job flags)";
        if(job_gone_t_>=from) return "the job is gone";
        if(trailer_jump_t_>=from) return "the trailer moved at once";
        if(delivered_t_>=from && delivered_auto_) return "auto.park.used";
        return nullptr;
    }
    // The delivery's end (S48): job.delivered (the SDK event) or the job gone; delivered_spot written (job
    // flags) as a help. nullopt while none since the plan.
    std::optional<std::string> delivered(const YardSessionInput& in) const {
        const std::string spot=in.job.job_flags_read && in.job.delivered_spot!=0?", delivered_spot "+std::to_string(in.job.delivered_spot):"";
        if(delivered_t_>=plan_t_) return std::string(delivered_auto_?"delivered (job.delivered, auto.park.used)":"delivered (job.delivered)")+spot;
        if(job_gone_t_>=plan_t_ || !(in.job.available && in.job.job)) return "the job is gone"+spot;
        if(delivered_spot_t_>=plan_t_) return "delivered (delivered_spot "+std::to_string(in.job.delivered_spot)+", no job.delivered yet)";
        return std::nullopt;
    }

    // ---- The company's marker (S48).
    // The marker in the tractor's frame: ahead of base_link, left of it.
    std::optional<std::array<double,2>> marker_local(const YardSessionInput& in) const {
        if(!yard_ || !yard_->marker.valid) return std::nullopt;
        const double dx=yard_->marker.x-in.x_m,dy=yard_->marker.y-in.y_m,c=std::cos(in.yaw_rad),sn=std::sin(in.yaw_rad);
        return std::array<double,2>{dx*c+dy*sn,-dx*sn+dy*c};
    }
    // Inside the tractor's box (the model's front_m, rear_m, half_width_m: the game's check is the model's bbox),
    // margin inside it.
    bool marker_inside(const YardSessionInput& in,double margin=0) const {
        const auto p=marker_local(in);
        return p && (*p)[0]>=-m_.rear_m+margin && (*p)[0]<=m_.front_m-margin && std::abs((*p)[1])<=m_.half_width_m-margin;
    }
    bool can_drive_to_marker(const YardSessionInput& in) const {
        return s_.marker_drive && task_==YardTask::Park && state_==YardSessionState::WaitChoice && yard_ && yard_->marker.valid &&
               coupled(in) && !marker_inside(in) && in.job.selected==kYardSelectedNone;
    }
    std::string marker_refusal(const YardSessionInput& in) const {
        if(!s_.marker_drive) return "the drive to the marker is off: drive over the company's marker, Enter, choose a difficulty";
        if(!yard_ || !yard_->marker.valid) return "the yard file has no marker: drive over the company's marker, Enter, choose a difficulty";
        if(marker_inside(in)) return std::string("the company's marker is under the tractor")+(in.job.hud_read?" (HUD activation "+std::to_string(in.job.hud_activation)+")":"")+": press Enter, choose a difficulty";
        if(!coupled(in)) return "not coupled";
        return "choose the parking spot first: Enter on the company's marker under the tractor, then a difficulty";
    }
    void at_marker(const YardSessionInput& in,YardSessionOutput& out) {
        const bool job=in.job.available && in.job.job;
        if(!job) {enter(YardSessionState::Idle,"the job is gone");task_=YardTask::None;return;}
        if(in.job.selected!=kYardSelectedNone) {choice_t_=t_;enter(YardSessionState::SkipCheck,std::string("chose ")+selected_name(in.job.selected));return;}
        const auto p=marker_local(in);
        const std::string where=p?"marker "+fmt((*p)[0])+" m ahead of base_link, "+fmt((*p)[1])+" m left ("+std::string(marker_inside(in)?"inside":"outside")+
                                   " the tractor's box), source "+yard_->marker.source:"no marker";
        at_marker_info_={{"t",t_},{"ahead_m",p?nlohmann::json((*p)[0]):nlohmann::json(nullptr)},{"left_m",p?nlohmann::json((*p)[1]):nlohmann::json(nullptr)},
                         {"inside",marker_inside(in)},{"source",yard_ && yard_->marker.valid?yard_->marker.source:""},
                         {"activation",in.job.hud_read?nlohmann::json(in.job.hud_activation):nlohmann::json(nullptr)}};
        if(!in.job.hud_read) {
            judged_["marker"]={{"by","HUD unread: the human looks"},{"t",t_}};
            enter(YardSessionState::WaitChoice,"at the company's marker ("+where+"); the HUD activation is unread: press Enter, choose a difficulty");
            return;
        }
        if(in.job.hud_activation==kActivationJobDelivery) {
            judged_["marker"]={{"by","HUD activation 14"},{"t",t_}};
            if(s_.press_enter_at_marker && standing(in) && !pressed_enter_) {
                out.press_activate=true;pressed_enter_=true;
                log_.push_back("Yard: pressing Enter at the marker (HUD activation 14, standing; "+where+")");
                enter(YardSessionState::WaitChoice,"Enter pressed at the marker (activation 14): choose a difficulty");
            } else enter(YardSessionState::WaitChoice,"at the company's marker, HUD activation 14: press Enter, choose a difficulty ("+where+")");
            return;
        }
        if(t_-since_<s_.marker_wait_s) return;
        judged_["marker"]={{"by","HUD activation "+std::to_string(in.job.hud_activation)+", not 14, "+fmt(s_.marker_wait_s)+" s after stopping"},{"t",t_}};
        const std::string why="at the computed marker but the HUD activation is "+std::to_string(in.job.hud_activation)+" ("+activation_name(in.job.hud_activation)+
                              "), not 14 ("+where+")"+(yard_ && yard_->marker.source=="company_point"?"; the marker is the company point (no comp_off locator): it may not be where the game's is":"")+
                              ": drive over the company's marker yourself, Enter, choose a difficulty";
        log_.push_back("Yard park: "+why);
        enter(YardSessionState::WaitChoice,why);
    }

    // ---- Pre-plans (S48): the job's valid spots planned before the choice, one at a time (easy first) on a
    // worker thread, from where the choice is expected (the marker drive's end, else where the truck stands).
    // The chosen spot: its pre-plan driven at once when the truck stands within preplan_reuse_* of that start;
    // still running: the session waits for it; else its world and guides reused within preplan_guides_m.
    struct PrePlan {bool have=false,ok=false;YardStart start;YardPlan plan;std::string why,label;std::shared_ptr<const YardPlanner> prepared;double t=0,ms=0;};
    void clear_preplans() {preplans_={};preplan_id_=0;preplan_sel_=kYardSelectedNone;preplan_queue_.clear();preplan_start_.reset();}
    static double angle_diff(double a,double b) {return std::abs(std::remainder(a-b,2*std::numbers::pi));}
    YardStart start_of(const YardSessionInput& in) const {
        return {in.x_m,in.y_m,in.yaw_rad,std::isfinite(in.hitch_rad)?in.hitch_rad:0.0,in.steer_applied*m_.front_per_unit};
    }
    bool near_start(const YardStart& a,const YardStart& b) const {
        return std::hypot(a.x_m-b.x_m,a.y_m-b.y_m)<=s_.preplan_reuse_m && angle_diff(a.yaw_rad,b.yaw_rad)<=s_.preplan_reuse_rad &&
               angle_diff(a.hitch_rad,b.hitch_rad)<=s_.preplan_reuse_hitch_rad;
    }
    void maybe_preplan(const YardSessionInput& in,YardSessionOutput& out) {
        if(!s_.preplan || task_!=YardTask::Park || !yard_ || preplan_id_!=0 || !coupled(in)) return;
        const bool before_choice=state_==YardSessionState::WaitChoice || state_==YardSessionState::AtMarker ||
                                 (state_==YardSessionState::Executing && plan_kind_==YardPlanKind::Marker);
        if(!before_choice || in.job.selected!=kYardSelectedNone) {preplan_queue_.clear();return;}
        if(!preplan_queue_.empty()) {next_preplan(in,out);return;}
        if(state_==YardSessionState::Executing || !standing(in) || t_-since_<s_.preplan_standing_s) return;
        const auto here=start_of(in);
        if(preplan_start_ && near_start(here,*preplan_start_)) return;   // planned from here already
        queue_preplans(in,here,"standing here");
        next_preplan(in,out);
    }
    void queue_preplans(const YardSessionInput& in,const YardStart& from,const std::string& why) {
        preplan_queue_.clear();
        for(std::uint32_t sel=0;sel<4;++sel) if(in.job.spots[sel].valid) preplan_queue_.push_back(sel);
        preplan_start_=from;
        if(!preplan_queue_.empty()) log_.push_back("Yard park: pre-planning "+std::to_string(preplan_queue_.size())+" spot(s) one at a time ("+why+")");
    }
    void next_preplan(const YardSessionInput& in,YardSessionOutput& out) {
        if(preplan_id_!=0 || preplan_queue_.empty() || !preplan_start_) return;
        const auto sel=preplan_queue_.front();preplan_queue_.erase(preplan_queue_.begin());
        const auto from=*preplan_start_;
        YardPlanRequest r;
        r.plan_id=++plan_id_;r.kind=YardPlanKind::Park;r.replan=false;r.map=yard_;r.model=m_;r.preplan=true;
        r.grid=s_.grid;r.world=s_.world;r.world.job_trailers_on_load_spots=s_.assume_load_trailers;r.planner=s_.planner;
        r.start=from;
        traffic_boxes(in,r.extras);
        {   // the rig at the start (rig_keep_free at that pose)
            const auto st=control::state_from_base(from.x_m,from.y_m,from.yaw_rad,from.hitch_rad,m_);
            r.extras.keep_free.push_back({from.x_m,from.y_m,from.yaw_rad,m_.front_m,m_.rear_m,m_.half_width_m});
            const auto k=control::kingpin_pose(st,m_);
            r.extras.keep_free.push_back({k.x,k.y,k.yaw,m_.trailer_front_m,m_.trailer_rear_m,m_.trailer_half_width_m});
        }
        YardPlanCandidate c;
        if(!spot_candidate(in,sel,c,false)) return;
        r.candidates.push_back(c);
        preplan_id_=r.plan_id;preplan_sel_=sel;preplan_req_=r;
        out.preplan=std::move(r);
    }
    void store_preplan(YardPlanResult r) {
        preplan_id_=0;
        for(auto& e:r.each) {
            if(e.selected>3) continue;
            auto& p=preplans_[e.selected];
            p.have=true;p.ok=e.ok;p.why=e.why;p.label=e.label;p.plan=std::move(e.plan);p.prepared=e.prepared;p.t=t_;p.ms=e.ms;
            p.start=preplan_req_.start;
            log_.push_back("Yard park: pre-plan "+std::to_string(r.plan_id)+" ("+e.label+"): "+(e.ok?"ok, "+fmt(p.plan.length_m)+" m, "+std::to_string(p.plan.cusps)+
                           " change(s) of direction":e.why)+", "+fmt(e.ms/1000)+" s");
        }
        preplan_sel_=kYardSelectedNone;
    }

    // ---- Plans.
    control::RigState rig_state(const YardSessionInput& in) const {
        return control::state_from_base(in.x_m,in.y_m,in.yaw_rad,std::isfinite(in.hitch_rad)?in.hitch_rad:0.0,m_);
    }
    void rig_keep_free(const YardSessionInput& in,bool trailer,YardWorldExtras& x) const {
        x.keep_free.push_back({in.x_m,in.y_m,in.yaw_rad,m_.front_m,m_.rear_m,m_.half_width_m});
        if(trailer) {
            const auto k=control::kingpin_pose(rig_state(in),m_);
            x.keep_free.push_back({k.x,k.y,k.yaw,m_.trailer_front_m,m_.trailer_rear_m,m_.trailer_half_width_m});
        }
    }
    std::array<double,3> kingpin(const YardSessionInput& in) const {
        const double yaw=in.job.trailer_yaw;
        if(std::isfinite(in.kingpin_x_m) && std::isfinite(in.kingpin_y_m)) return {in.kingpin_x_m,in.kingpin_y_m,yaw};
        return {in.job.trailer_x+s_.kingpin_ahead_m*std::cos(yaw),in.job.trailer_y+s_.kingpin_ahead_m*std::sin(yaw),yaw};
    }
    void traffic_boxes(const YardSessionInput& in,YardWorldExtras& x) const {
        for(const auto& b:in.traffic) {
            if(std::hypot(b.x-in.x_m,b.y-in.y_m)>s_.traffic_radius_m) continue;
            const bool parked=b.kind=="parked_vehicle" || b.kind=="parked_trailer";
            if(!parked && !(std::abs(b.speed_mps)<=s_.traffic_standing_mps)) continue;
            if(!(b.length_m>0) || !(b.width_m>0)) continue;
            x.blocked.push_back({b.x,b.y,b.yaw,b.length_m/2+s_.traffic_margin_m,b.length_m/2+s_.traffic_margin_m,b.width_m/2+s_.traffic_margin_m});
        }
    }

    void request(const YardSessionInput& in,YardSessionOutput& out,YardPlanKind kind,bool replan) {
        YardPlanRequest r;
        if(replan) {
            r=last_request_;
            if(last_chosen_>=0 && std::size_t(last_chosen_)<r.candidates.size()) r.candidates={r.candidates[std::size_t(last_chosen_)]};
            for(auto& c:r.candidates) c.prepared.reset();   // the pre-plan's world had the rig elsewhere
            r.extras={};r.preplan=false;
        }
        r.plan_id=++plan_id_;r.kind=kind;r.replan=replan;r.map=yard_;r.model=m_;
        r.grid=s_.grid;r.world=s_.world;r.world.job_trailers_on_load_spots=s_.assume_load_trailers;r.planner=s_.planner;
        if(kind==YardPlanKind::Marker) {r.planner.time_limit_s=std::min(r.planner.time_limit_s,s_.marker_time_limit_s);r.planner.fine_time_s=std::min(r.planner.fine_time_s,r.planner.time_limit_s);}
        const bool trailer=kind!=YardPlanKind::Couple;
        r.start={in.x_m,in.y_m,in.yaw_rad,trailer?(std::isfinite(in.hitch_rad)?in.hitch_rad:0.0):0.0,in.steer_applied*m_.front_per_unit};
        if(trailer && !std::isfinite(in.hitch_rad)) log_.push_back("Yard: no hitch angle; planning from a straight rig");
        traffic_boxes(in,r.extras);
        if(trailer) rig_keep_free(in,true,r.extras);
        else r.extras.keep_free.push_back({in.x_m,in.y_m,in.yaw_rad,m_.front_m,m_.rear_m,m_.half_width_m});
        std::optional<YardPlanResult> ready;bool wait_preplan=false;
        if(!replan) {
            r.candidates.clear();
            std::string why;
            switch(kind) {
            case YardPlanKind::Couple: why=couple_candidate(in,r);break;
            case YardPlanKind::Park: why=park_candidate(in,r,ready,wait_preplan);break;
            case YardPlanKind::Exit: why=exit_candidates(in,r);break;
            case YardPlanKind::Marker: why=marker_candidates(in,r);break;
            }
            if(!why.empty()) {
                if(kind==YardPlanKind::Marker) {enter(YardSessionState::WaitChoice,"cannot drive to the marker: "+why);return;}
                enter(YardSessionState::Failed,why);return;
            }
        } else if(kind==YardPlanKind::Couple) {
            const auto k=kingpin(in);
            r.extras.keep_free.push_back({k[0],k[1],k[2],m_.trailer_front_m+s_.couple_keep_free_ahead_m,m_.trailer_rear_m,m_.trailer_half_width_m+.3});
        }
        if(wait_preplan) {   // the chosen spot's pre-plan runs from where the truck stands: its result is the plan
            plan_kind_=kind;pending_id_=preplan_id_;plan_t_=t_;last_request_=preplan_req_;
            plan_info_={{"id",preplan_id_},{"kind",to_string(kind)},{"replan",false},{"ok",nullptr},{"ms",nullptr},{"why",""},{"candidates",1},{"from_preplan","running"}};
            enter(YardSessionState::Planning,"waiting for the pre-plan of "+r.candidates.front().label);
            return;
        }
        plan_kind_=kind;pending_id_=r.plan_id;plan_t_=t_;
        plan_info_={{"id",r.plan_id},{"kind",to_string(kind)},{"replan",replan},{"ok",nullptr},{"ms",nullptr},{"why",""},{"candidates",int(r.candidates.size())}};
        last_request_=r;
        enter(replan?YardSessionState::Replanning:YardSessionState::Planning,std::string("planning ")+to_string(kind)+(replan?" again":""));
        if(ready) {   // the pre-plan's trajectory (the truck stands where it was planned from)
            ready->plan_id=r.plan_id;ready->plan.trajectory.plan_id=r.plan_id;
            plan_info_["from_preplan"]=true;
            result_=std::move(*ready);
            return;
        }
        if(kind==YardPlanKind::Park && !r.candidates.empty() && r.candidates.front().prepared) plan_info_["guides_from_preplan"]=true;
        out.plan=std::move(r);
    }

    std::string couple_candidate(const YardSessionInput& in,YardPlanRequest& r) {
        if(!std::isfinite(in.job.trailer_x) || !std::isfinite(in.job.trailer_yaw)) return "the trailer's pose is unknown";
        const auto k=kingpin(in);
        const double ux=std::cos(k[2]),uy=std::sin(k[2]);
        YardPlanCandidate c;
        c.goal={YardMode::Couple,k[0],k[1],k[2]};
        c.world_target.depot=YardDepot::Load;c.world_target.x=k[0]-m_.trailer_rear_m*ux;c.world_target.y=k[1]-m_.trailer_rear_m*uy;c.world_target.yaw=k[2];
        c.label="kingpin";
        r.candidates.push_back(c);
        // The trailer to couple (and the way to its kingpin) is no obstacle of its own.
        r.extras.keep_free.push_back({k[0],k[1],k[2],m_.trailer_front_m+s_.couple_keep_free_ahead_m,m_.trailer_rear_m,m_.trailer_half_width_m+.3});
        target_={{"kind","kingpin"},{"x",k[0]},{"y",k[1]},{"yaw",k[2]},{"label","the job's trailer"}};
        return {};
    }

    // The C6 spot of a job spot by the pairing rule (nullptr: none).
    const YardSpot* c6_spot(const YardJobSpot& js) const {
        for(const auto& sp:yard_->spots)
            if(std::hypot(sp.x-js.x,sp.y-js.y)<=s_.same_spot_m && std::abs(std::remainder(sp.yaw-js.yaw,2*std::numbers::pi))<=s_.same_spot_rad) return &sp;
        return nullptr;
    }
    // A job spot as a park candidate (the C6 spot, else the job's own values).
    bool spot_candidate(const YardSessionInput& in,std::uint32_t sel,YardPlanCandidate& c,bool say) {
        if(sel>3 || !in.job.spots[sel].valid) return false;
        const auto& js=in.job.spots[sel];
        c.goal={YardMode::Park,js.x,js.y,js.yaw};
        const YardSpot* match=c6_spot(js);
        if(match) c.world_target=*match;
        else {
            c.world_target.x=js.x;c.world_target.y=js.y;c.world_target.yaw=js.yaw;c.world_target.difficulty=selected_name(sel);
            if(say) log_.push_back("Yard: the chosen spot is not in the yard file; planning to the job's spot");
        }
        c.label=std::string("spot ")+(match?std::to_string(match->index):"?")+" "+selected_name(sel);
        c.tol_long_m=c.tol_lat_m=s_.park_target_m;c.tol_yaw_rad=s_.park_target_rad;
        c.selected=sel;
        return true;
    }
    std::string park_candidate(const YardSessionInput& in,YardPlanRequest& r,std::optional<YardPlanResult>& ready,bool& wait) {
        const auto sel=in.job.selected;
        if(sel>3) return "no spot chosen";
        const auto& js=in.job.spots[sel];
        if(!js.valid) return std::string("the chosen spot (")+selected_name(sel)+") is not valid";
        YardPlanCandidate c;
        spot_candidate(in,sel,c,true);
        const YardSpot* match=c6_spot(js);
        target_={{"kind","spot"},{"x",js.x},{"y",js.y},{"yaw",js.yaw},{"selected",selected_name(sel)},{"spot",match?nlohmann::json(match->index):nlohmann::json(nullptr)},
                 {"difficulty",match?match->difficulty:selected_name(sel)},{"label",c.label}};
        // The pre-plan of this spot (S48).
        preplan_queue_.clear();
        const auto& p=preplans_[sel];
        if(preplan_id_!=0 && preplan_sel_==sel && near_start(r.start,preplan_req_.start)) {
            wait=true;
            log_.push_back("Yard park: the pre-plan of "+c.label+" is running from where the truck stands: waiting for it");
        } else if(p.have) {
            const double d=std::hypot(r.start.x_m-p.start.x_m,r.start.y_m-p.start.y_m);
            const bool same=near_start(r.start,p.start);
            if(p.ok && same) {
                YardPlanResult res;res.ok=true;res.chosen=0;res.label=c.label;res.plan=p.plan;res.ms=0;
                res.notes.push_back(c.label+": the pre-plan of "+fmt(t_-p.t)+" s ago ("+fmt(p.ms)+" ms then), the truck "+fmt(d)+" m from its start");
                if(std::isfinite(c.tol_long_m)) res.plan.trajectory.tol_long_m=c.tol_long_m;
                if(std::isfinite(c.tol_lat_m)) res.plan.trajectory.tol_lat_m=c.tol_lat_m;
                if(std::isfinite(c.tol_yaw_rad)) res.plan.trajectory.tol_yaw_rad=c.tol_yaw_rad;
                ready=std::move(res);
                log_.push_back("Yard park: the pre-plan of "+c.label+" is used (the truck "+fmt(d)+" m from where it was planned)");
            } else if(p.prepared && d<=s_.preplan_guides_m) {
                c.prepared=p.prepared;
                log_.push_back("Yard park: planning "+c.label+" on the pre-plan's world and guides (the truck "+fmt(d)+" m from its start"+(p.ok?"":"; the pre-plan failed: "+p.why)+")");
            }
        }
        r.candidates.push_back(c);
        return {};
    }

    std::string exit_candidates(const YardSessionInput& in,YardPlanRequest& r) {
        using namespace yard_session_detail;
        const double back=m_.fifth_wheel_behind_base_m()+m_.park_ref_behind_kingpin_m;
        const auto add=[&](double bx,double by,double yaw,const std::string& label,const std::string& lane,bool on_route,double width) {
            YardPlanCandidate c;
            const double ux=std::cos(yaw),uy=std::sin(yaw);
            c.goal={YardMode::Park,bx-back*ux,by-back*uy,control::wrap_angle(yaw)};
            c.world_target.x=c.goal.x_m;c.world_target.y=c.goal.y_m;c.world_target.yaw=c.goal.yaw_rad;
            c.clear_target=false;c.on_route=on_route;c.label=label;c.lane=lane;
            c.tol_long_m=s_.exit_tol_long_m;c.tol_yaw_rad=s_.exit_tol_yaw_rad;
            c.tol_lat_m=std::max(.2,std::min(s_.exit_tol_lat_m,width/2-.5));
            r.candidates.push_back(c);
        };
        for(std::size_t e=0;e<yard_->entrances.size();++e) {
            for(const auto& l:yard_->entrances[e].lanes_out) {
                if(l.pts.size()<2) continue;
                const double len=polyline_length(l.pts);
                double yaw=0;
                const double s=point_on(l.pts,std::min(std::clamp(s_.exit_distance_m,s_.exit_min_m,s_.exit_max_m),len),yaw);   // a branch shorter than that: its end
                const auto p=point_at(l.pts,s);
                bool on_route=std::find(in.route.lane_ids.begin(),in.route.lane_ids.end(),l.lane)!=in.route.lane_ids.end();
                if(!on_route && in.route.polyline.size()>=1) on_route=distance_to(in.route.polyline,p[0],p[1])<=s_.route_near_m;
                add(p[0],p[1],yaw,"lane "+l.lane+" (entrance "+std::to_string(e)+")",l.lane,on_route,l.width_m);
            }
        }
        if(r.candidates.empty()) {
            for(std::size_t e=0;e<yard_->entrances.size();++e) {
                const auto& en=yard_->entrances[e];
                const double ux=std::cos(en.yaw_in),uy=std::sin(en.yaw_in);
                add(en.x-s_.exit_fallback_m*ux,en.y-s_.exit_fallback_m*uy,en.yaw_in+std::numbers::pi,"entrance "+std::to_string(e)+" axis (no lanes_out)","",false,3.5);
            }
            if(!r.candidates.empty()) log_.push_back("Yard: the yard file has no lanes_out; leaving along the entrance axis");
        }
        if(r.candidates.empty()) return "the yard has no entrance";
        std::size_t on_route=0;for(const auto& c:r.candidates) on_route+=c.on_route?1:0;
        target_={{"kind",r.candidates.front().lane.empty()?"entrance_axis":"lane"},{"candidates",r.candidates.size()},{"on_route",on_route}};
        return {};
    }

    // The drive over the company's marker (S48): the rig straight, the marker on the tractor box's middle
    // (base_link (front_m - rear_m) / 2 behind it), headings: toward the marker from the truck, the truck's,
    // and along the nearest yard road within marker_road_m (its sense nearer the first). The planner's goal is
    // the trailer's check point behind that (as the exit's lanes); the trajectory has no goal check (C5 goal
    // None): at its end the session checks the marker marker_inside_m inside the tractor's box itself.
    std::string marker_candidates(const YardSessionInput& in,YardPlanRequest& r) {
        if(!yard_ || !yard_->marker.valid) return "the yard file has no marker";
        const double mx=yard_->marker.x,my=yard_->marker.y;
        const double toward=std::atan2(my-in.y_m,mx-in.x_m);
        std::vector<std::pair<double,std::string>> yaws{{toward,"toward the marker"},{in.yaw_rad,"the truck's heading"}};
        double best=s_.marker_road_m,road=kYardNaN;
        for(const auto& line:yard_->yard_roads) for(std::size_t k=0;k+1<line.size();++k) {
            const double dx=line[k+1][0]-line[k][0],dy=line[k+1][1]-line[k][1],l2=dx*dx+dy*dy;
            if(!(l2>0)) continue;
            const double t=std::clamp(((mx-line[k][0])*dx+(my-line[k][1])*dy)/l2,0.0,1.0);
            const double d=std::hypot(mx-line[k][0]-t*dx,my-line[k][1]-t*dy);
            if(d<best) {best=d;road=std::atan2(dy,dx);}
        }
        if(std::isfinite(road)) {
            if(angle_diff(road,toward)>std::numbers::pi/2) road+=std::numbers::pi;
            yaws.push_back({road,"along the yard road"});
        }
        const double mid=(m_.front_m-m_.rear_m)/2,back=m_.fifth_wheel_behind_base_m()+m_.park_ref_behind_kingpin_m;
        for(std::size_t k=0;k<yaws.size();++k) {
            const double yaw=control::wrap_angle(yaws[k].first);
            bool same=false;
            for(std::size_t q=0;q<k;++q) if(angle_diff(yaw,yaws[q].first)<10*std::numbers::pi/180) same=true;
            if(same) continue;
            const double ux=std::cos(yaw),uy=std::sin(yaw);
            const double bx=mx-mid*ux,by=my-mid*uy;
            YardPlanCandidate c;
            c.goal={YardMode::Park,bx-back*ux,by-back*uy,yaw};
            c.world_target.x=c.goal.x_m;c.world_target.y=c.goal.y_m;c.world_target.yaw=yaw;
            c.clear_target=false;c.label="marker ("+yaws[k].second+")";
            r.candidates.push_back(c);
        }
        ++marker_tries_;pressed_enter_=false;
        target_={{"kind","marker"},{"x",mx},{"y",my},{"source",yard_->marker.source},{"candidates",r.candidates.size()}};
        return {};
    }

    void take_result(const YardPlanResult& r,const YardSessionInput& in,YardSessionOutput& out) {
        if(r.plan_id!=pending_id_ || pending_id_==0) {log_.push_back("Yard: plan "+std::to_string(r.plan_id)+" ignored (not the pending one)");return;}
        pending_id_=0;
        const bool replan=state_==YardSessionState::Replanning;
        plan_info_["ok"]=r.ok;plan_info_["ms"]=r.ms;plan_info_["why"]=r.why;plan_info_["label"]=r.label;plan_info_["notes"]=r.notes;
        plan_info_["stage"]=r.plan.stage;plan_info_["cusps"]=r.plan.cusps;plan_info_["length_m"]=r.plan.length_m;plan_info_["search_ms"]=r.plan.ms;
        if(!r.ok) {
            if(replan) out.trajectory=control::Trajectory{};   // the maneuver waits standing: stop it, parking brake
            if(plan_kind_==YardPlanKind::Marker) {
                enter(YardSessionState::WaitChoice,"no plan to the company's marker ("+r.why+(yard_ && yard_->marker.source=="company_point"?"; the marker is the company point":"")+
                      "): drive over it yourself, Enter, choose a difficulty");
                return;
            }
            enter(YardSessionState::Failed,std::string("plan ")+to_string(plan_kind_)+" failed: "+r.why);
            return;
        }
        last_chosen_=r.chosen;
        if(r.chosen>=0 && std::size_t(r.chosen)<last_request_.candidates.size() && (plan_kind_==YardPlanKind::Exit || plan_kind_==YardPlanKind::Marker)) {
            const auto& c=last_request_.candidates[std::size_t(r.chosen)];
            target_["label"]=c.label;target_["lane"]=c.lane;target_["on_route"]=c.on_route;
            if(plan_kind_==YardPlanKind::Exit) {target_["x"]=c.goal.x_m;target_["y"]=c.goal.y_m;target_["yaw"]=c.goal.yaw_rad;}
            else {target_["goal_x"]=c.goal.x_m;target_["goal_y"]=c.goal.y_m;target_["goal_yaw"]=c.goal.yaw_rad;}
        }
        active_plan_id_=r.plan_id;
        auto traj=r.plan.trajectory;traj.plan_id=r.plan_id;traj.stamp_s=t_;
        // The marker drive: pre-plan the spots from where it ends (its last point) while it drives.
        if(plan_kind_==YardPlanKind::Marker && s_.preplan && !traj.points.empty()) {
            const auto& e=traj.points.back();
            queue_preplans(in,{e.x_m,e.y_m,e.yaw_rad,std::isfinite(e.hitch_rad)?e.hitch_rad:0.0,std::isfinite(e.steer_wheel_rad)?e.steer_wheel_rad:0.0},"from the marker drive's end, while it drives");
        }
        out.trajectory=std::move(traj);
        enter(YardSessionState::Executing,std::string("driving the ")+to_string(plan_kind_)+" plan "+std::to_string(r.plan_id)+" ("+r.label+")");
    }

    void track_maneuver(const YardSessionInput& in,YardSessionOutput& out) {
        if(state_!=YardSessionState::Executing && state_!=YardSessionState::Uncoupling) return;
        const auto& rep=in.maneuver;
        if(rep.plan_id!=active_plan_id_ || active_plan_id_==0) return;
        exec_=control::to_json(rep);
        if(state_==YardSessionState::Uncoupling) {
            if(rep.state==control::ManeuverState::Done && rep.uncoupled)
                enter(YardSessionState::WaitDelivery,std::string("dropped in the spot: waiting for job.delivered (the drop's end by ")+
                      (in.job.coupling_read?"the coupling state":"trailer.0.connected")+")");
            // The delivery decides: the maneuver not seeing the trailer come off still waits for it.
            else if(rep.state==control::ManeuverState::Failed) enter(YardSessionState::WaitDelivery,"the drop not seen ("+rep.reason+"): waiting for job.delivered");
            else if(rep.state==control::ManeuverState::Aborted) enter(YardSessionState::Aborted,rep.reason);
            return;
        }
        const bool marker=plan_kind_==YardPlanKind::Marker;
        switch(rep.state) {
        case control::ManeuverState::ReplanWait:
            if(rep.replan) request(in,out,plan_kind_,true);
            break;
        case control::ManeuverState::Done:
            maneuver_done(in,out);
            break;
        case control::ManeuverState::Failed:
            if(marker) enter(YardSessionState::WaitChoice,"the drive to the marker failed ("+rep.reason+"): drive over it yourself, Enter, choose a difficulty");
            else enter(YardSessionState::Failed,"the maneuver failed: "+rep.reason);
            break;
        case control::ManeuverState::Aborted:
            if(marker) enter(YardSessionState::WaitChoice,"the drive to the marker stopped ("+rep.reason+")");
            else enter(YardSessionState::Aborted,rep.reason);
            break;
        case control::ManeuverState::Cancelled:
            if(marker) enter(YardSessionState::WaitChoice,"the drive to the marker was cancelled ("+rep.reason+")");
            else enter(YardSessionState::Cancelled,rep.reason);
            break;
        default:
            break;
        }
    }

    void maneuver_done(const YardSessionInput& in,YardSessionOutput& out) {
        switch(plan_kind_) {
        case YardPlanKind::Couple:
            if(!coupled(in)) {enter(YardSessionState::Failed,"the maneuver ended but the trailer is not coupled");return;}
            judged_["couple"]={{"by",in.job.coupling_read?"coupling state "+std::string(coupling_name(in.job.coupling_state))+" and trailer.0.connected":"trailer.0.connected (coupling unread)"},{"t",t_}};
            if(s_.exit_after_couple) {
                log_.push_back("Yard couple: coupled; leaving the yard");
                const auto here=lib_->find_by_position(in.x_m,in.y_m);
                task_=YardTask::Exit;
                if(here.found() && here.yard!=yard_find_.yard) {yard_find_=here;yard_=lib_->map(here.yard);yard_file_=lib_->yards()[std::size_t(here.yard)].file;}
                request(in,out,YardPlanKind::Exit,false);
            } else enter(YardSessionState::Done,"coupled");
            return;
        case YardPlanKind::Exit:
            if(in.on_lane) {autopilot_ready_=true;enter(YardSessionState::Done,"on the lane: the autopilot may start");}
            else enter(YardSessionState::WaitLane,"waiting for LCC to take the lane");
            return;
        case YardPlanKind::Marker: {
            if(marker_inside(in,s_.marker_inside_m/2)) {enter(YardSessionState::AtMarker,"stopped at the company's marker");return;}
            const auto p=marker_local(in);
            const std::string where=p?fmt((*p)[0])+" m ahead of base_link, "+fmt((*p)[1])+" m left":"unknown";
            if(marker_tries_<2) {log_.push_back("Yard park: the drive ended with the marker "+where+", not inside the tractor's box: driving to it again");request(in,out,YardPlanKind::Marker,false);return;}
            enter(YardSessionState::WaitChoice,"the drive ended with the marker "+where+", not inside the tractor's box after "+std::to_string(marker_tries_)+
                  " drives: drive over it yourself, Enter, choose a difficulty");
            return;
        }
        case YardPlanKind::Park: {
            if(!in.job.company_trailer) {enter(YardSessionState::Done,"the player's own trailer: standing in the spot, the driver ends the job");return;}
            const auto e=spot_error(in);
            const std::string at=e?fmt((*e)[0])+" m, "+fmt((*e)[1]*180/std::numbers::pi)+" deg from the spot":"the check point unknown";
            bool drop=false;std::string by;
            if(in.job.marker_read) {
                // The game's own check (S48): the marker green. Its colour may follow the stop: settle first.
                if(done_since_<0 || done_plan_!=active_plan_id_) {done_since_=t_;done_plan_=active_plan_id_;}
                if(in.job.parking_marker!=kMarkerGreen && t_-done_since_<s_.marker_settle_s) return;   // Executing still: again next frame
                drop=in.job.parking_marker==kMarkerGreen;
                by=std::string("parking marker ")+marker_name(in.job.parking_marker);
                if(drop && e && (*e)[0]>s_.in_spot_m) log_.push_back("Yard park: the marker is green but the check point is "+at+" (the computed check: "+fmt(s_.in_spot_m)+" m)");
            } else {
                drop=e && (*e)[0]<=s_.park_accept_m && std::abs((*e)[1])<=s_.park_accept_rad;
                by="the check point within "+fmt(s_.park_accept_m)+" m, "+fmt(s_.park_accept_rad*180/std::numbers::pi)+" deg (marker unread)";
            }
            done_since_=-1;
            judged_["drop"]={{"drop",drop},{"by",by},{"where",at},{"t",t_}};
            if(drop) {
                drop_where_=", "+at;
                out.uncouple=true;enter(YardSessionState::Uncoupling,"dropping the trailer ("+by+"; "+at+")");return;
            }
            if(reparks_<s_.park_retries) {++reparks_;log_.push_back("Yard park: "+by+", "+at+": parking again");request(in,out,YardPlanKind::Park,false);return;}
            enter(YardSessionState::Failed,"parked "+at+" ("+by+") after "+std::to_string(reparks_+1)+" tries: the trailer stays coupled");
            return;
        }
        }
    }

    void cancel(const YardSessionInput& in,YardSessionOutput& out,YardSessionState to,const std::string& why) {
        const bool marker=task_==YardTask::Park && plan_kind_==YardPlanKind::Marker;
        switch(state_) {
        case YardSessionState::Executing:case YardSessionState::Replanning:case YardSessionState::Uncoupling:
            out.trajectory=control::Trajectory{};pending_id_=0;
            if(marker && state_!=YardSessionState::Uncoupling) {enter(YardSessionState::WaitChoice,"the drive to the marker was cancelled ("+why+")");break;}
            enter(to,why);
            break;
        case YardSessionState::Planning:
            pending_id_=0;
            if(marker) {enter(YardSessionState::WaitChoice,"the drive to the marker was cancelled ("+why+")");break;}
            enter(to,why);
            break;
        case YardSessionState::AtMarker:
            enter(YardSessionState::WaitChoice,"at the marker: "+why);
            break;
        case YardSessionState::Ready:case YardSessionState::WaitChoice:case YardSessionState::SkipCheck:case YardSessionState::WaitDelivery:case YardSessionState::WaitLane:
            enter(to,why);
            break;
        default:
            break;
        }
        (void)in;
    }

    // Park: the check point's distance and the largest trailer yaw error to the chosen spot (signed).
    std::optional<std::array<double,2>> spot_error(const YardSessionInput& in) const {
        const auto sel=in.job.selected;
        if(sel>3 || !in.job.spots[sel].valid) return std::nullopt;
        const auto& sp=in.job.spots[sel];
        double px=in.job.park_ref_x,py=in.job.park_ref_y,pyaw=in.job.park_ref_yaw;
        if(!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pyaw)) {
            if(!coupled(in)) return std::nullopt;
            const auto p=control::park_point_pose(rig_state(in),m_);
            px=p.x;py=p.y;pyaw=p.yaw;
        }
        double yaw=control::wrap_angle(pyaw-sp.yaw);
        for(const double y:in.trailer_yaws) if(std::isfinite(y) && std::abs(control::wrap_angle(y-sp.yaw))>std::abs(yaw)) yaw=control::wrap_angle(y-sp.yaw);
        return std::array<double,2>{std::hypot(px-sp.x,py-sp.y),yaw};
    }

    nlohmann::json status(const YardSessionInput& in) const {
        using json=nlohmann::json;
        json s={{"v",1},{"t",t_},{"task",to_string(task_)},{"state",to_string(state_)},{"reason",reason_},{"autopilot_ready",autopilot_ready_}};
        if(yard_) s["yard"]={{"file",yard_file_},{"company",yard_->company},{"city",yard_->city},{"by",yard_find_.why},
                             {"game_version",lib_?lib_->game_version():""}};
        else s["yard"]=nullptr;
        s["target"]=target_.is_null()?json(nullptr):target_;
        s["plan"]=plan_info_.is_null()?json(nullptr):plan_info_;
        s["exec"]=exec_.is_null()?json(nullptr):exec_;
        // The runtime values as read (S48: null when the group is unread) and what each judgment went by.
        const auto& j=in.job;
        s["runtime"]={{"hud_read",j.hud_read},{"activation",j.hud_read?json(j.hud_activation):json(nullptr)},{"activation_name",j.hud_read?activation_name(j.hud_activation):"unread"},
                      {"marker_read",j.marker_read},{"parking_marker",j.marker_read?marker_name(j.parking_marker):"unread"},
                      {"coupling_read",j.coupling_read},{"coupling_state",j.coupling_read?coupling_name(j.coupling_state):"unread"},
                      {"legs_fraction",j.coupling_read && std::isfinite(j.legs_fraction)?json(j.legs_fraction):json(nullptr)},
                      {"attach_disabled",j.coupling_read?json(j.attach_disabled):json(nullptr)},{"detach_disabled",j.coupling_read?json(j.detach_disabled):json(nullptr)},
                      {"job_flags_read",j.job_flags_read},{"auto_park_used",j.job_flags_read?json(j.auto_park_used):json(nullptr)},
                      {"delivered_spot",j.job_flags_read?json(j.delivered_spot):json(nullptr)}};
        s["judged"]=judged_.is_null()?json::object():judged_;
        if(task_==YardTask::Park) {
            json c={{"selected",selected_name(in.job.selected)},{"since_s",choice_t_>=0?json(t_-choice_t_):json(nullptr)},
                    {"activation_14",j.hud_read?json(j.hud_activation==kActivationJobDelivery):json(nullptr)}};
            json cues=json::array();
            if(choice_t_>=0) {
                const double from=choice_t_-s_.skip_before_s;
                if((j.job_flags_read && j.auto_park_used) || auto_park_t_>=from) cues.push_back("auto_park_used");
                if(job_gone_t_>=from) cues.push_back("job_gone");
                if(trailer_jump_t_>=from) cues.push_back("trailer_jump");
                if(delivered_t_>=from && delivered_auto_) cues.push_back("auto_park_used_event");
            }
            c["skip_cues"]=cues;
            s["choice"]=c;
            const auto e=spot_error(in);
            s["parking"]={{"in_spot",in_spot_},{"distance_m",e?json((*e)[0]):json(nullptr)},{"yaw_deg",e?json((*e)[1]*180/std::numbers::pi):json(nullptr)},
                          {"in_spot_s",in_spot_since_>=0?json(t_-in_spot_since_):json(nullptr)},{"reparks",reparks_}};
            if(yard_ && yard_->marker.valid) {
                const auto p=marker_local(in);
                s["marker"]={{"x",yard_->marker.x},{"y",yard_->marker.y},{"source",yard_->marker.source},{"ahead_m",p?json((*p)[0]):json(nullptr)},
                             {"left_m",p?json((*p)[1]):json(nullptr)},{"inside",marker_inside(in)},{"drive",can_drive_to_marker(in)},{"tries",marker_tries_},
                             {"stopped",at_marker_info_.is_null()?json(nullptr):at_marker_info_}};
            } else s["marker"]=nullptr;
            json pre=json::array();
            for(std::uint32_t k=0;k<4;++k) {
                const auto& p=preplans_[k];
                if(!p.have) continue;
                pre.push_back({{"selected",selected_name(k)},{"ok",p.ok},{"why",p.why},{"label",p.label},{"ms",p.ms},{"age_s",t_-p.t},
                               {"length_m",p.ok?json(p.plan.length_m):json(nullptr)},{"cusps",p.ok?json(p.plan.cusps):json(nullptr)}});
            }
            s["preplan"]={{"running",preplan_id_!=0?json(selected_name(preplan_sel_)):json(nullptr)},{"queued",preplan_queue_.size()},{"spots",pre}};
        } else {s["choice"]=nullptr;s["parking"]=nullptr;s["marker"]=nullptr;s["preplan"]=nullptr;}
        return s;
    }

    static std::string fmt(double v) {char b[32];std::snprintf(b,sizeof b,"%.1f",v);return b;}

    const YardLibrary* lib_;control::RigModel m_;YardSessionSettings s_;
    YardTask task_=YardTask::None;YardSessionState state_=YardSessionState::Idle;std::string reason_;double t_=0,since_=0;
    YardFind yard_find_;std::shared_ptr<const YardMap> yard_;std::string yard_file_;
    // Job tracking.
    std::uint32_t prev_selected_=kYardSelectedNone;bool prev_job_=false;std::array<double,2> prev_trailer_{kYardNaN,kYardNaN};double prev_trailer_t_=-1e18;
    double job_gone_t_=-1e18,trailer_jump_t_=-1e18,delivered_t_=-1e18,job_cancelled_t_=-1e18;bool delivered_auto_=false;
    double auto_park_t_=-1e18,delivered_spot_t_=-1e18;bool prev_auto_park_=false;std::uint32_t prev_delivered_spot_=0;
    std::uint32_t prev_activation_=kYardUnknown,prev_coupling_=kYardUnknown;std::uint8_t prev_marker_=kMarkerUnknown;
    double choice_t_=-1;int reparks_=0;
    // Plans.
    std::uint64_t plan_id_=0,pending_id_=0,active_plan_id_=0;YardPlanKind plan_kind_=YardPlanKind::Park;double plan_t_=-1e18;
    std::optional<YardPlanResult> result_;YardPlanRequest last_request_;int last_chosen_=-1;
    // The marker, the pre-plans, the delivery.
    int marker_tries_=0;bool pressed_enter_=false;
    std::array<PrePlan,4> preplans_{};std::uint64_t preplan_id_=0;std::uint32_t preplan_sel_=kYardSelectedNone;std::vector<std::uint32_t> preplan_queue_;
    std::optional<YardStart> preplan_start_;YardPlanRequest preplan_req_;
    double done_since_=-1;std::uint64_t done_plan_=0;bool only_dropped_=false;double only_dropped_t_=-1e18;std::string drop_where_;
    // Status.
    bool autopilot_ready_=false,in_spot_=false;double in_spot_since_=-1;
    nlohmann::json target_,plan_info_,exec_,judged_,at_marker_info_;
    std::vector<std::string> log_;
};

} // namespace planning
