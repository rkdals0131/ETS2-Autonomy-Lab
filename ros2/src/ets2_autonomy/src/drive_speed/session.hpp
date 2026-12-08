#pragma once
// drive_speed's driving session (start, cruise and autopilot mode): one armed epoch of ACC and LCC on the
// lane, and the state the sessions share (the feature switches, the planner's caps and stop points, the
// lane file's speed limits and junctions). session.cpp holds the session's loop.
#include "drive_speed/drive_node.hpp"
#include "control/acc_mass_prior.hpp"
#include "control/autopilot.hpp"
#include "control/junction_turn.hpp"
#include "control/mppi_drive.hpp"
#include "control/planner_cap.hpp"
#include "control/speed_limit_preview.hpp"
#include "control/stop_point.hpp"
#include "planning/zone_detour_runner.hpp"
#include "prediction/predict.hpp"
#include <nav_msgs/msg/path.hpp>
#include <array>
#include <atomic>
#include <memory>
#include <optional>
#include <string>

namespace drive_speed {

struct DriveSession : virtual DriveNode {
    // The lane file's speed limits ahead (control/speed_limit_preview.hpp, C4): limit_preview and its
    // deceleration (gt_drive_node.cpp's parameters).
    std::atomic<bool> preview_on{false};
    std::atomic<double> preview_deceleration{LimitPreviewSettings{}.deceleration_mps2};
    // Junctions (control/junction_turn.hpp): junction_speed_cap, junction_paths, turn_conflicts, and make_room.
    std::atomic<bool> junction_cap_on{false},junction_paths_on{false},turn_conflicts_on{false},make_room_on{true};
    // zone_detour, zone_detour_everywhere (planning/zone_detour_runner.hpp), on one clock (s since the start).
    bool zone_detour_on=false,zone_everywhere=false;
    Clock::time_point zone_clock_start{};
    planning::ZoneDetourRunner zone_runner{control::RigModel{}};
    // turn_predictor: the index in turn_predictors.
    static constexpr std::array<const char*,3> turn_predictors{"velocity","line","intent"};
    std::atomic<int> turn_predictor{0};
    // The planner's speed cap (planner_cap.hpp): /ets2/planning/speed_cap, the cap "planner" while a
    // value is at most 0.5 s old; the planner publishes it with its junction_c9 only.
    PlannerCap planner_cap;
    // The AI's planned junction curves (the traffic's E4 arrays) for the intent predictor; null: none.
    std::shared_ptr<const prediction::PlannedCurves> ai_planned;
    // The SDK job's cargo (latched) for the ACC's mass prior.
    std::optional<AccCargo> acc_cargo;
    bool mpc=false,lateral_mpc=false;
    // The speed_limit events of the lane file in use (limit_preview; speed_limit_preview.hpp).
    SpeedLimitSource speed_limits;
    // Junctions (junction_speed_cap, junction_paths; junction_turn.hpp): the junction events of the lane
    // file in use, the provider's scene file next to path_file (read only while a junction is planned),
    // and the wide turns spliced into the lane (it also extends the lane with the provider's revisions,
    // and maps the lane's distances to the provider's past a splice).
    junction_turn::SpanSource junction_spans;
    junction_turn::SceneSource scene_source{""};
    junction_turn::Turns junction_turns;
    // HUD inputs: LCC's path while it steers (empty otherwise, and at release) at 20 Hz; the
    // ACC mark rides on AssistState. hud_node turns them into the decal and Foxglove markers.
    std::shared_ptr<const drive_io::Publisher<nav_msgs::msg::Path>> plan_path;
    // The lateral MPC's own plan for the rear point over 1.5 s (debug, 20 Hz; empty unless it
    // steers on the MPC): what it intends, against what the truck then does.
    std::shared_ptr<const drive_io::Publisher<nav_msgs::msg::Path>> mpc_plan;
    // The lane in use (1 Hz).
    std::shared_ptr<const drive_io::Publisher<nav_msgs::msg::Path>> lane_path;
    static constexpr uint64_t lane_end_id=lane_end_lead_id,stop_point_id=stop_point_lead_id; // stop_point.hpp
    double resume_speed=0; // the set speed of the last session, for a resume after a pause
    // MPPI drives (mppi_drive, control/mppi_drive.hpp): the planner's answers on /ets2/planning/mppi, for all
    // sessions; mppi_driving: its controls drove the last frame.
    bool mppi_drive=false,mppi_driving=false;mppi::Settings mppi_settings;mppi::State mppi_state;
    // The planner's stop point (/ets2/planning/stop, stop_point.hpp), on the same clock and for all
    // sessions: in force until a newer message cancels it. Without messages nothing changes.
    // The same stop on the lane files beside the followed one (other_path_id/other_s) is used after a
    // lane change; without a matching entry the last distance is kept for up to 3 s, counted down by
    // travelled (the distance driven, integrated from the speed in every frame of every session).
    StopPointState stop_points;double travelled=0;

    static int predictor_index(const std::string& name);
    static double clock_s();
    double zone_clock() const;
    // Autopilot: the target speed's settings from the parameters in use (autopilot.hpp).
    static autopilot::TargetSettings pilot_settings(const DrivingParameters& p);
    static std::string offset_text(const DrivingParameters& p);
    // One armed epoch. set_speed is the cruise speed in cruise mode (else the parameter).
    End session(double set_speed);
};

}  // namespace drive_speed
