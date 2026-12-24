#pragma once
// drive_speed's driving session (start, cruise and autopilot mode): one armed epoch of ACC and LCC on the
// lane, and the state the sessions share (the feature switches, the planner's caps and stop points, the
// lane file's speed limits and junctions). session.cpp holds the session's loop.
#include "drive_speed/drive_node.hpp"
#include "control/acc_mass_prior.hpp"
#include "control/autopilot.hpp"
#include "control/junction_turn.hpp"
#include "control/neural_drive.hpp"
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
#include <set>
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
    // The AI's plans (the traffic's E4 arrays) for the intent predictor; null: none.
    std::shared_ptr<const prediction::PlannedPaths> ai_planned;
    // The SDK job's cargo (latched) for the ACC's mass prior.
    std::optional<AccCargo> acc_cargo;
    // For the truck and the trailer chassis in the game; since_trailer_s as acc_mass_prior's.
    AccMassPrior mass_prior(double since_trailer_s) const {
        std::optional<double> trailer;
        if(geometry.configuration && geometry.configuration->trailers.size()==1) {
            const auto& t=geometry.configuration->trailers.front();
            trailer=acc_trailer_mass_kg(t.id,int(std::set<double>(t.wheel_x_m.begin(),t.wheel_x_m.end()).size()));
        }
        return acc_mass_prior(since_trailer_s,acc_cargo,acc_truck_mass_kg(control::axle_count(live.axle_wheels)),trailer);
    }
    control::FollowingHitches following_hitches{};   // the trailers behind the first
    bool mpc=false,lateral_mpc=false;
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
    bool neural_drive=false;neural::Settings neural_settings;neural::State neural_state;

    static int predictor_index(const std::string& name);
    static double clock_s();
    double zone_clock() const;
    static std::string offset_text(const DrivingParameters& p);
    // One armed epoch. set_speed is the cruise speed in cruise mode (else the parameter).
    End session(double set_speed);
};

}  // namespace drive_speed
