#pragma once
// drive_speed's yard mode (planning/yard_drive.hpp, yard_session.hpp, control/maneuver.hpp), autopilot mode
// only: off a lane in a known yard the start button couples the job's trailer and leaves the yard onto a lane
// (then the autopilot drives on), and after the arrival and the player's choice it parks and drops the trailer.
// The yard library (C8) is read once, retried every 10 s until a folder with an index.json exists (the launcher
// exports it in the background when it is missing); the yard session runs in the standby at 10 Hz and in the yard
// mode's epoch; its plans run on yard_worker's threads (up to 20 s, never in the control loop); the maneuver drives
// each plan at 50 Hz in the yard mode's epoch (yard_drive). One clock for both (s since start). yard.cpp holds them.
#include "drive_speed/drive_node.hpp"
#include "control/maneuver.hpp"
#include "perception/local_map.hpp"
#include "planning/yard_drive.hpp"
#include <ets2_msgs/msg/job_target.hpp>
#include <ets2_msgs/msg/trailer_state.hpp>
#include <ets2_msgs/msg/trajectory.hpp>
#include <ets2_msgs/msg/vehicle_configuration.hpp>
#include <array>
#include <atomic>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace drive_speed {

struct YardMode : virtual DriveNode {
    // yard, yard_library, yard_game_version, yard_auto_start_parking, yard_exit_lane_wait_s,
    // yard_press_enter_at_marker (gt_drive_node.cpp's parameters).
    std::atomic<bool> yard_on{false};
    std::string yard_root,yard_game;
    bool yard_auto_park=false;
    double yard_lane_wait=10.0;
    bool yard_press_enter=false;
    // The yard mode's inputs: the game's job (latched), its events (buffered until the yard session reads them),
    // the trailers' states, the truck's fifth wheel (the latched configuration's hook, base_link) and trailer 0's
    // kingpin (its hook, in the trailer's frame; trailer 0 is the job's trailer).
    ets2_msgs::msg::JobTarget::SharedPtr job_target;
    std::vector<planning::YardGameEvent> yard_events;
    ets2_msgs::msg::TrailerState::SharedPtr trailer_states;Clock::time_point trailer_states_time{};
    ets2_msgs::msg::VehicleConfiguration::SharedPtr yard_vehicle_config;
    std::optional<std::array<double,2>> fifth_wheel_base,trailer_hook;
    // The yard mode's traffic (planning/yard_session.hpp: parked vehicles and trailers, standing traffic), from
    // the same GT messages as live.actors.
    std::vector<planning::YardTrafficBox> yard_traffic;
    // Its outputs: the plan being driven (C5; reliable, latched; empty points: cancelled) and the session's
    // status (JSON, planning/yard_session.hpp, with the node's "drive" part; latched).
    std::shared_ptr<const drive_io::Publisher<ets2_msgs::msg::Trajectory>> yard_path_pub;
    std::shared_ptr<const drive_io::Publisher<std_msgs::msg::String>> yard_status_pub;
    planning::YardLibrary yard_library;bool yard_loaded=false,yard_missing_said=false;Clock::time_point next_yard_load{};
    planning::YardLibraryChoice yard_choice;
    planning::YardSessionSettings yard_settings;
    std::optional<planning::YardSession> yard_session;
    planning::YardPlanWorker yard_worker;std::map<std::uint64_t,planning::YardPlanKind> yard_plan_kinds;std::set<std::uint64_t> yard_preplans;
    bool yard_press_pending=false;   // the session's activate press (yard_press_enter_at_marker), sent in the yard mode's next command
    // The rig model of a trajectory without its own (every yard plan carries the model it was made with).
    const control::RigModel yard_model{};
    control::Maneuver maneuver{yard_model};
    Clock::time_point yard_clock{};
    // The autopilot ended destination_arrived (the session's "arrived"): with a job until the job or its company
    // changes, without one until a job starts or the truck is out of the known yards; both until the autopilot
    // drives again.
    bool yard_arrived=false,yard_arrived_job=false;std::string yard_arrived_company;
    // yard_handover (gt_drive_node.cpp's parameter): after that arrival the yard's task starts without the start
    // button (planning/yard_drive.hpp yard_handover); pending until it starts, is refused or waits over 5 s.
    bool yard_handover_on=true,yard_handover_pending=false;Clock::time_point yard_handover_since{};
    // The LiDAR near grid (/ets2/perception/occupancy_near) remembered for the yard plans' obstacle cells
    // (perception/local_map.hpp): in a yard through the whole manoeuvre, on the road as the planner's.
    perception::LocalObstacleMap yard_obstacles;Clock::time_point yard_grid_time{};const Clock::time_point yard_grid_epoch=Clock::now();
    double yard_grid_t(Clock::time_point now) const {return std::chrono::duration<double>(now-yard_grid_epoch).count();}
    void yard_grid(const perception::GridFrame& f,Clock::time_point now) {
        const bool here=yard_loaded && yard_library.find_by_position(f.ego_x,f.ego_y).found();
        yard_obstacles.decay(yard_grid_t(now),here?perception::kYardDecayS:perception::LocalMapSettings{}.decay_s);
        yard_obstacles.integrate(f,yard_grid_t(now));yard_grid_time=now;
    }
    planning::YardRoute yard_route;Clock::time_point next_yard_route{};
    bool yard_running=false,yard_on_lane=false,yard_in_yard=false;
    nlohmann::json yard_last_status;
    control::TrajectorySource yard_last_source=control::TrajectorySource::YardPark;
    Clock::time_point next_yard_lane{};

    double yard_t(Clock::time_point now) const;
    void load_yards();
    // Whether LCC could take a lane here (the session's on_lane and the start button's rule): the lane the truck
    // is in (find_lane: within half its width, over 50 m ahead) and lane_fit's settled.
    bool lane_settled(const FrameInputs& in);
    static planning::YardJobTarget yard_job(const ets2_msgs::msg::JobTarget& m);
    // The measured rig model for the tractor's tag axle (kinematic_axles.hpp's lift_axle_down).
    control::RigModel yard_rig() const;
    // The session plans with the truck's model; a plan being driven with the other stops for a new one.
    void yard_follow_rig(const FrameInputs& in);
    // The disengage record's end part (disengage_log.hpp): the rig model of the plan driven last and of the
    // next plans, the wheels' lift states, the session's state and the maneuver's report.
    nlohmann::json yard_at_end(const FrameInputs& in) const;
    // The trailers (TrailerState, 0.5 s fresh): coupled (trailer 0's connected), the hitch angle (tractor - trailer 0
    // yaw while connected) and every connected trailer's yaw.
    struct YardTrailers {
        std::optional<bool> coupled;
        double hitch=NAN;
        std::vector<double> yaws;
        control::FollowingHitches following_hitches{};
        std::optional<control::RigPose> park_point;
        bool chain_ready=true;
    };
    YardTrailers yard_trailers(const FrameInputs& in,Clock::time_point now,const control::RigModel& model) const;
    // The job trailer's kingpin (world x, y and the trailer's yaw) from its pose in JobTarget and trailer 0's hook;
    // none without either.
    std::optional<std::array<double,3>> job_kingpin() const;
    static std::optional<bool> parking_brake_of(const FrameInputs& in,Clock::time_point now);
    control::ManeuverInput maneuver_input(const FrameInputs& in,Clock::time_point now) const;
    // The disengage record's yard part of this frame (disengage_log.hpp).
    DisengageYardSample yard_sample(const FrameInputs& in,Clock::time_point now,const control::ManeuverOutput& mo) const;
    void publish_yard_path(const control::Trajectory& t);
    void publish_yard_status(nlohmann::json status);
    // One session step: a finished plan handed over, the inputs, the update; then its log, a plan request to a worker
    // thread, a trajectory to the maneuver (and C5), a drop to the maneuver; the status published.
    planning::YardSessionOutput yard_step(const FrameInputs& in,Clock::time_point now,bool start,bool cancel,const std::string& cancel_why);
    // The truck's place for the start button and the status: on a lane (every 0.5 s) and in a known yard.
    void yard_place(const FrameInputs& in,Clock::time_point now,bool force);
    void yard_route_read(Clock::time_point now);
    End yard_drive(bool start);
    void yard_stop(const std::string& why);
};

}  // namespace drive_speed
