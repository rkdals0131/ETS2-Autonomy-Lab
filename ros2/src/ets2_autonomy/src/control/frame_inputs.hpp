#pragma once
// What one drive_speed control frame reads, in one place: the latest message of each input with
// its arrival time (the freshness rules are the frame's: 200 ms for the drive and vehicle state,
// the GT and the actuation, 1 s for the powertrain state and the planner's signal). The node's
// subscriptions fill one live copy; each 50 Hz frame takes a snapshot of it after spinning, so a
// frame computes on one consistent set. This is the seam where perception replaces the game's
// ground truth later: the GT fields are the ones marked so; the rest is the game's own telemetry
// (SDK, through the relay), the relay's drive state and the truck's geometry, which stay.
#include "kinematic_axles.hpp"
#include "lane_gap.hpp"
#include "planning/world.hpp"
#include <builtin_interfaces/msg/time.hpp>
#include <ets2_msgs/msg/actuation_state.hpp>
#include <ets2_msgs/msg/drive_state.hpp>
#include <ets2_msgs/msg/powertrain_state.hpp>
#include <ets2_msgs/msg/vehicle_state.hpp>
#include <chrono>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>

struct FrameInputs {
    using Clock=std::chrono::steady_clock;
    // The relay's drive state (/ets2/drive/state): armed owner and epoch, the axes, the driver's
    // inputs and the applied steering (the input loader).
    ets2_msgs::msg::DriveState::SharedPtr drive;Clock::time_point drive_time{};
    // SDK telemetry (/ets2/vehicle/*): speed, acceleration, yaw rate, engine, pause; the applied
    // pedals and engine gear (the MPC's allocator); cruise control, turn signal lever, speed
    // limit (navigation) and retarder step.
    ets2_msgs::msg::VehicleState::SharedPtr vehicle;Clock::time_point vehicle_time{};
    ets2_msgs::msg::ActuationState::SharedPtr actuation;Clock::time_point actuation_time{};
    ets2_msgs::msg::PowertrainState::SharedPtr powertrain;Clock::time_point powertrain_time{};
    // The planner's turn signal (/ets2/planning/turn_signal: -1 left, 0 off, 1 right; -2/2 a
    // junction's turn signal, which starts no lane change: turn_signal.hpp).
    std::optional<int> wanted_signal;Clock::time_point wanted_signal_time{};
    // The planner's activate presses asked so far (/ets2/planning/activate; a manual toll booth,
    // activate_press.hpp): a counter, so it needs no age.
    std::optional<uint32_t> activate_requests;
    // Game ground truth (/ets2/ground_truth/*). The ego pose is base_link (drive axle), yaw from its
    // quaternion; pose_stamp is simulation time (the HUD marks' TTL runs on it).
    double ego_x=0,ego_y=0,ego_z=0,ego_yaw=0;bool pose_received=false;Clock::time_point pose_time{};
    builtin_interfaces::msg::Time pose_stamp;
    // Game ground truth: the connected trailer's yaw (only while connected: the MPC's hitch angle,
    // the lane change gap's rear) and the traffic (a dropped message keeps the last actors).
    double trailer_yaw=0;Clock::time_point trailer_time{};
    std::vector<TrafficObject> actors;bool traffic_received=false;Clock::time_point traffic_time{};
    builtin_interfaces::msg::Time traffic_stamp;
    // The game's traffic lights and barriers near the truck, as last sent; none known without a usable message.
    std::vector<planning::SemaphoreEntry> signals;Clock::time_point signals_time{};
    // The truck's geometry (/ets2/sensors/config, the relay's latched configuration: wheel
    // positions, steering axle) and the wheels' ground contact (SDK, /ets2/wheels/state), for
    // the rear point and wheelbase (kinematic_axles.hpp: a lowered lift axle moves them), and the
    // lift axles' positions (SDK truck.wheel.lift) for the yard's rig model.
    double front_axle=0;std::map<uint32_t,AxleWheel> axle_wheels;bool liftable=false;
    std::map<uint32_t,bool> grounded;std::map<uint32_t,double> lift;bool wheels_received=false;
};
