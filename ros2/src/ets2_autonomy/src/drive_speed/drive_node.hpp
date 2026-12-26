#pragma once
// drive_speed's node I/O and the state its epochs share: the live inputs, the arming of an epoch on
// /ets2/drive/control, the command and AssistState publishers, the presses and the pad, the lane files.
// The driving session (session.hpp) and the yard mode (yard.hpp) build on it; gt_drive_node.cpp sets it up.
#include "control/activate_press.hpp"
#include "control/disengage_log.hpp"
#include "control/drive_session.hpp"
#include "control/frame_inputs.hpp"
#include "control/frame_pacer.hpp"
#include "control/drive_files.hpp"
#include "control/pad_trigger.hpp"
#include "control/parameters.hpp"
#include "control/turn_signal.hpp"
#include "control/vehicle_geometry.hpp"
#include "control/powertrain.hpp"
#include "drive_speed/ros_io.hpp"
#include <rclcpp/rclcpp.hpp>
#include <ets2_msgs/msg/assist_state.hpp>
#include <ets2_msgs/msg/drive_command.hpp>
#include <ets2_msgs/msg/stop_point.hpp>
#include <std_msgs/msg/string.hpp>
#include <nlohmann/json.hpp>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>

namespace drive_speed {

using Clock=std::chrono::steady_clock;

// One armed epoch's end. Paused: the game paused (or a hitch read as one); the standby engages again at
// the same set speed if the game runs again within 3 s.
// YardReady: the yard mode's exit ended on a lane (the standby starts the autopilot at once).
enum class End {Stopped,Released,Toggle,Reengage,Paused,YardReady};

struct DriveNode {
    rclcpp::Node::SharedPtr node;
    StopSignal* stop=nullptr;
    DrivingParameters initial;
    std::atomic<std::shared_ptr<const DrivingParameters>> configuration;
    DisengageLog events{""};
    // resident: cruise or autopilot mode (control/autopilot.hpp).
    bool cruise_engage=false,pilot_mode=false,resident=false;
    // GT pose, geometry and traffic: for the lane, and in cruise and autopilot mode for leads without one.
    bool ground_truth=false;
    std::string owner;
    // The latest message of every input with its arrival time (frame_inputs.hpp: which are game
    // ground truth, which the game's telemetry); each control frame works on a snapshot of it.
    FrameInputs live;
    // The truck and its trailers as the game has them now, and the truck's powertrain.
    control::VehicleGeometry geometry;
    std::optional<ets2::AccPowertrain> powertrain;
    FramePacing frame_pacing{};
    // An invalid GT message ends a session (the exception leaves its spin); outside one it is dropped.
    bool in_session=false;
    std::shared_ptr<const drive_io::Publisher<ets2_msgs::msg::DriveCommand>> publisher;
    drive_io::Client service;
    std::shared_ptr<const drive_io::Publisher<ets2_msgs::msg::AssistState>> assist_state;
    std::shared_ptr<const drive_io::Publisher<ets2_msgs::msg::StopPoint>> junction_wait;
    // Why it did what it did, for recordings (control/drive_debug.hpp); debug:=false: none.
    bool debug_on=true;
    std::shared_ptr<const drive_io::Publisher<std_msgs::msg::String>> debug_topic;
    uint64_t epoch=0,sequence=0;
    // With loader 0.42+ the MPC also owns the retarder and engine brake (axes bit 4, only
    // together with the pedals); otherwise its retarder steps are folded into the brake.
    bool auxiliary=false;
    // Axes the driver took back in this session: the brake ends ACC (loader 0.44+ keeps LCC);
    // it does not re-engage by itself. LCC keeps its axis: without a lane it searches.
    uint8_t taken=0;
    // The reason a session ended (DisengageLog's codes) and its detail.
    std::string end_reason,end_detail;
    control::DriveCore road;
    Clock::time_point signal_clock{};
    // Autopilot: the pad (pad_trigger.hpp) and the provider's route file (whether the game has a destination).
    XInputPad pad;PadPress pad_press{PadCombo{}};
    std::string route_path;
    std::optional<control::DriveFiles> lane_source;

    bool stopped() const;
    uint8_t axes() const;
    void control(bool enabled);
    // The game's cruise control speed, 0 when off; NaN while unknown (paused, or no state for 1 s),
    // which is neither an "off" nor an "on" edge.
    // Read at the call (Clock::now()), like the GT's freshness checks.
    double cruise_speed(const FrameInputs& in) const;
    // The kinematic rear point (kinematic_axles.hpp) in the world, from the GT pose.
    static std::array<double,2> rear_point(const FrameInputs& in);
    // The lane the truck is in (nearest, within half its width) from the three files, or none
    // and why not (lane_problem).
    std::pair<std::unique_ptr<LanePath>,int> find_lane(const FrameInputs& in);
    bool lane_settled(const FrameInputs& in,LanePath* lane) const;
    End ending(End end,const char* reason,std::string detail={});
    std::optional<int> signal_lever(const FrameInputs& in,Clock::time_point now) const;
    double signal_t(Clock::time_point now) const;
    // A control frame starts on a new game frame's drive and vehicle state, with GT once its pose and traffic are in
    // too (frame_pacer.hpp), on a grid of the LCC's fixed step.
    bool frame_fresh(Clock::time_point since) const;
    bool frame_complete() const;
    void publish_debug(const nlohmann::json& record) const;
};

}  // namespace drive_speed
