#pragma once
// drive_speed's node I/O and the state its epochs share: the live inputs, the arming of an epoch on
// /ets2/drive/control, the command and AssistState publishers, the presses and the pad, the lane files.
// The driving session (session.hpp) and the yard mode (yard.hpp) build on it; gt_drive_node.cpp sets it up.
#include "control/activate_press.hpp"
#include "control/disengage_log.hpp"
#include "control/drive_session.hpp"
#include "control/frame_inputs.hpp"
#include "control/frame_pacer.hpp"
#include "control/lane_source.hpp"
#include "control/pad_trigger.hpp"
#include "control/parameters.hpp"
#include "control/turn_signal.hpp"
#include "drive_speed/ros_io.hpp"
#include <rclcpp/rclcpp.hpp>
#include <ets2_msgs/msg/assist_state.hpp>
#include <ets2_msgs/msg/drive_command.hpp>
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
    FramePacing frame_pacing{};
    // An invalid GT message ends a session (the exception leaves its spin); outside one it is dropped.
    bool in_session=false;
    std::shared_ptr<const drive_io::Publisher<ets2_msgs::msg::DriveCommand>> publisher;
    drive_io::Client service;
    std::shared_ptr<const drive_io::Publisher<ets2_msgs::msg::AssistState>> assist_state;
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
    // The planner's turn signal as lever presses (turn_signal.hpp): one object for all sessions on
    // one clock, so a signal the assistance left on at a session end is still its own (and goes
    // off without a planner) at the next. The lever: -1/1, 2 hazards, 0 off; none without a
    // current powertrain state.
    TurnSignalControl turn_signals;Clock::time_point signal_clock{};
    // The planner's activate requests as presses (activate_press.hpp): one object for all sessions;
    // a new request is pressed only in a session's frame, and taken as seen in the standby.
    ActivatePresses activate_presses;
    // Autopilot: the pad (pad_trigger.hpp) and the provider's route file (whether the game has a destination).
    XInputPad pad;PadPress pad_press{PadCombo{}};
    std::string route_path;
    // start: the path file is read once at the start. cruise, autopilot: it is the provider's follow
    // output, read at each engagement (it may not exist yet).
    std::unique_ptr<LanePath> lane;
    int lane_side=0; // cruise mode: the file the lane came from, 0 followed, -1/1 left/right side lane
    // The lane files (lane_source.hpp: parsed once per version).
    LaneSource lane_source{""};
    // Why find_lane found no lane.
    std::string lane_problem;

    bool stopped() const;
    uint8_t axes() const;
    void control(bool enabled);
    // The game's cruise control speed, 0 when off; NaN while unknown (paused, or no state for 1 s),
    // which is neither an "off" nor an "on" edge.
    // Read at the call (Clock::now()), like the GT's freshness checks.
    double cruise_speed(const FrameInputs& in) const;
    // The kinematic rear point (kinematic_axles.hpp) in the world, from the GT pose.
    static std::array<double,2> rear_point(const FrameInputs& in);
    // Cruise mode: the provider's follow file and its side lanes (<file>.left/.right.json, only
    // where such a lane exists).
    std::unique_ptr<LanePath> read_lane(int side);
    // The lane the truck is in (nearest, within half its width) from the three files, or none
    // and why not (lane_problem).
    std::pair<std::unique_ptr<LanePath>,int> find_lane(const FrameInputs& in);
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
