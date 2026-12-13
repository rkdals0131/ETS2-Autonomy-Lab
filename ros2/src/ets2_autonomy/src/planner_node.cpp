// Planner (plan stage 2): the behavior tree (config/behavior.xml, planning/behavior.hpp) and
// the lane change state machine over the world model, ticked at 10 Hz, with each tick's tree
// and state machine on /ets2/planning/behavior (BehaviorStatus) for the Foxglove status board.
// Shadow mode (default): it decides and shows; drive_speed still decides and executes (the
// turn signal lane change), and nothing here commands the truck. With command:=true it sets
// the turn signal for its own lane changes (/ets2/planning/turn_signal): drive_speed presses
// the lever, and the assistance's signal starts drive_speed's turn signal lane change after
// 3 s when the gap allows.
// The world model comes from ground truth (the GT adapter below): drive_speed's assistance
// state, the driver's turn signal, the GT ego pose, traffic and trailer, and the map provider's
// lane files (the followed lane, the lanes beside, route events from --route, traffic light
// events) and the game's traffic light states (/ets2/ground_truth/semaphores).
// Traffic lights (planning/signal_stop.hpp), barriers (planning/barrier_stop.hpp, the lane files'
// toll_gate events), the GPS route's end (planning/destination_stop.hpp, the route file next to
// the lane file) and giving way at junctions (planning/junction_yield.hpp, the lane files' junction
// and conflict events with the GT traffic): decided every tick and shown in the status; with
// signals:=true, barriers:=true, destination_stop:=true, yields:=true (each default false) the nearest
// stop of the kinds turned on is published on /ets2/planning/stop (StopPoint) for drive_speed.
// Stop signs (planning/stop_sign.hpp, the junction events' stop_sign): a full stop at the junction's
// stop position, then the junction yield decides when to go; with stop_signs:=true (default false)
// the stop takes part in the stop point as reason 5. A give way sign (give_way_sign) makes an equal
// flow one to give way to in the junction yield (junction_yield.hpp).
// The AI's exit intent in the junction yield (P1-17, planning/junction_intent.hpp: the TrafficState's
// path and slot arrays of core 0.69.0): yield_use_intent shadow (default) judges each vehicle timed and
// records it with the decision the intent would have given; on lets a vehicle that leaves the prefab
// before the conflict go unheeded (not near the zone); off does neither.
// The lower speed limit ahead (the lane file's speed_limit events, contract C4) is shown in the
// status ("limit 60 in 180 m", planning/world.hpp's limit_ahead); drive_speed acts on it itself
// (its limit_preview, control/speed_limit_preview.hpp).
// Paying at a manual toll booth (planning/toll_activate.hpp: held at its closed barrier, the game's
// activate input): decided every tick and shown; with toll_activate:=true (default false) and barriers
// on, its press count is published on /ets2/planning/activate (std_msgs/UInt32, counted up from 0) for
// drive_speed, which presses each new count while armed. The game's toll events (/ets2/game/events,
// player.tollgate.paid) end the presses for that barrier.
// The turn signal for a junction's turn (the junction events' blinker spans): shown in the status;
// with turn_blinkers:=true (default false) and commanding, published as -2/2 on
// /ets2/planning/turn_signal (drive_speed presses the lever but starts no lane change for it).
// The learned tactical policy (docs/38, planning/policy_*.hpp): policy:=shadow runs the ONNX model
// policy_model once a second beside the tree and records each decision on /ets2/planning/policy
// (std_msgs/String, one JSON object) with the side the tree wanted; policy:=command lets its
// decisions take the place of the Overtake and Keep right branches (and implies command:=true).
// A model that does not load or run leaves the policy off and the status says why.
// Obstacles the LiDAR sees on the lane that no GT vehicle explains (planning/obstacle_stop.hpp, the
// occupancy node's /ets2/perception/blocked_m): a stop before one standing on the lane; with
// obstacle_stop:=true (default) it takes part in the stop point as reason 6 (control/stop_reason.hpp)
// while it acts: its line reachable, at any speed and anywhere; else it is shown and logged only. The
// driver's throttle (AssistState::driver_throttle) releases it.
// The low-speed zones (planning/low_speed_zone.hpp: barriers and gates on the lane, the yard library's
// company yards from yard_library, the route's end): on the lane's spans (barriers and gates) the zone
// speed zone_speed_kmh (default 30, 0 none) is the planner's speed cap on /ets2/planning/speed_cap
// (std_msgs/Float64, m/s, NaN none; every tick, with the junction entry's cap on C9 the lower of the two)
// and a limit in MPPI's scene.
// Its reasons for recordings (planning/planner_debug.hpp, P1-10): one JSON object per tick on
// /ets2/planning/debug (std_msgs/String): every stop kind's decision and which is in force and why, the
// traffic lights on the lane with their state, what the junction yield looked at (the vehicles timed per
// flow), the toll booth and the lane change wishes. On by default (debug:=false: none).
// The unified MPPI (planner/mppi_child.hpp, apps/learn/mppi): mppi:=shadow builds the policy scene every tick
// (planning/mppi_scene.hpp, the same scene sim_city gives it) and hands it to the MPPI child on its own thread;
// every answer and its solve time goes to /ets2/planning/mppi (std_msgs/String, control/mppi_drive.hpp's
// format). mppi:=drive also marks the answers for drive_speed's mppi_drive, which then drives with them, and MPPI's
// lever takes the place of the tree's lane change command on /ets2/planning/turn_signal (planning::published_lever, as
// sim_city's trajectory policy): drive_speed's turn signal lane change, blinker and lane switch then follow MPPI's
// choice, the rest of the tree and its state machine run as before; the junction turn signal (-2/2) stays while the
// lever is 0. Each change of the lever command and its source is in the log and the debug record's "lever".
// mppi_near:=true (default) adds the LiDAR near grid to the scene ("near", MPPI's static obstacle cost and detour).
#include "control/mppi_drive.hpp"
#include "control/node_spin.hpp"
#include "control/defaults.hpp"
#include "control/kinematic_axles.hpp"
#include "control/rig_configuration.hpp"
#include "control/lcc_state.hpp"
#include "control/stop_reason.hpp"
#include "node_io/node_io.hpp"
#include "planning/behavior.hpp"
#include "planning/lane_files.hpp"
#include "planning/mppi_scene.hpp"
#include "planner/mppi_child.hpp"
#include "planner/sample_pipe.hpp"
#include "planning/planner_debug.hpp"
#include "planning/policy_model.hpp"
#include "planning/yard_drive.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp/loggers/abstract_logger.h>
#include <ets2_msgs/msg/assist_state.hpp>
#include <ets2_msgs/msg/behavior_status.hpp>
#include <ets2_msgs/msg/powertrain_state.hpp>
#include <ets2_msgs/msg/semaphore_state.hpp>
#include <ets2_msgs/msg/stop_point.hpp>
#include <ets2_msgs/msg/traffic_state.hpp>
#include <ets2_msgs/msg/vehicle_configuration.hpp>
#include <ets2_msgs/msg/vehicle_state.hpp>
#include <ets2_msgs/msg/wheel_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <ctime>
#include <iostream>
#include <mutex>
#include <tuple>
#include <unordered_map>

using namespace std::chrono_literals;
using Clock=std::chrono::steady_clock;

static_assert(stop_reason::traffic_light==ets2_msgs::msg::StopPoint::REASON_TRAFFIC_LIGHT && stop_reason::barrier==ets2_msgs::msg::StopPoint::REASON_BARRIER &&
              stop_reason::destination==ets2_msgs::msg::StopPoint::REASON_DESTINATION && stop_reason::yield==ets2_msgs::msg::StopPoint::REASON_YIELD &&
              stop_reason::stop_sign==ets2_msgs::msg::StopPoint::REASON_STOP_SIGN && stop_reason::obstacle>ets2_msgs::msg::StopPoint::REASON_STOP_SIGN);

namespace {
// What each node returned in a tick: control nodes put finished children back to idle before
// the tick ends, so the statuses are caught as they change.
class TickRecorder : public BT::StatusChangeLogger {
public:
    explicit TickRecorder(BT::TreeNode* root):StatusChangeLogger(root) {}
    std::unordered_map<const BT::TreeNode*,BT::NodeStatus> seen;
    void callback(BT::Duration,const BT::TreeNode& node,BT::NodeStatus,BT::NodeStatus status) override {
        if(status!=BT::NodeStatus::IDLE) seen[&node]=status;
    }
    void flush() override {}
};

// Depth-first nodes with their parent's index.
void flatten(const BT::TreeNode* node,int parent,std::vector<std::pair<const BT::TreeNode*,int>>& out) {
    const int index=int(out.size());
    out.push_back({node,parent});
    if(const auto* control=dynamic_cast<const BT::ControlNode*>(node)) for(const auto* child:control->children()) flatten(child,index,out);
    else if(const auto* decorator=dynamic_cast<const BT::DecoratorNode*>(node)) if(decorator->child()) flatten(decorator->child(),index,out);
}

std::string side_file(const std::string& path,const char* side) {
    const auto dot=path.rfind('.');
    return path.substr(0,dot)+"."+side+(dot==std::string::npos?"":path.substr(dot));
}
} // namespace

int main(int argc,char** argv) {
    rclcpp::init(argc,argv,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
    int result=0;
    try {
        StopSignal stop(argc,argv);
        auto node=std::make_shared<rclcpp::Node>("ets2_planner");
        const auto tree_file=node->declare_parameter<std::string>("tree",ament_index_cpp::get_package_share_directory("ets2_autonomy")+"/config/behavior.xml");
        const auto path_file=node->declare_parameter<std::string>("path_file","");
        bool command=node->declare_parameter("command",false);
        planning::Context c;
        c.overtake_policy=node->declare_parameter<std::string>("overtake_policy","confirm");
        if(c.overtake_policy!="auto" && c.overtake_policy!="confirm") throw std::runtime_error("overtake_policy must be auto or confirm");
        // Traffic lights (planning/signal_stop.hpp). signals:=false (default): decided and shown
        // in the status only; true: the stop point on /ets2/planning/stop for drive_speed, and no
        // route or overtake lane change starts within signal_no_change_m of a stop.
        c.signals=node->declare_parameter("signals",false);
        c.signal_settings.range_m=node->declare_parameter("signal_range_m",c.signal_settings.range_m);
        c.signal_settings.stop_margin_m=node->declare_parameter("stop_margin_m",c.signal_settings.stop_margin_m);
        c.signal_settings.amber_decel_mps2=node->declare_parameter("amber_decel_mps2",c.signal_settings.amber_decel_mps2);
        c.signal_settings.unknown_decel_mps2=node->declare_parameter("unknown_decel_mps2",c.signal_settings.unknown_decel_mps2);
        c.signal_no_change_m=node->declare_parameter("signal_no_change_m",c.signal_no_change_m);
        // A light without an entry this close (250 m: the game lists its lights from 400 m) is not in
        // the game; an unknown light farther than signal_unknown_wait_far_m needs no stop below
        // signal_unknown_wait_decel_mps2 yet; a red or red-amber that needs more than
        // signal_red_decel_mps2 (the ACC's emergency threshold, 3.2) is passed (signal_stop.hpp).
        c.signal_settings.absent_near_m=node->declare_parameter("signal_absent_near_m",c.signal_settings.absent_near_m);
        c.signal_settings.unknown_wait_decel_mps2=node->declare_parameter("signal_unknown_wait_decel_mps2",c.signal_settings.unknown_wait_decel_mps2);
        c.signal_settings.unknown_wait_far_m=node->declare_parameter("signal_unknown_wait_far_m",c.signal_settings.unknown_wait_far_m);
        c.signal_settings.red_decel_mps2=node->declare_parameter("signal_red_decel_mps2",c.signal_settings.red_decel_mps2);
        // stop_reaction_s: the truck's reaction in the stopping distance of a junction yield and of an amber or
        // unknown light (control/stop_point.hpp's stop_reaction_s), one value for both rules.
        c.signal_settings.reaction_s=c.yield_settings.reaction_s=node->declare_parameter("stop_reaction_s",stop_reaction_s);
        for(const double v:{c.signal_settings.range_m,c.signal_settings.stop_margin_m,c.signal_settings.amber_decel_mps2,c.signal_settings.unknown_decel_mps2,c.signal_no_change_m,
                            c.signal_settings.absent_near_m,c.signal_settings.unknown_wait_decel_mps2,c.signal_settings.unknown_wait_far_m,c.signal_settings.red_decel_mps2,
                            c.signal_settings.reaction_s})
            if(!std::isfinite(v) || v<0) throw std::runtime_error("signal_range_m, stop_margin_m, amber_decel_mps2, unknown_decel_mps2, signal_no_change_m, signal_absent_near_m, "
                                                                  "signal_unknown_wait_decel_mps2, signal_unknown_wait_far_m, signal_red_decel_mps2 and stop_reaction_s must be finite "
                                                                  "and nonnegative");
        // Barriers (planning/barrier_stop.hpp) and the route's end (planning/destination_stop.hpp):
        // off, decided and shown only; on, their stops take part in the stop point and in the hold
        // of route and overtake lane changes, as the lights'.
        c.barriers=node->declare_parameter("barriers",false);
        c.barrier_settings.range_m=node->declare_parameter("barrier_range_m",c.barrier_settings.range_m);
        c.barrier_settings.line_before_m=node->declare_parameter("barrier_line_before_m",c.barrier_settings.line_before_m);
        c.destination_stops=node->declare_parameter("destination_stop",false);
        c.destination_settings.near_m=node->declare_parameter("destination_near_m",c.destination_settings.near_m);
        for(const double v:{c.barrier_settings.range_m,c.barrier_settings.line_before_m,c.destination_settings.near_m})
            if(!std::isfinite(v) || v<0) throw std::runtime_error("barrier_range_m, barrier_line_before_m and destination_near_m must be finite and nonnegative");
        // Paying at a manual toll booth (planning/toll_activate.hpp): off, decided and shown only; on
        // (with barriers), the press count on /ets2/planning/activate. toll_activate_types: the barriers'
        // semaphore types (the lane file's) paid with the activate input.
        c.toll_activate=node->declare_parameter("toll_activate",false);
        c.toll_settings.types=node->declare_parameter<std::vector<std::string>>("toll_activate_types",c.toll_settings.types);
        // Giving way at junctions (planning/junction_yield.hpp): off, decided and shown only; on, the
        // yield's stop takes part in the stop point and in the hold of route and overtake lane changes,
        // as the lights'. yield_range_m: conflict points this far ahead of the front bumper are
        // watched; yield_margin_s + yield_margin_per_s * the other vehicle's predicted arrival (s): the
        // truck's time in a conflict zone and another vehicle's may not come closer than this (before
        // and after). yield_merge_follow: at a merge into a flow above ours, a vehicle may come behind
        // the truck when it can follow braking at most yield_follow_decel_mps2 (the header's merge rule).
        // The other rules' numbers are in YieldSettings.
        c.yields=node->declare_parameter("yields",false);
        c.yield_settings.range_m=node->declare_parameter("yield_range_m",c.yield_settings.range_m);
        c.yield_settings.margin_s=node->declare_parameter("yield_margin_s",c.yield_settings.margin_s);
        c.yield_settings.margin_per_s=node->declare_parameter("yield_margin_per_s",c.yield_settings.margin_per_s);
        c.yield_settings.merge_follow=node->declare_parameter("yield_merge_follow",c.yield_settings.merge_follow);
        c.yield_settings.follow_decel_mps2=node->declare_parameter("yield_follow_decel_mps2",c.yield_settings.follow_decel_mps2);
        // The user's values (2026-12-11, junction_yield.hpp's YieldSettings says why): the same courtesy at crossings and for
        // a standing vehicle that starts, the deceleration asked rising to yield_follow_decel_max_mps2 between
        // yield_impatience_from_s and yield_impatience_to_s of standing at the yield, a vehicle standing
        // yield_standing_timeout_s near the zone parked or yielding, the margin at most yield_margin_max_s.
        c.yield_settings.cross_follow=node->declare_parameter("yield_cross_follow",c.yield_settings.cross_follow);
        c.yield_settings.follow_decel_max_mps2=node->declare_parameter("yield_follow_decel_max_mps2",c.yield_settings.follow_decel_max_mps2);
        c.yield_settings.impatience_from_s=node->declare_parameter("yield_impatience_from_s",c.yield_settings.impatience_from_s);
        c.yield_settings.impatience_to_s=node->declare_parameter("yield_impatience_to_s",c.yield_settings.impatience_to_s);
        c.yield_settings.standing_timeout_s=node->declare_parameter("yield_standing_timeout_s",c.yield_settings.standing_timeout_s);
        c.yield_settings.margin_max_s=node->declare_parameter("yield_margin_max_s",c.yield_settings.margin_max_s);
        // yield_traffic_stale_s: the traffic GT older than this is unknown, and a flow the truck would
        // have to check is a yield ("traffic unknown") until fresh traffic says go.
        c.yield_settings.traffic_stale_s=node->declare_parameter("yield_traffic_stale_s",c.yield_settings.traffic_stale_s);
        // yield_junction_speed_cap: the truck's time through a junction with drive_speed's junction speed cap
        // (control/junction_speed.hpp), as drive_speed drives it with its junction_speed_cap on (the launcher
        // sets both with its traffic rules switch); off (default), the curve speed rule alone.
        c.yield_settings.junction_speed_cap=node->declare_parameter("yield_junction_speed_cap",c.yield_settings.junction_speed_cap);
        // driving_style: drive_speed's (control/driving_style.hpp, "brisk" or "relaxed") for the truck's motion in the
        // yield, at the ACC's mass estimate.
        const auto style_name=node->declare_parameter<std::string>("driving_style","brisk");
        const auto planner_style=driving_style::named(style_name);
        if(!planner_style) throw std::runtime_error("driving_style must be brisk or relaxed");
        // drive_speed's speed rule for MPPI's scene (planning/mppi_scene.hpp SpeedRule), its parameters of the same
        // names and defaults (control/defaults.hpp): engage autopilot, a limit l with the player's offset,
        // l (1 + speed_offset_percent / 100) + speed_offset_kmh / 3.6 at most max_speed_kmh (autopilot.hpp); else
        // l (1 + speed_limit_tolerance) - speed_limit_margin_mps. The offsets are read for every scene: the launcher
        // sets them on the running node.
        const DrivingParameters drive_defaults;
        const bool pilot_rule=node->declare_parameter<std::string>("engage","autopilot")=="autopilot";
        node->declare_parameter("speed_offset_percent",drive_defaults.speed_offset_percent);
        node->declare_parameter("speed_offset_kmh",drive_defaults.speed_offset_kmh);
        const double max_speed_kmh=node->declare_parameter("max_speed_kmh",drive_defaults.max_speed_kmh);
        const double limit_tolerance=node->declare_parameter("speed_limit_tolerance",drive_defaults.speed_limit_tolerance);
        const double limit_margin_mps=node->declare_parameter("speed_limit_margin_mps",drive_defaults.speed_limit_margin_mps);
        const auto speed_rule=[&]() {
            planning::scene::SpeedRule r;
            if(pilot_rule) {
                r.limit_tolerance=node->get_parameter("speed_offset_percent").as_double()/100;
                r.limit_margin_mps=-node->get_parameter("speed_offset_kmh").as_double()/3.6;
                r.limit_max_mps=max_speed_kmh/3.6;
            } else {r.limit_tolerance=limit_tolerance;r.limit_margin_mps=limit_margin_mps;}
            r.limit_decel_mps2=LimitPreviewSettings{}.deceleration_mps2;
            return r;
        };
        // yield_use_intent (P1-17, junction_yield.hpp's intent rule, junction_intent.hpp): the AI's exit intent
        // from the traffic GT (ets2_msgs 0.8.0). off: not looked at; shadow (default): each timed vehicle's
        // intent and the decision with it go to the debug record and the log, the decision is as off; on: a
        // vehicle judged to leave the prefab before the conflict is no one to give way to, unless its front
        // is within the zone's radius + yield_intent_keep_m of the conflict point. yield_intent_match: how its
        // part in the prefab is found (auto, uid, position).
        {
            // On the command line (yield_use_intent:=off) YAML reads off and on as booleans: false is off, true on.
            rcl_interfaces::msg::ParameterDescriptor any_type;any_type.dynamic_typing=true;
            const auto value=node->declare_parameter("yield_use_intent",rclcpp::ParameterValue(std::string("shadow")),any_type);
            std::optional<planning::YieldSettings::Intent> use;
            if(value.get_type()==rclcpp::ParameterType::PARAMETER_BOOL) use=value.get<bool>()?planning::YieldSettings::Intent::On:planning::YieldSettings::Intent::Off;
            else if(value.get_type()==rclcpp::ParameterType::PARAMETER_STRING) use=planning::intent_use_from(value.get<std::string>());
            const auto match=planning::intent_match_from(node->declare_parameter<std::string>("yield_intent_match","auto"));
            if(!use) throw std::runtime_error("yield_use_intent must be off, shadow or on");
            if(!match) throw std::runtime_error("yield_intent_match must be auto, uid or position");
            c.yield_settings.intent=*use;c.yield_settings.intent_match=*match;
        }
        c.yield_settings.intent_keep_m=node->declare_parameter("yield_intent_keep_m",c.yield_settings.intent_keep_m);
        // The junction entry on C9 (junction_yield.hpp's C9 rules). junction_c9 (default false:
        // the yield rule alone, no speed cap published): the cells, Slow, the approach cap, the creep and deadlock, the
        // defence, and the speed cap on /ets2/planning/speed_cap (std_msgs/Float64, m/s, NaN none; every tick).
        // junction_c9_rear, _slow, _approach, _creep, _defend (default true): each part with junction_c9 (false: as the
        // rule alone). junction_c9_predictor: line (default, the flow lines; the exit intent as yield_use_intent says) or
        // intent (the flow lines narrowed by the AI's plan: yield_use_intent on). junction_c9_compare (default false):
        // the decision without C9 too, in the decision words where it differs and in the debug record.
        c.yield_settings.c9=node->declare_parameter("junction_c9",false);
        c.yield_settings.c9_rear=node->declare_parameter("junction_c9_rear",true);
        c.yield_settings.c9_slow=node->declare_parameter("junction_c9_slow",true);
        c.yield_settings.c9_approach=node->declare_parameter("junction_c9_approach",true);
        c.yield_settings.c9_creep=node->declare_parameter("junction_c9_creep",true);
        c.yield_settings.c9_defend=node->declare_parameter("junction_c9_defend",true);
        c.yield_compare=node->declare_parameter("junction_c9_compare",false);
        {
            const auto predictor=node->declare_parameter<std::string>("junction_c9_predictor","line");
            if(predictor!="line" && predictor!="intent") throw std::runtime_error("junction_c9_predictor must be line or intent");
            c.yield_settings.c9_predictor=predictor;
            if(c.yield_settings.c9 && predictor=="intent") c.yield_settings.intent=planning::YieldSettings::Intent::On;
        }
        for(const double v:{c.yield_settings.range_m,c.yield_settings.margin_s,c.yield_settings.margin_per_s,c.yield_settings.traffic_stale_s,c.yield_settings.follow_decel_mps2,
                            c.yield_settings.intent_keep_m,c.yield_settings.follow_decel_max_mps2,c.yield_settings.impatience_from_s,c.yield_settings.impatience_to_s,
                            c.yield_settings.standing_timeout_s,c.yield_settings.margin_max_s})
            if(!std::isfinite(v) || v<0) throw std::runtime_error("yield_range_m, yield_margin_s, yield_margin_per_s, yield_traffic_stale_s, yield_follow_decel_mps2, yield_intent_keep_m, "
                                                                  "yield_follow_decel_max_mps2, yield_impatience_from_s, yield_impatience_to_s, yield_standing_timeout_s and "
                                                                  "yield_margin_max_s must be finite and nonnegative");
        // Stop signs (planning/stop_sign.hpp): off, decided and shown only; on, the full stop at the
        // junction's stop position takes part in the stop point (reason 5) and in the hold of route
        // and overtake lane changes, as the lights'. Going after it is the junction yield's decision.
        c.stop_signs=node->declare_parameter("stop_signs",false);
        // Obstacles on the lane (planning/obstacle_stop.hpp): on (default), the stop takes part in the stop
        // point and in the hold of route and overtake lane changes; off, decided and shown only. The
        // first blocked point's place blocked on every tick for obstacle_confirm_s within obstacle_still_m
        // makes the stop, obstacle_line_before_m before it; it ends after obstacle_clear_s clear or
        // obstacle_unknown_s without LiDAR.
        c.obstacles=node->declare_parameter("obstacle_stop",true);
        c.obstacle_settings.confirm_s=node->declare_parameter("obstacle_confirm_s",c.obstacle_settings.confirm_s);
        c.obstacle_settings.still_m=node->declare_parameter("obstacle_still_m",c.obstacle_settings.still_m);
        c.obstacle_settings.line_before_m=node->declare_parameter("obstacle_line_before_m",c.obstacle_settings.line_before_m);
        c.obstacle_settings.clear_s=node->declare_parameter("obstacle_clear_s",c.obstacle_settings.clear_s);
        c.obstacle_settings.unknown_s=node->declare_parameter("obstacle_unknown_s",c.obstacle_settings.unknown_s);
        // Where it acts (obstacle_stop.hpp): the line reachable at obstacle_max_decel_mps2. The zones
        // (low_speed_zone.hpp): zone_barrier_before_m, zone_barrier_after_m, zone_yard_margin_m, zone_route_end_m;
        // the company yards from yard_library (the C8 root, bridge/recordings/yards; its yard_game_version
        // folder, else the newest), none without it. zone_speed_kmh: the speed on the spans (0 none).
        c.obstacle_settings.max_decel_mps2=node->declare_parameter("obstacle_max_decel_mps2",c.obstacle_settings.max_decel_mps2);
        c.zone_settings.speed_mps=node->declare_parameter("zone_speed_kmh",c.zone_settings.speed_mps*3.6)/3.6;
        c.zone_settings.barrier_before_m=node->declare_parameter("zone_barrier_before_m",c.zone_settings.barrier_before_m);
        c.zone_settings.barrier_after_m=node->declare_parameter("zone_barrier_after_m",c.zone_settings.barrier_after_m);
        c.zone_settings.yard_margin_m=node->declare_parameter("zone_yard_margin_m",c.zone_settings.yard_margin_m);
        c.zone_settings.route_end_m=node->declare_parameter("zone_route_end_m",c.zone_settings.route_end_m);
        for(const double v:{c.obstacle_settings.confirm_s,c.obstacle_settings.still_m,c.obstacle_settings.line_before_m,c.obstacle_settings.clear_s,c.obstacle_settings.unknown_s,
                            c.obstacle_settings.max_decel_mps2,c.zone_settings.barrier_before_m,c.zone_settings.barrier_after_m,
                            c.zone_settings.yard_margin_m,c.zone_settings.route_end_m,c.zone_settings.speed_mps})
            if(!std::isfinite(v) || v<0) throw std::runtime_error("obstacle_confirm_s, obstacle_still_m, obstacle_line_before_m, obstacle_clear_s, obstacle_unknown_s, "
                                                                  "obstacle_max_decel_mps2, the zone_ distances and zone_speed_kmh must be finite and nonnegative");
        {
            const auto root=node->declare_parameter<std::string>("yard_library","");
            const auto choice=planning::choose_yard_library(root,node->declare_parameter<std::string>("yard_game_version",""));
            planning::YardLibrary library;
            if(!choice.dir.empty() && library.load(choice.dir)) {
                c.yards=planning::yard_areas(library.yards());
                std::cout<<"Low-speed zones: "<<c.yards.size()<<" company yards from "<<choice.dir.string()<<(choice.warning.empty()?"":" ("+choice.warning+")")<<std::endl;
            } else std::cout<<"Low-speed zones: no company yards ("<<(choice.warning.empty()?"the yard library did not load":choice.warning)<<"); barriers, gates and the route's end only"<<std::endl;
        }
        // Where a junction without a stop line has its stop position (the stop sign's and the yield's,
        // world.hpp's junction_conflict_stops): junction_stop_standoff_m before its first conflict's zone
        // as the game's AI keeps it, and back while a front corner is within the other lane's half width
        // plus junction_stop_side_margin_m of another flow's centre line.
        c.junction_stop_settings.zone_standoff_m=node->declare_parameter("junction_stop_standoff_m",c.junction_stop_settings.zone_standoff_m);
        c.junction_stop_settings.side_margin_m=node->declare_parameter("junction_stop_side_margin_m",c.junction_stop_settings.side_margin_m);
        // The turn signal for a junction's turn (junction_yield.hpp's JunctionSignal: max(turn_blinker_before_m,
        // turn_blinker_before_s at the speed) before a blinker span to its end): with turn_blinkers:=true
        // and commanding, published as -2/2 (a lane change's own signal first); off, shown in the status only.
        c.turn_blinkers=node->declare_parameter("turn_blinkers",false);
        c.junction_signal.before_m=node->declare_parameter("turn_blinker_before_m",c.junction_signal.before_m);
        c.junction_signal.before_s=node->declare_parameter("turn_blinker_before_s",c.junction_signal.before_s);
        // (A standoff below minus half the zone leaves the corner rule alone; it only has to be finite.)
        if(!std::isfinite(c.junction_stop_settings.zone_standoff_m)) throw std::runtime_error("junction_stop_standoff_m must be finite");
        for(const double v:{c.junction_stop_settings.side_margin_m,c.junction_signal.before_m,c.junction_signal.before_s})
            if(!std::isfinite(v) || v<0) throw std::runtime_error("junction_stop_side_margin_m, turn_blinker_before_m and turn_blinker_before_s must be finite and nonnegative");
        // Back to the right lane after overtaking (KeepRightReady): nobody slower within this range
        // ahead in the right lane, for this long.
        c.keep_right.range_m=node->declare_parameter("keep_right_range_m",c.keep_right.range_m);
        c.keep_right.hold_s=node->declare_parameter("keep_right_hold_s",c.keep_right.hold_s);
        if(!std::isfinite(c.keep_right.range_m) || c.keep_right.range_m<0 || !std::isfinite(c.keep_right.hold_s) || c.keep_right.hold_s<0)
            throw std::runtime_error("keep_right_range_m and keep_right_hold_s must be finite and nonnegative");
        // The learned policy (docs/38): off (default), shadow or command; the model file; the action
        // set given to the model (lane: actions 3-6 masked; all: they are recorded, never applied).
        // policy_time_gap_s: drive_speed's following_time_s (AssistState does not carry it);
        // policy_cruise_max_kmh: the set speed's ceiling without a speed limit.
        c.policy=node->declare_parameter<std::string>("policy","off");
        if(c.policy!="off" && c.policy!="shadow" && c.policy!="command") throw std::runtime_error("policy must be off, shadow or command");
        const auto policy_model=node->declare_parameter<std::string>("policy_model","");
        const auto policy_actions=planning::policy::action_set_from(node->declare_parameter<std::string>("policy_actions","lane"));
        if(!policy_actions) throw std::runtime_error("policy_actions must be lane or all");
        const double policy_time_gap_s=node->declare_parameter("policy_time_gap_s",1.3);
        const double policy_cruise_max_mps=node->declare_parameter("policy_cruise_max_kmh",100.0)/3.6;
        if(!std::isfinite(policy_time_gap_s) || policy_time_gap_s<=0 || !std::isfinite(policy_cruise_max_mps) || policy_cruise_max_mps<=0)
            throw std::runtime_error("policy_time_gap_s and policy_cruise_max_kmh must be finite and positive");
        // Commanding, its lane changes go out as the planner's turn signal.
        if(c.policy=="command") command=true;
        // The debug record (planner_debug.hpp); with it the yield decision keeps what it looked at.
        const bool debug_on=node->declare_parameter("debug",true);
        c.trace=debug_on;
        planning::policy::Model model;
        planning::policy::Decisions decisions;
        decisions.action_set=*policy_actions;
        if(c.policy!="off") {
            if(model.load(policy_model))
                std::cout<<"Policy ("<<c.policy<<"): "<<policy_model<<", action set "<<(model.action_set().empty()?"?":model.action_set())
                         <<", given "<<(*policy_actions==planning::policy::ActionSet::Lane?"lane":"all")<<" -> /ets2/planning/policy"<<std::endl;
            else std::cout<<"Policy ("<<c.policy<<") unavailable: "<<model.error()<<" (the tree decides alone)"<<std::endl;
        }
        // MPPI: off (default), shadow or drive; the child's command line from mppi_python (apps/learn/.venv-cuda's
        // python.exe), mppi_script (apps/sim/python/traj_policy.py), mppi_device (cuda or cpu), mppi_samples and
        // mppi_args (more traj_policy.py mppi options, e.g. --set name=value); its stderr and its per-call log
        // (--log) go to mppi_log_dir (default: the working folder).
        const auto mppi_mode=node->declare_parameter<std::string>("mppi","off");
        if(mppi_mode!="off" && mppi_mode!="shadow" && mppi_mode!="drive") throw std::runtime_error("mppi must be off, shadow or drive");
        const auto mppi_python=node->declare_parameter<std::string>("mppi_python","");
        const auto mppi_script=node->declare_parameter<std::string>("mppi_script","");
        const auto mppi_device=node->declare_parameter<std::string>("mppi_device","cuda");
        const auto mppi_samples=node->declare_parameter<int64_t>("mppi_samples",2048);
        const auto mppi_args=node->declare_parameter<std::string>("mppi_args","");
        const auto lane_shadow=node->declare_parameter<std::string>("mppi_lane_shadow","");
        const auto prepare_shadow=node->declare_parameter<std::string>("mppi_prepare_shadow","");
        const auto mppi_log_dir=node->declare_parameter<std::string>("mppi_log_dir","");
        // mppi_pause (settable while running, ros2 param set /ets2_planner mppi_pause true): no scenes go to the child,
        // which keeps its GPU memory (the GPU budget's OFF phases, apps/learn/mppi/README.md).
        node->declare_parameter("mppi_pause",false);
        if(mppi_mode!="off" && (mppi_python.empty() || mppi_script.empty())) throw std::runtime_error("mppi needs mppi_python and mppi_script");
        if(mppi_device!="cuda" && mppi_device!="cpu") throw std::runtime_error("mppi_device must be cuda or cpu");
        if(mppi_samples<16) throw std::runtime_error("mppi_samples must be at least 16");
        // mppi:=drive: MPPI's lever takes the place of the tree's lane change command (planning::published_lever), so
        // the planner commands the turn signal.
        if(mppi_mode=="drive") command=true;
        // mppi_near (default true; with mppi on): the occupancy node's near grid (/ets2/perception/occupancy_near,
        // which it builds only while it has a subscriber) kept in a local map (perception/local_map.hpp), given to
        // MPPI as the scene's "near" field while a grid came within 1 s (planning/mppi_scene.hpp near_if_fresh).
        const bool mppi_near=node->declare_parameter("mppi_near",true) && mppi_mode!="off";
        const planning::scene::NearSettings near_settings;
        // mppi_lever_max_age_s: MPPI's lever counts while its scene is at most this old. Longer than drive_speed's
        // mppi_max_age_s so a late answer does not hand the lane change command to the tree between two answers.
        mppi::Settings lever_settings{1.0};
        lever_settings.max_age_s=node->declare_parameter("mppi_lever_max_age_s",lever_settings.max_age_s);
        if(!std::isfinite(lever_settings.max_age_s) || lever_settings.max_age_s<=0) throw std::runtime_error("mppi_lever_max_age_s must be finite and positive");
        c.commands_signal=command;
        const planning::policy::ModelFunction run_model=[&model](const float* obs,const float* mask) {return model.run(obs,mask);};
        const auto started=Clock::now();
        const auto seconds=[&](Clock::time_point t) {return std::chrono::duration<double>(t-started).count();};
        // GT adapter: messages into the world model, each with its arrival time for staleness.
        ets2_msgs::msg::AssistState::SharedPtr assist;Clock::time_point assist_time{},pose_time{},traffic_time{},blocked_time{},trailer_time{};
        bool traffic_received=false;   // a usable TrafficState (World::traffic_age_s is infinite before)
        long long path_s_id=-1;double path_s_last=NAN;   // the followed lane's path_id and path_s of the last tick
        int last_signal=0;
        // The road's speed limit (PowertrainState, 0 none, NaN unknown) for the policy's observation.
        double speed_limit=NAN;Clock::time_point speed_limit_time{};
        auto as=node_io::subscribe<ets2_msgs::msg::AssistState>(*node,"/ets2/drive/assist",rclcpp::QoS(10),
            [&](ets2_msgs::msg::AssistState::SharedPtr m){assist=std::move(m);assist_time=Clock::now();});
        auto ps=node_io::subscribe<ets2_msgs::msg::PowertrainState>(*node,"/ets2/vehicle/powertrain",rclcpp::QoS(1),[&](ets2_msgs::msg::PowertrainState::SharedPtr m) {
            const int signal=m->turn_signal_left!=m->turn_signal_right?(m->turn_signal_left?-1:1):0;
            if(signal!=last_signal) {last_signal=signal;c.signal_since=seconds(Clock::now());}
            c.w.signal=signal;
            speed_limit=m->speed_limit_mps;speed_limit_time=Clock::now();
        });
        // MPPI's ego: the acceleration and yaw rate (base_link), the axle geometry (the relay's latched
        // /ets2/sensors/config and the wheels on the ground, as drive_speed's), the fifth wheel and the trailer's
        // kingpin and wheels (/ets2/vehicle/configuration) and the trailer's heading.
        double ego_accel=0,ego_yaw_rate=0,trailer_yaw=NAN;
        std::optional<AxleConfig> axles;std::map<uint32_t,bool> grounded;
        ets2_msgs::msg::VehicleConfiguration::SharedPtr vehicle_config;
        ets2_msgs::msg::TrailerState::SharedPtr trailers;Clock::time_point trailers_time{};
        control::RigModel trailer_geometry;
        auto vs=node_io::subscribe<ets2_msgs::msg::VehicleState>(*node,"/ets2/vehicle/state",rclcpp::QoS(1),[&](ets2_msgs::msg::VehicleState::SharedPtr m) {
            c.w.speed=m->speed_mps;ego_accel=m->acceleration_base_mps2[0];ego_yaw_rate=m->angular_velocity_base_radps[2];
        });
        auto cs=mppi_mode=="off"?nullptr:node_io::subscribe<std_msgs::msg::String>(*node,"/ets2/sensors/config",rclcpp::QoS(1).transient_local(),[&](std_msgs::msg::String::SharedPtr m) {
            try {axles=axle_config(nlohmann::json::parse(m->data));} catch(const std::exception&) {}   // a copy that does not parse keeps the known geometry
        });
        auto ws=mppi_mode=="off"?nullptr:node_io::subscribe<ets2_msgs::msg::WheelState>(*node,"/ets2/wheels/state",rclcpp::QoS(1),[&](ets2_msgs::msg::WheelState::SharedPtr m) {
            if(m->index.size()==m->on_ground.size()) for(size_t i=0;i<m->index.size();++i) grounded[m->index[i]]=m->on_ground[i];
        });
        auto vcs=node_io::subscribe<ets2_msgs::msg::VehicleConfiguration>(*node,"/ets2/vehicle/configuration",rclcpp::QoS(1).transient_local(),
            [&](ets2_msgs::msg::VehicleConfiguration::SharedPtr m){trailer_geometry=control::configured_rig({},*m);vehicle_config=std::move(m);});
        auto tss=node_io::subscribe<ets2_msgs::msg::TrailerState>(*node,"/ets2/vehicle/trailers",rclcpp::QoS(1),
            [&](ets2_msgs::msg::TrailerState::SharedPtr m){trailers=std::move(m);trailers_time=Clock::now();});
        auto es=node_io::subscribe<geometry_msgs::msg::PoseStamped>(*node,"/ets2/ground_truth/ego/pose",rclcpp::QoS(1),[&](geometry_msgs::msg::PoseStamped::SharedPtr m) {
            const auto& p=m->pose.position;const auto& q=m->pose.orientation;
            c.w.x=p.x;c.w.y=p.y;c.w.z=p.z;c.w.yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));pose_time=Clock::now();
        });
        auto ts=node_io::subscribe<ets2_msgs::msg::TrafficState>(*node,"/ets2/ground_truth/traffic",rclcpp::QoS(1),[&](ets2_msgs::msg::TrafficState::SharedPtr m) {
            c.w.objects.clear();c.w.parked.clear();c.w.intents.clear();c.w.intents_known=false;
            const auto n=m->id.size();
            if(!m->available || m->x.size()!=n || m->y.size()!=n || m->yaw.size()!=n || m->speed_mps.size()!=n ||
               m->length_m.size()!=n || m->width_m.size()!=n) return;
            for(size_t i=0;i<n;++i) {
                // AI trailers are entries of their own (core 0.65.0): one more box each. The new
                // arrays (accel, towed_by, model, kind) may be empty from an older relay.
                c.w.objects.push_back({m->id[i],m->x[i],m->y[i],m->yaw[i],m->speed_mps[i],m->length_m[i],m->width_m[i],
                                       i<m->z.size()?m->z[i]:NAN,i<m->height_m.size()?m->height_m[i]:NAN,i<m->towed_by.size()?m->towed_by[i]:0,
                                       i<m->accel_mps2.size()?m->accel_mps2[i]:NAN});
                // Parked vehicles and trailers (core 0.66.0): no traffic for the yield.
                if(i<m->kind.size() && (m->kind[i]=="parked_vehicle" || m->kind[i]=="parked_trailer")) c.w.parked.push_back(m->id[i]);
            }
            // The AI's intent (core 0.69.0, ets2_msgs 0.8.0): none from an older core or relay (the junction
            // yield then judges no intent), only with the yield's intent looked at.
            if(c.yield_settings.intent!=planning::YieldSettings::Intent::Off)
                if(auto intents=planning::intents_from_message(*m)) {c.w.intents=std::move(*intents);c.w.intents_known=true;}
            traffic_time=Clock::now();traffic_received=true;
        });
        // The game's gameplay events (core 0.67.0 with loader 0.49.0; one JSON object per message,
        // its "id" the SDK's): a toll paid ends the manual booth's presses (toll_activate.hpp).
        auto gs=node_io::subscribe<std_msgs::msg::String>(*node,"/ets2/game/events",rclcpp::QoS(50),[&](std_msgs::msg::String::SharedPtr m) {
            try {
                if(planning::json_string(nlohmann::json::parse(m->data),"id")=="player.tollgate.paid") {
                    c.toll.paid_event();
                    std::cout<<"Game event: toll paid"<<std::endl;
                }
            } catch(const std::exception&) {}
        });
        // A connected trailer (the relay sends its pose only then) puts the lane change gap's rear
        // 15 m behind the truck, as in drive_speed.
        auto trs=node_io::subscribe<geometry_msgs::msg::PoseStamped>(*node,"/ets2/ground_truth/trailer/pose",rclcpp::QoS(1),
            [&](geometry_msgs::msg::PoseStamped::SharedPtr m) {
                const auto& q=m->pose.orientation; // drive_speed ignores an invalid one the same way
                if(m->header.frame_id=="world" && std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w)) {
                    trailer_time=Clock::now();trailer_yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
                }
            });
        perception::LocalObstacleMap near_map;Clock::time_point near_time{};bool near_received=false,said_near=false;
        auto ns=!mppi_near?nullptr:node_io::subscribe<nav_msgs::msg::OccupancyGrid>(*node,"/ets2/perception/occupancy_near",rclcpp::QoS(1),
            [&](nav_msgs::msg::OccupancyGrid::SharedPtr m) {
                const auto now=Clock::now();
                const auto& o=m->info.origin.position;const double half=m->info.resolution/2;
                const bool pose_fresh=now-pose_time<=500ms;
                near_map.integrate(perception::grid_frame(*m,pose_fresh?c.w.x:o.x+m->info.width*half,pose_fresh?c.w.y:o.y+m->info.height*half),seconds(now));
                near_time=now;near_received=true;
            });
        auto bs=node_io::subscribe<std_msgs::msg::Float32>(*node,"/ets2/perception/blocked_m",rclcpp::QoS(1),[&](std_msgs::msg::Float32::SharedPtr m){c.w.blocked_m=m->data;blocked_time=Clock::now();});
        // The game's traffic lights near the truck (core 0.65.0): the latest message's entries, joined
        // to the lane's traffic_light events by key every tick. A message with misaligned arrays or
        // not available counts as one without entries.
        // Positions (x, y) only when the message's arrays carry them (the barriers' position match).
        // Such a message is no list of what the game has: it reaches nowhere (semaphores_usable false,
        // World::semaphores_reach_m 0), so no light is taken for one the game does not have.
        std::vector<planning::SemaphoreEntry> semaphores;Clock::time_point semaphores_time{};bool semaphores_received=false,semaphores_usable=false;
        auto ss=node_io::subscribe<ets2_msgs::msg::SemaphoreState>(*node,"/ets2/ground_truth/semaphores",rclcpp::QoS(1),[&](ets2_msgs::msg::SemaphoreState::SharedPtr m) {
            semaphores.clear();semaphores_time=Clock::now();semaphores_received=true;semaphores_usable=false;
            const auto n=m->prefab_uid.size();
            if(!m->available || m->number.size()!=n || m->kind.size()!=n || m->state.size()!=n || m->time_remaining_s.size()!=n || m->green_s.size()!=n ||
               m->amber_s.size()!=n || m->red_s.size()!=n || m->red_amber_s.size()!=n || m->cycle_s.size()!=n || m->offset_s.size()!=n) return;
            semaphores_usable=true;
            const bool placed=m->x.size()==n && m->y.size()==n,turned=placed && m->yaw.size()==n;
            for(size_t i=0;i<n;++i)
                semaphores.push_back({m->prefab_uid[i],m->number[i],m->kind[i],m->state[i],m->time_remaining_s[i],m->green_s[i],m->amber_s[i],
                                      m->red_s[i],m->red_amber_s[i],m->cycle_s[i],m->offset_s[i],placed?m->x[i]:NAN,placed?m->y[i]:NAN,turned?m->yaw[i]:NAN});
        });
        auto status=node_io::advertise<ets2_msgs::msg::BehaviorStatus>(*node,"/ets2/planning/behavior",rclcpp::QoS(1));
        auto stop_point=node_io::advertise<ets2_msgs::msg::StopPoint>(*node,"/ets2/planning/stop",rclcpp::QoS(1));
        auto turn_signal=node_io::advertise<std_msgs::msg::Int8>(*node,"/ets2/planning/turn_signal",rclcpp::QoS(1));
        auto policy_record=node_io::advertise<std_msgs::msg::String>(*node,"/ets2/planning/policy",rclcpp::QoS(10));
        auto activate=node_io::advertise<std_msgs::msg::UInt32>(*node,"/ets2/planning/activate",rclcpp::QoS(1));
        auto debug_topic=node_io::advertise<std_msgs::msg::String>(*node,"/ets2/planning/debug",rclcpp::QoS(10));
        auto mppi_topic=mppi_mode=="off"?nullptr:node_io::advertise<std_msgs::msg::String>(*node,"/ets2/planning/mppi",rclcpp::QoS(10));
        const auto steady_ns=[](Clock::time_point t) {return int64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count());};
        // MPPI's newest lever (control/mppi_drive.hpp's LeverWatch), written by the child's thread.
        std::mutex lever_mutex;mppi::LeverWatch lever_watch;
        auto sample_topic=mppi_topic?node_io::advertise<std_msgs::msg::String>(*node,"/ets2/planning/mppi_samples",rclcpp::QoS(1).best_effort()):nullptr;
        std::unique_ptr<SamplePipe> sample_pipe;
        std::unique_ptr<MppiChild> mppi;
        if(mppi_topic) {
            const std::time_t wall=std::time(nullptr);std::tm local{};
#ifdef _WIN32
            localtime_s(&local,&wall);
#else
            localtime_r(&wall,&local);
#endif
            char stamp[32];std::strftime(stamp,sizeof stamp,"%Y%m%d-%H%M%S",&local);
            const auto dir=std::filesystem::path(mppi_log_dir.empty()?".":mppi_log_dir);
            const auto base=(dir/(std::string("mppi-")+stamp)).string();
            // -E: the ROS environment's PYTHONPATH (the pixi Python's site-packages) breaks another Python's numpy.
            std::string child_command=LineProcess::quote(mppi_python)+" -E "+LineProcess::quote(mppi_script)+" mppi --device "+mppi_device+" --samples "+std::to_string(mppi_samples)
                                +" --log "+LineProcess::quote(base+".jsonl.gz");
            sample_pipe=std::make_unique<SamplePipe>();
            if(!sample_pipe->name().empty()) child_command+=" --sample-pipe "+LineProcess::quote(sample_pipe->name());
            if(!mppi_args.empty()) child_command+=" "+mppi_args;
            if(!lane_shadow.empty()) child_command+=" --lane-shadow "+LineProcess::quote(lane_shadow);
            if(!prepare_shadow.empty()) child_command+=" --prepare-shadow "+LineProcess::quote(prepare_shadow);
            mppi=std::make_unique<MppiChild>(MppiChild::Settings{child_command,base+".log",mppi_mode},
                [mppi_topic,&lever_mutex,&lever_watch](const nlohmann::json& m) {
                    {std::lock_guard lock(lever_mutex);lever_watch.receive(m);}
                    std_msgs::msg::String text;text.data=m.dump();mppi_topic->publish(text);
                },
                [steady_ns] {return steady_ns(Clock::now());});
            std::cout<<"MPPI ("<<mppi_mode<<"): scenes at 10 Hz to "<<child_command<<" -> /ets2/planning/mppi"<<(mppi_mode=="drive"?" (drive_speed's mppi_drive applies them)":"")
                     <<(mppi_near?"; the near grid (/ets2/perception/occupancy_near)":"")<<std::endl;
        }
        // The objects' past and the scene file's junction curves for MPPI's scene.
        planning::scene::Past mppi_past;std::vector<planning::scene::Lane> scene_lanes;bool said_mppi_wait=false;
        double next_lane_shadow=0;
        planning::policy::SpeedPreparation preparation;
        auto speed_cap=node_io::advertise<std_msgs::msg::Float64>(*node,"/ets2/planning/speed_cap",rclcpp::QoS(1));

        BT::BehaviorTreeFactory factory;
        planning::register_nodes(factory,c);
        auto tree=factory.createTreeFromFile(tree_file);
        std::vector<std::pair<const BT::TreeNode*,int>> nodes;
        flatten(tree.rootNode(),-1,nodes);
        TickRecorder recorder(tree.rootNode());
        ets2_msgs::msg::BehaviorStatus message;
        for(const auto& [n,parent]:nodes) {message.node_name.push_back(n->name());message.node_kind.push_back(n->registrationName());message.node_parent.push_back(parent);}
        for(const auto* name:planning::LaneChangeFsm::names) message.fsm_state.push_back(name);
        message.shadow=!command;
        std::cout<<(command?"Planner (commands the turn signal): ":"Planner (shadow): ")<<tree_file<<", "<<nodes.size()<<" nodes -> /ets2/planning/behavior"
                 <<"; stops -> /ets2/planning/stop: traffic lights "<<(c.signals?"on":"shown only")<<", barriers "<<(c.barriers?"on":"shown only")
                 <<", destination "<<(c.destination_stops?"on":"shown only")<<", junction yields "<<(c.yields?"on":"shown only")
                 <<", stop signs "<<(c.stop_signs?"on":"shown only")<<", obstacles "<<(c.obstacles?"on":"shown only")<<" (AI exit intent in the yield: "<<planning::intent_use_name(c.yield_settings.intent)
                 <<(c.yield_settings.intent==planning::YieldSettings::Intent::Off?"":std::string(", match ")+planning::intent_match_name(c.yield_settings.intent_match))<<")"
                 <<"; junction turn signals "<<(c.turn_blinkers && command?"on":"shown only")
                 <<"; manual toll booths "<<(c.toll_activate && c.barriers?"paid -> /ets2/planning/activate":"shown only")<<std::endl;

        auto next_lanes=Clock::now();std::string last_decision,last_policy_error,said_no_lane;
        double last_limit_s=NAN,last_limit_mps=NAN;   // the limit ahead last said in the log
        uint64_t red_passed_uid=0;uint32_t red_passed_number=0;   // the red last said passed in the log
        planning::Context::Stop said_stop;            // the stop in force last said in the log
        uint64_t said_yield_vehicle=0,said_yield_prefab=0;   // the yield last said in the log
        double said_cap=INFINITY;bool said_zone_cap=false;   // the speed cap last said in the log, whether the zone's
        bool said_obstacle_acts=false,said_released=false;   // the obstacle stop's acting and the driver's release, as last said
        uint64_t said_intent_vehicle=0,said_intent_prefab=0; // the yield the other way last said (P1-17)
        planning::policy::LaneFileFacts lane_facts;
        // The three lane files as last read, whether read yet, drive_speed's lane in use they were last read for, the file the
        // world's lane comes from, and the lane followed last said in the log.
        planning::LaneFiles lane_files;bool lanes_read=false;std::pair<long long,int> lanes_read_for{0,0};int lane_followed=0;
        std::tuple<int,long long,long long,int> said_lane_in_use{2,0,0,0};
        const auto file_word=[](int side) {return side<0?"left":side>0?"right":"followed";};
        std::tuple<int,planning::LeverBy,std::optional<int>,int,bool> said_lever{0,planning::LeverBy::None,std::nullopt,0,false};   // the lever last said in the log
        auto timer=node_io::wall_timer(*node,100ms,[&] {
            const auto now=Clock::now();
            auto& w=c.w;
            w.t=seconds(now);
            // drive_speed's state is current only while it publishes (an armed session).
            const bool live=assist && now-assist_time<=500ms;
            w.acc=live && assist->acc_active;w.lcc=live && assist->lcc_state!=0;w.driver_throttle=live && assist->driver_throttle;
            w.set_speed=live?assist->set_speed_mps:0;w.grade=live && std::isfinite(assist->grade)?assist->grade:0;
            if(live) w.brake_factor=rig_brake_factor(assist->mass_kg);   // the ACC's mass estimate (0 without the MPC ACC)
            planning::apply_style(c.yield_settings,driving_style::at_mass(*planner_style,live?assist->mass_kg:NAN));
            // The lead is a vehicle (P1-12): AssistState's lead is the ACC's, also drive_speed's virtual cars
            // (the lane end, the stop line) and a vehicle beyond 150 m, which carry lead_id 0. Before, a
            // stop line in force counted for the collision branch, SlowLead and the policy's lead inputs
            // (the city simulator gives the planner vehicles only).
            w.lead=live && assist->lead_valid && assist->lead_id!=0;
            w.lead_gap=w.lead?assist->lead_gap_m:0;w.lead_speed=w.lead?assist->lead_speed_mps:0;w.lead_id=w.lead?assist->lead_id:0;
            // A session that ends (no more AssistState) during a lane change interrupts it.
            w.change_interrupted=live?assist->lane_change_interrupted:w.change_active;
            w.change_request=live?assist->lane_change_request:0;w.change_active=live?assist->lane_change_active:0;
            w.signal_by=live?assist->turn_signal_by:(w.signal!=0?1:0);w.signal_cancelled=live && assist->turn_signal_cancelled;
            // Keep drive_speed's clearance beyond the rear bumper when the articulated rig is longer.
            const auto chain=trailers && now-trailers_time<=200ms?control::connected_trailers(*trailers,w.yaw):control::ConnectedTrailers{};
            const bool two=chain.pose_count==2 && trailer_geometry.trailer_count()==2;
            const bool coupled=two || (now-trailer_time<=200ms && std::isfinite(trailer_yaw));
            const double rear=trailer_geometry.trailer_rear_behind_base_m();
            w.gap_front_m=live && assist->truck_front_m>0?assist->truck_front_m:6;
            w.gap_rear_m=coupled?lane_gap_rear_trailer_m+(rear-control::RigModel{}.trailer_rear_behind_base_m()):lane_gap_rear_cab_m;
            w.body_rear_m=coupled && trailer_geometry.trailer_count()>1?rear:planning::body_rear_m(coupled);
            if(now-traffic_time>500ms) {w.objects.clear();w.parked.clear();w.intents.clear();w.intents_known=false;}
            w.traffic_age_s=traffic_received?std::chrono::duration<double>(now-traffic_time).count():INFINITY;
            if(now-blocked_time>500ms) w.blocked_m=NAN;
            // drive_speed's lane in use while it publishes and the GT pose is current: its path, file and the truck's
            // offset from it. The world's lane is the file's that holds it (planning/lane_files.hpp).
            std::optional<planning::LaneInUse> in_use;
            if(live && assist->lane_path_id && now-pose_time<=500ms) in_use=planning::LaneInUse{assist->lane_path_id,assist->lane_source,assist->lateral_offset_m};
            // A lane in use under a path id none of the files read has: the files again at once, once per lane named.
            if(in_use && lanes_read && std::make_pair(in_use->path_id,in_use->side)!=lanes_read_for) {
                bool known=false;
                for(const auto& f:lane_files) known=known || (f.lane && f.lane->path_id==in_use->path_id);
                if(!known) next_lanes=now;
            }
            // The provider's lanes, once a second; the truck's place on the followed lane every tick.
            const bool read_now=!path_file.empty() && now>=next_lanes;
            if(read_now) {
                next_lanes=now+1s;
                lane_files=planning::read_lane_files(path_file);lanes_read=true;
                if(in_use) lanes_read_for={in_use->path_id,in_use->side};
            }
            if(lanes_read) {
                const int followed=planning::lane_in_use_file(lane_files,in_use,w.x,w.y);
                if(read_now || followed!=lane_followed) {
                    // Junctions without a stop line stop before their first conflict point (the stop sign's and the yield's
                    // stop position, Junction::stop_s); the lanes beside with their lights, barriers and junctions for the
                    // stop point on those lanes (StopPoint's other_path_id/other_s).
                    planning::load_world_lanes(w,lane_files,followed,c.junction_stop_settings);
                    lane_followed=followed;
                    const auto& data=planning::lane_file(lane_files,followed).data;
                    lane_facts=planning::policy::lane_file_facts(data);
                    if(w.lane_end_reason=="no_lane") {
                        std::string msg="no lane";
                        if(data.contains("no_lane") && data.at("no_lane").is_object()) {
                            const auto& nl=data.at("no_lane");
                            msg+=": "+nl.value("reason",std::string("off_lane"));
                            if(nl.contains("distance_m") && nl.at("distance_m").is_number()) {
                                char buf[40];std::snprintf(buf,sizeof buf,", %.1f m",nl.at("distance_m").get<double>());msg+=buf;
                            }
                        }
                        if(msg!=said_no_lane) {std::cout<<"Lane file: "<<msg<<std::endl;said_no_lane=msg;}
                    } else if(w.lane) said_no_lane.clear();
                }
                // The lane the planner follows, when it or drive_speed's lane changes: its file and path, drive_speed's.
                const auto said=std::make_tuple(followed,w.lane?w.lane->path_id:0LL,in_use?in_use->path_id:0LL,in_use?in_use->side:0);
                if(said!=said_lane_in_use) {
                    std::cout<<std::fixed<<std::setprecision(2)<<"Lane followed: ";
                    if(w.lane) std::cout<<"path "<<w.lane->path_id<<" from the "<<file_word(followed)<<" file";
                    else std::cout<<"none";
                    std::cout<<" (files: left "<<(lane_files[0].lane?lane_files[0].lane->path_id:0)<<", followed "<<(lane_files[1].lane?lane_files[1].lane->path_id:0)
                             <<", right "<<(lane_files[2].lane?lane_files[2].lane->path_id:0)<<"); drive_speed's lane in use: ";
                    if(in_use) std::cout<<"path "<<in_use->path_id<<" from the "<<file_word(in_use->side)<<" file, the truck "<<in_use->offset<<" m off it";
                    else std::cout<<"none";
                    if(w.lane && w.lane->points.size()>=2) {const auto p=w.lane->ego_projection(w.x,w.y,NAN,0,w.yaw);std::cout<<"; the truck "<<w.lane->offset(w.x,w.y,p.s)<<" m off the followed lane";}
                    std::cout<<std::defaultfloat<<std::endl;
                    said_lane_in_use=said;
                }
            }
            if(read_now) {
                // The provider's scene file (<name>.scene.json): its junction curves for MPPI's lanes.
                if(mppi) {
                    scene_lanes.clear();
                    try {
                        scene_lanes=planning::scene::scene_file_lanes(planning::read_map_json(side_file(path_file,"scene")),w.lane?w.lane->width:3.5);
                    } catch(const std::exception&) {}
                }
                // The GPS route's end (the provider's --game-route file next to the lane file,
                // <name>.route.json). A missing, unavailable or half-written file gives none.
                w.route_goal.reset();
                try {
                    w.route_goal=planning::route_goal_from_json(planning::read_map_json(side_file(path_file,"route")));
                } catch(const std::exception&) {}
            }
            if(w.lane && now-pose_time<=500ms) {
                w.path_s=planning::lane_path_s(*w.lane,w.x,w.y,w.lane->path_id==path_s_id?path_s_last:NAN,20,w.yaw);
                path_s_id=w.lane->path_id;path_s_last=w.path_s;
            }
            // The game's speed limit now (0 none), unknown after 1 s without one.
            w.speed_limit_mps=now-speed_limit_time<=1s && std::isfinite(speed_limit)?speed_limit:NAN;
            w.semaphores_age_s=semaphores_received?std::chrono::duration<double>(now-semaphores_time).count():INFINITY;
            // A full list (64 entries) does not reach beyond its farthest entry (signal_stop.hpp).
            w.semaphores_reach_m=semaphores_usable?planning::semaphore_reach(semaphores,w.x,w.y):0.0;
            planning::join_semaphores(w.lights,semaphores);
            planning::join_barriers(w.barriers,semaphores,w.lane,c.barrier_settings.match_m);
            planning::add_gate_barriers(w.barriers,semaphores,w.lane,c.barrier_settings.match_m,c.barrier_settings.gate);
            planning::join_conflict_signals(w.conflicts,semaphores);
            // The policy's decision (once a second), before the tree that acts on it.
            if(c.policy!="off") {
                planning::policy::ObservationExtras extras;
                const auto lanes=planning::policy::lane_numbers(lane_facts,w);
                extras.lane_index=lanes.index;extras.lane_count=lanes.count;
                extras.time_gap_s=policy_time_gap_s;
                const double limit=now-speed_limit_time<=1s && std::isfinite(speed_limit) && speed_limit>0?speed_limit:0;
                extras.speed_limit_mps=limit;
                extras.set_speed_ceiling_mps=planning::policy::set_speed_ceiling(limit,policy_cruise_max_mps);
                extras.lane_end_m=planning::policy::lane_end_distance(lane_facts,w);
                decisions.before_tick(c,extras,run_model);
            }
            // MPPI's lever while its newest answer is fresh: in drive it takes the place of the tree's lane change
            // command (planning::published_lever); in shadow it is recorded beside the tree's.
            std::optional<int> mppi_lever,newest_lever;std::string mppi_branch;
            if(mppi) {
                std::lock_guard lock(lever_mutex);
                mppi_lever=lever_watch.at(steady_ns(now),lever_settings);newest_lever=lever_watch.lever;mppi_branch=lever_watch.branch;
            }
            // MPPI chooses no lane while it cannot drive: its lever counts only while drive_speed is armed and LCC steers
            // or searches, not while LCC yields to the driver's steering, with LCC off or in the standby (no AssistState).
            // The tree's command then, and after the handback MPPI's scene starts from the lane drive_speed took.
            // Nor in a barrier's plaza, where no lane change of the tree starts either (NotInBarrierPlaza).
            const char* lever_held=!live?"the standby":assist->lcc_state==uint8_t(Lcc::Yield)?"the driver steers":assist->lcc_state==uint8_t(Lcc::Off)?"LCC off":
                                   planning::barrier_plaza(c.w,c.zone_settings)?"a barrier's plaza":nullptr;
            c.planner_lever=mppi_mode=="drive" && !lever_held?mppi_lever:std::nullopt;
            c.begin();recorder.seen.clear();
            tree.tickOnce();
            c.end();
            if(auto record=decisions.after_tick(c)) {
                std_msgs::msg::String text;text.data=planning::policy::record_json(*record,decisions).dump();
                policy_record->publish(text);
                if(!record->output.ok && record->output.error!=last_policy_error) std::cout<<"Policy unavailable: "<<record->output.error<<std::endl;
                last_policy_error=record->output.ok?"":record->output.error;
            }
            message.header.stamp=node->now();message.header.frame_id="";
            message.node_status.assign(nodes.size(),0);
            for(size_t i=0;i<nodes.size();++i) {
                const auto found=recorder.seen.find(nodes[i].first);
                const auto s=found!=recorder.seen.end()?found->second:nodes[i].first->status();
                message.node_status[i]=s==BT::NodeStatus::RUNNING?1:s==BT::NodeStatus::SUCCESS?2:s==BT::NodeStatus::FAILURE?3:0;
            }
            message.fsm_active=c.fsm.state();message.fsm_note=c.fsm.note();message.decision=c.decision;
            // The lower speed limit ahead ("limit 60 in 180 m") after the decision words: on the board
            // only (its distance changes every tick); the log says each new one once.
            if(const auto ahead=planning::limit_ahead(w)) {
                message.decision+=(message.decision.empty()?"":"; ")+planning::limit_ahead_text(*ahead);
                if(ahead->s!=last_limit_s || ahead->limit_mps!=last_limit_mps)
                    std::cout<<"Speed limit ahead: "<<planning::limit_ahead_text(*ahead)<<" (s="<<ahead->s<<")"<<std::endl;
                last_limit_s=ahead->s;last_limit_mps=ahead->limit_mps;
            } else last_limit_s=last_limit_mps=NAN;
            // The policy's running counts (or why it is unavailable) after the decision words.
            if(const auto policy=decisions.status(c.policy);!policy.empty()) message.decision+=(message.decision.empty()?"":"; ")+policy;
            status->publish(message);
            // Its lane change's signal (-1, 1), else a junction's turn signal (-2, 2) with turn_blinkers, else 0; in mppi
            // drive MPPI's lever in place of the tree's lane change.
            const int tree_command=planning::turn_signal_command(c);
            const auto lever=planning::published_lever(c);
            if(command) {std_msgs::msg::Int8 wanted;wanted.data=int8_t(lever.command);turn_signal->publish(wanted);}
            // Each change of the command, its source, MPPI's newest lever or the tree's command in the log.
            if(const auto said=std::make_tuple(lever.command,lever.by,newest_lever,tree_command,lever_held!=nullptr);said!=said_lever) {
                std::cout<<"Lever: "<<(command?"":"(not commanded) ")<<lever.command<<" by "<<planning::lever_by_name(lever.by)<<"; the tree's command "<<tree_command
                         <<", MPPI's lever "<<(newest_lever?std::to_string(*newest_lever)+" (branch "+mppi_branch+", "+mppi_mode+(mppi_lever?")":", older than mppi_lever_max_age_s)")
                                                       :std::string(mppi?"none":"off"))<<(lever_held && mppi?std::string("; MPPI's lever held: ")+lever_held:std::string())<<std::endl;
                said_lever=said;
            }
            // The manual booth's presses asked so far (only with toll_activate; it rises only with
            // barriers on too): drive_speed presses each new count while armed.
            if(c.toll_activate) {std_msgs::msg::UInt32 count;count.data=c.toll.presses;activate->publish(count);}
            auto stop=planning::stop_output(c);
            // All stop kinds off: for the first 3 s a cancel (s NaN), so that a stop a planner started
            // before with them on (the launcher restarts it on a switch change) does not stay in
            // force in drive_speed, which keeps a stop until a newer message cancels it.
            if(!stop && w.t<3) stop=planning::StopOutput{};
            if(stop) {
                ets2_msgs::msg::StopPoint point;
                point.header.stamp=message.header.stamp;point.header.frame_id="";
                point.path_id=stop->path_id;point.s=stop->s;point.reason=stop->reason;point.prefab_uid=stop->prefab_uid;point.number=stop->number;
                point.other_path_id=stop->other_path_id;point.other_s=stop->other_s;
                stop_point->publish(point);
            }
            if(c.decision!=last_decision) {std::cout<<"Decision: "<<c.decision<<std::endl;last_decision=c.decision;}
            // The obstacle stop's start with its numbers and whether it acts (the zone, or why shown only), its
            // acting later, its end with why, and the driver's release with its end.
            if(const auto& o=c.obstacle_stop;o.stop && o.started==w.t)
                std::cout<<std::fixed<<std::setprecision(1)<<"Obstacle on the lane: "<<o.obstacle_m<<" m ahead of the front bumper (s="<<o.obstacle_s
                         <<"), blocked for "<<c.obstacle_settings.confirm_s<<" s within "<<o.far_s-o.obstacle_s<<" m; stop line "<<o.distance_m<<" m ahead at "
                         <<std::max(0.0,w.speed)*3.6<<" km/h, needs "<<planning::debug::stop_decel(o.distance_m,w.speed,c.signal_settings.stop_margin_m)<<" m/s^2"
                         <<(o.acts?"; stopping ("+(o.zone.empty()?std::string("outside the zones"):o.zone)+")":"; shown only ("+o.shown_why+")")<<(c.obstacles?"":" [obstacle_stop off]")<<std::defaultfloat<<std::endl;
            else if(o.stop && o.acts && !said_obstacle_acts)
                std::cout<<std::fixed<<std::setprecision(1)<<"Obstacle stop acts now ("<<(o.zone.empty()?"outside the zones":o.zone)<<"): stop line "<<o.distance_m<<" m ahead at "<<std::max(0.0,w.speed)*3.6
                         <<" km/h"<<std::defaultfloat<<std::endl;
            else if(!o.ended.empty()) std::cout<<"Obstacle stop ended: "<<o.ended<<std::endl;
            said_obstacle_acts=c.obstacle_stop.stop && c.obstacle_stop.acts;
            if(const auto& o=c.obstacle_stop;o.released && !said_released)
                std::cout<<std::fixed<<std::setprecision(1)<<"Obstacle released by the driver's throttle up to s="<<o.released_s<<" ("<<o.released_s-(w.path_s+w.gap_front_m)
                         <<" m ahead of the front bumper): no obstacle stop up to there until the front bumper is past it or the truck stops and moves again"
                         <<std::defaultfloat<<std::endl;
            else if(!c.obstacle_stop.released_ended.empty()) std::cout<<"Obstacle release ended: "<<c.obstacle_stop.released_ended<<std::endl;
            said_released=c.obstacle_stop.released;
            // A red or red-amber passed because the stop would need more than signal_red_decel_mps2
            // (signal_stop.hpp, P1-8; before, every red was a stop): the numbers, once per light.
            const auto& light=c.signal_stop;
            const bool red_passed=light.light && !light.stop && (light.reason=="red, too close to stop" || light.reason=="red-amber, too close to stop");
            if(red_passed && (light.prefab_uid!=red_passed_uid || light.number!=red_passed_number)) {
                std::cout<<"Traffic light "<<std::hex<<light.prefab_uid<<std::dec<<":"<<light.number<<" "<<light.reason<<": "
                         <<std::fixed<<std::setprecision(1)<<light.distance_m<<" m ahead at "<<std::max(0.0,w.speed)*3.6<<" km/h needs "
                         <<light.decel_mps2<<" m/s^2, above the "<<c.signal_settings.red_decel_mps2<<" m/s^2 of signal_red_decel_mps2: going through"
                         <<std::defaultfloat<<std::endl;
                red_passed_uid=light.prefab_uid;red_passed_number=light.number;
            }
            if(!light.light) red_passed_uid=0,red_passed_number=0;
            // The stop in force with its numbers when it changes (the decision words carry none): the kind and
            // key, the line, the distance and the deceleration it needs, the kind's reason; and none again.
            {
                const auto in_force=c.stop_in_force();
                const bool finite=std::isfinite(in_force.s),said_finite=std::isfinite(said_stop.s);
                const bool changed=in_force.reason!=said_stop.reason || in_force.prefab_uid!=said_stop.prefab_uid || in_force.number!=said_stop.number ||
                                   finite!=said_finite || (finite && std::abs(in_force.s-said_stop.s)>1);
                if(changed) {
                    if(in_force.reason) {
                        std::string why;
                        for(const auto& k:planning::debug::candidates(c)) if(k.reason==in_force.reason) why=k.why;
                        std::cout<<"Stop in force: "<<planning::debug::stop_kind(in_force.reason);
                        if(in_force.prefab_uid) std::cout<<" "<<planning::debug::hex(in_force.prefab_uid)<<(in_force.reason<=2?":"+std::to_string(in_force.number):std::string());
                        std::cout<<std::fixed<<std::setprecision(1)<<" at s="<<in_force.s<<", "<<in_force.distance_m<<" m ahead at "<<std::max(0.0,w.speed)*3.6
                                 <<" km/h, needs "<<planning::debug::stop_decel(in_force.distance_m,w.speed,c.signal_settings.stop_margin_m)<<" m/s^2 ("<<why<<")"
                                 <<std::defaultfloat<<std::endl;
                    } else if(said_stop.reason) std::cout<<"Stop in force: none (was "<<planning::debug::stop_kind(said_stop.reason)<<")"<<std::endl;
                    said_stop=in_force;
                }
            }
            // A yield with the vehicle given way to and both intervals, once per junction and vehicle.
            if(const auto& y=c.yield_stop;y.stop && y.vehicle && (y.vehicle!=said_yield_vehicle || y.prefab_uid!=said_yield_prefab)) {
                std::cout<<std::fixed<<std::setprecision(1)<<"Yield at junction "<<planning::debug::hex(y.prefab_uid)<<": vehicle "<<y.vehicle<<" ("<<y.reason<<"), "
                         <<y.distance_m<<" m before the stop position at "<<std::max(0.0,w.speed)*3.6<<" km/h; truck in the zone "<<y.ours_in<<"-"<<y.ours_out
                         <<" s, the vehicle "<<y.theirs_in<<"-"<<y.theirs_out<<" s (margin "<<planning::yield_detail::margin(c.yield_settings,y.theirs_in)<<" s)"
                         <<(y.intent.empty()?"":"; its intent: "+y.intent)<<std::defaultfloat<<std::endl;
                said_yield_vehicle=y.vehicle;said_yield_prefab=y.prefab_uid;
            } else if(!c.yield_stop.stop) said_yield_vehicle=said_yield_prefab=0;
            // The yield the other way (P1-17): when it differs, once per junction and vehicle. Shadow: the truck
            // waits but with the intent would go (or the reverse); on: it goes because of the intent and
            // without it would wait.
            {
                const auto& y=c.yield_stop;const auto& o=c.yield_other;
                const bool differs=c.yield_settings.intent!=planning::YieldSettings::Intent::Off && (y.junction || o.junction) && y.stop!=o.stop;
                const uint64_t key_prefab=y.stop?y.prefab_uid:o.prefab_uid,key_vehicle=y.stop?y.vehicle:o.vehicle;
                if(differs && (key_prefab!=said_intent_prefab || key_vehicle!=said_intent_vehicle)) {
                    const bool shadow=c.yield_settings.intent==planning::YieldSettings::Intent::Shadow;
                    std::cout<<"Yield intent ("<<planning::intent_use_name(c.yield_settings.intent)<<") at junction "<<planning::debug::hex(key_prefab)<<": "
                             <<(y.stop?"yield to vehicle "+std::to_string(y.vehicle)+" ("+y.reason+(y.intent.empty()?"":"; its intent: "+y.intent)+")":"go ("+y.reason+")")
                             <<"; "<<(shadow?"with":"without")<<" the intent: "
                             <<(o.stop?"yield to vehicle "+std::to_string(o.vehicle)+" ("+o.reason+(o.intent.empty()?"":"; its intent: "+o.intent)+")":"go ("+o.reason+")")<<std::endl;
                    said_intent_prefab=key_prefab;said_intent_vehicle=key_vehicle;
                } else if(!differs) said_intent_prefab=said_intent_vehicle=0;
            }
            {
                // The cap (NaN none): drive_speed takes a value for 0.5 s. The log: the yield's on a change over
                // 0.25 m/s, the zone's when it starts (its approach changes every tick).
                std_msgs::msg::Float64 cap;const double value=c.speed_cap();cap.data=std::isfinite(value)?value:NAN;speed_cap->publish(cap);
                const auto zone=c.zone_cap();
                const bool by_zone=std::isfinite(value) && value==zone.cap && !(c.yield_cap()<zone.cap);
                if(std::isfinite(value)!=std::isfinite(said_cap) || by_zone!=said_zone_cap || (!by_zone && std::isfinite(value) && std::abs(value-said_cap)>.25)) {
                    if(by_zone) std::cout<<std::fixed<<std::setprecision(1)<<"Speed cap: "<<value<<" m/s, "<<c.zone_settings.speed_mps*3.6<<" km/h from the low-speed zone ("<<zone.what<<") "
                                         <<zone.distance_m<<" m ahead"<<std::defaultfloat<<std::endl;
                    else if(std::isfinite(value)) std::cout<<std::fixed<<std::setprecision(1)<<"Speed cap: "<<value<<" m/s ("<<planning::yield_words(c.yield_stop)<<" at junction "
                                                         <<planning::debug::hex(c.yield_stop.prefab_uid)<<": "<<c.yield_stop.reason<<")"<<std::defaultfloat<<std::endl;
                    else std::cout<<"Speed cap: none"<<std::endl;
                    said_cap=value;said_zone_cap=by_zone;
                }
            }
            if(debug_on) {
                auto record=planning::debug::planner_debug(c);
                // The lever command and where it came from (mppi: null without a fresh answer or with mppi off).
                record["lever"]={{"command",lever.command},{"by",planning::lever_by_name(lever.by)},{"commanded",command},{"tree",tree_command},
                                 {"mppi",mppi_lever?nlohmann::json(*mppi_lever):nlohmann::json(nullptr)},{"mppi_mode",mppi_mode},{"mppi_held",lever_held?lever_held:""}};
                if(mppi_lever) record["lever"]["mppi_branch"]=mppi_branch;
                // The file the world's lane (and MPPI's scene route) comes from, and drive_speed's lane in use (null: none).
                record["lane_file"]=lane_followed;
                record["lane_in_use"]=in_use?nlohmann::json{{"path_id",in_use->path_id},{"file",in_use->side},{"offset_m",std::round(in_use->offset*100)/100}}:nlohmann::json(nullptr);
                std_msgs::msg::String text;text.data=record.dump();debug_topic->publish(text);
            }
            // MPPI's scene (planning/mppi_scene.hpp) for the child, at the drive axle (kinematic_axles.hpp's rear point).
            if(mppi) {
                const bool samples=!sample_pipe->name().empty() && sample_topic->get_subscription_count()>0;
                if(samples) {
                    std_msgs::msg::String frame;
                    frame.data=sample_pipe->take();
                    if(!frame.data.empty()) sample_topic->publish(frame);
                }
                const bool pose_fresh=now-pose_time<=500ms;
                if(pose_fresh) {
                    std::vector<planning::scene::Seen> seen;
                    for(const auto& o:w.objects) seen.push_back({o.id,o.x,o.y,o.yaw,o.speed});
                    mppi_past.emplace_back(w.t,std::move(seen));
                    while(!mppi_past.empty() && mppi_past.front().first<w.t-2) mppi_past.pop_front();
                }
                std::string wait;
                std::optional<KinematicAxles> axle;
                if(!w.lane || w.lane->points.size()<2) wait="no lane file";
                else if(!pose_fresh) wait="no GT pose";
                else if(!std::isfinite(w.speed)) wait="no vehicle state (speed not finite)";
                else if(!axles) wait="no axle geometry (/ets2/sensors/config)";
                else try {axle=kinematic_axles(axles->wheels,grounded);} catch(const std::exception& e) {wait=e.what();}
                if(!wait.empty()) {
                    if(!said_mppi_wait) std::cout<<"MPPI waits: "<<wait<<std::endl;
                    said_mppi_wait=true;
                } else {
                    said_mppi_wait=false;
                    namespace S=planning::scene;
                    S::Ego ego;
                    ego.t=w.t;ego.yaw=w.yaw;ego.x=w.x+axle->rear_x*std::cos(w.yaw);ego.y=w.y+axle->rear_x*std::sin(w.yaw);
                    ego.lift_axle_down=lift_axle_down(axles->wheels,grounded);
                    ego.v=w.speed;ego.a=ego_accel;ego.yaw_rate=ego_yaw_rate;ego.z=w.z;ego.grade=w.grade;
                    const bool armed=assist && now-assist_time<=500ms;
                    ego.steer=armed && std::isfinite(assist->steering_applied)?lcc_mpc_angle_per_unit_rad*assist->steering_applied:0.0;
                    // Without an armed session (no set speed) the game's limit, else 50 km/h, is the set speed.
                    ego.set_speed=w.set_speed>0?w.set_speed:std::isfinite(w.speed_limit_mps) && w.speed_limit_mps>0?w.speed_limit_mps:50/3.6;
                    ego.speed_limit=w.speed_limit_mps;ego.lever=w.signal;
                    const bool trailer=coupled;
                    if(trailer) {
                        ego.hitch=std::remainder(w.yaw-trailer_yaw,2*std::numbers::pi);
                        // Without the configuration: the simulator's rig (Scania S fifth wheel, its 13.6 m trailer).
                        ego.trailer_c_m=.478;ego.trailer_l2_m=7.851;ego.trailer_length_m=13.6;
                        if(vehicle_config && std::isfinite(vehicle_config->hook_base_m[0])) ego.trailer_c_m=axle->rear_x-vehicle_config->hook_base_m[0];
                        if(two) {
                            ego.hitch=chain.hitch_rad;ego.second_hitch=chain.following_hitches[0];
                            ego.lead=trailer_geometry.trailer_link(0);ego.tail=trailer_geometry.trailer_link(1);
                            ego.trailer_l2_m=ego.lead.wheelbase_m;ego.trailer_length_m=ego.lead.front_m+ego.lead.rear_m;
                        } else if(vehicle_config && !vehicle_config->trailers.empty()) {
                            const auto& k=vehicle_config->trailers.front();
                            double sum=0;int n=0;
                            for(size_t i=0;i<k.wheel_x_m.size();++i) if(!(i<k.wheel_steerable.size() && k.wheel_steerable[i]) && std::isfinite(k.wheel_x_m[i])) {sum+=k.wheel_x_m[i];++n;}
                            if(n && std::isfinite(k.hook_position_m[0])) ego.trailer_l2_m=k.hook_position_m[0]-sum/n;
                        }
                    }
                    // The curve rule as drive_speed applies it: its published lateral acceleration (its rig mass, its
                    // trailer), else the style at the ACC's mass estimate; the deceleration at that estimate.
                    ego.rule=speed_rule();
                    const auto style=driving_style::at_mass(*planner_style,armed?assist->mass_kg:NAN);
                    ego.rule.curve_lateral_mps2=armed && assist->curve_lateral_acceleration_mps2>0?assist->curve_lateral_acceleration_mps2:driving_style::curve_lateral(style,trailer);
                    ego.rule.curve_decel_mps2=style.curve_deceleration_mps2;
                    const double route_s=w.lane->ego_projection(ego.x,ego.y,w.path_s-w.lane->start_s,std::abs(axle->rear_x),w.yaw).s;
                    const double axle_s=w.lane->start_s+route_s;
                    std::vector<S::Lane> lanes=S::lane_file_pieces(*w.lane,w.junctions,"f",0,true);
                    if(w.left) for(auto& l:S::lane_file_pieces(*w.left,w.left_junctions,"l",-1,false)) lanes.push_back(std::move(l));
                    if(w.right) for(auto& l:S::lane_file_pieces(*w.right,w.right_junctions,"r",1,false)) lanes.push_back(std::move(l));
                    lanes.insert(lanes.end(),scene_lanes.begin(),scene_lanes.end());
                    auto settings=S::policy_settings();settings.past_match_s=.06;
                    auto scene=S::build(c,ego,*w.lane,route_s,axle_s,axle_s+w.gap_front_m-axle->rear_x,lanes,S::traffic_objects(w.objects),mppi_past,settings);
                    scene["pose"]={ego.x,ego.y,ego.yaw};
                    if(!lane_shadow.empty() && w.t>=next_lane_shadow) {
                        scene["c2"]=planning::policy::lane_option_input(c,lane_facts,policy_time_gap_s,policy_cruise_max_mps);
                        // C2 measures vehicle centres from the base, not the rear axle used in C7.
                        scene["c2"]["bumpers"]={w.gap_front_m,coupled?rear:w.body_rear_m};
                        next_lane_shadow=w.t+planning::policy::decision_period_s;
                    }
                    const bool paused=node->get_parameter("mppi_pause").as_bool();
                    if(!prepare_shadow.empty() && !paused) {
                        preparation.append(scene,c,[&] {
                            return planning::policy::lane_option_input(c,lane_facts,policy_time_gap_s,policy_cruise_max_mps).at("obs");
                        });
                    }
                    if(samples) scene["show_samples"]=true;
                    if(mppi_near) {
                        const double age=near_received?std::chrono::duration<double>(now-near_time).count():INFINITY;
                        auto grid=S::near_if_fresh(near_map,w.t,age,ego,near_settings);
                        if(grid.has_value()!=said_near) {
                            std::cout<<"MPPI near grid: ";
                            if(grid) std::cout<<"in the scene"<<std::endl;
                            else std::cout<<"not in the scene (no grid within "<<near_settings.max_grid_age_s<<" s)"<<std::endl;
                        }
                        said_near=grid.has_value();
                        if(grid) scene["near"]=std::move(*grid);
                    }
                    if(!paused) mppi->offer(std::move(scene),steady_ns(now));
                }
            }
        });
        spin_until_stopped(node,stop);
    } catch(const std::exception& e) {std::cerr<<e.what()<<std::endl;result=1;}
    rclcpp::shutdown();
    return result;
}
