#include "control/drive_session.hpp"
#include <rclcpp/rclcpp.hpp>
#include <ets2_msgs/msg/drive_command.hpp>
#include <ets2_msgs/msg/drive_state.hpp>
#include <ets2_msgs/msg/vehicle_state.hpp>
#include <ets2_msgs/msg/traffic_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include "control/activate_press.hpp"
#include "control/parameters.hpp"
#include "control/kinematic_axles.hpp"
#include "control/lead_tracker.hpp"
#include "control/acc_mpc.hpp"
#include "control/lcc_mpc.hpp"
#include "control/hud_path.hpp"
#include "control/road_grade.hpp"
#include "control/turn_signal.hpp"
#include "control/lane_merge.hpp"
#include "control/lane_gap.hpp"
#include "control/lead_selection.hpp"
#include "control/lane_change_request.hpp"
#include "control/lcc_state.hpp"
#include "control/cruise_button.hpp"
#include "control/lane_source.hpp"
#include "control/frame_inputs.hpp"
#include "control/speed_pid.hpp"
#include "control/curve_speed.hpp"
#include "control/disengage_log.hpp"
#include "control/stale_hold.hpp"
#include "control/stop_point.hpp"
#include "control/speed_limit_preview.hpp"
#include "control/junction_turn.hpp"
#include <ets2_msgs/msg/assist_state.hpp>
#include <ets2_msgs/msg/stop_point.hpp>
#include <ets2_msgs/msg/actuation_state.hpp>
#include <ets2_msgs/msg/powertrain_state.hpp>
#include <nav_msgs/msg/path.hpp>
#include <ets2_msgs/msg/wheel_state.hpp>
#include <ets2_msgs/srv/drive_control.hpp>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <iostream>
#include <numbers>
#include <optional>
#include <sstream>
#include <thread>

using namespace std::chrono_literals;
using Clock=std::chrono::steady_clock;

int main(int argc,char** argv) {
    rclcpp::init(argc,argv,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
    std::optional<StopSignal> stop;
    try {stop.emplace(argc,argv);} catch(const std::exception& e) {std::cerr<<e.what()<<std::endl;rclcpp::shutdown();return 1;}
    const auto stopped=[&]{return stop->requested();};
    auto node=std::make_shared<rclcpp::Node>("ets2_drive_speed");
    const auto initial=declare_driving_parameters(*node);
    // Every session end, with the reason and the last 10 s of the loop (disengage_log.hpp);
    // empty: drive.log's summary line only.
    DisengageLog events(node->declare_parameter<std::string>("event_log",""));
    std::atomic<std::shared_ptr<const DrivingParameters>> configuration{std::make_shared<const DrivingParameters>(initial)};
    // The lane file's speed limits ahead (control/speed_limit_preview.hpp, docs/32 contract C4):
    // limit_preview (default false; the launcher's stop switch turns it on) lowers the speed target
    // so that the truck is at a lower limit ahead when the game changes to it, at
    // limit_preview_deceleration_mps2 (0.45, under the ACC's 0.5 m/s^2 set-speed ramp, as the curve
    // speed). Both can be set while running (ros2 param set /ets2_drive_speed limit_preview true).
    std::atomic<bool> preview_on{node->declare_parameter("limit_preview",false)};
    std::atomic<double> preview_deceleration{node->declare_parameter("limit_preview_deceleration_mps2",LimitPreviewSettings{}.deceleration_mps2)};
    if(!std::isfinite(preview_deceleration.load()) || !(preview_deceleration.load()>0)) {
        std::cerr<<"limit_preview_deceleration_mps2 must be finite and positive"<<std::endl;rclcpp::shutdown();return 1;
    }
    // Junctions (control/junction_turn.hpp, docs/36 P2-4c), with ACC and LCC on the lane:
    // junction_speed_cap (default false; the launcher's traffic rules switch turns it on) caps the speed
    // in a junction's span at max(8 km/h, sqrt(1.0 m/s^2 R)) on the path driven (control/junction_speed.hpp)
    // and slows for it before at curve_deceleration_mps2; junction_paths (default false; the launcher's
    // wide turn trial checkbox) splices a wide turn path (control/junction_path.hpp) into the lane ahead
    // of a junction when the space it needs outside the lane is free of traffic. Both can be set while
    // running (ros2 param set /ets2_drive_speed junction_paths true).
    std::atomic<bool> junction_cap_on{node->declare_parameter("junction_speed_cap",false)};
    std::atomic<bool> junction_paths_on{node->declare_parameter("junction_paths",false)};
    auto parameters=node->add_on_set_parameters_callback([&](const auto& values) {
        for(const auto& p:values) {
            rcl_interfaces::msg::SetParametersResult refused;refused.successful=false;
            if(p.get_name()=="limit_preview" && p.get_type()!=rclcpp::ParameterType::PARAMETER_BOOL) {refused.reason="limit_preview must be bool";return refused;}
            if((p.get_name()=="junction_speed_cap" || p.get_name()=="junction_paths") && p.get_type()!=rclcpp::ParameterType::PARAMETER_BOOL) {
                refused.reason=p.get_name()+" must be bool";return refused;
            }
            if(p.get_name()=="limit_preview_deceleration_mps2" && (p.get_type()!=rclcpp::ParameterType::PARAMETER_DOUBLE || !std::isfinite(p.as_double()) || !(p.as_double()>0))) {
                refused.reason="limit_preview_deceleration_mps2 must be finite and positive";return refused;
            }
        }
        return check_driving_parameter_changes(values,*configuration.load());
    });
    auto parameter_updates=node->add_post_set_parameters_callback([&](const auto& values) {
        auto next=std::make_shared<DrivingParameters>(*configuration.load());
        apply_driving_parameter_changes(*next,values);
        configuration.store(std::move(next));
        for(const auto& p:values) {
            if(p.get_name()=="limit_preview") {preview_on=p.as_bool();std::cout<<"Speed limit preview "<<(p.as_bool()?"on":"off")<<std::endl;}
            else if(p.get_name()=="limit_preview_deceleration_mps2") preview_deceleration=p.as_double();
            else if(p.get_name()=="junction_speed_cap") {junction_cap_on=p.as_bool();std::cout<<"Junction speed cap "<<(p.as_bool()?"on":"off")<<std::endl;}
            else if(p.get_name()=="junction_paths") {junction_paths_on=p.as_bool();std::cout<<"Junction wide turns "<<(p.as_bool()?"on":"off")<<std::endl;}
        }
    });
    const bool cruise_engage=initial.engage=="cruise";
    // start: the path file is read once now. cruise: it is the provider's follow output, read at
    // each engagement (it may not exist yet).
    std::unique_ptr<LanePath> lane;
    int lane_side=0; // cruise mode: the file the lane came from, 0 followed, -1/1 left/right side lane
    // The lane files (lane_source.hpp: parsed once per version).
    LaneSource lane_source(initial.path_file);
    // The speed_limit events of the lane file in use (limit_preview; speed_limit_preview.hpp).
    SpeedLimitSource speed_limits;
    // Junctions (junction_speed_cap, junction_paths; junction_turn.hpp): the junction events of the lane
    // file in use, the provider's scene file next to path_file (read only while a junction is planned),
    // and the wide turns spliced into the lane (it also extends the lane with the provider's revisions,
    // and maps the lane's distances to the provider's past a splice).
    junction_turn::SpanSource junction_spans;
    junction_turn::SceneSource scene_source(junction_turn::scene_file(initial.path_file));
    junction_turn::Turns junction_turns;
    if(!cruise_engage && !initial.path_file.empty()) try {lane=lane_source.load(0);} catch(const std::exception& e) {
        std::cerr<<e.what()<<std::endl;rclcpp::shutdown();return 1;
    }
    if(!initial.arm || !valid_driving_parameters(initial)) {
        const auto conflict=generated_lateral_conflict(initial);
        std::cerr<<(initial.arm?"Invalid driving parameters":"No driving enabled; start explicitly with -p arm:=true")<<(initial.arm && !conflict.empty()?" ("+conflict+")":"")<<std::endl;
        rclcpp::shutdown();return initial.arm?1:0;
    }
    const auto owner=controller_owner("speed");
    // The latest message of every input with its arrival time (frame_inputs.hpp: which are game
    // ground truth, which the game's telemetry); each control frame works on a snapshot of it.
    FrameInputs live;
    auto ds=node->create_subscription<ets2_msgs::msg::DriveState>("/ets2/drive/state",rclcpp::QoS(1),
        [&](ets2_msgs::msg::DriveState::SharedPtr value){live.drive=std::move(value);live.drive_time=Clock::now();});
    auto vs=node->create_subscription<ets2_msgs::msg::VehicleState>("/ets2/vehicle/state",rclcpp::QoS(1),
        [&](ets2_msgs::msg::VehicleState::SharedPtr value){live.vehicle=std::move(value);live.vehicle_time=Clock::now();});
    // The MPC's allocator uses the engine gear (throttle map, shift freeze).
    auto as=node->create_subscription<ets2_msgs::msg::ActuationState>("/ets2/vehicle/actuation",rclcpp::QoS(1),
        [&](ets2_msgs::msg::ActuationState::SharedPtr value){live.actuation=std::move(value);live.actuation_time=Clock::now();});
    // The game's cruise control speed (0 when off) is the engage button in cruise mode; the
    // retarder step applied feeds the ACC's mass estimator.
    auto pts=node->create_subscription<ets2_msgs::msg::PowertrainState>("/ets2/vehicle/powertrain",rclcpp::QoS(1),
        [&](ets2_msgs::msg::PowertrainState::SharedPtr value){live.powertrain=std::move(value);live.powertrain_time=Clock::now();});
    // The turn signal the planner wants (-1 left, 0 off, 1 right; -2/2 a junction's turn signal, which
    // starts no lane change: turn_signal.hpp), current for 1 s.
    auto wss=node->create_subscription<std_msgs::msg::Int8>("/ets2/planning/turn_signal",rclcpp::QoS(1),[&](std_msgs::msg::Int8::SharedPtr value) {
        live.wanted_signal=std::clamp(int(value->data),-2,2);live.wanted_signal_time=Clock::now();
    });
    // The planner's activate presses asked so far (a manual toll booth; activate_press.hpp).
    auto acs=node->create_subscription<std_msgs::msg::UInt32>("/ets2/planning/activate",rclcpp::QoS(1),[&](std_msgs::msg::UInt32::SharedPtr value) {
        live.activate_requests=value->data;
    });
    const bool mpc=initial.longitudinal=="mpc",lateral_mpc=initial.lateral=="mpc";
    // GT subscriptions (frame_inputs.hpp): ego pose (base_link, the drive axle), the truck's
    // geometry and wheel contact (the rear point and wheelbase follow the grounded axles,
    // kinematic_axles.hpp, so a lowered lift axle moves them), trailer and traffic.
    using Actor=TrafficObject;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr ps;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr config;
    rclcpp::Subscription<ets2_msgs::msg::WheelState>::SharedPtr ws;
    rclcpp::Subscription<ets2_msgs::msg::TrafficState>::SharedPtr ts;
    // Connected trailer (relay: SDK placement, only while connected) for the MPC's hitch angle.
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr trs;
    // An invalid GT message ends a session (the exception leaves its spin). Outside a session (the
    // resident standby, discovery) it is dropped and reported at most every 5 s: one bad message
    // must not end the process.
    bool in_session=false;int gt_dropped=0;Clock::time_point gt_reported{};
    const auto invalid_gt=[&](const std::string& what) {
        if(in_session) throw std::runtime_error(what);
        ++gt_dropped;
        if(const auto now=Clock::now();now-gt_reported>=5s) {std::cerr<<"Dropped outside a session: "<<what<<" ("<<gt_dropped<<" since the last report)"<<std::endl;gt_reported=now;gt_dropped=0;}
    };
    // GT pose, geometry and traffic: for the lane, and in cruise mode for leads without one.
    const bool ground_truth=lane || cruise_engage;
    if(ground_truth) {
        ps=node->create_subscription<geometry_msgs::msg::PoseStamped>("/ets2/ground_truth/ego/pose",rclcpp::QoS(1),[&](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
            const auto& p=msg->pose.position;const auto& q=msg->pose.orientation;
            if(msg->header.frame_id!="world" || !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w))
                return invalid_gt("Invalid GT ego pose");
            live.ego_x=p.x;live.ego_y=p.y;live.ego_z=p.z;live.ego_yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));live.pose_received=true;live.pose_time=Clock::now();live.pose_stamp=msg->header.stamp;
        });
        // The relay's latched configuration. A copy that does not parse (2026-10-21 20:16: one
        // arrived as Foxglove connected and ended the session) is dropped: the geometry already
        // known stays, and without one the session waits for a good copy.
        config=node->create_subscription<std_msgs::msg::String>("/ets2/sensors/config",rclcpp::QoS(1).transient_local(),[&](std_msgs::msg::String::SharedPtr msg) {
            try {
                const auto data=nlohmann::json::parse(msg->data);double front=0;
                std::map<uint32_t,AxleWheel> wheels;
                for(const auto& w:data.at("vehicle").at("wheels")) {
                    const AxleWheel wheel{w.at("position_base_m").at(0).template get<double>(),w.value("steerable",false),w.value("liftable",false)};
                    if(!std::isfinite(wheel.x)) throw std::runtime_error("nonfinite wheel position");
                    wheels[w.at("index").template get<uint32_t>()]=wheel;
                    if(wheel.steerable) front=std::max(front,wheel.x);
                }
                if(!std::isfinite(front) || front<=0) throw std::runtime_error("no steering axle");
                live.front_axle=front;live.axle_wheels=std::move(wheels);
                live.liftable=std::any_of(live.axle_wheels.begin(),live.axle_wheels.end(),[](const auto& w){return w.second.liftable;});
            } catch(const std::exception& e) {
                std::cerr<<"Ignored /ets2/sensors/config ("<<e.what()<<"; "<<msg->data.size()<<" bytes, starts '"<<msg->data.substr(0,40)<<"'); "
                    <<(live.front_axle>0?"keeping the known geometry":"waiting for a valid one")<<std::endl;
            }
        });
        trs=node->create_subscription<geometry_msgs::msg::PoseStamped>("/ets2/ground_truth/trailer/pose",rclcpp::QoS(1),[&](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
            const auto& q=msg->pose.orientation;
            if(msg->header.frame_id!="world" || !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w)) return invalid_gt("Invalid GT trailer pose");
            live.trailer_yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));live.trailer_time=Clock::now();
        });
        ws=node->create_subscription<ets2_msgs::msg::WheelState>("/ets2/wheels/state",rclcpp::QoS(1),[&](ets2_msgs::msg::WheelState::SharedPtr msg) {
            if(msg->index.size()!=msg->on_ground.size()) return invalid_gt("Misaligned wheel state arrays");
            for(size_t i=0;i<msg->index.size();++i) live.grounded[msg->index[i]]=msg->on_ground[i];
            live.wheels_received=true;
        });
        ts=node->create_subscription<ets2_msgs::msg::TrafficState>("/ets2/ground_truth/traffic",rclcpp::QoS(1),[&](ets2_msgs::msg::TrafficState::SharedPtr msg) {
            if(!msg->available || msg->header.frame_id!="world") return invalid_gt("GT traffic unavailable: "+msg->error);
            const auto n=msg->id.size();
            if(msg->x.size()!=n || msg->y.size()!=n || msg->yaw.size()!=n || msg->speed_mps.size()!=n || msg->length_m.size()!=n || msg->width_m.size()!=n ||
               msg->z.size()!=n || msg->height_m.size()!=n || (!msg->towed_by.empty() && msg->towed_by.size()!=n)) return invalid_gt("Misaligned GT traffic arrays");
            std::vector<Actor> fresh; // a dropped message keeps the last actors
            for(size_t i=0;i<n;++i) {
                // AI trailers are entries of their own (core 0.65.0); a relay before it sends no towed_by.
                Actor a{msg->id[i],msg->x[i],msg->y[i],msg->yaw[i],msg->speed_mps[i],msg->length_m[i],msg->width_m[i],msg->z[i],msg->height_m[i],
                        msg->towed_by.empty()?0:msg->towed_by[i]};
                if(!std::isfinite(a.x)||!std::isfinite(a.y)||!std::isfinite(a.yaw)||!std::isfinite(a.speed)||!std::isfinite(a.length)||!std::isfinite(a.width)||a.length<=0||a.width<=0) return invalid_gt("Invalid GT traffic actor");
                fresh.push_back(a);
            }
            live.actors=std::move(fresh);live.traffic_received=true;live.traffic_time=Clock::now();
        });
    }
    auto publisher=node->create_publisher<ets2_msgs::msg::DriveCommand>("/ets2/drive/command",rclcpp::QoS(1).best_effort());
    auto service=node->create_client<ets2_msgs::srv::DriveControl>("/ets2/drive/control");
    // HUD inputs: LCC's path while it steers (empty otherwise, and at release) at 20 Hz; the
    // ACC mark rides on AssistState. hud_node turns them into the decal and Foxglove markers.
    auto plan_path=node->create_publisher<nav_msgs::msg::Path>("/ets2/drive/plan",rclcpp::QoS(1).best_effort());
    // The lateral MPC's own plan for the rear point over 1.5 s (debug, 20 Hz; empty unless it
    // steers on the MPC): what it intends, against what the truck then does.
    auto mpc_plan=node->create_publisher<nav_msgs::msg::Path>("/ets2/drive/mpc_plan",rclcpp::QoS(1).best_effort());
    const auto plan_clear=[&]() {
        nav_msgs::msg::Path path;path.header.frame_id="world";path.header.stamp=live.pose_stamp;plan_path->publish(path);mpc_plan->publish(path);
    };
    // Controller internals for recordings (50 Hz while armed) and the lane in use (1 Hz).
    auto assist_state=node->create_publisher<ets2_msgs::msg::AssistState>("/ets2/drive/assist",rclcpp::QoS(10));
    auto lane_path=node->create_publisher<nav_msgs::msg::Path>("/ets2/drive/lane",rclcpp::QoS(1));
    uint64_t epoch=0,sequence=0;int result=0;
    // With loader 0.42+ the MPC also owns the retarder and engine brake (axes bit 4, only
    // together with the pedals); otherwise its retarder steps are folded into the brake.
    bool auxiliary=false;
    // Axes the driver took back in this session: the brake ends ACC (loader 0.44+ keeps LCC);
    // it does not re-engage by itself. LCC keeps its axis: without a lane it searches.
    uint8_t taken=0;
    const auto axes=[&]() {const auto a=configuration.load()->axes()&~taken;return uint8_t(a|(auxiliary && (a&2)?4:0));};
    const auto control=[&](bool enabled) {epoch=request_drive_control(node,service,owner,enabled,epoch,enabled?axes():0);};
    // The game's cruise control speed, 0 when off; NaN while unknown (paused, or no state for 1 s),
    // which is neither an "off" nor an "on" edge.
    // Read at the call (Clock::now()), like the GT's freshness checks.
    const auto cruise_speed=[&](const FrameInputs& in) {
        return in.powertrain && Clock::now()-in.powertrain_time<=1s?in.powertrain->cruise_control_mps:std::numeric_limits<double>::quiet_NaN();
    };
    // The kinematic rear point (kinematic_axles.hpp) in the world, from the GT pose.
    const auto rear_point=[&](const FrameInputs& in) {
        const auto axles=kinematic_axles(in.axle_wheels,in.grounded);
        return std::array<double,2>{in.ego_x+axles.rear_x*std::cos(in.ego_yaw),in.ego_y+axles.rear_x*std::sin(in.ego_yaw)};
    };
    // Cruise mode: the provider's follow file and its side lanes (<file>.left/.right.json, only
    // where such a lane exists).
    const auto read_lane=[&](int side) {return lane_source.read(side);};
    // The lane the truck is in (nearest, within half its width) from the three files, or none
    // and why not.
    std::string lane_problem;
    const auto find_lane=[&](const FrameInputs& in)->std::pair<std::unique_ptr<LanePath>,int> {
        if(initial.path_file.empty()) {lane_problem="no path_file";return {nullptr,0};}
        const auto [x,y]=rear_point(in);
        std::pair<std::unique_ptr<LanePath>,int> best{nullptr,0};double best_d=0;
        lane_problem.clear();
        for(const int side:{0,-1,1}) {
            std::unique_ptr<LanePath> fresh;
            try {fresh=lane_source.load(side);}
            catch(const std::exception& e) {if(!side) lane_problem=std::string("lane file unusable: ")+e.what();continue;}
            const auto p=fresh->track(x,y);
            if(p.d<=fresh->width/2 && fresh->remaining()>50) {if(!best.first || p.d<best_d) {best_d=p.d;best={std::move(fresh),side};}}
            else if(!side) lane_problem="lane file is "+std::to_string(p.d)+" m from the truck, "+std::to_string(fresh->remaining())+" m ahead";
        }
        if(best.first) lane_problem.clear();
        return best;
    };
    constexpr uint64_t lane_end_id=lane_end_lead_id,stop_point_id=stop_point_lead_id; // stop_point.hpp
    // One armed epoch. set_speed is the cruise speed in cruise mode (else the parameter).
    // Paused: the game paused (or a hitch read as one); the standby engages again at the same
    // set speed if the game runs again within 3 s.
    enum class End {Stopped,Released,Toggle,Reengage,Paused};
    double resume_speed=0; // the set speed of the last session, for a resume after a pause
    // The reason a session ended (DisengageLog's codes) and its detail.
    std::string end_reason,end_detail;
    const auto ending=[&](End end,const char* reason,std::string detail={}) {end_reason=reason;end_detail=std::move(detail);return end;};
    // The planner's turn signal as lever presses (turn_signal.hpp): one object for all sessions on
    // one clock, so a signal the assistance left on at a session end is still its own (and goes
    // off without a planner) at the next. The lever: -1/1, 2 hazards, 0 off; none without a
    // current powertrain state.
    TurnSignalControl turn_signals;const auto signal_clock=Clock::now();
    // The planner's activate requests as presses (activate_press.hpp): one object for all sessions;
    // a new request is pressed only in a session's frame, and taken as seen in the standby.
    ActivatePresses activate_presses;
    const auto signal_lever=[&](const FrameInputs& in,Clock::time_point now)->std::optional<int> {
        if(!in.powertrain || now-in.powertrain_time>1s) return std::nullopt;
        return in.powertrain->turn_signal_left && in.powertrain->turn_signal_right?2:in.powertrain->turn_signal_left?-1:in.powertrain->turn_signal_right?1:0;
    };
    const auto signal_t=[&](Clock::time_point now) {return std::chrono::duration<double>(now-signal_clock).count();};
    // The planner's stop point (/ets2/planning/stop, stop_point.hpp), on the same clock and for all
    // sessions: in force until a newer message cancels it. Without messages nothing changes.
    // The same stop on the lane files beside the followed one (other_path_id/other_s) is used after a
    // lane change; without a matching entry the last distance is kept for up to 3 s, counted down by
    // travelled (the distance driven, integrated from the speed in every frame of every session).
    StopPointState stop_points;double travelled=0;
    // Why the stop in force is there, as the log says it; the reason of the last message (a stop
    // sign's line becomes the yield's at the same place once the stop is made: said once).
    const auto stop_reason=[](const ets2_msgs::msg::StopPoint& m) {
        std::ostringstream text;text<<std::hex;
        if(m.reason==ets2_msgs::msg::StopPoint::REASON_TRAFFIC_LIGHT) text<<" (traffic light "<<m.prefab_uid<<std::dec<<":"<<m.number<<")";
        else if(m.reason==ets2_msgs::msg::StopPoint::REASON_BARRIER) text<<" (barrier "<<m.prefab_uid<<std::dec<<":"<<m.number<<")";
        else if(m.reason==ets2_msgs::msg::StopPoint::REASON_DESTINATION) text<<" (destination)";
        else if(m.reason==ets2_msgs::msg::StopPoint::REASON_YIELD) text<<" (yield at junction "<<m.prefab_uid<<")";
        else if(m.reason==ets2_msgs::msg::StopPoint::REASON_STOP_SIGN) text<<" (stop sign at junction "<<m.prefab_uid<<")";
        return text.str();
    };
    uint8_t stop_reason_said=0;
    auto sps=node->create_subscription<ets2_msgs::msg::StopPoint>("/ets2/planning/stop",rclcpp::QoS(1),[&](ets2_msgs::msg::StopPoint::SharedPtr m) {
        if(stop_points.receive({m->path_id,m->s,m->reason,m->prefab_uid,m->number,m->other_path_id,m->other_s},signal_t(Clock::now()))) {
            stop_reason_said=stop_points.active()?m->reason:0;
            if(!stop_points.active()) {std::cout<<"Stop point cancelled"<<std::endl;return;}
            std::cout<<"Stop point: s="<<m->s<<" on path "<<m->path_id;
            for(size_t i=0;i<m->other_path_id.size() && i<m->other_s.size();++i) std::cout<<(i?", ":" (also s=")<<m->other_s[i]<<" on path "<<m->other_path_id[i]<<(i+1==std::min(m->other_path_id.size(),m->other_s.size())?")":"");
            std::cout<<stop_reason(*m)<<std::endl;
        } else if(stop_points.active() && m->reason!=stop_reason_said) {
            stop_reason_said=m->reason;
            std::cout<<"Stop point: the same line, now"<<stop_reason(*m)<<std::endl;
        }
    });
    const auto session=[&](double set_speed)->End {
        in_session=true;struct Leave {bool& flag;~Leave() {flag=false;}} leave{in_session};
        taken=0;events.start(set_speed);end_reason="error";end_detail.clear();
        if(!axes()) throw std::runtime_error("Enable ACC or LCC explicitly before starting");
        // Cruise mode: the loader also refuses to arm while the driver's LB+RT is still read as
        // throttle activity (LB freezes the throttle value at 0, so the node cannot see it);
        // the game's cruise keeps the speed meanwhile, so retry for up to 10 s.
        for(const auto give_up=Clock::now()+10s;;) {
            try {control(true);break;} catch(const std::exception&) {
                if(!cruise_engage || !(cruise_speed(live)>0) || Clock::now()>=give_up || stopped()) throw;
            }
            for(const auto until=Clock::now()+100ms;Clock::now()<until;) {rclcpp::spin_some(node);std::this_thread::sleep_for(5ms);}
        }
        // Wait for the state that shows this epoch armed: an older state (e.g. "disconnected"
        // from the previous relay) would otherwise read as a release in the first frame.
        const auto confirmed=[&]{return live.drive->armed && live.drive->owner==owner && live.drive->epoch==epoch;};
        const auto confirm_until=Clock::now()+1s;
        while(!stopped() && Clock::now()<confirm_until && !confirmed()) {rclcpp::spin_some(node);std::this_thread::sleep_for(2ms);}
        if(!stopped() && !confirmed()) throw std::runtime_error("The armed state did not arrive within 1 s");
        std::cout<<"Driving armed; owner="<<owner<<", epoch="<<epoch<<", axes="<<unsigned(axes());
        if(cruise_engage) std::cout<<", set "<<set_speed*3.6<<" km/h. The cruise control button disengages.";
        else std::cout<<". Ctrl+C releases control.";
        std::cout<<std::endl;
        auto report=Clock::now(),previous=report;
        SpeedPid speed_pid;speed_pid.previous_speed=live.vehicle->speed_mps; // speed_pid.hpp
        VirtualEps eps;
        LeadTracker leads;AccMpc acc_mpc;LccMpc lcc_mpc;RoadGrade grade;const auto started=Clock::now();
        if(lane) std::cout<<"Lateral: "<<(lateral_mpc?"MPC":"pure pursuit")<<std::endl;
        uint64_t pedal_sequence=0;Clock::time_point next_lane_read=started+500ms,next_hud=started,next_lane_publish=started;
        // The speed limits ahead (limit_preview): the events of the lane in use (read every 0.25 s, and at
        // once when the lane's path changes: they are that path's), and the event the log last said the
        // preview slows for.
        std::vector<SpeedLimitEvent> limit_events;Clock::time_point next_limit_read=started;long long limit_events_path=-1;
        double limit_said_s=NAN,limit_said_mps=NAN;
        // The junction events of the lane in use (read as the limits above), the junction the log last said
        // the cap slows for, and the stop line in force last frame (provider s, NaN none) for the wide turn.
        std::vector<junction_turn::Span> junction_events;Clock::time_point next_junction_read=started;long long junction_events_path=-1;
        std::string junction_cap_said="(none)";double last_stop_s=NAN;
        // LCC steers (merging softly onto the lane at every (re)engagement), yields to the
        // driver's steering, or searches (lcc_state.hpp).
        LccState lcc_machine;std::optional<LaneMerge> merge;bool lane_replaced=false,was_on_lane=false;
        const Lcc& lcc_state=lcc_machine.state;
        // Turn signal lane change (lane_change_request.hpp): the lever on to one side requests one;
        // it starts while LCC steers, once the gap on the side lane is clear, and keeps going
        // until merged (changing: its side) or LCC stops steering (interrupted).
        LaneChangeRequest lane_change;
        // The driver's steering: yields LCC, and ends both when it goes on (lcc_state.hpp).
        DriverSteering driver_stick;
        // Cruise mode: the game's cruise control is still on at arm. A light brake cancels it
        // (as the driver's brake does); a later press of the button turns it on again, which
        // reads as the driver's switch: off while ACC runs, re-engage after a brake cancel
        // (cruise_button.hpp).
        CruiseButton cruise_button(cruise_engage,started);
        std::optional<ets2_msgs::msg::DriveCommand> last_command;bool last_steered=false;std::optional<Clock::time_point> stale_since;
        hud::Points mpc_points;
        resume_speed=set_speed;
        // Fixed 50 Hz schedule: sleep_until the next 20 ms deadline keeps the mean
        // period at 20 ms even with Windows' coarse sleep granularity; after an
        // overrun the schedule restarts from now instead of bursting to catch up.
        for(auto next=Clock::now();!stopped() && rclcpp::ok();) {
            rclcpp::spin_some(node);const auto now=Clock::now();
            // This frame's inputs (frame_inputs.hpp): nothing below spins, so they are the live
            // ones until the next frame.
            const FrameInputs frame=live;
            // ---- Safety and the driver's overrides: the relay's release, the driver's brake, the
            // axes, the cruise control button, the driver's steering, a late or paused game.
            if(!frame.drive->armed || frame.drive->owner!=owner || frame.drive->epoch!=epoch) {
                if(frame.drive->reason=="paused") {std::cout<<"Released by a game pause"<<std::endl;epoch=0;return ending(End::Paused,"game_paused","relay");}
                if(frame.drive->reason!="manual") {end_reason="relay_release";throw std::runtime_error("Driving released: "+frame.drive->reason);}
                std::cout<<"The driver took over; control released"<<std::endl;epoch=0;return ending(End::Released,"driver_takeover");
            }
            // Loader 0.44+: the driver's brake revokes the pedals after a command that held them.
            // It ends LCC too; the cruise control button engages both again.
            if(pedal_sequence && frame.drive->sequence>=pedal_sequence && !(frame.drive->axes&2) && !(taken&2)) {
                taken|=2;std::cout<<"The driver's brake: ACC and LCC off"<<std::endl;return ending(End::Released,"driver_brake");
            }
            const auto settings=configuration.load();
            auto enabled_axes=axes();
            if(!enabled_axes) {std::cout<<"ACC and LCC disabled; releasing control"<<std::endl;return ending(End::Released,"axes_disabled");}
            const bool acc=enabled_axes&2;bool lcc=enabled_axes&1;
            if(const auto cruise=cruise_speed(frame);cruise_engage && !std::isnan(cruise)) {
                switch(cruise_button.update(cruise,acc,frame.drive->throttle_manual,now)) {
                case CruiseButton::Event::Off: std::cout<<"Cruise control button: off"<<std::endl;return ending(End::Toggle,"cruise_button_off");
                case CruiseButton::Event::Reengage: std::cout<<"Cruise control button: ACC again at "<<cruise*3.6<<" km/h"<<std::endl;return ending(End::Reengage,"cruise_button_reengage");
                case CruiseButton::Event::NotCancelled: throw std::runtime_error("The game's cruise control did not cancel on a brake pulse; it keeps the speed");
                case CruiseButton::Event::None: break;
                }
            }
            // The driver's steering overrides LCC (the loader passes it alone); LCC resumes 0.5 s
            // after the stick is let go and ACC keeps running. Steering for steering_takeover_s
            // ends both.
            if(driver_stick.update(frame.drive->steering_manual,lcc,now,settings->steering_takeover_s)) {
                std::cout<<"The driver steered for "<<settings->steering_takeover_s<<" s: ACC and LCC off"<<std::endl;return ending(End::Released,"driver_steering");
            }
            const bool driver_steering=driver_stick.yields(lcc,now);
            if(!acc) speed_pid.integral=0;
            // A game hitch stops the state for a moment: up to 1 s the session stays armed with a
            // hold command computed each frame from the last one (stale_hold.hpp: the steering
            // input that holds the wheel angle, the last brakes, no throttle after 0.2 s; a new
            // sequence and stamp, as it is computed now) and nothing else is computed on old
            // state; longer is a lost game. A paused game ends the session as a pause.
            if(frame.vehicle->paused) {std::cout<<"The game paused"<<std::endl;return ending(End::Paused,"game_paused");}
            if(now-frame.drive_time>1s || now-frame.vehicle_time>1s || !std::isfinite(frame.vehicle->speed_mps))
                throw std::runtime_error("Current game state is unavailable for over 1 s");
            if(now-frame.drive_time>200ms || now-frame.vehicle_time>200ms) {
                if(!stale_since) {stale_since=now;std::cout<<"Game state late; holding the wheel angle and the brakes"<<std::endl;}
                if(last_command) {
                    auto again=stale_hold(*last_command,std::chrono::duration<double>(now-*stale_since).count(),last_steered,settings->relative_steering,
                                          frame.drive->steering_applied,frame.vehicle->speed_mps);
                    again.sequence=++sequence;again.sent_steady_ns=steady_ns();publisher->publish(again);
                }
                next+=20ms;if(next<Clock::now()) next=Clock::now();
                std::this_thread::sleep_until(next);
                continue;
            }
            if(stale_since) {
                std::cout<<"Game state back after "<<std::chrono::duration<double>(now-*stale_since).count()<<" s"<<std::endl;stale_since.reset();
                previous=now; // the controllers' dt skips the hitch
            }
            // ---- Lateral, the lane: the lane in use from the provider's files and the turn signal
            // lane change.
            // Cruise mode, every 0.25 s: follow the provider's revisions of the lane in use (from
            // its file). A truck off its lane (the driver changed lanes) takes the lane it is in
            // from any of the three files at once, without waiting for the provider to reset.
            // When the lane's file moved on to another lane (the provider reset after a lane
            // change), the same lane is taken from the file that has it now, keeping the merge
            // in progress; until then the loaded lane stays.
            if(cruise_engage && lcc && now>=next_lane_read) {
                next_lane_read=now+250ms;
                bool moved=!lane;
                // Through junction_turns: a lane with a wide turn spliced in is extended from its unspliced copy.
                if(lane) try {junction_turns.extend(*lane,lane_source.file(lane_side));} catch(const std::exception&) {moved=true;}
                if(!lane || !was_on_lane) {
                    if(auto [fresh,side]=find_lane(frame);fresh) {lane=std::move(fresh);lane_side=side;lane_replaced=true;}
                } else if(moved) {
                    const auto [x,y]=rear_point(frame);
                    const auto offset=lane->offset(x,y,lane->progress),heading=lane->heading(lane->progress);
                    for(const int side:{0,-1,1}) {
                        auto fresh=read_lane(side);
                        if(!fresh) continue;
                        const auto p=fresh->track(x,y);
                        if(std::abs(fresh->offset(x,y,p.s)-offset)>.3 || std::abs(std::remainder(fresh->heading(p.s)-heading,2*std::numbers::pi))>.05) continue;
                        if(merge) merge->s0+=p.s-lane->progress;
                        lane=std::move(fresh);lane_side=side;
                        break;
                    }
                }
            }
            // Turn signal lane change (lane_change_request.hpp), from the lever in the relay's
            // powertrain state (the driver's or the assistance's own signal). It is checked while LCC
            // steers on the followed lane with the truck on it: the side lane from its file and the
            // truck's place on it (the rear point), then the gap (lane_gap.hpp: front and rear from
            // the rear point, the trailer included).
            const int signal=frame.powertrain && now-frame.powertrain_time<=1s && frame.powertrain->turn_signal_left!=frame.powertrain->turn_signal_right?(frame.powertrain->turn_signal_left?-1:1):0;
            // The planner's current request (none after 1 s without one): -1/1 its lane change's signal,
            // -2/2 a junction's turn signal.
            const auto wanted_signal=now-frame.wanted_signal_time<=1s?frame.wanted_signal:std::nullopt;
            // Who set the lever, before the request reads it: a lever change that follows the
            // assistance's own press (turn_signals.update below, in an earlier frame) is its own
            // from this first frame, so its 3 s apply (observe() does nothing for an unchanged lever).
            // With the planner's request: whether the assistance's own signal is a turn signal.
            if(const auto lever=signal_lever(frame,now)) turn_signals.observe(signal_t(now),*lever,wanted_signal);
            // The merge a start would plan (the same as change.start below), and whether the target
            // lane stays one lane over along it (lane_along: the stretch the merge takes).
            std::unique_ptr<LanePath> target;LateralController::Output to{};double target_rear_x=0;LaneMerge planned{};
            // The assistance's turn signal for a junction is no lane change request (lane_change_signal).
            const auto change=lane_change.update(turn_signals.lane_change_signal(signal),now,cruise_engage && lcc,lcc_state==Lcc::Active && lane && lane_side==0 && was_on_lane,turn_signals.by==2,
                [&](int side) {
                    target=read_lane(side);
                    const auto [x,y]=rear_point(frame);
                    const auto axles=kinematic_axles(frame.axle_wheels,frame.grounded);
                    if(!target) return LaneChangeRequest::Target{};
                    to=LateralController::update(*target,x,y,frame.ego_yaw,frame.vehicle->speed_mps,axles.wheelbase(),lateral_settings(*settings));
                    target_rear_x=axles.rear_x;
                    planned=LaneMerge::start(to.s,to.offset,to.heading_error,frame.vehicle->speed_mps,settings->lane_change_lateral_acceleration_mps2,settings->lane_change_min_s);
                    return LaneChangeRequest::Target{true,to.offset,target->width,lane_along(*lane,*target,to.s,planned.length,side)};
                },
                [&] {
                    return lane_gap(frame.actors,*target,to.s,frame.front_axle+settings->front_overhang_m-target_rear_x,(now-frame.trailer_time<=200ms?15.0:3.0),
                                    std::max(0.0,frame.vehicle->speed_mps),frame.ego_z,grade.grade);
                });
            if(change.withdrawn) std::cout<<"Lane change request withdrawn"<<std::endl;
            if(change.wait_changed) std::cout<<"Lane change to the "<<(lane_change.request<0?"left":"right")<<" waits: "<<lane_change.waiting<<std::endl;
            if(change.start) {
                merge=planned;
                lane=std::move(target);lane_side=lane_change.changing;
                std::cout<<"Lane change to the "<<(lane_change.changing<0?"left":"right")<<" over "<<merge->length<<" m"<<std::endl;
            }
            // ---- The frame's set speed (cruise speed, speed limit; the limits ahead below, with the
            // lane) and the GT's freshness.
            const auto dt=std::chrono::duration<double>(now-previous).count();
            // The distance driven (the stop point's countdown in a gap); a long first frame counts 0.2 s.
            if(std::isfinite(frame.vehicle->speed_mps) && std::isfinite(dt)) travelled+=std::max(0.0,frame.vehicle->speed_mps)*std::clamp(dt,0.0,.2);
            if(ground_truth) grade.update(frame.ego_x,frame.ego_y,frame.ego_z);
            auto speed_target=cruise_engage?set_speed:settings->target_speed_mps;
            // The road's speed limit (SDK navigation, 0 none) with the tolerated excess caps the
            // set speed; a lower limit is reached on the ACC's set-speed ramp after the sign.
            const double speed_limit=frame.powertrain && now-frame.powertrain_time<=1s && frame.powertrain->speed_limit_mps>0?frame.powertrain->speed_limit_mps:NAN;
            if(std::isfinite(speed_limit)) speed_target=std::min(speed_target,speed_limit*(1+settings->speed_limit_tolerance)-settings->speed_limit_margin_mps);
            auto steering_target=settings->steering_target;double steering_rate=0;
            double path_error=0,path_offset=0,remaining=0,lead_gap=std::numeric_limits<double>::infinity(),lead_ahead=lead_gap;
            std::optional<uint64_t> lead_id;double lead_speed=0;uint64_t lead_combination=0;
            // MPC lead: bumper-to-bumper gap; front_offset is the gap reference point to the front bumper.
            double front_offset=frame.front_axle+settings->front_overhang_m,cruise_target=speed_target;
            if(ground_truth && (now-frame.pose_time>200ms || now-frame.traffic_time>200ms)) throw std::runtime_error("Current GT pose/traffic observation is unavailable");
            // ---- Lateral, LCC: the lane errors, LCC's state, the merge and the steering target
            // (with ACC: the curve speed and the lane end).
            // Lane errors (against the smoothed lane, at the rear point) and the LCC state. LCC
            // takes the lane once the truck is settled in it (lcc_state.hpp: 0.4 m inside the lane
            // edge counting the travel to turn back, 0.1 rad) and the driver has let go; it keeps
            // it while within half a lane width.
            // The axles come from the GT geometry; without GT (start mode without path_file) there
            // is no lane to use them on.
            const auto axles=ground_truth?kinematic_axles(frame.axle_wheels,frame.grounded):KinematicAxles{0,0};
            // Junctions (junction_turn.hpp): the wide turn spliced into the lane ahead (junction_paths: planned
            // once per lane or scene file version when a junction is within 100 m, used when the space it needs
            // outside the lane is free, fixed 3 m before its start) and the speed cap through junctions
            // (junction_speed_cap, applied with the curve speed below). The lane may be rebuilt here, ahead of
            // the truck only. The lane file's junction events are read every 0.25 s, at once on a new path.
            junction_turn::Frame junction;
            const bool cap_on=junction_cap_on.load(),paths_on=junction_paths_on.load();
            if(lane && (cap_on || paths_on)) {
                if(now>=next_junction_read || lane->path_id!=junction_events_path) {
                    next_junction_read=now+250ms;junction_events_path=lane->path_id;
                    junction_events=junction_spans.spans(lane_source.file(lane_side),lane->path_id);
                }
                junction_turn::Inputs in;
                in.t=signal_t(now);in.front_m=frame.front_axle+settings->front_overhang_m-axles.rear_x;
                in.speed=frame.vehicle->speed_mps;in.deceleration=settings->curve_deceleration_mps2;
                in.cap=cap_on;in.paths=paths_on;
                in.actors=&frame.actors;in.ego_z=frame.ego_z;in.grade=grade.grade;in.stop_s=last_stop_s;
                in.scene=[&] {return scene_source.scene();};
                junction=junction_turns.update(*lane,junction_events,in);
                for(const auto& line:junction.log) std::cout<<line<<std::endl;
            }
            LateralController::Output goal{};LaneFit fit;
            if(lane) {
                const auto [rear_x,rear_y]=rear_point(frame);
                goal=LateralController::update(*lane,rear_x,rear_y,frame.ego_yaw,frame.vehicle->speed_mps,axles.wheelbase(),lateral_settings(*settings));
                path_error=goal.distance;path_offset=goal.offset;remaining=goal.remaining;
                // On the lane (the merge's path during a merge or lane change) and settled in it.
                fit=lane_fit(goal.offset,goal.heading_error,merge?merge->at(goal.s).offset:0,lane->width,frame.vehicle->speed_mps);
            }
            const bool on_lane=fit.on_lane;
            const auto lcc_step=lcc_machine.update(lcc,bool(lane),cruise_engage,driver_steering,fit,lane_replaced);
            const auto previous_lcc=lcc_step.previous;
            if(lcc_step.merge_reset) merge.reset();
            else if(lcc_step.merge_start) merge=LaneMerge::start(goal.s,goal.offset,goal.heading_error,frame.vehicle->speed_mps);
            if(merge && merge->done(goal.s)) merge.reset();
            if(const auto ended=lane_change.finish(merge.has_value(),lcc_state==Lcc::Active);ended.side)
                std::cout<<"Lane change to the "<<(ended.side<0?"left":"right")<<(ended.interrupted?" interrupted":" done")<<std::endl;
            was_on_lane=lane && on_lane;
            if(lcc_state!=previous_lcc) {
                std::cout<<"LCC: "<<(lcc_state==Lcc::Active?"steering":lcc_state==Lcc::Yield?"yields to the driver's steering":lcc_state==Lcc::Off?"off":"searching for a lane");
                if(lcc_state==Lcc::Search) {
                    if(!lane) std::cout<<" ("<<lane_problem<<")";
                    else std::cout<<" (offset "<<goal.offset<<" m, heading error "<<goal.heading_error<<" rad, lane width "<<lane->width<<" m)";
                }
                if(merge) std::cout<<"; merging over "<<merge->length<<" m from "<<goal.offset<<" m";
                std::cout<<std::endl;
            } else if(lane_replaced && merge) std::cout<<"LCC: new lane (path "<<lane->path_id<<"); merging over "<<merge->length<<" m from "<<goal.offset<<" m"<<std::endl;
            lane_replaced=false;
            // Start mode: a fixed lane that the truck left is not coming back.
            if(lcc_state==Lcc::Search && lane && !cruise_engage && !acc) throw std::runtime_error("LCC lane reference lost; releasing assistance");
            const bool steering=lcc_state==Lcc::Active,lane_frame=lane && on_lane;
            if(!steering) eps.reset();
            LaneMerge::Reference reference{0,0,0};
            double wheel_angle=0,wheel_rate=0;
            if(lane) {
                if(merge) reference=merge->at(goal.s);
                if(lane_frame) front_offset-=axles.rear_x; // lane distances are from the rear point
                wheel_angle=goal.wheel_angle;wheel_rate=goal.wheel_rate;
                if(lateral_mpc) {
                    LccMpc::Input in;
                    in.enable=steering;in.speed_mps=frame.vehicle->speed_mps;
                    in.lateral_error_m=goal.offset-reference.offset;in.heading_error_rad=goal.heading_error-reference.heading;
                    for(int i=0;i<LccMpc::preview_points;++i) {
                        const auto s=goal.s+i*LccMpc::preview_step_m;
                        in.curvature_preview[i]=lane->curvature(s,settings->curvature_window_m)+(merge?merge->at(s).curvature:0);
                    }
                    in.wheel_angle_rad=settings->steering_angle_per_unit_rad*(std::isfinite(frame.drive->steering_applied)?frame.drive->steering_applied:0);
                    in.wheelbase_m=axles.wheelbase();
                    in.trailer_connected=now-frame.trailer_time<=200ms;
                    in.hitch_angle_rad=std::remainder(frame.ego_yaw-frame.trailer_yaw,2*std::numbers::pi);
                    const auto& out=lcc_mpc.update(in);
                    // Status 4 (inputs out of range): the baseline steers this frame.
                    if(in.enable && out.status!=LccMpc::BadInput) {wheel_angle=out.wheel_angle_rad;wheel_rate=out.wheel_rate_rad_s;}
                    // Its plan in the world: sample i is i*dt ahead at the current speed, moved left
                    // of the lane by the reference (the merge) plus the planned error.
                    mpc_points.clear();
                    if(in.enable && out.status==LccMpc::Mpc)
                        for(int i=0;i<LccMpc::predicted_points;++i) {
                            const auto s=goal.s+std::max(0.0,frame.vehicle->speed_mps)*i*out.predicted_dt_s;
                            const auto c=lane->at(s);const auto h=lane->heading(s);
                            const auto r=(merge?merge->at(s).offset:0)+out.predicted_offset_m[i];
                            mpc_points.push_back({c.x-std::sin(h)*r,c.y+std::cos(h)*r});
                        }
                }
                if(steering) {
                    steering_target=std::clamp(wheel_angle/settings->steering_angle_per_unit_rad,-1.0,1.0);
                    steering_rate=wheel_rate/settings->steering_angle_per_unit_rad;
                    if(acc) {
                        // Curve speed from the lane ahead (curve_speed.hpp).
                        speed_target=std::min(speed_target,curve_speed(*lane,goal.s,settings->lateral_acceleration_mps2,settings->curve_deceleration_mps2));
                        // The junction speed cap (junction_speed.hpp), said once per junction when it slows the truck.
                        if(cap_on && junction.cap<speed_target) {
                            if(junction.cap_prefab!=junction_cap_said) {
                                std::cout<<"Junction speed cap: "<<std::lround(junction.cap*36)/10.0<<" km/h for junction "<<junction.cap_prefab<<" (R "
                                         <<std::lround(junction.cap_radius_m*10)/10.0<<" m, "<<(junction.cap_distance_m>0?std::to_string(std::lround(junction.cap_distance_m))+" m ahead":std::string("in it"))
                                         <<"), slowing from "<<std::lround(frame.vehicle->speed_mps*3.6)<<" km/h"<<std::endl;
                                junction_cap_said=junction.cap_prefab;
                            }
                            speed_target=junction.cap;
                        }
                        cruise_target=speed_target;
                        // The PID stops at the lane end on a speed ramp; the MPC sees a stopped car
                        // there, placed so its 5 m standstill gap leaves the rear point 1 m short
                        // (stop_point.hpp).
                        if(mpc) {const auto end=lane_end_lead(remaining);lead_gap=end.gap;lead_id=lane_end_id;lead_speed=0;lead_ahead=end.ahead;}
                        else speed_target=std::min(speed_target,std::sqrt(2*settings->stopping_deceleration_mps2*std::max(0.0,remaining-1)));
                    }
                }
            }
            // The speed limits ahead on the lane in use (speed_limit_preview.hpp), with ACC and the truck
            // on the lane: a lower limit ahead lowers the set speed so that the front bumper is at it
            // 2 m before the sign, a passed one holds until the game's limit changes. It only lowers
            // the target: a higher limit ahead waits for the game's. The events are the lane file's
            // the lane came from (after a lane change the target lane's), only of the lane's path.
            double preview_cap=INFINITY;
            if(preview_on.load() && lane_frame && acc) {
                if(now>=next_limit_read || lane->path_id!=limit_events_path) {
                    next_limit_read=now+250ms;limit_events_path=lane->path_id;
                    limit_events=speed_limits.events(lane_source.file(lane_side),lane->path_id);
                }
                LimitPreviewSettings preview_settings;
                preview_settings.deceleration_mps2=preview_deceleration.load();
                preview_settings.tolerance=settings->speed_limit_tolerance;preview_settings.margin_mps=settings->speed_limit_margin_mps;
                // The provider's arc length (the events'): past a wide turn's splice the lane's own differs.
                const double reference_s=junction_turns.provider_s(*lane,lane->progress);
                const auto preview=limit_preview(limit_events,junction_turns.provider_s(*lane,lane->progress+front_offset),reference_s,preview_settings);
                if(preview.cap<speed_target) {
                    preview_cap=preview.cap;
                    if(!preview.passed && (preview.s!=limit_said_s || preview.limit_mps!=limit_said_mps)) {
                        std::cout<<"Speed limit preview: limit "<<std::lround(preview.limit_mps*3.6)<<" in "<<std::lround(preview.distance_m)<<" m (s="<<preview.s
                                 <<"), slowing from "<<std::lround(frame.vehicle->speed_mps*3.6)<<" km/h"<<std::endl;
                        limit_said_s=preview.s;limit_said_mps=preview.limit_mps;
                    }
                }
                speed_target=std::min(speed_target,preview.cap);cruise_target=std::min(cruise_target,preview.cap);
            }
            // The planner's stop point (stop_point.hpp) on the followed path while the truck is on the
            // lane: the MPC sees a stopped car placed so the front bumper stops stop_margin_m before
            // the line (the nearer of it and the lane end); the PID stops there on a speed ramp.
            // The entry for the followed path (the main one or a lane beside); none matching right
            // after a lane change: the last distance, counted down, for up to 3 s.
            // The reference point's provider arc length (the stop's s is the provider's; past a wide turn's
            // splice the lane's own distance differs: junction_turns maps them).
            const double path_s=lane?junction_turns.provider_s(*lane,lane->progress):NAN;
            const auto stop_frame=stop_points.update(signal_t(now),lane?std::optional<long long>(lane->path_id):std::nullopt,path_s,travelled);
            if(stop_frame.stale_notice) std::cout<<"No stop point message for over 1 s; holding the stop at s="<<stop_points.stop().s<<std::endl;
            if(stop_frame.held_notice) std::cout<<"Stop point not given for path "<<(lane?lane->path_id:0)<<"; keeping the line "<<*stop_frame.ahead<<" m ahead, counted down, for up to "<<stop_points.hold_s<<" s"<<std::endl;
            // The line in the provider's arc length (a held distance counted down: from where the truck is).
            last_stop_s=!lane?NAN:stop_frame.ahead?path_s+*stop_frame.ahead:stop_frame.s?*stop_frame.s:NAN;
            if(lane_frame && acc && (stop_frame.ahead || stop_frame.s)) {
                const double line_ahead=junction_turns.lane_s(*lane,last_stop_s)-lane->progress;
                if(mpc) {
                    const auto line=stop_line_lead(line_ahead,front_offset,settings->stop_margin_m);
                    if(line.gap<lead_gap) {lead_gap=line.gap;lead_id=stop_point_id;lead_speed=0;lead_ahead=line.ahead;}
                } else speed_target=std::min(speed_target,stop_line_speed(line_ahead,front_offset,settings->stop_margin_m,settings->stopping_deceleration_mps2));
            }
            // ---- Longitudinal: the lead, the lane end, then the command (steering, pedals, the
            // cruise button's brake pulse, the turn signal presses).
            // The lead from the traffic (lead_selection.hpp): along the lane when on it, else along
            // the heading; the PID's target lowered per vehicle ahead.
            if(ground_truth && acc) {
                const LeadFollowing follow{mpc,front_offset,frame.vehicle->speed_mps,frame.front_axle,settings->standstill_gap_m,settings->following_time_s,settings->following_gain};
                const auto found=select_lead(frame.actors,{lane.get(),lane_frame,goal.offset,frame.ego_x,frame.ego_y,frame.ego_yaw,frame.ego_z,grade.grade},follow,
                                             {speed_target,lead_id,lead_gap,lead_ahead,lead_speed});
                speed_target=found.speed_target;lead_id=found.id;lead_gap=found.gap;lead_ahead=found.ahead;lead_speed=found.speed;
                lead_combination=found.combination;
            }
            if(lane) {
                const bool lane_end_hold=mpc && acc && lead_id==lane_end_id && acc_mpc.output().mode==AccMpc::Hold;
                if(steering && (lane_end_hold || (remaining<=1 && (!acc || (!mpc && std::abs(frame.vehicle->speed_mps)<0.1))))) {std::cout<<"Lane reference ended; releasing control"<<std::endl;return ending(End::Released,"lane_end",lane_end_hold?"stopped at the lane end":"lane end");}
            }
            const auto lead=leads.update(lead_id,lead_gap,lead_speed,std::chrono::duration<double>(now-started).count(),{},lead_combination);
            ets2_msgs::msg::DriveCommand command;
            command.owner=owner;command.epoch=epoch;command.sequence=++sequence;
            command.sent_steady_ns=steady_ns();
            command.axes=enabled_axes;
            // The message's float32 inputs and int8 retarder step take values already clamped to
            // their range (steering [-1, 1], pedals [0, 1], step 0..5: virtual_eps, speed_pid, acc_mpc).
            command.steering=steering?float(steering_target):0.f;
            if(steering && settings->relative_steering) {
                if(!std::isfinite(frame.drive->steering_applied)) throw std::runtime_error("Applied steering feedback is unavailable");
                command.steering=float(eps.command(steering_target,steering_rate,frame.drive->steering_applied,frame.vehicle->speed_mps,dt,eps_settings(*settings)));
            }
            // The PID (speed_pid.hpp); the MPC below replaces its pedals.
            const auto effort=speed_pid.update(speed_target,frame.vehicle->speed_mps,dt,
                {settings->throttle_gain,settings->brake_gain,settings->speed_integral_gain,settings->speed_derivative_gain});
            previous=now;
            command.throttle=acc?float(std::max(0.0,effort)):0.f;command.brake=acc?float(std::max(0.0,-effort)):0.f;
            if(mpc) {
                AccMpc::Input in;
                in.enable=acc;in.set_speed_mps=cruise_target;in.time_gap_s=settings->following_time_s;
                in.ego_speed_mps=frame.vehicle->speed_mps;in.ego_accel_mps2=frame.vehicle->acceleration_base_mps2[0];
                in.lead_valid=lead.valid;in.lead_gap_m=lead.gap_m;in.lead_speed_mps=lead.speed_mps;in.lead_accel_mps2=lead.accel_mps2;
                // Resume from HOLD: the driver taps the accelerator.
                // Or a stop point that held the truck was cancelled (stop_point.hpp: the ACC leaves
                // HOLD by itself only for a real lead pulling away within 3 s).
                in.resume=(std::isfinite(frame.drive->throttle_manual) && frame.drive->throttle_manual>.2) || stop_frame.resume;
                in.engine_rpm=frame.vehicle->engine_rpm;
                in.gear=frame.actuation && now-frame.actuation_time<=200ms && frame.actuation->engine_gear_available?frame.actuation->engine_gear:0;
                // Mass estimator: grade (NaN unknown), no prior yet (learns from 20.3 t), and the
                // applied pedals and retarder so the driver's own throttle teaches it too.
                in.pitch_rad=grade.grade;in.mass_prior_kg=0;
                in.actuation_valid=frame.actuation && now-frame.actuation_time<=200ms;
                if(in.actuation_valid) {in.throttle_applied=frame.actuation->throttle_applied;in.brake_applied=frame.actuation->brake_applied;}
                in.retarder_applied=frame.powertrain && now-frame.powertrain_time<=200ms?int32_t(frame.powertrain->retarder_step):-1;
                const auto& out=acc_mpc.update(in,std::chrono::duration<double>(now-started).count());
                // A non-finite MPC output: its state is lost and does not come back; the session ends
                // without sending this frame (the release follows; the last command sent was finite).
                if(acc && out.status==AccMpc::NonFinite) {std::cout<<"ACC MPC output not finite; releasing control"<<std::endl;return ending(End::Released,"acc_fault","ACC MPC output not finite");}
                stop_points.holding(acc && out.mode==AccMpc::Hold && lead_id==stop_point_id);
                command.throttle=acc?float(out.throttle):0.f;
                if(enabled_axes&4) {command.brake=acc?float(out.brake):0.f;command.retarder_step=acc?int8_t(out.retarder_step):int8_t(0);command.engine_brake=acc && out.engine_brake;}
                else command.brake=acc?float(AccMpc::folded_brake(out)):0.f;
            }
            if(cruise_button.brakes(acc,cruise_speed(frame))) {command.throttle=0;command.brake=std::max(command.brake,.05f);}
            // The planner's turn signal as lever presses (the relay forwards new counts). A signal
            // the assistance turns on for a lane change (-1/1) starts the same turn signal lane change
            // as the driver's; one for a junction's turn (-2/2) does not.
            // Without a current request the assistance's own signal goes off (the planner stopped).
            if(const auto lever=signal_lever(frame,now)) turn_signals.update(signal_t(now),wanted_signal,*lever);
            command.left_signal_presses=turn_signals.left;command.right_signal_presses=turn_signals.right;
            // The planner's new activate request (a manual toll booth) as one press of the game's
            // activate input; the relay presses each count it has not seen in this epoch.
            if(activate_presses.update(frame.activate_requests,true)) std::cout<<"Activate press "<<activate_presses.presses<<" (the planner: a manual toll booth)"<<std::endl;
            command.activate_presses=activate_presses.presses;
            if(enabled_axes&2) pedal_sequence=command.sequence;
            publisher->publish(command);last_command=command;last_steered=steering;
            // ---- Publish: HUD inputs, AssistState, the lane in use, the disengage log, the 1 Hz line.
            // HUD inputs. The ACC mark: the lead's rear bumper (150 m at most), or without a lead
            // the gap ACC keeps (front bumper + 5 m + time gap); along the lane when the truck is
            // on it, else on the arc of its yaw rate.
            const auto v=std::max(0.0,frame.vehicle->speed_mps);
            const bool lead_marked=acc && lead.valid && lead.id!=lane_end_id && lead.id!=stop_point_id && std::isfinite(lead_ahead) && lead_ahead<=150;
            std::optional<double> mark;
            if(lead_marked) mark=std::max(2.0,lead_ahead);
            else if(acc) mark=front_offset+5+settings->following_time_s*v;
            std::array<double,3> mark_pose{};
            if(mark && lane_frame) {
                const auto s=lane->progress+*mark;const auto p=lane->at(s);
                mark_pose={p.x,p.y,lane->heading(s)};
            } else if(mark && ground_truth) {
                const auto yaw_rate=frame.vehicle->angular_velocity_base_radps[2];
                const auto arc=hud::arc(frame.ego_x,frame.ego_y,frame.ego_yaw,v>1 && std::isfinite(yaw_rate)?yaw_rate/v:0,*mark);
                const auto [px,py]=arc[arc.size()-2];const auto [x,y]=arc.back();
                mark_pose={x,y,std::atan2(y-py,x-px)};
            }
            // LCC's path at 20 Hz: from 1 m past the front bumper (front_offset is from the rear
            // point here; under the cab it only overlapped the truck) to the ACC mark, or 3 s ahead
            // (40-120 m); through the merge during a (re)engagement or lane change.
            if(ground_truth && now>=next_hud) {
                next_hud=now+50ms;
                nav_msgs::msg::Path path;path.header.frame_id="world";path.header.stamp=frame.pose_stamp;
                const auto ribbon_start=front_offset+1,ribbon_end=mark?*mark:ribbon_start+std::clamp(3*v,40.0,120.0);
                if(steering && lane && ribbon_end-ribbon_start>=hud::step_m)
                    for(const auto& [x,y]:hud::lane(*lane,lane->progress+ribbon_start,ribbon_end-ribbon_start,merge?&*merge:nullptr)) {
                        geometry_msgs::msg::PoseStamped pose;pose.pose.position.x=x;pose.pose.position.y=y;pose.pose.orientation.w=1;path.poses.push_back(pose);
                    }
                plan_path->publish(path);
                nav_msgs::msg::Path plan;plan.header=path.header;
                if(steering) for(const auto& [x,y]:mpc_points) {
                    geometry_msgs::msg::PoseStamped pose;pose.pose.position.x=x;pose.pose.position.y=y;pose.pose.orientation.w=1;plan.poses.push_back(pose);
                }
                mpc_plan->publish(plan);
            }
            {
                ets2_msgs::msg::AssistState state;
                state.header.stamp=frame.pose_stamp;state.header.frame_id="world";
                state.lcc_state=uint8_t(lcc_state);state.acc_active=acc;
                if(lane) {
                    state.lane_path_id=lane->path_id;state.lane_s_m=goal.s;state.lane_remaining_m=remaining;
                    state.lateral_offset_m=goal.offset;state.heading_error_rad=goal.heading_error;state.lane_curvature=goal.path_curvature;
                }
                state.merge_offset_m=reference.offset;state.merge_heading_rad=reference.heading;
                state.lane_source=int8_t(lane_side);state.lane_change_request=int8_t(lane_change.request);state.lane_change_active=int8_t(lane_change.changing);
                state.lane_change_interrupted=int8_t(lane_change.interrupted);
                state.turn_signal_by=int8_t(turn_signals.by);state.turn_signal_cancelled=turn_signals.cancelled;
                state.lcc_status=lane && lateral_mpc?lcc_mpc.output().status:0;
                state.wheel_angle_target_rad=wheel_angle;state.wheel_rate_target_rad_s=wheel_rate;
                state.steering_target=steering_target;state.steering_input=command.steering;state.steering_applied=frame.drive->steering_applied;
                state.set_speed_mps=cruise_engage?set_speed:settings->target_speed_mps;state.target_speed_mps=mpc?cruise_target:speed_target;
                if(mpc) {state.acc_mode=acc_mpc.output().mode;state.accel_target_mps2=acc_mpc.output().a_des_mps2;state.mass_kg=acc_mpc.output().mass_kg;}
                state.lead_valid=lead.valid;state.lead_gap_m=lead.gap_m;state.lead_speed_mps=lead.speed_mps;state.grade=grade.grade;
                state.acc_mark=mark && ground_truth?(lead_marked?2:1):0;
                state.acc_mark_x=mark_pose[0];state.acc_mark_y=mark_pose[1];state.acc_mark_heading=mark_pose[2];
                state.lane_width_m=lane?lane->width:0;state.driver_throttle=acc && frame.drive->throttle_manual>0;
                state.lead_id=lead_marked?lead.id:0;state.lane_change_blocker_id=lane_change.request?lane_change.blocker:0;
                state.target_gap_m=5+settings->following_time_s*v;state.curve_lateral_acceleration_mps2=settings->lateral_acceleration_mps2;
                // Truck outline: front bumper (estimate, front_overhang_m) and 1 m behind the last axle.
                double last_axle=0;for(const auto& [index,w]:frame.axle_wheels) last_axle=std::min(last_axle,w.x);
                state.truck_front_m=frame.front_axle+settings->front_overhang_m;state.truck_rear_m=last_axle-1;
                assist_state->publish(state);
            }
            // The lane in use, 50 m behind to 400 m ahead, once a second.
            if(lane && now>=next_lane_publish) {
                next_lane_publish=now+1s;
                nav_msgs::msg::Path path;path.header.frame_id="world";path.header.stamp=frame.pose_stamp;
                for(const auto& p:lane->points) if(p.s>=lane->progress-50 && p.s<=lane->progress+400) {
                    geometry_msgs::msg::PoseStamped pose;pose.pose.position.x=p.x;pose.pose.position.y=p.y;pose.pose.orientation.w=1;path.poses.push_back(pose);
                }
                lane_path->publish(path);
            }
            {
                DisengageSample e;
                e.t=std::chrono::duration<double>(now-started).count();e.speed=frame.vehicle->speed_mps;e.set_speed=set_speed;e.target_speed=mpc?cruise_target:speed_target;
                if(mpc) {e.accel_target=acc_mpc.output().a_des_mps2;e.acc_mode=acc_mpc.output().mode;}
                e.throttle=command.throttle;e.brake=command.brake;e.steering=command.steering;e.steering_applied=frame.drive->steering_applied;
                e.driver_throttle=frame.drive->throttle_manual;e.driver_brake=frame.drive->brake_manual;e.driver_steering=frame.drive->steering_manual;
                e.lcc=int(lcc_state);e.lane_change=lane_change.changing;
                if(lane) {e.lane_offset=goal.offset;e.heading_error=goal.heading_error;e.lane_remaining=remaining;}
                if(lead.valid) {e.lead_gap=lead.gap_m;e.lead_speed=lead.speed_mps;}
                e.cruise=cruise_speed(frame);e.axes=frame.drive->axes;
                e.state_age_ms=std::chrono::duration<double,std::milli>(now-std::min(frame.drive_time,frame.vehicle_time)).count();
                events.sample(e);
            }
            if(now>=report) {
                std::cout<<"speed="<<frame.vehicle->speed_mps<<" target="<<speed_target<<" speed_limit="<<speed_limit<<" limit_preview="<<preview_cap<<" path_error="<<path_error<<" path_offset="<<path_offset<<" remaining="<<remaining<<" lead_gap="<<lead_gap<<" lead_accel="<<lead.accel_mps2
                    <<" steering_target="<<steering_target<<" steering_applied="<<frame.drive->steering_applied<<" steering_input="<<command.steering<<" throttle="<<command.throttle<<" brake="<<command.brake
                    <<" axes="<<unsigned(frame.drive->axes)<<" accepted_sequence="<<frame.drive->sequence
                    <<" driver_throttle="<<frame.drive->throttle_manual<<" driver_steering="<<frame.drive->steering_manual<<(driver_steering?" (LCC yields)":"");
                if(cruise_engage) std::cout<<" game_cruise="<<cruise_speed(frame);
                std::cout<<" lcc="<<(lcc_state==Lcc::Active?"steering":lcc_state==Lcc::Yield?"yield":lcc_state==Lcc::Off?"off":"search")<<" merge_offset="<<reference.offset<<" lane_source="<<lane_side<<" lane_change="<<lane_change.changing;
                if(cap_on) std::cout<<" junction_cap="<<junction.cap;
                if(paths_on) std::cout<<" wide_turn="<<(junction.wide.empty()?"none":"\""+junction.wide+"\"");
                if(lane && lateral_mpc) std::cout<<" lcc_status="<<unsigned(lcc_mpc.output().status)<<" trailer="<<(now-frame.trailer_time<=200ms)
                    <<" hitch="<<std::remainder(frame.ego_yaw-frame.trailer_yaw,2*std::numbers::pi);
                if(mpc) std::cout<<" acc_mode="<<unsigned(acc_mpc.output().mode)<<" a_des="<<acc_mpc.output().a_des_mps2
                    <<" retarder="<<int(command.retarder_step)<<" engine_brake="<<command.engine_brake
                    <<" mass_t="<<acc_mpc.output().mass_kg/1000<<(acc_mpc.output().mass_valid?"":"(learning)")<<" grade="<<grade.grade<<" lead="<<(!lead.valid?"none":lead.id==lane_end_id?"lane_end":lead.id==stop_point_id?"stop_point":std::to_string(lead.id));
                std::cout<<std::endl;
                report=now+1s;
            }
            next+=20ms;
            if(next<Clock::now()) next=Clock::now(); // overrun: restart the schedule
            std::this_thread::sleep_until(next);
        }
        return ending(End::Stopped,"node_stopped");
    };
    // A session that ended (or failed to arm): the event file and drive.log. At the end: the
    // relay's last drive state and the ages of the game state and GT.
    const auto log_end=[&](const char* failure) {
        nlohmann::json at_end;
        if(live.drive) at_end["drive"]={{"armed",live.drive->armed},{"reason",live.drive->reason},{"axes",live.drive->axes},{"throttle_manual",live.drive->throttle_manual},
                                   {"brake_manual",live.drive->brake_manual},{"steering_manual",live.drive->steering_manual},{"available",live.drive->available}};
        if(live.vehicle) at_end["paused"]=bool(live.vehicle->paused);
        const auto now=Clock::now();
        const auto age=[&](Clock::time_point t) {return std::round(std::chrono::duration<double,std::milli>(now-t).count());};
        at_end["drive_age_ms"]=age(live.drive_time);at_end["vehicle_age_ms"]=age(live.vehicle_time);
        at_end["pose_age_ms"]=age(live.pose_time);at_end["traffic_age_ms"]=age(live.traffic_time);
        std::cout<<events.write(end_reason,failure?std::string(failure):end_detail,at_end)<<std::endl;
    };
    // Outside a session the assistance is off: AssistState says so at once and every 0.5 s
    // after (Foxglove's indicators and the hud node read the latest message; without it the
    // last armed state stayed on screen after a brake, 2026-10-21).
    const auto publish_off=[&]() {
        ets2_msgs::msg::AssistState state;state.header.stamp=live.pose_stamp;state.header.frame_id="world";
        assist_state->publish(state);
    };
    const auto release=[&]() {
        if(epoch) try {control(false);} catch(const std::exception& error) {std::cerr<<"Release: "<<error.what()<<std::endl;}
        epoch=0;plan_clear();publish_off();
    };
    const auto driver_input=[&]() {
        return ((axes()&1) && live.drive->steering_manual!=0) || ((axes()&2) && (live.drive->throttle_manual!=0 || live.drive->brake_manual!=0));
    };
    try {
        // Cruise mode is resident: wait for the game (it may be paused or loading) without a deadline.
        const auto until=cruise_engage?Clock::time_point::max():Clock::now()+10s;
        if(cruise_engage) std::cout<<"Waiting for the bridge and the game"<<std::endl;
        const auto discovered=[&]() {
            return live.drive && live.vehicle && (!ground_truth || (live.pose_received && live.traffic_received && live.front_axle>0 && (live.wheels_received || !live.liftable)))
                && (!cruise_engage || live.powertrain) && service->service_is_ready() && publisher->get_subscription_count();
        };
        while(!stopped() && Clock::now()<until && !discovered()) {rclcpp::spin_some(node);std::this_thread::sleep_for(10ms);}
        if(stopped()) throw std::runtime_error("Stopped before arm");
        if(!discovered()) throw std::runtime_error("Bridge discovery timed out");
        if(!live.drive->available || !live.drive->permitted || !live.drive->profile_supported || (!cruise_engage && live.vehicle->paused)) throw std::runtime_error("Game input is unavailable or paused");
        if(!axes()) throw std::runtime_error("Enable ACC or LCC explicitly before starting");
        if(axes()!=3 && !live.drive->independent_axes) throw std::runtime_error("Independent ACC/LCC requires the updated loader; restart the game");
        auxiliary=mpc && live.drive->auxiliary_brakes;
        if(mpc) std::cout<<"Longitudinal: MPC, retarder "<<(auxiliary?"owned":"folded into the brake (loader < 0.42)")<<std::endl;
        if(!cruise_engage) {
            // The loader refuses to arm an axis the driver is using (its reason then reads only "disabled").
            if(driver_input()) throw std::runtime_error("Driver input on a requested axis; let go of the pedals and stick, then start again");
            try {session(0);log_end(nullptr);} catch(const std::exception& error) {log_end(error.what());throw;}
        } else {
            if(!(axes()&2)) throw std::runtime_error("Cruise engage needs ACC enabled");
            std::cout<<"Standby: the game's cruise control button engages"<<std::endl;
            bool wait_off=!(cruise_speed(live)<=0),reengage=false;
            std::optional<Clock::time_point> resume_until; // after a pause: engage again by itself until then
            auto next_off=Clock::now();
            while(!stopped() && rclcpp::ok()) {
                rclcpp::spin_some(node);
                if(Clock::now()>=next_off) {next_off=Clock::now()+500ms;publish_off();}
                // Lever changes between sessions are the driver's (nothing is pressed here).
                if(const auto lever=signal_lever(live,Clock::now())) turn_signals.observe(signal_t(Clock::now()),*lever);
                // Activate requests between sessions are seen, never pressed later.
                activate_presses.update(live.activate_requests,false);
                if(resume_until) {
                    const auto now=Clock::now();
                    const bool running=live.vehicle && live.drive && now-live.vehicle_time<=200ms && now-live.drive_time<=200ms && !live.vehicle->paused && live.drive->available;
                    if(now>resume_until) {resume_until.reset();std::cout<<"The pause lasted over 3 s; standby: the game's cruise control button engages"<<std::endl;continue;}
                    if(!running || driver_input()) {std::this_thread::sleep_for(20ms);continue;}
                    resume_until.reset();
                    std::cout<<"The game runs again: engaging at "<<resume_speed*3.6<<" km/h"<<std::endl;
                    taken=0;std::tie(lane,lane_side)=find_lane(live);
                    End end=End::Released;
                    try {end=session(resume_speed);log_end(nullptr);} catch(const std::exception& error) {std::cerr<<error.what()<<std::endl;log_end(error.what());}
                    release();taken=0;
                    if(end==End::Stopped) break;
                    if(end==End::Paused) {resume_until=Clock::now()+3s;continue;}
                    reengage=end==End::Reengage;wait_off=!reengage;
                    std::cout<<(reengage?"Re-engaging":"Standby: the game's cruise control button engages")<<std::endl;
                    continue;
                }
                if(!reengage) {
                    const auto cruise=cruise_speed(live);
                    if(cruise<=0) wait_off=false;
                    if(wait_off || !(cruise>0)) {std::this_thread::sleep_for(20ms);continue;}
                }
                reengage=false;
                // Pressing LB+RT pulls the throttle, and the loader refuses to arm a used
                // axis: the game's cruise control keeps the speed until the driver lets go.
                const auto give_up=Clock::now()+10s;
                while(!stopped() && Clock::now()<give_up && cruise_speed(live)>0 && driver_input()) {rclcpp::spin_some(node);std::this_thread::sleep_for(20ms);}
                if(stopped()) break;
                if(!(cruise_speed(live)>0)) continue;
                if(driver_input()) {std::cout<<"Driver input did not stop within 10 s; press the cruise control button again"<<std::endl;wait_off=true;continue;}
                if(live.vehicle->paused) {wait_off=true;continue;}
                taken=0;std::tie(lane,lane_side)=find_lane(live);
                End end=End::Released;
                try {end=session(cruise_speed(live));log_end(nullptr);} catch(const std::exception& error) {std::cerr<<error.what()<<std::endl;log_end(error.what());}
                release();taken=0;
                if(end==End::Stopped) break;
                if(end==End::Paused) {resume_until=Clock::now()+3s;continue;}
                reengage=end==End::Reengage;wait_off=!reengage;
                std::cout<<(reengage?"Re-engaging":"Standby: the game's cruise control button engages")<<std::endl;
            }
        }
    } catch(const std::exception& error) {std::cerr<<error.what()<<std::endl;result=1;}
    release();
    rclcpp::shutdown();return result;
}
