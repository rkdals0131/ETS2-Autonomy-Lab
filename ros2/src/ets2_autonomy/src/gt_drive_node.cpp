#include "control/drive_session.hpp"
#include <rclcpp/rclcpp.hpp>
#include <ets2_msgs/msg/drive_command.hpp>
#include <ets2_msgs/msg/drive_state.hpp>
#include <ets2_msgs/msg/vehicle_state.hpp>
#include <ets2_msgs/msg/traffic_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include "control/activate_press.hpp"
#include "control/parameters.hpp"
#include "control/kinematic_axles.hpp"
#include "control/lead_tracker.hpp"
#include "control/acc_mpc.hpp"
#include "control/acc_leads.hpp"
#include "control/acc_mass_prior.hpp"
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
#include "control/curve_lead.hpp"
#include "control/curve_speed.hpp"
#include "control/disengage_log.hpp"
#include "control/drive_debug.hpp"
#include "control/stale_hold.hpp"
#include "control/stop_point.hpp"
#include "control/speed_limit_preview.hpp"
#include "control/junction_turn.hpp"
#include "control/planner_cap.hpp"
#include "planning/junction_intent.hpp"
#include "control/autopilot.hpp"
#include "control/pad_trigger.hpp"
#include "control/maneuver.hpp"
#include "control/make_room.hpp"
#include "perception/occupancy.hpp"
#include "planning/zone_detour_runner.hpp"
#include <nav_msgs/msg/occupancy_grid.hpp>
#include "planning/junction_yield.hpp"
#include "planning/yard_drive.hpp"
#include <ets2_msgs/msg/job_info.hpp>
#include <ets2_msgs/msg/job_target.hpp>
#include <ets2_msgs/msg/trailer_state.hpp>
#include <ets2_msgs/msg/trajectory.hpp>
#include <ets2_msgs/msg/vehicle_configuration.hpp>
#include <ets2_msgs/msg/assist_state.hpp>
#include <ets2_msgs/msg/stop_point.hpp>
#include <ets2_msgs/msg/actuation_state.hpp>
#include <ets2_msgs/msg/powertrain_state.hpp>
#include <nav_msgs/msg/path.hpp>
#include <ets2_msgs/msg/wheel_state.hpp>
#include <ets2_msgs/srv/drive_control.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <iostream>
#include <numbers>
#include <optional>
#include <set>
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
    // The lane file's speed limits ahead (control/speed_limit_preview.hpp, C4):
    // limit_preview (default false; the launcher's stop switch turns it on) lowers the speed target
    // so that the truck is at a lower limit ahead when the game changes to it, at
    // limit_preview_deceleration_mps2 (0.45, under the ACC's 0.5 m/s^2 set-speed ramp, as the curve
    // speed). Both can be set while running (ros2 param set /ets2_drive_speed limit_preview true).
    std::atomic<bool> preview_on{node->declare_parameter("limit_preview",false)};
    std::atomic<double> preview_deceleration{node->declare_parameter("limit_preview_deceleration_mps2",LimitPreviewSettings{}.deceleration_mps2)};
    if(!std::isfinite(preview_deceleration.load()) || !(preview_deceleration.load()>0)) {
        std::cerr<<"limit_preview_deceleration_mps2 must be finite and positive"<<std::endl;rclcpp::shutdown();return 1;
    }
    // Junctions (control/junction_turn.hpp), with ACC and LCC on the lane:
    // junction_speed_cap (default false; the launcher's traffic rules switch turns it on) caps the speed
    // in a junction's span at max(8 km/h, sqrt(1.0 m/s^2 R)) on the path driven (control/junction_speed.hpp)
    // and slows for it before at the driving style's curve deceleration; junction_paths (default false; the launcher's
    // wide turn trial checkbox) splices a wide turn path (control/junction_path.hpp) into the lane ahead
    // of a junction when the space it needs outside the lane is free of traffic. Both can be set while
    // running (ros2 param set /ets2_drive_speed junction_paths true).
    std::atomic<bool> junction_cap_on{node->declare_parameter("junction_speed_cap",false)};
    std::atomic<bool> junction_paths_on{node->declare_parameter("junction_paths",false)};
    // turn_conflicts (default false; the launcher's turn conflicts checkbox; can be set while running).
    // In a junction turn the truck's occupancy on the path followed is checked against the
    // traffic's predictions: it waits at a wait line before it leaves its lane (merged with the planner's
    // stop line, the nearer), slows (cap conflict), or creeps at CrawlSpeed to show its intent to a vehicle
    // standing for it; the wide turn's choice then no longer falls back to the lane as is (junction_turn.hpp).
    std::atomic<bool> turn_conflicts_on{node->declare_parameter("turn_conflicts",false)};
    // make_room (default true; can be set while running): the autopilot reverses along the path it drove when
    // a vehicle waits in front of it at a turn (control/make_room.hpp).
    std::atomic<bool> make_room_on{node->declare_parameter("make_room",true)};
    // zone_detour (default false): in a low-speed zone the autopilot holds before an obstacle the rig following the
    // lane would touch and drives round it on a zone plan (planning/zone_detour_runner.hpp); zone_detour_everywhere
    // takes every place for such a zone (planning/low_speed_zone.hpp).
    const bool zone_detour_on=node->declare_parameter("zone_detour",false);
    const bool zone_everywhere=node->declare_parameter("zone_detour_everywhere",false);
    const auto zone_clock_start=Clock::now();
    const auto zone_clock=[&] {return std::chrono::duration<double>(Clock::now()-zone_clock_start).count();};
    planning::ZoneDetourRunner zone_runner{control::RigModel{}};
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr zone_grids;
    if(zone_detour_on) zone_grids=node->create_subscription<nav_msgs::msg::OccupancyGrid>("/ets2/perception/occupancy",rclcpp::QoS(1),
        [&](nav_msgs::msg::OccupancyGrid::SharedPtr m) {
            const auto& q=m->info.origin.orientation;
            const double yaw=2*std::atan2(q.z,q.w),c=std::cos(yaw),sn=std::sin(yaw);
            const perception::Params grid;
            perception::GridFrame f;
            f.nx=int(m->info.width);f.ny=int(m->info.height);f.cell=m->info.resolution;f.yaw=yaw;
            f.origin_x=m->info.origin.position.x;f.origin_y=m->info.origin.position.y;
            f.ego_x=f.origin_x+grid.behind*c-grid.side*sn;f.ego_y=f.origin_y+grid.behind*sn+grid.side*c;
            f.cells=std::span<const std::int8_t>(m->data.data(),m->data.size());
            zone_runner.on_grid(f,zone_clock());
        });
    // turn_predictor ("velocity", "line" or "intent"; default junction_turn's, velocity; can be set while
    // running): the turn conflicts' prediction of the traffic, straight on at each vehicle's velocity, along
    // the scene's lanes, or along the scene's lanes the game's plan for the vehicle runs on (the traffic's E4 arrays,
    // prediction/predict.hpp's intent: line where it names none). Another value at the start: a warning, and the default.
    const std::string turn_predictor_default=junction_turn::Settings{}.predict.predictor;
    static constexpr std::array<const char*,3> turn_predictors{"velocity","line","intent"};
    const auto predictor_index=[](const std::string& name) {
        for(size_t i=0;i<turn_predictors.size();++i) if(name==turn_predictors[i]) return int(i);
        return -1;
    };
    std::atomic<int> turn_predictor{std::max(0,predictor_index(turn_predictor_default))};
    {
        const auto given=node->declare_parameter<std::string>("turn_predictor",turn_predictor_default);
        if(const int i=predictor_index(given);i>=0) turn_predictor=i;
        else std::cerr<<"turn_predictor "<<given<<" is not velocity, line or intent: "<<turn_predictor_default<<std::endl;
    }
    // The planner's speed cap (planner_cap.hpp): /ets2/planning/speed_cap, the cap "planner" while a
    // value is at most 0.5 s old; the planner publishes it with its junction_c9 only.
    PlannerCap planner_cap;
    const auto clock_s=[] {return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();};
    // The AI's planned junction curves (the traffic's E4 arrays) for the intent predictor; null: none.
    std::shared_ptr<const prediction::PlannedCurves> ai_planned;
    // The yard mode (planning/yard_drive.hpp, yard_session.hpp, control/maneuver.hpp), autopilot mode
    // only: off a lane in a known yard the start button couples the job's trailer and leaves the yard onto a lane
    // (then the autopilot drives on), and after the arrival and the player's choice it parks and drops the trailer.
    // yard (default false; the launcher's yard switch turns it on; can be set while running); yard_library: the C8
    // root (bridge/recordings/yards), of which the folder of yard_game_version (the game's exe version, from the
    // launcher) is read, else the newest with a warning; yard_auto_start_parking (false: the park waits for the
    // start button after the choice); yard_exit_lane_wait_s (10 s): after the exit, how long LCC's lane may take
    // to appear (the provider's follow file is written again from the new position); yard_press_enter_at_marker
    // (false): after the drive over the company's marker, press activate (Enter) once when the HUD's
    // activation reads 14 and the truck stands (else the player presses it).
    std::atomic<bool> yard_on{node->declare_parameter("yard",false)};
    const auto yard_root=node->declare_parameter<std::string>("yard_library","");
    const auto yard_game=node->declare_parameter<std::string>("yard_game_version","");
    const bool yard_auto_park=node->declare_parameter("yard_auto_start_parking",false);
    const double yard_lane_wait=node->declare_parameter("yard_exit_lane_wait_s",10.0);
    const bool yard_press_enter=node->declare_parameter("yard_press_enter_at_marker",false);
    auto parameters=node->add_on_set_parameters_callback([&](const auto& values) {
        for(const auto& p:values) {
            rcl_interfaces::msg::SetParametersResult refused;refused.successful=false;
            if(p.get_name()=="limit_preview" && p.get_type()!=rclcpp::ParameterType::PARAMETER_BOOL) {refused.reason="limit_preview must be bool";return refused;}
            if((p.get_name()=="junction_speed_cap" || p.get_name()=="junction_paths" || p.get_name()=="turn_conflicts" || p.get_name()=="make_room" || p.get_name()=="yard") && p.get_type()!=rclcpp::ParameterType::PARAMETER_BOOL) {
                refused.reason=p.get_name()+" must be bool";return refused;
            }
            if(p.get_name()=="turn_predictor" && (p.get_type()!=rclcpp::ParameterType::PARAMETER_STRING || predictor_index(p.as_string())<0)) {
                refused.reason="turn_predictor must be velocity, line or intent";return refused;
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
            else if(p.get_name()=="turn_conflicts") {turn_conflicts_on=p.as_bool();std::cout<<"Turn conflicts "<<(p.as_bool()?"on":"off")<<std::endl;}
            else if(p.get_name()=="turn_predictor") {turn_predictor=predictor_index(p.as_string());std::cout<<"Turn conflicts' predictor "<<p.as_string()<<std::endl;}
            else if(p.get_name()=="make_room") {make_room_on=p.as_bool();std::cout<<"Make room "<<(p.as_bool()?"on":"off")<<std::endl;}
            else if(p.get_name()=="yard") {yard_on=p.as_bool();std::cout<<"Yard mode "<<(p.as_bool()?"on":"off")<<std::endl;}
        }
    });
    const bool cruise_engage=initial.engage=="cruise";
    // Autopilot mode (control/autopilot.hpp): resident like cruise mode; the pad's engage_buttons
    // (control/pad_trigger.hpp, XInput) engage and disengage, also at a standstill, the game's cruise
    // control button too while moving. resident: cruise or autopilot mode.
    const bool pilot_mode=initial.engage=="autopilot",resident=cruise_engage || pilot_mode;
    // start: the path file is read once now. cruise, autopilot: it is the provider's follow output, read at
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
    if(!resident && !initial.path_file.empty()) try {lane=lane_source.load(0);} catch(const std::exception& e) {
        std::cerr<<e.what()<<std::endl;rclcpp::shutdown();return 1;
    }
    if(!initial.arm || !valid_driving_parameters(initial)) {
        const auto conflict=generated_lateral_conflict(initial);
        std::cerr<<(initial.arm?"Invalid driving parameters":"No driving enabled; start explicitly with -p arm:=true")<<(initial.arm && !conflict.empty()?" ("+conflict+")":"")<<std::endl;
        rclcpp::shutdown();return initial.arm?1:0;
    }
    // Autopilot: the pad (pad_trigger.hpp), the provider's route file (whether the game has a destination),
    // and the target speed's settings from the parameters in use (autopilot.hpp).
    const auto pad_combo=parse_pad_combo(initial.engage_buttons);
    if(pilot_mode && !pad_combo) {
        std::cerr<<"engage_buttons: unknown pad combination '"<<initial.engage_buttons<<"' (A B X Y LB RB LT RT BACK START LS RS UP DOWN LEFT RIGHT joined by +)"<<std::endl;
        rclcpp::shutdown();return 1;
    }
    XInputPad pad;PadPress pad_press(pad_combo?*pad_combo:PadCombo{});
    const std::string route_path=autopilot::route_file(initial.path_file);
    const auto pilot_settings=[](const DrivingParameters& p) {
        return autopilot::TargetSettings{p.speed_offset_percent,p.speed_offset_kmh,p.max_speed_kmh,p.no_limit_speed_kmh};
    };
    const auto offset_text=[](const DrivingParameters& p) {
        std::ostringstream text;text<<"the limit";
        if(p.speed_offset_percent>0) text<<" +"<<p.speed_offset_percent<<" %";
        if(p.speed_offset_kmh>0) text<<" +"<<p.speed_offset_kmh<<" km/h";
        text<<", at most "<<p.max_speed_kmh<<" km/h";
        return text.str();
    };
    const auto owner=controller_owner("speed");
    // The latest message of every input with its arrival time (frame_inputs.hpp: which are game
    // ground truth, which the game's telemetry); each control frame works on a snapshot of it.
    FrameInputs live;
    // The yard mode's traffic (planning/yard_session.hpp: parked vehicles and trailers, standing traffic), from
    // the same GT messages as live.actors.
    std::vector<planning::YardTrafficBox> yard_traffic;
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
    auto pcs=node->create_subscription<std_msgs::msg::Float64>("/ets2/planning/speed_cap",rclcpp::QoS(1),[&](std_msgs::msg::Float64::SharedPtr value) {
        planner_cap.receive(clock_s(),value->data);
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
    // The SDK job's cargo (latched) for the ACC's mass prior.
    rclcpp::Subscription<ets2_msgs::msg::JobInfo>::SharedPtr cargo_sub;std::optional<AccCargo> acc_cargo;
    // An invalid GT message ends a session (the exception leaves its spin). Outside a session (the
    // resident standby, discovery) it is dropped and reported at most every 5 s: one bad message
    // must not end the process.
    bool in_session=false;int gt_dropped=0;Clock::time_point gt_reported{};
    const auto invalid_gt=[&](const std::string& what) {
        if(in_session) throw std::runtime_error(what);
        ++gt_dropped;
        if(const auto now=Clock::now();now-gt_reported>=5s) {std::cerr<<"Dropped outside a session: "<<what<<" ("<<gt_dropped<<" since the last report)"<<std::endl;gt_reported=now;gt_dropped=0;}
    };
    // GT pose, geometry and traffic: for the lane, and in cruise and autopilot mode for leads without one.
    const bool ground_truth=lane || resident;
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
        cargo_sub=node->create_subscription<ets2_msgs::msg::JobInfo>("/ets2/game/job",rclcpp::QoS(1).transient_local(),[&](ets2_msgs::msg::JobInfo::SharedPtr m) {
            acc_cargo=AccCargo{m->active,m->cargo_loaded,m->cargo_mass_kg,m->cargo_unit_mass_kg};
            const auto with_trailer=acc_mass_prior(0,acc_cargo);
            std::cout<<"Job "<<(m->active?m->cargo_id:"none")<<", cargo "<<m->cargo_mass_kg<<" kg: ACC mass prior with a trailer "<<with_trailer.kg/1000<<" t (1-sigma "<<with_trailer.sigma_kg/1000<<" t)"<<std::endl;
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
                // The predictions for turn_conflicts: acceleration and the parked kinds (array absent: unknown).
                if(i<msg->accel_mps2.size()) a.accel=msg->accel_mps2[i];
                if(i<msg->kind.size()) a.parked=msg->kind[i]=="parked_vehicle" || msg->kind[i]=="parked_trailer";
                fresh.push_back(a);
            }
            live.actors=std::move(fresh);live.traffic_received=true;live.traffic_time=Clock::now();
            // The intent predictor's plans (only with it chosen: none otherwise).
            if(turn_predictor.load()==2) {
                if(auto intents=planning::intents_from_message(*msg)) ai_planned=std::make_shared<const prediction::PlannedCurves>(prediction::planned_curves(*intents));
                else ai_planned.reset();
            } else ai_planned.reset();
            if(pilot_mode) {
                yard_traffic.clear();
                for(size_t i=0;i<n;++i) yard_traffic.push_back({msg->id[i],msg->x[i],msg->y[i],msg->yaw[i],msg->length_m[i],msg->width_m[i],msg->speed_mps[i],
                                                                i<msg->kind.size()?msg->kind[i]:std::string()});
            }
        });
    }
    // The yard mode's inputs (autopilot mode): the game's job (latched), its events (buffered until the yard session
    // reads them), the trailers' states, the truck's fifth wheel (the latched configuration's hook, base_link) and
    // trailer 0's kingpin (its hook, in the trailer's frame; trailer 0 is the job's trailer).
    ets2_msgs::msg::JobTarget::SharedPtr job_target;
    std::vector<planning::YardGameEvent> yard_events;
    ets2_msgs::msg::TrailerState::SharedPtr trailer_states;Clock::time_point trailer_states_time{};
    std::optional<std::array<double,2>> fifth_wheel_base,trailer_hook;
    rclcpp::Subscription<ets2_msgs::msg::JobTarget>::SharedPtr job_sub;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr game_events_sub;
    rclcpp::Subscription<ets2_msgs::msg::TrailerState>::SharedPtr trailers_sub;
    rclcpp::Subscription<ets2_msgs::msg::VehicleConfiguration>::SharedPtr vehicle_config_sub;
    // Its outputs: the plan being driven (C5; reliable, latched; empty points: cancelled) and the session's
    // status (JSON, planning/yard_session.hpp, with the node's "drive" part; latched).
    rclcpp::Publisher<ets2_msgs::msg::Trajectory>::SharedPtr yard_path_pub;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr yard_status_pub;
    if(pilot_mode) {
        job_sub=node->create_subscription<ets2_msgs::msg::JobTarget>("/ets2/game/job_target",rclcpp::QoS(1).transient_local(),
            [&](ets2_msgs::msg::JobTarget::SharedPtr m) {job_target=std::move(m);});
        game_events_sub=node->create_subscription<std_msgs::msg::String>("/ets2/game/events",rclcpp::QoS(50),[&](std_msgs::msg::String::SharedPtr m) {
            yard_events.push_back(planning::parse_game_event(m->data));
            if(yard_events.size()>200) yard_events.erase(yard_events.begin());
        });
        trailers_sub=node->create_subscription<ets2_msgs::msg::TrailerState>("/ets2/vehicle/trailers",rclcpp::QoS(1),
            [&](ets2_msgs::msg::TrailerState::SharedPtr m) {trailer_states=std::move(m);trailer_states_time=Clock::now();});
        vehicle_config_sub=node->create_subscription<ets2_msgs::msg::VehicleConfiguration>("/ets2/vehicle/configuration",rclcpp::QoS(1).transient_local(),
            [&](ets2_msgs::msg::VehicleConfiguration::SharedPtr m) {
                if(m->hook_available && std::isfinite(m->hook_base_m[0]) && std::isfinite(m->hook_base_m[1])) fifth_wheel_base=std::array<double,2>{m->hook_base_m[0],m->hook_base_m[1]};
                else fifth_wheel_base.reset();
                std::optional<std::array<double,2>> hook;std::string trailer_name;
                for(const auto& t:m->trailers)
                    if(t.index==0 && t.hook_available && std::isfinite(t.hook_position_m[0]) && std::isfinite(t.hook_position_m[1])) {
                        hook=std::array<double,2>{t.hook_position_m[0],t.hook_position_m[1]};trailer_name=t.id;
                    }
                if(hook!=trailer_hook) {
                    if(hook) std::cout<<"Yard: trailer 0 ("<<trailer_name<<") has its kingpin "<<(*hook)[0]<<" m ahead of its origin, "<<(*hook)[1]<<" m beside"<<std::endl;
                    else std::cout<<"Yard: trailer 0's kingpin not given; a box trailer's is assumed"<<std::endl;
                }
                trailer_hook=hook;
            });
        yard_path_pub=node->create_publisher<ets2_msgs::msg::Trajectory>("/ets2/planning/yard_path",rclcpp::QoS(1).reliable().transient_local());
        yard_status_pub=node->create_publisher<std_msgs::msg::String>("/ets2/planning/yard_status",rclcpp::QoS(1).reliable().transient_local());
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
    // Why it did what it did, for recordings (control/drive_debug.hpp): one JSON object every
    // 50 ms in a session (the speed caps and the winner, the steering, the lane against the provider's
    // files, the lane change, the stop point, the frame's time), every 0.5 s in the standby and once at
    // each session end. On by default (debug:=false: none).
    const bool debug_on=node->declare_parameter("debug",true);
    auto debug_topic=node->create_publisher<std_msgs::msg::String>("/ets2/drive/debug",rclcpp::QoS(10));
    const auto publish_debug=[&](const nlohmann::json& record) {
        std_msgs::msg::String text;text.data=record.dump();debug_topic->publish(text);
    };
    // The last session's end for the standby's record.
    std::string last_end_reason,last_end_detail;Clock::time_point last_end_time{};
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
            catch(const std::exception& e) {if(!side) lane_problem=is_no_lane_error(e.what())?std::string(e.what()):std::string("lane file unusable: ")+e.what();continue;}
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
    // YardReady: the yard mode's exit ended on a lane (the standby starts the autopilot at once).
    enum class End {Stopped,Released,Toggle,Reengage,Paused,YardReady};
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
        else if(m.reason==stop_reason::obstacle) text<<" (obstacle on the lane)";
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
        // the game's cruise keeps the speed meanwhile, so retry for up to 10 s. Autopilot: the standby
        // armed once XInput read the combination let go; the loader's own reading may lag: up to 3 s.
        for(const auto give_up=Clock::now()+(pilot_mode?3s:10s);;) {
            try {control(true);break;} catch(const std::exception&) {
                const bool again=cruise_engage?cruise_speed(live)>0:pilot_mode;
                if(!again || Clock::now()>=give_up || stopped()) throw;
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
        else if(pilot_mode) std::cout<<", autopilot at "<<offset_text(*configuration.load())<<". The pad's "<<pad_press.combo().name<<" or the cruise control button disengages.";
        else std::cout<<". Ctrl+C releases control.";
        std::cout<<std::endl;
        auto report=Clock::now(),previous=report;
        SpeedPid speed_pid;speed_pid.previous_speed=live.vehicle->speed_mps; // speed_pid.hpp
        VirtualEps eps;
        LeadTracker leads;AccMpc acc_mpc;LccMpc lcc_mpc;RoadGrade grade;const auto started=Clock::now();
        // Which lead the ACC gets (the vehicle or a virtual one) and the resume out of HOLD once what the
        // truck stopped for has gone (acc_leads.hpp); the lead of the last frame (its acceleration).
        acc_leads::LeadChoice lead_choice;acc_leads::HoldRelease hold_release;LeadTracker::Lead last_lead;
        curve_lead::Gate curve_lead_gate;
        if(lane) std::cout<<"Lateral: "<<(lateral_mpc?"MPC":"pure pursuit")<<std::endl;
        uint64_t pedal_sequence=0;Clock::time_point next_lane_read=started+500ms,next_hud=started,next_lane_publish=started;
        // The speed limits ahead (limit_preview): the events of the lane in use (read every 0.25 s, and at
        // once when the lane's path changes: they are that path's), and the event the log last said the
        // preview slows for.
        std::vector<SpeedLimitEvent> limit_events;Clock::time_point next_limit_read=started;long long limit_events_path=-1;
        double limit_said_s=NAN,limit_said_mps=NAN;
        // The events of the lane in use, read again after 0.25 s or for a new path (the preview's, and the
        // autopilot's limit at the truck where the game gives none).
        const auto read_limit_events=[&](Clock::time_point now) {
            if(now>=next_limit_read || lane->path_id!=limit_events_path) {
                next_limit_read=now+250ms;limit_events_path=lane->path_id;
                limit_events=speed_limits.events(lane_source.file(lane_side),lane->path_id);
            }
        };
        // The junction events of the lane in use (read as the limits above), the junction the log last said
        // the cap slows for, and the stop line in force last frame (provider s, NaN none) for the wide turn.
        std::vector<junction_turn::Span> junction_events;Clock::time_point next_junction_read=started;long long junction_events_path=-1;
        std::string junction_cap_said="(none)";double last_stop_s=NAN;
        ObstacleThrottleRelease obstacle_release;
        // Turn conflicts' creep: the pedals that hold the creep's speed (the yard's CrawlSpeed).
        control::CrawlSpeed turn_crawl;bool turn_crawling=false;
        // LCC steers (merging softly onto the lane at every (re)engagement), yields to the
        // driver's steering, or searches (lcc_state.hpp).
        // was_kept: LCC steered on the lane last frame (off it too while the autopilot keeps it, lcc_state.hpp).
        LccState lcc_machine;std::optional<LaneMerge> merge;bool lane_replaced=false,was_on_lane=false,was_kept=false,keep_said=false;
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
        // Autopilot: the game's cruise that comes on within 1 s of the arm is the engaging LB+RT's own.
        CruiseButton cruise_button(resident,started,pilot_mode?started+1s:started);
        // Autopilot mode (autopilot.hpp): the start from a standstill (the brake held and the ACC off until
        // it is done and LCC steers, at most 10 s), the arrival (and what the truck stood at: the session's
        // end), nobody steering while driving (the brake, then the parking brake as at the arrival: park);
        // the target this frame; the pad's off press (pad_trigger.hpp; the session ends 0.3 s later unless
        // the same press turned the game's cruise on, which cruise_button cancels and then ends it); a launch
        // that does not move.
        autopilot::StartSequence start_sequence;autopilot::Arrival arrival,park;autopilot::SteerWatch steer_watch;autopilot::Target pilot{};
        autopilot::ArrivalAt arrival_at;
        control::MakeRoomSettings room_settings;room_settings.rear_m=planning::body_rear_m(true);
        control::MakeRoom make_room(room_settings);std::unique_ptr<control::Maneuver> room;
        std::unique_ptr<control::Maneuver> zone_drive;double zone_hold_s=NAN;
        std::uint32_t zone_up=0,zone_up_base=0;
        std::uint32_t room_reverse=0,room_up=0,room_reverse_base=0,room_up_base=0;
        bool pilot_started=false,no_move_said=false;
        std::optional<Clock::time_point> pad_off_at,lane_wait_since,no_move_since;
        std::optional<ets2_msgs::msg::DriveCommand> last_command;bool last_steered=false;std::optional<Clock::time_point> stale_since;
        hud::Points mpc_points;
        // The debug record's state across frames (drive_debug.hpp): the followed file's last read (why it
        // did not continue the lane, and the paths the three files had then), the winner and the LCC MPC
        // status said in the log, and the frame times (ms: the last frame, the maximum over the last second).
        std::string file_problem;std::array<long long,3> file_ids{0,0,0};bool files_checked=false;
        drive_debug::HeldChange winner_said,mpc_status_said;
        Clock::time_point next_debug=started,frame_window_end=started+1s;
        double frame_ms=NAN,frame_ms_max=NAN,frame_ms_window=0,debug_ms=NAN;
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
            // The PID path's stop deceleration for the rig's mass prior (the MPC ACC brakes for its own estimate).
            const double mass_prior_kg=acc_mass_prior(std::chrono::duration<double>(now-frame.trailer_time).count(),acc_cargo).kg;
            const double stopping_mps2=settings->stopping_deceleration_mps2*rig_brake_factor(mass_prior_kg);
            const auto style=driving_style::at_mass(style_values(*settings),driving_style::rig_mass_kg(mass_prior_kg,mpc?acc_mpc.output().mass_kg:NAN));
            const double style_lateral=driving_style::curve_lateral(style,now-frame.trailer_time<=200ms);
            auto enabled_axes=axes();
            if(!enabled_axes) {std::cout<<"ACC and LCC disabled; releasing control"<<std::endl;return ending(End::Released,"axes_disabled");}
            const bool acc=enabled_axes&2;bool lcc=enabled_axes&1;
            if(const auto cruise=cruise_speed(frame);resident && !std::isnan(cruise)) {
                switch(cruise_button.update(cruise,acc,frame.drive->throttle_manual,now)) {
                case CruiseButton::Event::Off: std::cout<<"Cruise control button: off"<<std::endl;return ending(End::Toggle,"cruise_button_off");
                case CruiseButton::Event::Reengage: std::cout<<"Cruise control button: ACC again at "<<cruise*3.6<<" km/h"<<std::endl;return ending(End::Reengage,"cruise_button_reengage");
                case CruiseButton::Event::NotCancelled: throw std::runtime_error("The game's cruise control did not cancel on a brake pulse; it keeps the speed");
                case CruiseButton::Event::None: break;
                }
            }
            // Autopilot: the pad's combination pressed again is the off switch (0.3 s for the game's cruise,
            // which the same press turns on while moving: then the cruise button above ends the session).
            if(pilot_mode) {
                if(pad_press.update(pad.read(now)) && !pad_off_at) {pad_off_at=now;std::cout<<"Pad "<<pad_press.combo().name<<": off"<<std::endl;}
                if(pad_off_at && now-*pad_off_at>=300ms && !cruise_button.cancel_pending) {
                    std::cout<<"Autopilot off by the pad"<<std::endl;return ending(End::Toggle,"pad_button_off");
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
            if(resident && lcc && now>=next_lane_read) {
                next_lane_read=now+250ms;
                bool moved=!lane;
                // Why the followed file did not continue the lane (the debug record, and the log once).
                std::string problem;
                // Through junction_turns: a lane with a wide turn spliced in is extended from its unspliced copy.
                if(lane) try {junction_turns.extend(*lane,lane_source.file(lane_side));} catch(const std::exception& e) {moved=true;problem=e.what();}
                if(lane_side!=0 && problem.starts_with("Cannot open lane file ")) problem="side lane gone with the main reset";
                const bool turn_hold_main=lane && !moved && lane_side==0 && !driver_steering && lane->remaining()>50 &&
                    lane->project(rear_point(frame)[0],rear_point(frame)[1],lane->progress,lane->progress+LanePath::track_window_m).d<=0.75*lane->width+1.5;
                if(moved && lane_side==0 && is_no_lane_error(problem)) {
                    if(problem!=file_problem) std::cout<<"Lane file: "<<problem<<"; dropping path "<<lane->path_id<<std::endl;
                    lane.reset();merge.reset();lane_problem=problem;files_checked=false;
                } else if((!lane || !(was_on_lane || was_kept)) && !turn_hold_main) {
                    if(auto [fresh,side]=find_lane(frame);fresh) {lane=std::move(fresh);lane_side=side;lane_replaced=true;}
                    problem.clear();files_checked=false;
                } else if(moved) {
                    const auto [x,y]=rear_point(frame);
                    auto taken=take_over_lane(lane_source,*lane,x,y);
                    const auto& seen=taken.seen;
                    if(taken.lane) {
                        if(merge) merge->s0+=taken.ds;
                        std::cout<<"Lane file: took path "<<taken.lane->path_id<<" revision "<<taken.lane->revision<<" from the "<<drive_debug::side_name(taken.side)<<" file (path "
                                 <<lane->path_id<<" revision "<<lane->revision<<": "<<problem<<")"<<std::endl;
                        lane=std::move(taken.lane);lane_side=taken.side;
                        problem.clear();files_checked=false;
                    } else {
                        // The lane stays until a file has the lane the truck is on: say so once per problem and files.
                        if(problem!=file_problem || !files_checked || seen[1]!=file_ids[1])
                            std::cout<<"Lane file: "<<problem<<"; keeping path "<<lane->path_id<<" revision "<<lane->revision<<" ("<<std::lround(lane->remaining())
                                     <<" m left"<<(lane->end_reason.empty()?"":", "+lane->end_reason)<<") until a file has the lane the truck is on (files: main path "
                                     <<seen[1]<<", left "<<seen[0]<<", right "<<seen[2]<<")"<<std::endl;
                        file_ids=seen;files_checked=true;
                    }
                } else files_checked=false;
                file_problem=problem;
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
            // lane stays one lane over along it (lane_along: the stretch the merge takes; for a lane
            // that leaves, a shorter merge that stays on the lanes: plan_lane_change).
            std::unique_ptr<LanePath> target;LateralController::Output to{};double target_rear_x=0;LaneMerge planned{};LaneAlong planned_along=LaneAlong::Beside;bool planned_short=false;
            // The assistance's turn signal for a junction is no lane change request (lane_change_signal).
            const auto change=lane_change.update(turn_signals.lane_change_signal(signal),now,resident && lcc,lcc_state==Lcc::Active && lane && lane_side==0 && was_on_lane,turn_signals.by==2,
                [&](int side) {
                    target=read_lane(side);
                    const auto [x,y]=rear_point(frame);
                    const auto axles=kinematic_axles(frame.axle_wheels,frame.grounded);
                    if(!target) return LaneChangeRequest::Target{};
                    to=LateralController::update(*target,x,y,frame.ego_yaw,frame.vehicle->speed_mps,axles.wheelbase(),lateral_settings(*settings));
                    target_rear_x=axles.rear_x;
                    const auto plan=plan_lane_change(*lane,*target,to.s,to.offset,to.heading_error,frame.vehicle->speed_mps,
                                                     settings->lane_change_lateral_acceleration_mps2,settings->lane_change_min_s,side);
                    planned=plan.merge;planned_along=plan.along;planned_short=plan.shortened;
                    // How long the target lane stays beside at this speed: a short room makes a gap.
                    const double room_s=lane_room(*lane,*target,to.s,side,600)/std::max(1.0,frame.vehicle->speed_mps);
                    return LaneChangeRequest::Target{true,to.offset,target->width,planned_along,room_s};
                },
                [&] {
                    return lane_gap(frame.actors,*target,to.s,frame.front_axle+settings->front_overhang_m-target_rear_x,(now-frame.trailer_time<=200ms?lane_gap_rear_trailer_m:lane_gap_rear_cab_m),
                                    std::max(0.0,frame.vehicle->speed_mps),frame.ego_z,grade.grade);
                });
            if(change.withdrawn) std::cout<<"Lane change request withdrawn"<<(change.withdrawn_waiting.empty()?"":" (it waited: "+change.withdrawn_waiting+")")<<std::endl;
            if(change.wait_changed) std::cout<<"Lane change to the "<<(lane_change.request<0?"left":"right")<<" waits: "<<lane_change.waiting<<std::endl;
            if(change.start) {
                merge=planned;
                lane=std::move(target);lane_side=lane_change.changing;
                std::cout<<"Lane change to the "<<(lane_change.changing<0?"left":"right")<<" over "<<merge->length<<" m"
                         <<(planned_along==LaneAlong::LeavesAfterMerge?" (into a lane that leaves this one after the change: the path stays on the lanes)":"")
                         <<(planned_short?" (shortened to stay on the lanes)":"")<<std::endl;
            }
            // ---- The frame's set speed (cruise speed, speed limit; the limits ahead below, with the
            // lane) and the GT's freshness.
            const auto dt=std::chrono::duration<double>(now-previous).count();
            const double session_t=std::chrono::duration<double>(now-started).count();
            // The distance driven (the stop point's countdown in a gap); a long first frame counts 0.2 s.
            if(std::isfinite(frame.vehicle->speed_mps) && std::isfinite(dt)) travelled+=std::max(0.0,frame.vehicle->speed_mps)*std::clamp(dt,0.0,.2);
            if(ground_truth) grade.update(frame.ego_x,frame.ego_y,frame.ego_z);
            // The road's speed limit (SDK navigation; NaN: none applies or unknown).
            const double speed_limit=frame.powertrain && now-frame.powertrain_time<=1s && frame.powertrain->speed_limit_mps>0?frame.powertrain->speed_limit_mps:NAN;
            // Autopilot: the set speed from the limit (the game's, else the lane file's at the reference point,
            // as of the last frame's progress) with the player's offset, at most the top speed (autopilot.hpp).
            if(pilot_mode) {
                double map_limit=NAN;
                if(lane) {read_limit_events(now);map_limit=map_limit_at(limit_events,speed_limits.start_limit(lane->path_id),junction_turns.provider_s(*lane,lane->progress));}
                pilot=autopilot::target_speed(speed_limit,map_limit,pilot_settings(*settings));
            }
            auto speed_target=pilot_mode?pilot.mps:cruise_engage?set_speed:settings->target_speed_mps;
            // This frame's reasons (drive_debug.hpp): every cap as it is applied, the winner after the ACC.
            drive_debug::Frame dbg;
            dbg.caps.set(drive_debug::Set,speed_target);
            // The road's speed limit with the tolerated excess caps the set speed; a lower limit is reached
            // on the ACC's set-speed ramp after the sign. Not in autopilot mode: its set speed is the limit's.
            if(!pilot_mode && std::isfinite(speed_limit)) {
                const double road=speed_limit*(1+settings->speed_limit_tolerance)-settings->speed_limit_margin_mps;
                dbg.caps.set(drive_debug::RoadLimit,road);
                speed_target=std::min(speed_target,road);
            }
            auto steering_target=settings->steering_target;double steering_rate=0;
            double path_error=0,path_offset=0,remaining=0,lead_gap=std::numeric_limits<double>::infinity(),lead_ahead=lead_gap;
            std::optional<uint64_t> lead_id;double lead_speed=0;uint64_t lead_combination=0;
            curve_lead::Lead clead{};bool clead_active=false;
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
            const bool cap_on=junction_cap_on.load(),paths_on=junction_paths_on.load(),conflicts_on=turn_conflicts_on.load();
            if(lane && (cap_on || paths_on || conflicts_on)) {
                if(now>=next_junction_read || lane->path_id!=junction_events_path) {
                    next_junction_read=now+250ms;junction_events_path=lane->path_id;
                    junction_events=junction_spans.spans(lane_source.file(lane_side),lane->path_id);
                }
                junction_turn::Inputs in;
                in.t=signal_t(now);in.front_m=frame.front_axle+settings->front_overhang_m-axles.rear_x;
                in.speed=frame.vehicle->speed_mps;in.deceleration=style.curve_deceleration_mps2;
                in.cap=cap_on;junction_turns.cap_settings(driving_style::junction_cap(style,junction_turns.settings().cap));in.paths=paths_on;
                in.actors=&frame.actors;in.ego_z=frame.ego_z;in.grade=grade.grade;in.stop_s=junction_stop_line(stop_points,last_stop_s);
                in.scene=[&] {return scene_source.scene();};
                // Turn conflicts: the truck's acceleration and hitch angle, its cap before the curve and
                // junction caps (set speed and road limit) for the decision's Go profile, and a planner stop the truck
                // keeps within 150 m (any reason but a yield or an obstacle: no creep past it). last_stop_s stays the planner's line.
                in.conflicts=conflicts_on;
                if(conflicts_on) {
                    in.accel=frame.vehicle->acceleration_base_mps2[0];
                    in.trailer=now-frame.trailer_time<=200ms;
                    if(in.trailer) in.hitch=std::remainder(frame.ego_yaw-frame.trailer_yaw,2*std::numbers::pi);
                    in.set_speed=speed_target;
                    in.predictor=turn_predictors[size_t(std::clamp(turn_predictor.load(),0,2))];in.planned=ai_planned.get();
                    in.must_stop=stop_points.active() && stop_points.stop().reason!=ets2_msgs::msg::StopPoint::REASON_YIELD && std::isfinite(in.stop_s)
                                 && in.stop_s-junction_turns.provider_s(*lane,lane->progress)<150;
                }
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
            // The autopilot drives: LCC keeps its lane while the truck still overlaps it and the lane goes on.
            const bool keep=pilot_mode && pilot_started && frame.vehicle->speed_mps>steer_watch.settings.standing_mps && (!lane || goal.remaining>0);
            const auto lcc_step=lcc_machine.update(lcc,bool(lane),resident,driver_steering,fit,lane_replaced,keep);
            const auto previous_lcc=lcc_step.previous;
            if(lcc_step.merge_reset) merge.reset();
            else if(lcc_step.merge_start) merge=LaneMerge::start(goal.s,goal.offset,goal.heading_error,frame.vehicle->speed_mps);
            if(merge && merge->done(goal.s)) merge.reset();
            if(const auto ended=lane_change.finish(merge.has_value(),lcc_state==Lcc::Active);ended.side)
                std::cout<<"Lane change to the "<<(ended.side<0?"left":"right")<<(ended.interrupted?" interrupted":" done")<<std::endl;
            was_on_lane=lane && fit.on_lane;was_kept=lane && lcc_state==Lcc::Active;
            if(was_kept && !fit.on_lane && !keep_said) {
                keep_said=true;
                std::cout<<"LCC: "<<goal.offset<<" m off the lane, heading error "<<goal.heading_error<<" rad: keeps steering on path "<<lane->path_id
                         <<" (the autopilot drives; it lets go beyond "<<lane->width/2+truck_half_width_m<<" m or "<<along_lane_rad<<" rad)"<<std::endl;
            } else if(fit.on_lane) keep_said=false;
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
            if(lcc_state==Lcc::Search && lane && !resident && !acc) throw std::runtime_error("LCC lane reference lost; releasing assistance");
            const bool steering=lcc_state==Lcc::Active,lane_frame=lane && (fit.on_lane || steering);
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
                    dbg.mpc_status=out.status;
                    if(in.enable) dbg.steer=out.status!=LccMpc::BadInput?"mpc":"baseline";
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
                dbg.baseline_wheel_rad=goal.wheel_angle;
                if(steering && dbg.steer.empty()) dbg.steer="baseline";
                if(steering) {
                    steering_target=std::clamp(wheel_angle/settings->steering_angle_per_unit_rad,-1.0,1.0);
                    steering_rate=wheel_rate/settings->steering_angle_per_unit_rad;
                    if(acc) {
                        const double a_lat=style_lateral;
                        const double curve=curve_speed(*lane,goal.s,a_lat,style.curve_deceleration_mps2,700,5,10,settings->curve_early_s);
                        dbg.caps.set(drive_debug::Curve,curve);
                        speed_target=std::min(speed_target,curve);
                        if(cap_on && std::isfinite(junction.cap)) {
                            dbg.caps.set(drive_debug::Junction,junction.cap);
                            dbg.junction_prefab=junction.cap_prefab;dbg.junction_radius_m=junction.cap_radius_m;dbg.junction_distance_m=junction.cap_distance_m;
                        }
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
                        if(mpc) {
                            std::vector<curve_lead::Point> cpoints;
                            curve_lead::lane_points(*lane,goal.s,a_lat,cpoints);
                            if(cap_on && std::isfinite(junction.cap_span_mps) && std::isfinite(junction.cap_distance_m))
                                cpoints.push_back({junction.cap_distance_m,junction.cap_span_mps});
                            clead=curve_lead::choose(cpoints,style.curve_braking_mps2,settings->following_time_s,settings->curve_early_s);
                            clead_active=curve_lead_gate.update(clead,frame.vehicle->speed_mps);
                            if(clead_active) {dbg.curve_lead_gap=clead.gap;dbg.curve_lead_speed=clead.speed;}
                        }
                        const bool entry=lane_end_is_entry(lane->end_reason);
                        if(mpc) {
                            const auto end=entry?stop_line_lead(remaining,front_offset,settings->stop_margin_m):lane_end_lead(remaining);
                            lead_gap=end.gap;lead_id=lane_end_id;lead_speed=0;lead_ahead=end.ahead;dbg.lane_end_gap=end.gap;
                        } else {
                            const double end=entry?stop_line_speed(remaining,front_offset,settings->stop_margin_m,stopping_mps2)
                                                  :std::sqrt(2*stopping_mps2*std::max(0.0,remaining-1));
                            dbg.caps.set(drive_debug::LaneEnd,end);
                            speed_target=std::min(speed_target,end);
                        }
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
                read_limit_events(now);
                LimitPreviewSettings preview_settings;
                preview_settings.deceleration_mps2=preview_deceleration.load();
                preview_settings.tolerance=settings->speed_limit_tolerance;preview_settings.margin_mps=settings->speed_limit_margin_mps;
                // Autopilot: the limits ahead with its own rule, l (1 + p / 100) + k / 3.6 (speed_limit_preview.hpp).
                if(pilot_mode) {preview_settings.tolerance=settings->speed_offset_percent/100;preview_settings.margin_mps=-settings->speed_offset_kmh/3.6;}
                // The provider's arc length (the events'): past a wide turn's splice the lane's own differs.
                const double reference_s=junction_turns.provider_s(*lane,lane->progress);
                const auto preview=limit_preview(limit_events,junction_turns.provider_s(*lane,lane->progress+front_offset),reference_s,preview_settings);
                if(std::isfinite(preview.cap)) {
                    dbg.caps.set(drive_debug::LimitPreview,preview.cap);
                    dbg.preview_limit_mps=preview.limit_mps;dbg.preview_s=preview.s;dbg.preview_distance_m=preview.distance_m;dbg.preview_passed=preview.passed;
                }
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
            // A waiting lane change of the assistance with little room left slows the truck to go behind
            // the vehicle in the way (lane_change_request.hpp gap_speed; its wait text says so).
            if(acc && lane_frame) {
                const double gap_cap=lane_change.gap_speed(cruise_target);
                if(std::isfinite(gap_cap)) {
                    dbg.caps.set(drive_debug::LaneChangeGap,gap_cap);
                    speed_target=std::min(speed_target,gap_cap);cruise_target=std::min(cruise_target,gap_cap);
                }
            }
            // Turn conflicts' cap (junction_turn.hpp): a junction turn's Slow, and its creep's speed (CrawlSpeed's
            // pedals drive the creep below).
            if(acc && lane_frame && std::isfinite(junction.conflict_cap)) {
                dbg.caps.set(drive_debug::Conflict,junction.conflict_cap);
                speed_target=std::min(speed_target,junction.conflict_cap);cruise_target=std::min(cruise_target,junction.conflict_cap);
            }
            // The planner's cap: the junction entry's Slow, approach cap or creep (junction_c9); a value
            // older than 0.5 s is none, said once.
            const double planner_cap_now=planner_cap.update(clock_s());
            if(planner_cap.lapse) std::cout<<"Planner speed cap: no value for "<<planner_cap.fresh_s<<" s, not applied"<<std::endl;
            if(acc && lane_frame && std::isfinite(planner_cap_now)) {
                dbg.caps.set(drive_debug::Planner,planner_cap_now);
                speed_target=std::min(speed_target,planner_cap_now);cruise_target=std::min(cruise_target,planner_cap_now);
            }
            // The planner's stop point (stop_point.hpp) on the followed path while the truck is on the
            // lane: the MPC sees a stopped car placed so the front bumper stops stop_margin_m before
            // the line (the nearer of it and the lane end); the PID stops there on a speed ramp.
            // The entry for the followed path (the main one or a lane beside); none matching right
            // after a lane change: the last distance, counted down, for up to 3 s.
            // The reference point's provider arc length (the stop's s is the provider's; past a wide turn's
            // splice the lane's own distance differs: junction_turns maps them).
            const double path_s=lane?junction_turns.provider_s(*lane,lane->progress):NAN;
            auto stop_frame=stop_points.update(signal_t(now),lane?std::optional<long long>(lane->path_id):std::nullopt,path_s,travelled);
            // The driver's throttle drops an obstacle stop's line at once (stop_point.hpp's ObstacleThrottleRelease).
            const bool obstacle_in_force=stop_points.active() && stop_points.stop().reason==stop_reason::obstacle;
            const auto obstacle_released=obstacle_release.update(obstacle_in_force,stop_points.stop().s,frame.drive->throttle_manual);
            if(obstacle_released.began) std::cout<<"Obstacle stop at s="<<obstacle_release.line()<<" released by the driver's throttle ("<<frame.drive->throttle_manual<<")"<<std::endl;
            if(obstacle_released.ended) std::cout<<"Obstacle stop release ended: the planner's stop in force is "<<(obstacle_in_force?"a farther obstacle":"no obstacle stop")<<std::endl;
            if(obstacle_released.drop) {stop_frame.s.reset();stop_frame.ahead.reset();stop_frame.held=stop_frame.held_notice=false;}
            if(stop_frame.stale_notice) std::cout<<"No stop point message for over 1 s; holding the stop at s="<<stop_points.stop().s<<std::endl;
            if(stop_frame.held_notice) std::cout<<"Stop point not given for path "<<(lane?lane->path_id:0)<<"; keeping the line "<<*stop_frame.ahead<<" m ahead, counted down, for up to "<<stop_points.hold_s<<" s"<<std::endl;
            // The line in the provider's arc length (a held distance counted down: from where the truck is).
            last_stop_s=!lane?NAN:stop_frame.ahead?path_s+*stop_frame.ahead:stop_frame.s?*stop_frame.s:NAN;
            double line_ahead_m=NAN;  // the planner's stop line from the reference point on the lane, NaN none placed
            // Turn conflicts: a junction turn's wait line (Wait, Blocked) nearer than the planner's line is the
            // line given instead, the same way (the planner's stays last_stop_s, the wide turn's condition). A creep's end
            // is not given: CrawlSpeed stops there.
            const bool planner_line=lane_frame && acc && (stop_frame.ahead || stop_frame.s);
            const bool turn_wait=lane_frame && acc && std::isfinite(junction.wait_line_s) && !junction.creep && (!planner_line || junction.wait_line_s<last_stop_s);
            if(planner_line || turn_wait) {
                if(planner_line) {line_ahead_m=junction_turns.lane_s(*lane,last_stop_s)-lane->progress;dbg.stop_line_m=line_ahead_m;}
                const double line_ahead=turn_wait?junction_turns.lane_s(*lane,junction.wait_line_s)-lane->progress:line_ahead_m;
                if(turn_wait) {dbg.turn_wait=true;dbg.turn_line_m=line_ahead;}
                if(mpc) {
                    const auto line=stop_line_lead(line_ahead,front_offset,settings->stop_margin_m);
                    dbg.stop_line_gap=line.gap;
                    if(line.gap<lead_gap) {lead_gap=line.gap;lead_id=stop_point_id;lead_speed=0;lead_ahead=line.ahead;}
                } else {
                    const double line=stop_line_speed(line_ahead,front_offset,settings->stop_margin_m,stopping_mps2);
                    dbg.caps.set(drive_debug::StopLine,line);
                    speed_target=std::min(speed_target,line);
                }
            }
            if(lane_frame && acc && std::isfinite(zone_hold_s)) {
                const double line_ahead=zone_hold_s-lane->progress+front_offset+settings->stop_margin_m;
                if(mpc) {
                    const auto line=stop_line_lead(line_ahead,front_offset,settings->stop_margin_m);
                    if(line.gap<lead_gap) {lead_gap=line.gap;lead_id=stop_point_id;lead_speed=0;lead_ahead=line.ahead;}
                } else speed_target=std::min(speed_target,stop_line_speed(line_ahead,front_offset,settings->stop_margin_m,settings->stopping_deceleration_mps2));
            }
            if(stop_points.active()) {
                const auto& point=stop_points.stop();
                dbg.stop=true;dbg.stop_reason=point.reason;dbg.stop_prefab=point.prefab_uid;dbg.stop_number=point.number;dbg.stop_path_id=point.path_id;
                dbg.stop_s=stop_frame.s?*stop_frame.s:point.s;dbg.stop_on_path=stop_frame.s.has_value();dbg.stop_held=stop_frame.held;
                if(stop_frame.ahead) dbg.stop_ahead_m=*stop_frame.ahead;
            }
            // ---- Autopilot: the start (autopilot.hpp's StartSequence: LCC steering, engine, parking brake, drive,
            // while the brake is held and the ACC is off), then the ACC's start once LCC steers (at most 10 s
            // after the sequence), given as the driver's resume (acc_leads.hpp's HoldRelease::start); after it,
            // nobody steering (SteerWatch: no throttle, then the brake to a stop and the parking brake).
            const auto parking_brake=frame.powertrain && now-frame.powertrain_time<=1s?std::optional<bool>(bool(frame.powertrain->parking_brake)):std::nullopt;
            bool start_done=true;std::string pilot_wait;
            autopilot::SteerWatch::Output steer_out;
            const bool actuation_fresh=frame.actuation && now-frame.actuation_time<=200ms;
            const auto pilot_gear=autopilot::gear_direction(actuation_fresh && (frame.actuation->engine_gear_available || frame.actuation->displayed_gear_available),
                                                            actuation_fresh && frame.actuation->engine_gear_available?frame.actuation->engine_gear:0,
                                                            actuation_fresh && frame.actuation->displayed_gear_available?frame.actuation->displayed_gear:0);
            if(pilot_mode) {
                // Why LCC does not steer (the log, the start's failure, the session's end).
                std::string no_lane;
                if(!lcc) no_lane="LCC off";
                else if(lcc_state!=Lcc::Active) {
                    if(!lane) no_lane=lane_problem.empty()?std::string("no lane"):lane_problem;
                    else if(driver_steering) no_lane="the driver steers";
                    else {
                        char text[240];
                        if(lcc_machine.lost && keep)
                            std::snprintf(text,sizeof text,"offset %.2f m, heading error %.3f rad from the lane; LCC takes it within %.2f m of its centre and %.2f rad when the merge from there stays in the lane",
                                          goal.offset,goal.heading_error,lane->width/2,along_lane_rad);
                        else std::snprintf(text,sizeof text,"offset %.2f m, heading error %.3f rad from the lane; LCC takes it within %.2f m of its centre and 0.1 rad",
                                           goal.offset,goal.heading_error,lane->width/2-.4);
                        no_lane=text;
                    }
                }
                autopilot::StartInputs si;
                si.t=session_t;si.speed=frame.vehicle->speed_mps;si.engine_rpm=frame.vehicle->engine_rpm;si.parking_brake=parking_brake;
                si.gear=pilot_gear;si.lane=lcc && lcc_state==Lcc::Active;si.no_lane=no_lane;
                // Already at the destination: its stop line within 3 m of where the front bumper stops for it.
                si.at_destination=stop_points.active() && stop_points.stop().reason==ets2_msgs::msg::StopPoint::REASON_DESTINATION && std::isfinite(line_ahead_m)
                    && line_ahead_m-front_offset-settings->stop_margin_m<=3 && std::abs(frame.vehicle->speed_mps)<.5;
                for(const auto& line:start_sequence.update(si)) std::cout<<line<<std::endl;
                if(start_sequence.done() && !pilot_started) {
                    if(!start_sequence.standing()) pilot_started=true;   // driving already: the ACC goes on as in cruise mode
                    else if(lcc && lcc_state==Lcc::Active) {
                        pilot_started=true;hold_release.start();
                        std::cout<<"Autopilot: starting at "<<std::lround(pilot.mps*3.6)<<" km/h (limit "
                                 <<(std::isfinite(pilot.limit_mps)?std::to_string(std::lround(pilot.limit_mps*3.6))+" km/h from the "+pilot.source:std::string("unknown"))<<")"<<std::endl;
                    } else {
                        pilot_wait="lane";
                        if(!lane_wait_since) {
                            lane_wait_since=now;
                            std::cout<<"Autopilot: waiting for LCC to take the lane ("<<no_lane<<")"<<std::endl;
                        }
                        if(now-*lane_wait_since>10s)
                            for(const auto& line:start_sequence.abort(si,"no lane to steer on within 10 s: "+no_lane))
                                std::cout<<line<<std::endl;
                    }
                }
                if(start_sequence.failed()) return ending(End::Released,"autopilot_start_failed",start_sequence.failure());
                // Standing, the ACC is off (the brake held) until LCC steers, so nothing (the driver's accelerator,
                // a stop cancelled, a lead pulling away) launches the truck before (the header's rule).
                start_done=start_sequence.done() && pilot_started;
                if(pilot_started && hold_release.start_pending()) pilot_wait="acc_hold";
                // Nobody steering while driving: LCC steers, yields to the driver's stick, or the driver steers off the lane.
                if(pilot_started) {
                    std::vector<std::string> lines;
                    const bool steered=lcc && (lcc_state==Lcc::Active || lcc_state==Lcc::Yield || driver_steering);
                    steer_out=steer_watch.update(session_t,steered,frame.vehicle->speed_mps,no_lane,lines);
                    for(const auto& line:lines) std::cout<<line<<std::endl;
                    if(steer_out.resumed) hold_release.start();
                }
            }
            // The ACC drives (its pedals and its step's enable) once the autopilot's start is done, and not while
            // nobody steers for over a second.
            const bool acc_run=acc && start_done && !steer_out.acc_off;
            // ---- Longitudinal: the lead, the lane end, then the command (steering, pedals, the
            // cruise button's brake pulse, the turn signal presses).
            // A stopped lead goes to the MPC only within the range its mode logic acts on (acc_leads.hpp,
            // Its follow range, plus 30 m while following or stopping; while launching out of HOLD
            // below 1 m/s the 8 m creep limit): the virtual cars (the nearer of the lane end and the stop
            // line) here, a stopped vehicle below.
            const uint8_t acc_mode_last=acc_mpc.output().mode;
            if(mpc) {
                const double range=acc_leads::stopped_lead_range(frame.vehicle->speed_mps,acc_mode_last,settings->following_time_s);
                dbg.stopped_lead_range_m=range;
                dbg.lane_end_withheld=std::isfinite(dbg.lane_end_gap) && dbg.lane_end_gap>range;
                dbg.stop_line_withheld=std::isfinite(dbg.stop_line_gap) && dbg.stop_line_gap>range;
                if(lead_id && !acc_leads::lead_given(lead_gap,0,frame.vehicle->speed_mps,acc_mode_last,settings->following_time_s)) {
                    lead_id.reset();lead_gap=lead_ahead=std::numeric_limits<double>::infinity();
                }
            }
            // The lead from the traffic (lead_selection.hpp): along the lane when on it, else along
            // the heading; the PID's target lowered per vehicle ahead.
            if(ground_truth && acc) {
                const LeadFollowing follow{mpc,front_offset,frame.vehicle->speed_mps,frame.front_axle,settings->standstill_gap_m,settings->following_time_s,settings->following_gain};
                // From an infinite target, then the lower of it and the target so far (the same as from the
                // target so far): the PID's lead cap on its own for the record. The nearest vehicle alone;
                // the virtual car is weighed against it below.
                auto found=select_lead(frame.actors,{lane.get(),lane_frame,goal.offset,frame.ego_x,frame.ego_y,frame.ego_yaw,frame.ego_z,grade.grade},follow,
                                       {std::numeric_limits<double>::infinity(),std::nullopt,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::infinity(),0});
                if(!mpc && std::isfinite(found.speed_target)) dbg.caps.set(drive_debug::Lead,found.speed_target);
                speed_target=std::min(speed_target,found.speed_target);
                dbg.vehicle_id=found.vehicle_id;dbg.vehicle_gap=found.vehicle_gap;dbg.vehicle_speed=found.vehicle_speed;
                if(mpc && found.id && !acc_leads::lead_given(found.gap,found.speed,frame.vehicle->speed_mps,acc_mode_last,settings->following_time_s)) {
                    dbg.vehicle_withheld=true;found.id.reset();found.gap=found.ahead=std::numeric_limits<double>::infinity();found.combination=0;
                }
                // The vehicle or the virtual car, whichever asks for the lower speed on the MPC's own
                // approach profile (a moving vehicle can hide a stop line it drives past); the PID has
                // no virtual car.
                const double vehicle_accel=found.id && last_lead.valid && last_lead.id==*found.id?last_lead.accel_mps2:0;
                if(mpc && lead_choice.update(found.id?found.gap:std::numeric_limits<double>::infinity(),found.speed,vehicle_accel,
                                             lead_id?lead_gap:std::numeric_limits<double>::infinity(),settings->following_time_s)) lead_combination=0;
                else {lead_id=found.id;lead_gap=found.gap;lead_ahead=found.ahead;lead_speed=found.speed;lead_combination=found.combination;}
                if(mpc && clead_active) {
                    const double cur_accel=(lead_id && found.id && *lead_id==*found.id)?vehicle_accel:0.0;
                    if(!lead_id || clead.aim<acc_leads::profile_speed(lead_gap,lead_speed,cur_accel,settings->following_time_s)) {
                        lead_id=curve_lead_id;lead_gap=clead.gap;lead_speed=clead.speed;lead_ahead=clead.distance;lead_combination=0;
                    }
                }
            }
            if(!steering || !acc_run) curve_lead_gate.on=false;
            if(lane) {
                const bool lane_end_hold=mpc && acc && lead_id==lane_end_id && acc_mpc.output().mode==AccMpc::Hold;
                // Autopilot: standing at the lane's end is the arrival below (the parking brake first; the route's
                // end is the destination). The lane's end reached: the reference point at it, or at an entry
                // where the truck stops for it (the front bumper stop_margin_m short).
                const bool pilot_arrival=pilot_mode && lane_end_hold;
                const double end_short=lane_end_is_entry(lane->end_reason)?front_offset+settings->stop_margin_m:0;
                if(steering && !pilot_arrival && (lane_end_hold || (remaining-end_short<=1 && (!acc || (!mpc && std::abs(frame.vehicle->speed_mps)<0.1))))) {std::cout<<"Lane reference ended; releasing control"<<std::endl;return ending(End::Released,"lane_end",lane_end_hold?"stopped at the lane end":"lane end");}
            }
            const auto lead=leads.update(lead_id,lead_gap,lead_speed,std::chrono::duration<double>(now-started).count(),{},lead_combination);
            last_lead=lead;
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
            } else if(!steering && steer_out.hold_wheel && lcc && !driver_steering)
                command.steering=float(wheel_hold_input(settings->relative_steering,frame.drive->steering_applied,frame.vehicle->speed_mps));
            // The PID (speed_pid.hpp); the MPC below replaces its pedals.
            const auto effort=speed_pid.update(speed_target,frame.vehicle->speed_mps,dt,
                {settings->throttle_gain,settings->brake_gain,settings->speed_integral_gain,settings->speed_derivative_gain});
            previous=now;
            command.throttle=acc_run?float(std::max(0.0,effort)):0.f;command.brake=acc_run?float(std::max(0.0,-effort)):0.f;
            if(mpc) {
                AccMpc::Input in;
                in.enable=acc_run;in.set_speed_mps=cruise_target;in.time_gap_s=settings->following_time_s;
                in.ego_speed_mps=frame.vehicle->speed_mps;in.ego_accel_mps2=frame.vehicle->acceleration_base_mps2[0];
                in.lead_valid=lead.valid;in.lead_gap_m=lead.gap_m;in.lead_speed_mps=lead.speed_mps;in.lead_accel_mps2=lead.id==curve_lead_id?0.0:lead.accel_mps2;
                // Resume from HOLD: the driver taps the accelerator.
                // Or a stop point that held the truck was cancelled (stop_point.hpp: the ACC leaves
                // HOLD by itself only for a real lead pulling away within 3 s), or what the truck stopped
                // for has gone (acc_leads.hpp's HoldRelease: a stop moved farther, a vehicle that
                // left or drives off after the 3 s), unless a stop point is in force that is not placed on
                // the lane (off it, no entry for the followed path).
                const bool stop_unplaced=stop_points.active() && !obstacle_released.drop && !(lane_frame && (stop_frame.ahead || stop_frame.s));
                const auto release=hold_release.update({std::chrono::duration<double>(now-started).count(),acc_mode_last,lead.valid,
                                                        lead.valid?lead.gap_m:std::numeric_limits<double>::infinity(),lead.speed_mps,stop_unplaced});
                if(release.released) {
                    std::cout<<"ACC resume: "<<release.why<<" (stopped "<<std::lround(release.gap_stop*10)/10.0<<" m behind it)"<<std::endl;
                    dbg.resume=release.why;
                }
                in.resume=(std::isfinite(frame.drive->throttle_manual) && frame.drive->throttle_manual>.2) || stop_frame.resume || release.resume;
                in.engine_rpm=frame.vehicle->engine_rpm;
                in.gear=frame.actuation && now-frame.actuation_time<=200ms && frame.actuation->engine_gear_available?frame.actuation->engine_gear:0;
                // Mass estimator: grade (NaN unknown), the prior (acc_mass_prior.hpp: the truck
                // alone, or with a trailer and the job's cargo), and the applied pedals and retarder
                // so the driver's own throttle teaches it too.
                in.pitch_rad=grade.grade;in.mass_prior_kg=mass_prior_kg;
                in.accel_max_mps2=style.accel_mps2;in.set_speed_down_mps2=style.set_speed_down_mps2;
                in.actuation_valid=frame.actuation && now-frame.actuation_time<=200ms;
                if(in.actuation_valid) {in.throttle_applied=frame.actuation->throttle_applied;in.brake_applied=frame.actuation->brake_applied;}
                in.retarder_applied=frame.powertrain && now-frame.powertrain_time<=200ms?int32_t(frame.powertrain->retarder_step):-1;
                const auto& out=acc_mpc.update(in,std::chrono::duration<double>(now-started).count());
                // A non-finite MPC output: its state is lost and does not come back; the session ends
                // without sending this frame (the release follows; the last command sent was finite).
                if(acc_run && out.status==AccMpc::NonFinite) {std::cout<<"ACC MPC output not finite; releasing control"<<std::endl;return ending(End::Released,"acc_fault","ACC MPC output not finite");}
                stop_points.holding(acc_run && out.mode==AccMpc::Hold && lead_id==stop_point_id && !turn_wait);
                command.throttle=acc_run?float(out.throttle):0.f;
                if(enabled_axes&4) {command.brake=acc_run?float(out.brake):0.f;command.retarder_step=acc_run?int8_t(out.retarder_step):int8_t(0);command.engine_brake=acc_run && out.engine_brake;}
                else command.brake=acc_run?float(AccMpc::folded_brake(out)):0.f;
                // Autopilot: the arrival (autopilot.hpp), the ACC holding the truck at standstill at the planner's
                // destination stop or at the lane's end: the parking brake, then the session ends and the driver
                // drives on (destination_arrived at the destination stop and the route's end, else lane_end).
                if(pilot_mode && acc_run) {
                    const bool standing=out.mode==AccMpc::Hold && std::abs(frame.vehicle->speed_mps)<.1;
                    const bool at_stop=lead_id==stop_point_id && !turn_wait && stop_points.active() && stop_points.stop().reason==ets2_msgs::msg::StopPoint::REASON_DESTINATION;
                    const bool at_end=lead_id==lane_end_id && lane;
                    const bool holding=standing && (at_stop || at_end);
                    if(holding) arrival_at=autopilot::arrival_at(at_stop,lane?lane->end_reason:std::string());
                    for(const auto& line:arrival.update(session_t,holding,parking_brake,arrival_at.where))
                        std::cout<<line<<std::endl;
                    if(arrival.done()) {
                        const bool destination=arrival_at.reason=="destination_arrived";
                        const std::string brake_words=arrival.parked()?"parking brake set":"parking brake not confirmed";
                        std::cout<<(destination?std::string("Destination reached"):"Stopped at "+arrival_at.where)<<", "<<brake_words<<": control released, the driver takes over"<<std::endl;
                        // The detail: the parking brake, and where unless the planner's destination stop.
                        if(destination) return ending(End::Released,"destination_arrived",(arrival_at.where.rfind("the planner's",0)==0?std::string():arrival_at.where+": ")+brake_words);
                        return ending(End::Released,"lane_end","stopped at "+arrival_at.where+": "+brake_words);
                    }
                    // A launch that does not move: the ACC in GO with throttle for 5 s and the truck standing (said once).
                    if(pilot_started && out.mode==AccMpc::Go && out.throttle>.1 && std::abs(frame.vehicle->speed_mps)<.2) {
                        if(!no_move_since) no_move_since=now;
                        if(!no_move_said && now-*no_move_since>5s) {
                            no_move_said=true;
                            std::cout<<"Autopilot: the ACC launches (throttle "<<out.throttle<<") but the truck stands for 5 s: parking brake "
                                     <<(parking_brake?(*parking_brake?"on":"off"):"unknown")<<", gear "<<autopilot::gear_name(pilot_gear)
                                     <<", air pressure "<<(frame.powertrain?frame.powertrain->air_pressure_psi:NAN)<<" psi"<<std::endl;
                        }
                    } else no_move_since.reset();
                }
            }
            // Turn conflicts' creep: CrawlSpeed holds the creep's speed with the pedals to its end, the front
            // bumper stop_margin_m before the line (the ACC's STOP gives no throttle below 1 m/s within 3 m of a
            // stopped lead, acc_leads.hpp), and holds the brake there. Not past the planner's line nearer than its end,
            // not in the ACC's emergency, not with a vehicle lead within 5 m beyond its end: the ACC's pedals then.
            const double creep_end=lane_frame && junction.creep && std::isfinite(junction.wait_line_s)
                                   ?junction_turns.lane_s(*lane,junction.wait_line_s)-lane->progress-front_offset-settings->stop_margin_m:NAN;
            const bool creeping=acc_run && std::isfinite(creep_end) && !(planner_line && last_stop_s<=junction.wait_line_s)
                                && !(mpc && acc_mpc.output().mode==AccMpc::Emergency)
                                && !(lead.valid && lead_id!=stop_point_id && lead_id!=lane_end_id && lead.gap_m<std::max(0.0,creep_end)+5);
            // The planner's creep (C9 junction entry, junction_yield.hpp): its yield line (reason 4) moved
            // creep_max_m on with the creep's speed as its cap (at most 1.05 m/s) and the truck within 6 m of it: the
            // same pedals, to the line given (the same exceptions).
            const double planner_creep_end=planner_line && stop_points.active() && stop_points.stop().reason==4 && planner_cap_now<=1.05 && std::isfinite(line_ahead_m)
                                           ?line_ahead_m-front_offset-settings->stop_margin_m:NAN;
            const bool planner_creeping=!creeping && acc_run && std::isfinite(planner_creep_end) && planner_creep_end<=6
                                        && !(mpc && acc_mpc.output().mode==AccMpc::Emergency)
                                        && !(lead.valid && lead_id!=stop_point_id && lead_id!=lane_end_id && lead.gap_m<std::max(0.0,planner_creep_end)+5);
            if(creeping || planner_creeping) {
                const double to_end=creeping?creep_end:planner_creep_end;
                const double creep=creeping?(std::isfinite(junction.conflict_cap)?junction.conflict_cap:1.0):planner_cap_now;
                const auto pedals=turn_crawl.update(to_end>.05?std::min(creep,std::sqrt(2*.5*std::max(0.0,to_end))):0.0,0.0,frame.vehicle->speed_mps,dt);
                command.throttle=float(pedals.throttle);command.brake=float(pedals.brake);command.retarder_step=0;command.engine_brake=false;
            } else if(turn_crawling) turn_crawl.reset();
            turn_crawling=creeping || planner_creeping;
            // Autopilot: the start holds the brake (the ACC is off until it is done and LCC steers); nobody steering
            // cuts the throttle, then brakes to a stop (the ACC off) and parks: the session ends once the parking
            // brake is on (autopilot_no_lane). The start's, the arrival's and the park's game control presses
            // (counted in this epoch; the relay presses each new count).
            if(pilot_mode) {
                if(acc && !start_done) {command.throttle=0;command.brake=std::max(command.brake,.3f);command.retarder_step=0;command.engine_brake=false;}
                else if(acc && steer_out.acc_off) {command.throttle=0;command.brake=std::max(command.brake,steer_out.brake);command.retarder_step=0;command.engine_brake=false;}
                else if(steer_out.throttle_off) command.throttle=0;
                if(steer_watch.stopped()) {
                    for(const auto& line:park.update(session_t,true,parking_brake,"a standstill without steering")) std::cout<<line<<std::endl;
                    if(park.done()) {
                        const std::string brake_words=park.parked()?"parking brake set":"parking brake not confirmed";
                        std::cout<<"Autopilot: nobody steered ("<<steer_watch.why()<<"); stopped, "<<brake_words<<": control released, the driver takes over"<<std::endl;
                        return ending(End::Released,"autopilot_no_lane","nobody steered ("+steer_watch.why()+"): stopped, "+brake_words);
                    }
                }
                command.engine_presses=start_sequence.engine_presses;command.gear_up_presses=start_sequence.gear_up_presses;
                command.parking_brake_presses=start_sequence.parking_brake_presses+arrival.parking_brake_presses+park.parking_brake_presses;
            }
            if(pilot_mode && start_done && make_room_on.load()) {
                const bool trailer=now-frame.trailer_time<=200ms;
                const double hitch=trailer?std::remainder(frame.ego_yaw-frame.trailer_yaw,2*std::numbers::pi):NAN;
                const double v=frame.vehicle->speed_mps;
                make_room.record(frame.ego_x,frame.ego_y,frame.ego_yaw,hitch,v);
                if(!room || !room->controlling()) {
                    const auto d=make_room.decide(session_t,frame.ego_x,frame.ego_y,frame.ego_yaw,hitch,v,junction.plan,junction.inside,junction.deciding,junction.turn,frame.actors);
                    if(!d.text.empty()) std::cout<<"Make room: "<<d.text<<std::endl;
                    if(d.call==control::MakeRoomCall::Reverse) {
                        control::ManeuverSettings ms;ms.end_gear=1;ms.park_at_end=false;ms.park_at_stop=false;
                        room=std::make_unique<control::Maneuver>(control::RigModel{},ms);
                        if(const auto problem=room->set(d.reverse);!problem.empty()) {
                            std::cout<<"Make room: reverse refused: "<<problem<<std::endl;make_room.finished(frame.ego_x,frame.ego_y);room.reset();
                        } else {room_reverse_base=room_reverse;room_up_base=room_up;}
                    }
                }
                if(room && room->controlling()) {
                    if(const auto who=make_room.behind_now(frame.ego_x,frame.ego_y,frame.actors)) room->cancel("vehicle "+std::to_string(who)+" behind");
                    control::ManeuverInput m;
                    m.t_s=session_t;m.x_m=frame.ego_x;m.y_m=frame.ego_y;m.yaw_rad=frame.ego_yaw;m.speed_mps=v;
                    m.steer_applied=std::isfinite(frame.drive->steering_applied)?frame.drive->steering_applied:0;
                    m.gear_known=actuation_fresh && frame.actuation->displayed_gear_available;m.gear_displayed=m.gear_known?frame.actuation->displayed_gear:0;
                    m.hitch_rad=hitch;m.parking_brake=parking_brake;m.engine_rpm=frame.vehicle->engine_rpm;
                    m.driver_stick=frame.drive->steering_manual;m.driver_throttle=frame.drive->throttle_manual;m.driver_brake=frame.drive->brake_manual;
                    const auto mo=room->update(m);
                    for(const auto& l:mo.log) std::cout<<"Make room: "<<l<<std::endl;
                    room_reverse=room_reverse_base+mo.gear_reverse_presses;room_up=room_up_base+mo.gear_up_presses;
                    if(settings->relative_steering) {
                        if(!std::isfinite(frame.drive->steering_applied)) throw std::runtime_error("Applied steering feedback is unavailable");
                        command.steering=float(eps.command(mo.steer_unit,0,frame.drive->steering_applied,v,dt,eps_settings(*settings)));
                    } else command.steering=float(std::clamp(mo.steer_unit,-1.0,1.0));
                    command.throttle=float(std::clamp(mo.throttle,0.0,1.0));command.brake=float(std::clamp(mo.brake,0.0,1.0));
                    command.retarder_step=0;command.engine_brake=false;
                    if(lane) {const auto [rx,ry]=rear_point(frame);lane->rewind(rx,ry,5);}
                    if(control::maneuver_final(room->state())) make_room.finished(frame.ego_x,frame.ego_y);
                }
                command.gear_up_presses+=room_up;command.gear_reverse_presses=room_reverse;
            }
            zone_hold_s=NAN;
            if(pilot_mode && start_done && zone_detour_on) {
                const bool trailer=now-frame.trailer_time<=200ms;
                const double hitch=trailer?std::remainder(frame.ego_yaw-frame.trailer_yaw,2*std::numbers::pi):NAN;
                const double v=frame.vehicle->speed_mps;
                const double applied=std::isfinite(frame.drive->steering_applied)?frame.drive->steering_applied:0;
                const bool holding=stop_points.active() && stop_points.stop().reason==::stop_reason::obstacle;
                planning::ZoneRunnerInput zi;
                zi.t_s=zone_clock();zi.enabled=lane!=nullptr;zi.zone=planning::low_speed_zone_from_stop(zone_everywhere,holding);
                zi.x=frame.ego_x;zi.y=frame.ego_y;zi.yaw=frame.ego_yaw;zi.hitch=hitch;zi.front_rad=applied*control::RigModel{}.front_per_unit;zi.speed_mps=v;
                if(lane) {
                    for(const auto& p:lane->points) if(p.s>=lane->progress-40 && p.s<=lane->progress+200) {
                        if(zi.lane.empty()) zi.lane_s0=p.s;
                        zi.lane.push_back({p.x,p.y});
                    }
                }
                zi.actors=frame.actors;
                zi.driving=(zone_drive && zone_drive->controlling()) || (room && room->controlling());
                auto zo=zone_runner.step(zi);
                for(const auto& l:zo.log) std::cout<<l<<std::endl;
                zone_hold_s=zo.hold_s;
                if(zo.drive) {
                    control::ManeuverSettings ms;ms.end_gear=1;ms.park_at_end=false;ms.park_at_stop=false;
                    zone_drive=std::make_unique<control::Maneuver>(control::RigModel{},ms);
                    if(const auto problem=zone_drive->set(*zo.drive);!problem.empty()) {std::cout<<"Zone detour: trajectory refused: "<<problem<<std::endl;zone_drive.reset();}
                    else zone_up_base=zone_up;
                }
                if(!zo.handover.empty() && !(zone_drive && zone_drive->controlling())) {
                    for(const auto& line:park.update(session_t,true,parking_brake,"zone detour: "+zo.handover)) std::cout<<line<<std::endl;
                    if(park.done()) {
                        std::cout<<"Autopilot: zone detour: "<<zo.handover<<"; stopped: control released, the driver takes over"<<std::endl;
                        return ending(End::Released,"autopilot_zone_detour",zo.handover);
                    }
                }
                if(zone_drive && zone_drive->controlling()) {
                    if(const auto who=planning::vehicle_on_path(zone_drive->trajectory(),zone_drive->report().remaining_m>0?zone_drive->trajectory().points.back().s_m-zone_drive->report().remaining_m:0,25,frame.actors,1.0))
                        zone_drive->cancel("vehicle "+std::to_string(who)+" on the detour");
                    control::ManeuverInput m;
                    m.t_s=session_t;m.x_m=frame.ego_x;m.y_m=frame.ego_y;m.yaw_rad=frame.ego_yaw;m.speed_mps=v;m.steer_applied=applied;
                    m.gear_known=actuation_fresh && frame.actuation->displayed_gear_available;m.gear_displayed=m.gear_known?frame.actuation->displayed_gear:0;
                    m.hitch_rad=hitch;m.parking_brake=parking_brake;m.engine_rpm=frame.vehicle->engine_rpm;
                    m.driver_stick=frame.drive->steering_manual;m.driver_throttle=frame.drive->throttle_manual;m.driver_brake=frame.drive->brake_manual;
                    const auto mo=zone_drive->update(m);
                    for(const auto& l:mo.log) std::cout<<"Zone detour: "<<l<<std::endl;
                    zone_up=zone_up_base+mo.gear_up_presses;
                    if(settings->relative_steering) {
                        if(!std::isfinite(frame.drive->steering_applied)) throw std::runtime_error("Applied steering feedback is unavailable");
                        command.steering=float(eps.command(mo.steer_unit,0,frame.drive->steering_applied,v,dt,eps_settings(*settings)));
                    } else command.steering=float(std::clamp(mo.steer_unit,-1.0,1.0));
                    command.throttle=float(std::clamp(mo.throttle,0.0,1.0));command.brake=float(std::clamp(mo.brake,0.0,1.0));
                    command.retarder_step=0;command.engine_brake=false;
                    if(control::maneuver_final(zone_drive->state())) {
                        std::cout<<"Zone detour: "<<control::to_string(zone_drive->state())<<(zone_drive->reason().empty()?"":" ("+zone_drive->reason()+")")<<std::endl;
                        zone_runner.detour_ended(zone_drive->state()==control::ManeuverState::Done);
                    }
                }
                command.gear_up_presses+=zone_up;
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
                state.set_speed_mps=pilot_mode?pilot.mps:cruise_engage?set_speed:settings->target_speed_mps;state.target_speed_mps=mpc?cruise_target:speed_target;
                if(mpc) {state.acc_mode=acc_mpc.output().mode;state.accel_target_mps2=acc_mpc.output().a_des_mps2;state.mass_kg=acc_mpc.output().mass_kg;}
                state.lead_valid=lead.valid;state.lead_gap_m=lead.gap_m;state.lead_speed_mps=lead.speed_mps;state.grade=grade.grade;
                state.acc_mark=mark && ground_truth?(lead_marked?2:1):0;
                state.acc_mark_x=mark_pose[0];state.acc_mark_y=mark_pose[1];state.acc_mark_heading=mark_pose[2];
                state.lane_width_m=lane?lane->width:0;state.driver_throttle=acc && frame.drive->throttle_manual>0;
                state.lead_id=lead_marked?lead.id:0;state.lane_change_blocker_id=lane_change.request?lane_change.blocker:0;
                state.target_gap_m=5+settings->following_time_s*v;state.curve_lateral_acceleration_mps2=style_lateral;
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
            // ---- The reasons (drive_debug.hpp): the rest of this frame's record, a log line when the winner
            // (held 1 s; an emergency at once) or the LCC MPC status (held 1 s, while steering) changes, and the
            // record every 50 ms.
            dbg.t=session_t;dbg.sequence=command.sequence;
            dbg.stamp_ns=int64_t(frame.pose_stamp.sec)*1000000000LL+int64_t(frame.pose_stamp.nanosec);
            dbg.axes=enabled_axes;dbg.taken=taken;dbg.cruise_mps=cruise_speed(frame);
            dbg.acc=acc;dbg.mpc=mpc;dbg.speed=frame.vehicle->speed_mps;dbg.target=mpc?cruise_target:speed_target;dbg.speed_limit_mps=speed_limit;
            if(mpc) dbg.acc_mode=acc_mpc.output().mode;
            dbg.lead=acc?drive_debug::lead_kind(lead_id):drive_debug::LeadKind::None;
            dbg.winner=drive_debug::winner(dbg.caps,acc,mpc,dbg.acc_mode,dbg.lead);
            dbg.lcc=lcc;dbg.on_lane=fit.on_lane;dbg.settled=fit.settled;dbg.driver_steering=driver_steering;
            if(steering) dbg.wheel_rad=wheel_angle;
            if(merge) {dbg.merge_length_m=merge->length;dbg.merge_left_m=merge->s0+merge->length-goal.s;}
            dbg.wide_turn=junction.wide;dbg.prediction=junction.prediction;
            dbg.trailer=now-frame.trailer_time<=200ms;
            if(dbg.trailer) dbg.hitch_rad=std::remainder(frame.ego_yaw-frame.trailer_yaw,2*std::numbers::pi);
            if(lane) {
                dbg.lane=true;dbg.path_id=lane->path_id;dbg.revision=lane->revision;dbg.side=lane_side;dbg.end_reason=lane->end_reason;
                dbg.start_s=lane->start_s;dbg.progress_m=lane->progress;dbg.provider_s=path_s;dbg.distance_m=goal.distance;dbg.remaining_m=remaining;dbg.width_m=lane->width;
            } else dbg.lane_problem=lane_problem;
            dbg.file_problem=file_problem;dbg.files_checked=files_checked && !file_problem.empty();dbg.file_path_id=file_ids;
            dbg.request=lane_change.request;dbg.changing=lane_change.changing;dbg.waiting=lane_change.waiting;dbg.planner_signal=wanted_signal;
            dbg.frame_ms=frame_ms;dbg.frame_ms_max=frame_ms_max;dbg.debug_ms=debug_ms;
            if(pilot_mode) {
                dbg.autopilot=true;dbg.pilot_limit_mps=pilot.limit_mps;dbg.pilot_source=pilot.source;dbg.pilot_capped=pilot.capped;
                dbg.pilot_start=autopilot::StartSequence::phase_name(start_sequence.phase());dbg.pilot_steps=start_sequence.steps();
                dbg.pilot_started=pilot_started;dbg.pilot_wait=pilot_wait;dbg.pilot_arrival=autopilot::Arrival::phase_name(arrival.phase());
                dbg.pilot_arrival_at=arrival.phase()==autopilot::Arrival::Phase::Driving?std::string():arrival_at.where;
                dbg.pilot_unsteered=autopilot::SteerWatch::state_name(steer_watch.state());
            }
            if(acc) {
                const auto before=winner_said.said;
                if(winner_said.update(session_t,dbg.winner,dbg.winner=="emergency"))
                    std::cout<<"Speed set by "<<drive_debug::winner_text(dbg)<<" (was "<<(before.empty()?"none":before)<<")"<<std::endl;
            }
            if(steering && lateral_mpc && dbg.mpc_status>=0) {
                const auto before=mpc_status_said.said;const std::string status=drive_debug::lcc_status_name(uint8_t(dbg.mpc_status));
                if(mpc_status_said.update(session_t,status) && !(before.empty() && status=="mpc"))
                    std::cout<<"LCC MPC: "<<status<<" (was "<<(before.empty()?"none":before)<<") at "<<std::lround(frame.vehicle->speed_mps*3.6)<<" km/h"<<std::endl;
            }
            if(debug_on && now>=next_debug) {
                // On a 50 ms schedule over the 20 ms frames (60 and 40 ms apart, 50 on average); after a stall it restarts.
                next_debug+=50ms;
                if(next_debug<=now) next_debug=now+50ms;
                const auto built=Clock::now();
                publish_debug(drive_debug::to_json(dbg));
                debug_ms=std::chrono::duration<double,std::milli>(Clock::now()-built).count();
            }
            {
                DisengageSample e;
                e.t=std::chrono::duration<double>(now-started).count();e.speed=frame.vehicle->speed_mps;e.set_speed=pilot_mode?pilot.mps:set_speed;e.target_speed=mpc?cruise_target:speed_target;
                if(mpc) {e.accel_target=acc_mpc.output().a_des_mps2;e.acc_mode=acc_mpc.output().mode;}
                e.throttle=command.throttle;e.brake=command.brake;e.steering=command.steering;e.steering_applied=frame.drive->steering_applied;
                e.driver_throttle=frame.drive->throttle_manual;e.driver_brake=frame.drive->brake_manual;e.driver_steering=frame.drive->steering_manual;
                e.lcc=int(lcc_state);e.lane_change=lane_change.changing;
                if(lane) {e.lane_offset=goal.offset;e.heading_error=goal.heading_error;e.lane_remaining=remaining;}
                if(lead.valid) {e.lead_gap=lead.gap_m;e.lead_speed=lead.speed_mps;}
                e.cruise=cruise_speed(frame);e.axes=frame.drive->axes;
                e.state_age_ms=std::chrono::duration<double,std::milli>(now-std::min(frame.drive_time,frame.vehicle_time)).count();
                e.limit=dbg.winner;e.lead_kind=drive_debug::lead_name(dbg.lead);
                if(lane) {e.lane_path_id=lane->path_id;e.lane_revision=lane->revision;e.lane_side=lane_side;e.lane_distance=goal.distance;}
                e.file_problem=file_problem;
                if(dbg.stop) {e.stop_reason=dbg.stop_reason;e.stop_ahead=dbg.stop_ahead_m;}
                if(!junction.plan.empty()) {e.turn_plan=junction.plan;e.turn_phase=junction.phase;e.turn_vehicle=junction.deciding;e.turn_waited_s=junction.waited_s;}
                events.sample(e);
            }
            if(now>=report) {
                std::cout<<"speed="<<frame.vehicle->speed_mps<<" target="<<speed_target<<" speed_limit="<<speed_limit<<" limit_preview="<<preview_cap<<" path_error="<<path_error<<" path_offset="<<path_offset<<" remaining="<<remaining<<" lead_gap="<<lead_gap<<" lead_accel="<<lead.accel_mps2
                    <<" steering_target="<<steering_target<<" steering_applied="<<frame.drive->steering_applied<<" steering_input="<<command.steering<<" throttle="<<command.throttle<<" brake="<<command.brake
                    <<" axes="<<unsigned(frame.drive->axes)<<" accepted_sequence="<<frame.drive->sequence
                    <<" driver_throttle="<<frame.drive->throttle_manual<<" driver_steering="<<frame.drive->steering_manual<<(driver_steering?" (LCC yields)":"");
                if(resident) std::cout<<" game_cruise="<<cruise_speed(frame);
                if(pilot_mode) std::cout<<" pilot_target="<<pilot.mps<<" pilot_limit="<<pilot.limit_mps<<"("<<pilot.source<<")"
                    <<" pilot_start="<<autopilot::StartSequence::phase_name(start_sequence.phase())<<" pilot_started="<<pilot_started;
                std::cout<<" lcc="<<(lcc_state==Lcc::Active?"steering":lcc_state==Lcc::Yield?"yield":lcc_state==Lcc::Off?"off":"search")<<" merge_offset="<<reference.offset<<" lane_source="<<lane_side<<" lane_change="<<lane_change.changing;
                if(cap_on) std::cout<<" junction_cap="<<junction.cap;
                std::cout<<" style="<<settings->driving_style<<"(lat "<<style_lateral<<", decel "<<style.curve_deceleration_mps2<<", accel "<<style.accel_mps2<<")";
                if(paths_on) std::cout<<" wide_turn="<<(junction.wide.empty()?"none":"\""+junction.wide+"\"");
                if(conflicts_on && !junction.plan.empty()) std::cout<<" turn="<<junction.turn<<":"<<junction.plan<<(creeping?"(creeping)":"");
                if(lane && lateral_mpc) std::cout<<" lcc_status="<<unsigned(lcc_mpc.output().status)<<" trailer="<<(now-frame.trailer_time<=200ms)
                    <<" hitch="<<std::remainder(frame.ego_yaw-frame.trailer_yaw,2*std::numbers::pi);
                if(mpc) std::cout<<" acc_mode="<<unsigned(acc_mpc.output().mode)<<" a_des="<<acc_mpc.output().a_des_mps2
                    <<" retarder="<<int(command.retarder_step)<<" engine_brake="<<command.engine_brake
                    <<" mass_t="<<acc_mpc.output().mass_kg/1000<<(acc_mpc.output().mass_valid?"":"(learning)")<<" brake_k="<<acc_mpc.output().brake_scale<<" grade="<<grade.grade<<" lead="<<(!lead.valid?"none":lead.id==lane_end_id?"lane_end":lead.id==stop_point_id?"stop_point":std::to_string(lead.id));
                std::cout<<std::endl;
                report=now+1s;
            }
            // The frame's computation (the debug record's timing), and its maximum over each second.
            {
                const auto end=Clock::now();
                frame_ms=std::chrono::duration<double,std::milli>(end-now).count();
                frame_ms_window=std::max(frame_ms_window,frame_ms);
                if(end>=frame_window_end) {frame_ms_max=frame_ms_window;frame_ms_window=0;frame_window_end=end+1s;}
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
        const auto detail=failure?std::string(failure):end_detail;
        std::cout<<events.write(end_reason,detail,at_end)<<std::endl;
        // The debug topic's record of the end (drive_debug.hpp), and the standby's after it.
        last_end_reason=end_reason;last_end_detail=detail;last_end_time=now;
        if(debug_on) publish_debug(drive_debug::end_json(events.history().empty()?NAN:events.history().back().t,end_reason,detail));
    };
    // Outside a session the assistance is off: AssistState says so at once and every 0.5 s
    // after (Foxglove's indicators and the hud node read the latest message; without it the
    // last armed state stayed on screen after a brake, 2026-10-21).
    // Autopilot's standby (drive_debug.hpp's standby record): the pad as last read, whether the game has a
    // destination (the provider's route file, read every 2 s), the last engage attempt and when.
    PadState pad_state;std::optional<bool> destination;
    drive_debug::EngageAttempt last_attempt;Clock::time_point last_attempt_time{};
    const auto publish_off=[&]() {
        ets2_msgs::msg::AssistState state;state.header.stamp=live.pose_stamp;state.header.frame_id="world";
        assist_state->publish(state);
        if(!debug_on) return;
        nlohmann::json pilot=nullptr;
        if(pilot_mode) {
            auto attempt=last_attempt;
            if(!attempt.trigger.empty()) attempt.ago_s=std::chrono::duration<double>(Clock::now()-last_attempt_time).count();
            pilot=drive_debug::standby_autopilot_json(pad_state.connected,pad_state.slot,destination,attempt);
        }
        publish_debug(drive_debug::standby_json(cruise_speed(live),last_end_reason,last_end_detail,
                                                last_end_reason.empty()?NAN:std::chrono::duration<double>(Clock::now()-last_end_time).count(),pilot));
    };
    // An engage attempt's outcome: drive.log (the launcher's window shows it) and the standby record.
    const auto attempted=[&](const std::string& trigger,const std::string& outcome,const std::string& why={}) {
        last_attempt={trigger,outcome,why};last_attempt_time=Clock::now();
        if(outcome!="engaged") std::cout<<"Autopilot not engaged ("<<trigger<<"): "<<why<<std::endl;
    };
    const auto release=[&]() {
        if(epoch) try {control(false);} catch(const std::exception& error) {std::cerr<<"Release: "<<error.what()<<std::endl;}
        epoch=0;plan_clear();publish_off();
    };
    const auto driver_input=[&]() {
        return ((axes()&1) && live.drive->steering_manual!=0) || ((axes()&2) && (live.drive->throttle_manual!=0 || live.drive->brake_manual!=0));
    };
    // ---- The yard mode (the parameters above). The yard library (C8) is read once, retried every 10 s
    // until a folder with an index.json exists (the launcher exports it in the background when it is missing); the
    // yard session (planning/yard_session.hpp) runs in the standby at 10 Hz and in the yard mode's epoch; its plans
    // run on yard_worker's threads (up to 20 s, never in the control loop); the maneuver (control/maneuver.hpp)
    // drives each plan at 50 Hz in the yard mode's epoch (yard_drive below). One clock for both (s since start).
    planning::YardLibrary yard_library;bool yard_loaded=false,yard_missing_said=false;Clock::time_point next_yard_load{};
    planning::YardLibraryChoice yard_choice;
    planning::YardSessionSettings yard_settings;
    yard_settings.auto_start_parking=yard_auto_park;yard_settings.exit_lane_wait_s=yard_lane_wait;yard_settings.press_enter_at_marker=yard_press_enter;
    std::optional<planning::YardSession> yard_session;
    planning::YardPlanWorker yard_worker;std::map<std::uint64_t,planning::YardPlanKind> yard_plan_kinds;std::set<std::uint64_t> yard_preplans;
    bool yard_press_pending=false;   // the session's activate press (yard_press_enter_at_marker), sent in the yard mode's next command
    const control::RigModel yard_model{};
    control::Maneuver maneuver(yard_model);
    const auto yard_clock=Clock::now();
    const auto yard_t=[&](Clock::time_point now) {return std::chrono::duration<double>(now-yard_clock).count();};
    // The autopilot ended destination_arrived (the session's "arrived"): until the job or its company changes, or
    // the autopilot drives again.
    bool yard_arrived=false;std::string yard_arrived_company;
    planning::YardRoute yard_route;Clock::time_point next_yard_route{};
    bool yard_running=false,yard_on_lane=false,yard_in_yard=false;
    nlohmann::json yard_last_status;
    control::TrajectorySource yard_last_source=control::TrajectorySource::YardPark;
    const auto load_yards=[&]() {
        if(yard_loaded || Clock::now()<next_yard_load) return;
        next_yard_load=Clock::now()+10s;
        yard_choice=planning::choose_yard_library(yard_root,yard_game);
        if(yard_choice.dir.empty()) {
            if(!yard_missing_said) std::cout<<"Yard library: "<<yard_choice.warning<<" (the yard mode waits for it; checked every 10 s)"<<std::endl;
            yard_missing_said=true;return;
        }
        const auto t0=Clock::now();
        if(!yard_library.load(yard_choice.dir)) {
            if(!yard_missing_said) for(const auto& w:yard_library.warnings()) std::cout<<"Yard library: "<<w<<std::endl;
            yard_missing_said=true;return;
        }
        yard_loaded=true;
        std::cout<<"Yard library: "<<yard_library.yards().size()<<" yards from "<<yard_choice.dir.string()<<" in "
                 <<std::lround(std::chrono::duration<double,std::milli>(Clock::now()-t0).count())<<" ms"<<(yard_choice.warning.empty()?"":" ("+yard_choice.warning+")")<<std::endl;
        for(const auto& w:yard_library.warnings()) std::cout<<"Yard library: "<<w<<std::endl;
        if(const auto w=yard_library.check_game_version(yard_game);!w.empty()) std::cout<<"Yard library: "<<w<<std::endl;
        yard_session.emplace(&yard_library,yard_model,yard_settings);
    };
    // Whether LCC could take a lane here (the session's on_lane and the start button's rule): the lane the truck
    // is in (find_lane: within half its width, over 50 m ahead) and lane_fit's settled.
    const auto lane_settled=[&](const FrameInputs& in)->bool {
        if(in.front_axle<=0 || !in.vehicle) return false;
        auto found=find_lane(in);
        if(!found.first) return false;
        const auto axles=kinematic_axles(in.axle_wheels,in.grounded);
        const auto [x,y]=rear_point(in);
        const double v=std::isfinite(in.vehicle->speed_mps)?in.vehicle->speed_mps:0;
        const auto goal=LateralController::update(*found.first,x,y,in.ego_yaw,v,axles.wheelbase(),lateral_settings(*configuration.load()));
        return lane_fit(goal.offset,goal.heading_error,0,found.first->width,v).settled;
    };
    const auto yard_job=[](const ets2_msgs::msg::JobTarget& m) {
        planning::YardJobTarget j;
        j.available=m.available;j.economy=m.economy;j.job=m.job;j.source_company_id=m.source_company_id;j.target_company_id=m.target_company_id;
        for(size_t k=0;k<4;++k) j.spots[k]={bool(m.spots[k].valid),m.spots[k].x_m,m.spots[k].y_m,m.spots[k].yaw_rad};
        j.source_spot={bool(m.source_spot.valid),m.source_spot.x_m,m.source_spot.y_m,m.source_spot.yaw_rad};
        j.selected=m.selected_target;j.company_trailer=m.company_trailer;j.trailer_present=m.trailer_present;j.trailer_coupled=m.trailer_coupled;
        j.trailer_x=m.trailer_x_m;j.trailer_y=m.trailer_y_m;j.trailer_yaw=m.trailer_yaw_rad;
        j.park_ref_x=m.parking_reference_x_m;j.park_ref_y=m.parking_reference_y_m;j.park_ref_yaw=m.parking_reference_yaw_rad;
        // The runtime values (core 0.71.0, ets2_msgs 0.10.0): each group only with its *_read.
        j.hud_read=m.hud_read;j.hud_activation=m.hud_activation;
        j.marker_read=m.marker_read;j.parking_marker=m.parking_marker;
        j.coupling_read=m.coupling_read;j.coupling_state=m.coupling_state;j.legs_fraction=m.legs_fraction;
        j.attach_disabled=m.attach_disabled;j.detach_disabled=m.detach_disabled;
        j.job_flags_read=m.job_flags_read;j.auto_park_used=m.auto_park_used;j.auto_park_not_placed=m.auto_park_not_placed;j.delivered_spot=m.delivered_spot;
        return j;
    };
    // The trailers (TrailerState, 0.5 s fresh): coupled (trailer 0's connected), the hitch angle (tractor - trailer 0
    // yaw while connected) and every connected trailer's yaw.
    struct YardTrailers {std::optional<bool> coupled;double hitch=NAN;std::vector<double> yaws;};
    const auto yard_trailers=[&](const FrameInputs& in,Clock::time_point now) {
        YardTrailers out;
        if(!trailer_states || now-trailer_states_time>500ms) {
            if(job_target && job_target->available) out.coupled=bool(job_target->trailer_coupled);
            return out;
        }
        for(const auto& t:trailer_states->trailers)
            if(t.connected_available && t.connected && t.pose_available && std::isfinite(t.yaw_rad)) out.yaws.push_back(t.yaw_rad);
        if(!trailer_states->trailers.empty()) {
            const auto& t0=trailer_states->trailers.front();
            if(t0.connected_available) out.coupled=bool(t0.connected);
            if(t0.connected_available && t0.connected && t0.pose_available && std::isfinite(t0.yaw_rad)) out.hitch=control::wrap_angle(in.ego_yaw-t0.yaw_rad);
        } else if(job_target && job_target->available) out.coupled=bool(job_target->trailer_coupled);
        return out;
    };
    // The job trailer's kingpin (world x, y and the trailer's yaw) from its pose in JobTarget and trailer 0's hook;
    // none without either.
    const auto job_kingpin=[&]() -> std::optional<std::array<double,3>> {
        if(!trailer_hook || !job_target || !job_target->available) return std::nullopt;
        const double x=job_target->trailer_x_m,y=job_target->trailer_y_m,yaw=job_target->trailer_yaw_rad;
        if(!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw)) return std::nullopt;
        const auto k=planning::trailer_kingpin(x,y,yaw,(*trailer_hook)[0],(*trailer_hook)[1]);
        return std::array<double,3>{k[0],k[1],yaw};
    };
    const auto parking_brake_of=[&](const FrameInputs& in,Clock::time_point now) {
        return in.powertrain && now-in.powertrain_time<=1s?std::optional<bool>(bool(in.powertrain->parking_brake)):std::nullopt;
    };
    const auto maneuver_input=[&](const FrameInputs& in,Clock::time_point now) {
        control::ManeuverInput m;
        m.t_s=yard_t(now);m.x_m=in.ego_x;m.y_m=in.ego_y;m.yaw_rad=in.ego_yaw;m.speed_mps=in.vehicle->speed_mps;
        m.steer_applied=std::isfinite(in.drive->steering_applied)?in.drive->steering_applied:0;
        const bool actuation=in.actuation && now-in.actuation_time<=200ms;
        m.gear_known=actuation && in.actuation->displayed_gear_available;m.gear_displayed=m.gear_known?in.actuation->displayed_gear:0;
        const auto tr=yard_trailers(in,now);
        m.hitch_rad=tr.hitch;m.coupled=tr.coupled;
        m.parking_brake=parking_brake_of(in,now);
        m.engine_rpm=in.vehicle->engine_rpm;
        if(fifth_wheel_base) {
            const double c=std::cos(in.ego_yaw),s=std::sin(in.ego_yaw);
            m.fifth_wheel_x_m=in.ego_x+(*fifth_wheel_base)[0]*c-(*fifth_wheel_base)[1]*s;
            m.fifth_wheel_y_m=in.ego_y+(*fifth_wheel_base)[0]*s+(*fifth_wheel_base)[1]*c;
        }
        if(const auto k=job_kingpin()) {m.kingpin_x_m=(*k)[0];m.kingpin_y_m=(*k)[1];m.kingpin_yaw_rad=(*k)[2];}
        m.driver_stick=in.drive->steering_manual;m.driver_throttle=in.drive->throttle_manual;m.driver_brake=in.drive->brake_manual;
        // The game's coupling values: JobTarget (sent when it changes, latched) with coupling_read.
        if(job_target && job_target->available && job_target->coupling_read) {
            m.coupling_read=true;m.coupling_state=job_target->coupling_state;
            m.attach_disabled=job_target->attach_disabled;m.detach_disabled=job_target->detach_disabled;
        }
        return m;
    };
    const auto publish_yard_path=[&](const control::Trajectory& t) {
        ets2_msgs::msg::Trajectory m;
        m.header.frame_id="world";m.header.stamp=live.pose_stamp;
        m.source=uint8_t(t.points.empty()?yard_last_source:t.source);m.plan_id=t.plan_id;m.stop_at_end=t.stop_at_end;m.goal_kind=uint8_t(t.goal_kind);
        m.goal_x_m=t.goal_x_m;m.goal_y_m=t.goal_y_m;m.goal_yaw_rad=t.goal_yaw_rad;
        m.tol_long_m=t.tol_long_m;m.tol_lat_m=t.tol_lat_m;m.tol_yaw_rad=t.tol_yaw_rad;
        m.hitch_offset_m=t.hitch_offset_m;m.trailer_wheelbase_m=t.trailer_wheelbase_m;
        m.points.reserve(t.points.size());
        for(const auto& p:t.points) {
            ets2_msgs::msg::TrajectoryPoint q;
            q.t_s=p.t_s;q.s_m=p.s_m;q.x_m=p.x_m;q.y_m=p.y_m;q.yaw_rad=p.yaw_rad;q.hitch_rad=p.hitch_rad;q.curvature_per_m=p.curvature_per_m;
            q.steer_wheel_rad=p.steer_wheel_rad;q.v_mps=p.v_mps;q.a_mps2=p.a_mps2;q.direction=int8_t(p.direction<0?-1:1);
            m.points.push_back(q);
        }
        if(!t.points.empty()) yard_last_source=t.source;
        if(yard_path_pub) yard_path_pub->publish(m);
    };
    const auto publish_yard_status=[&](nlohmann::json status) {
        status["drive"]={{"enabled",yard_on.load()},{"running",yard_running},{"library",yard_loaded?yard_choice.dir.string():std::string()},
                         {"library_version",yard_loaded?yard_choice.version:std::string()},{"library_warning",yard_choice.warning},
                         {"game_version",yard_game},{"auto_start_parking",yard_auto_park},{"press_enter_at_marker",yard_press_enter},{"on_lane",yard_on_lane},{"in_yard",yard_in_yard},
                         {"arrived",yard_arrived},{"plans_running",yard_worker.running()}};
        yard_last_status=status;
        if(!yard_status_pub) return;
        std_msgs::msg::String text;text.data=status.dump();yard_status_pub->publish(text);
    };
    // One session step: a finished plan handed over, the inputs, the update; then its log, a plan request to a worker
    // thread, a trajectory to the maneuver (and C5), a drop to the maneuver; the status published.
    const auto yard_step=[&](const FrameInputs& in,Clock::time_point now,bool start,bool cancel,const std::string& cancel_why) {
        if(auto r=yard_worker.take()) {
            const auto kind=yard_plan_kinds.count(r->plan_id)?yard_plan_kinds[r->plan_id]:planning::YardPlanKind::Park;
            const bool pre=yard_preplans.erase(r->plan_id)>0;
            std::cout<<(pre?"Yard: pre-"+planning::yard_plan_line(*r,kind).substr(6):planning::yard_plan_line(*r,kind))<<std::endl;
            yard_plan_kinds.erase(r->plan_id);
            yard_session->on_plan(std::move(*r));
        }
        planning::YardSessionInput y;
        y.t_s=yard_t(now);
        if(job_target) y.job=yard_job(*job_target);
        y.events.swap(yard_events);
        y.x_m=in.ego_x;y.y_m=in.ego_y;y.yaw_rad=in.ego_yaw;y.speed_mps=in.vehicle && std::isfinite(in.vehicle->speed_mps)?in.vehicle->speed_mps:0;
        const auto tr=yard_trailers(in,now);
        y.hitch_rad=tr.hitch;y.trailer_yaws=tr.yaws;y.coupled=tr.coupled;
        y.steer_applied=in.drive && std::isfinite(in.drive->steering_applied)?in.drive->steering_applied:0;
        y.on_lane=yard_on_lane;y.arrived=yard_arrived;y.start=start;y.cancel=cancel;y.cancel_why=cancel_why;
        y.route=yard_route;y.traffic=yard_traffic;y.maneuver=maneuver.report();
        if(const auto k=job_kingpin()) {y.kingpin_x_m=(*k)[0];y.kingpin_y_m=(*k)[1];}
        auto o=yard_session->update(y);
        for(const auto& l:o.log) std::cout<<l<<std::endl;
        if(o.plan) {
            std::cout<<"Yard: plan "<<o.plan->plan_id<<" ("<<planning::to_string(o.plan->kind)<<(o.plan->replan?", again":"")<<"): "<<o.plan->candidates.size()
                     <<" candidate(s), on a planning thread"<<std::endl;
            yard_plan_kinds[o.plan->plan_id]=o.plan->kind;
            yard_worker.start(*o.plan);
        }
        if(o.preplan) {
            std::cout<<"Yard: pre-plan "<<o.preplan->plan_id<<" ("<<(o.preplan->candidates.empty()?std::string("?"):o.preplan->candidates.front().label)
                     <<"), before the choice, on a planning thread"<<std::endl;
            yard_plan_kinds[o.preplan->plan_id]=o.preplan->kind;yard_preplans.insert(o.preplan->plan_id);
            yard_worker.start(*o.preplan);
        }
        if(o.press_activate) {
            if(yard_running) yard_press_pending=true;
            else std::cout<<"Yard: activate not pressed (the yard mode does not drive: no epoch to press in)"<<std::endl;
        }
        if(o.trajectory) {
            if(o.trajectory->points.empty()) std::cout<<"Yard: the plan is cancelled (stop, parking brake)"<<std::endl;
            if(const auto problem=maneuver.set(*o.trajectory);!problem.empty()) std::cout<<"Yard: the maneuver refused plan "<<o.trajectory->plan_id<<": "<<problem<<std::endl;
            publish_yard_path(*o.trajectory);
        }
        if(o.uncouple && !maneuver.uncouple(o.reason)) std::cout<<"Yard: the maneuver could not drop the trailer (state "<<control::to_string(maneuver.state())<<")"<<std::endl;
        publish_yard_status(o.status);
        return o;
    };
    // The truck's place for the start button and the status: on a lane (every 0.5 s) and in a known yard.
    Clock::time_point next_yard_lane{};
    const auto yard_place=[&](const FrameInputs& in,Clock::time_point now,bool force) {
        if(!force && now<next_yard_lane) return;
        next_yard_lane=now+500ms;
        yard_on_lane=lane_settled(in);
        yard_in_yard=yard_loaded && in.pose_received && yard_library.find_by_position(in.ego_x,in.ego_y).found();
    };
    const auto yard_route_read=[&](Clock::time_point now) {
        if(now<next_yard_route) return;
        next_yard_route=now+2s;
        yard_route=planning::read_yard_route(route_path);
    };
    // The yard mode's epoch: armed as the autopilot (axes, 3 s retry, the state confirmed), the session at 10 Hz and
    // the maneuver at 50 Hz; the command is the maneuver's (steering through VirtualEps with relative steering,
    // throttle, brake) while it drives, else the brake held (0.3 standing, 0.4 moving) with the wheel where it is.
    // Presses: the maneuver's counters (engine, parkingbrake, gearreverse, gearup, attach; the relay presses each
    // count above the epoch's first command, so the first command carries the counts from before its frame) and
    // the end's parking brake (autopilot.hpp's Arrival); never activate (Enter). Ends: the session ended (done,
    // failed, aborted, cancelled; waiting for the player; idle), the maneuver not driving, standing with the parking
    // brake on (pressed when it is not); exit done on a lane: End::YardReady (the standby starts the autopilot);
    // the pad's start button (cancel: the session's cancel, then that end); the driver (the relay's release or
    // brake), a pause (End::Paused: the standby engages the yard mode again within 3 s), a lost game.
    // start: the start button's Start: the session gets the start request until it plans (at most 5 s).
    const auto yard_drive=[&](bool start)->End {
        in_session=true;struct Leave {bool& flag;bool& running;~Leave() {flag=false;running=false;}} leave{in_session,yard_running};
        yard_running=true;
        taken=0;events.start(NAN);end_reason="error";end_detail.clear();
        if(!axes()) throw std::runtime_error("Enable ACC or LCC explicitly before starting");
        for(const auto give_up=Clock::now()+3s;;) {
            try {control(true);break;} catch(const std::exception&) {if(Clock::now()>=give_up || stopped()) throw;}
            for(const auto until=Clock::now()+100ms;Clock::now()<until;) {rclcpp::spin_some(node);std::this_thread::sleep_for(5ms);}
        }
        const auto confirmed=[&]{return live.drive->armed && live.drive->owner==owner && live.drive->epoch==epoch;};
        const auto confirm_until=Clock::now()+1s;
        while(!stopped() && Clock::now()<confirm_until && !confirmed()) {rclcpp::spin_some(node);std::this_thread::sleep_for(2ms);}
        if(!stopped() && !confirmed()) throw std::runtime_error("The armed state did not arrive within 1 s");
        std::cout<<"Yard mode armed; owner="<<owner<<", epoch="<<epoch<<", axes="<<unsigned(axes())<<"; "<<planning::to_string(yard_session->task())
                 <<". The pad's "<<pad_press.combo().name<<" cancels (stop, parking brake)."<<std::endl;
        const auto started=Clock::now();
        auto previous=started;
        VirtualEps eps;autopilot::Arrival end_park;
        bool first_command=true,cancel_request=false,start_pending=start,ready=false;std::string cancel_why;
        Clock::time_point press_hold_until{};   // after the activate press: the epoch stays so the relay presses it
        yard_press_pending=false;
        std::optional<ets2_msgs::msg::DriveCommand> last_command;std::optional<Clock::time_point> stale_since;
        uint64_t pedal_sequence=0;
        Clock::time_point next_tick=started,next_off=started;
        yard_place(live,started,true);
        for(auto next=Clock::now();!stopped() && rclcpp::ok();) {
            rclcpp::spin_some(node);const auto now=Clock::now();
            const FrameInputs frame=live;
            // ---- The relay's release, the driver's brake, a paused or late game (as the autopilot's session).
            if(!frame.drive->armed || frame.drive->owner!=owner || frame.drive->epoch!=epoch) {
                if(frame.drive->reason=="paused") {std::cout<<"Yard mode: released by a game pause"<<std::endl;epoch=0;return ending(End::Paused,"game_paused","relay");}
                if(frame.drive->reason!="manual") {end_reason="relay_release";throw std::runtime_error("Driving released: "+frame.drive->reason);}
                std::cout<<"Yard mode: the driver took over; control released"<<std::endl;epoch=0;return ending(End::Released,"driver_takeover");
            }
            if(pedal_sequence && frame.drive->sequence>=pedal_sequence && !(frame.drive->axes&2) && !(taken&2)) {
                taken|=2;std::cout<<"Yard mode: the driver's brake; control released"<<std::endl;return ending(End::Released,"driver_brake");
            }
            const auto settings=configuration.load();
            const auto enabled_axes=axes();
            if(!enabled_axes) {std::cout<<"Yard mode: ACC and LCC disabled; releasing control"<<std::endl;return ending(End::Released,"axes_disabled");}
            if(frame.vehicle->paused) {std::cout<<"Yard mode: the game paused"<<std::endl;return ending(End::Paused,"game_paused");}
            if(now-frame.drive_time>1s || now-frame.vehicle_time>1s || !std::isfinite(frame.vehicle->speed_mps))
                throw std::runtime_error("Current game state is unavailable for over 1 s");
            if(now-frame.drive_time>200ms || now-frame.vehicle_time>200ms) {
                if(!stale_since) {stale_since=now;std::cout<<"Yard mode: game state late; holding the wheel angle and the brakes"<<std::endl;}
                if(last_command) {
                    auto again=stale_hold(*last_command,std::chrono::duration<double>(now-*stale_since).count(),true,settings->relative_steering,
                                          frame.drive->steering_applied,frame.vehicle->speed_mps);
                    again.sequence=++sequence;again.sent_steady_ns=steady_ns();publisher->publish(again);
                }
                next+=20ms;if(next<Clock::now()) next=Clock::now();
                std::this_thread::sleep_until(next);
                continue;
            }
            if(stale_since) {std::cout<<"Yard mode: game state back after "<<std::chrono::duration<double>(now-*stale_since).count()<<" s"<<std::endl;stale_since.reset();previous=now;}
            const double dt=std::clamp(std::chrono::duration<double>(now-previous).count(),0.0,.1);previous=now;
            const double t=yard_t(now);
            // ---- Cancel: the start button again, or the yard switch turned off.
            if(pad_press.update(pad.read(now)) && !cancel_request) {cancel_request=true;cancel_why="cancelled by the start button";std::cout<<"Pad "<<pad_press.combo().name<<": yard mode cancelled"<<std::endl;}
            if(!yard_on.load() && !cancel_request) {cancel_request=true;cancel_why="the yard mode was switched off";std::cout<<"Yard mode switched off: cancelled"<<std::endl;}
            yard_place(frame,now,false);yard_route_read(now);
            if(const auto lever=signal_lever(frame,now)) turn_signals.observe(signal_t(now),*lever);
            activate_presses.update(frame.activate_requests,false);
            // ---- The maneuver (50 Hz).
            const auto parking_brake=parking_brake_of(frame,now);
            const auto before=maneuver.report();
            control::ManeuverOutput mo;
            if(maneuver.state()!=control::ManeuverState::Idle) {
                mo=maneuver.update(maneuver_input(frame,now));
                for(const auto& l:mo.log) std::cout<<l<<std::endl;
            }
            const auto after=maneuver.report();
            if(after.attach_presses>before.attach_presses) {
                char text[240];
                if(after.state==control::ManeuverState::Uncouple || before.state==control::ManeuverState::Uncouple) {
                    const auto& p=yard_last_status.contains("parking")?yard_last_status["parking"]:nlohmann::json();
                    const auto num=[&](const char* k) {return p.is_object() && p.contains(k) && p[k].is_number()?p[k].get<double>():NAN;};
                    std::snprintf(text,sizeof text,"Yard: attach pressed at %.1f s to drop the trailer; the check point %.2f m, %.1f deg from the spot (the game's check 1.2 m, 10 deg)",
                                  t,num("distance_m"),num("yaw_deg"));
                } else std::snprintf(text,sizeof text,"Yard: attach pressed at %.1f s to couple; the fifth wheel %.2f m ahead of the kingpin, %.2f m beside, yaw %.1f deg",
                                     t,after.attach_ahead_m,after.attach_lateral_m,after.attach_yaw_rad*180/std::numbers::pi);
                std::cout<<text<<std::endl;
            }
            // ---- The session (10 Hz).
            if(now>=next_tick) {
                next_tick=now+100ms;
                if(start_pending && now-started>5s) {start_pending=false;std::cout<<"Yard: the start request was not taken within 5 s ("<<yard_session->reason()<<")"<<std::endl;}
                const auto o=yard_step(frame,now,start_pending,cancel_request,cancel_why);
                cancel_request=false;
                using S=planning::YardSessionState;
                const bool startable=o.state==S::Ready || o.state==S::Idle || o.state==S::Failed || o.state==S::Aborted || o.state==S::Cancelled;
                if(start_pending && (o.plan || !startable)) start_pending=false;
                ready=o.autopilot_ready;
            }
            // ---- The command.
            ets2_msgs::msg::DriveCommand command;
            command.owner=owner;command.epoch=epoch;command.sequence=++sequence;command.sent_steady_ns=steady_ns();
            command.axes=enabled_axes;
            const bool driving=mo.active;
            const bool standing=std::abs(frame.vehicle->speed_mps)<.05;
            const double applied=std::isfinite(frame.drive->steering_applied)?frame.drive->steering_applied:0;
            const double desired=driving?mo.steer_unit:applied;
            if(settings->relative_steering) {
                if(!std::isfinite(frame.drive->steering_applied)) throw std::runtime_error("Applied steering feedback is unavailable");
                command.steering=float(eps.command(desired,0,frame.drive->steering_applied,frame.vehicle->speed_mps,dt,eps_settings(*settings)));
            } else command.steering=float(std::clamp(desired,-1.0,1.0));
            double throttle=driving?mo.throttle:0,brake=driving?mo.brake:std::max(mo.brake,standing?.3:.4);
            // ---- The end: the session no longer needs the truck and the maneuver does not drive.
            using S=planning::YardSessionState;
            const auto st=yard_session->state();
            const bool busy=st==S::Planning || st==S::Replanning || st==S::Executing || st==S::Uncoupling || st==S::WaitDelivery || st==S::WaitLane || st==S::SkipCheck ||
                            st==S::AtMarker || yard_press_pending || now<press_hold_until;
            std::optional<std::pair<const char*,std::string>> finish;
            if(!busy && !start_pending && !maneuver.controlling()) {
                const std::string why=yard_session->reason();
                if(ready) {
                    std::cout<<"Yard mode: out of the yard on a lane: the autopilot starts"<<std::endl;
                    finish.emplace("yard_ready",why);
                } else {
                    for(auto line:end_park.update(t,standing,parking_brake,"the yard mode's end")) {
                        if(line.rfind("Autopilot: ",0)==0) line="Yard: "+line.substr(11);
                        std::cout<<line<<std::endl;
                    }
                    if(end_park.done() || (parking_brake && *parking_brake)) {
                        const char* code=st==S::Done?"yard_done":st==S::Failed?"yard_failed":st==S::Aborted?"yard_aborted":st==S::Cancelled?"yard_cancelled":
                                         st==S::Idle?"yard_idle":"yard_waiting";
                        std::cout<<"Yard mode ended: "<<planning::to_string(yard_session->task())<<" "<<planning::to_string(st)<<(why.empty()?"":" ("+why+")")
                                 <<", parking brake "<<(parking_brake?(*parking_brake?"on":"off"):"unknown")<<": control released"<<std::endl;
                        finish.emplace(code,why);
                    }
                }
            }
            command.throttle=float(std::clamp(throttle,0.0,1.0));command.brake=float(std::clamp(brake,0.0,1.0));
            if(enabled_axes&4) {command.retarder_step=0;command.engine_brake=false;}
            const auto& counts=first_command?before:after;
            command.engine_presses=counts.engine_presses;command.gear_up_presses=counts.gear_up_presses;command.gear_reverse_presses=counts.gear_reverse_presses;
            command.attach_presses=counts.attach_presses;
            command.parking_brake_presses=counts.parking_brake_presses+(first_command?0u:end_park.parking_brake_presses);
            command.left_signal_presses=turn_signals.left;command.right_signal_presses=turn_signals.right;
            // The session's activate press at the company's marker (yard_press_enter_at_marker): one count up
            // after the epoch's first command (the relay presses counts above that); the epoch stays 1 s after.
            if(yard_press_pending && !first_command) {
                ++activate_presses.presses;yard_press_pending=false;press_hold_until=now+1s;
                char text[160];std::snprintf(text,sizeof text,"Yard: activate press %u at %.1f s (the company's marker, HUD activation 14)",unsigned(activate_presses.presses),t);
                std::cout<<text<<std::endl;
            }
            command.activate_presses=activate_presses.presses;
            first_command=false;
            if(enabled_axes&2) pedal_sequence=command.sequence;
            publisher->publish(command);last_command=command;
            // ---- AssistState off every 0.5 s (no ACC or LCC marks: the HUD draws the yard path), the event log's samples.
            if(now>=next_off) {next_off=now+500ms;ets2_msgs::msg::AssistState off;off.header.stamp=frame.pose_stamp;off.header.frame_id="world";assist_state->publish(off);}
            {
                DisengageSample e;
                e.t=std::chrono::duration<double>(now-started).count();e.speed=frame.vehicle->speed_mps;
                e.throttle=command.throttle;e.brake=command.brake;e.steering=command.steering;e.steering_applied=frame.drive->steering_applied;
                e.driver_throttle=frame.drive->throttle_manual;e.driver_brake=frame.drive->brake_manual;e.driver_steering=frame.drive->steering_manual;
                e.axes=frame.drive->axes;
                e.state_age_ms=std::max(std::chrono::duration<double,std::milli>(now-frame.drive_time).count(),std::chrono::duration<double,std::milli>(now-frame.vehicle_time).count());
                events.sample(e);
            }
            if(finish) return ending(std::string(finish->first)=="yard_ready"?End::YardReady:End::Released,finish->first,finish->second);
            next+=20ms;
            if(next<Clock::now()) next=Clock::now();
            std::this_thread::sleep_until(next);
        }
        return ending(End::Stopped,"node_stopped");
    };
    // After the yard mode's epoch (not a pause, not the hand-over to the autopilot): a maneuver still driving and a
    // session still busy are cancelled (the status says why), and the maneuver goes back to idle.
    const auto yard_stop=[&](const std::string& why) {
        if(!yard_session) return;
        using S=planning::YardSessionState;
        const auto st=yard_session->state();
        const bool busy=st==S::Planning || st==S::Replanning || st==S::Executing || st==S::Uncoupling || st==S::WaitDelivery || st==S::WaitLane || st==S::SkipCheck || st==S::Ready ||
                        st==S::AtMarker;
        if(maneuver.controlling()) maneuver.cancel(why);
        if(busy) yard_step(live,Clock::now(),false,true,why);
        maneuver.reset();
    };
    try {
        // Cruise and autopilot mode are resident: wait for the game (it may be paused or loading) without a deadline.
        const auto until=resident?Clock::time_point::max():Clock::now()+10s;
        if(resident) std::cout<<"Waiting for the bridge and the game"<<std::endl;
        const auto discovered=[&]() {
            return live.drive && live.vehicle && (!ground_truth || (live.pose_received && live.traffic_received && live.front_axle>0 && (live.wheels_received || !live.liftable)))
                && (!resident || live.powertrain) && service->service_is_ready() && publisher->get_subscription_count();
        };
        while(!stopped() && Clock::now()<until && !discovered()) {rclcpp::spin_some(node);std::this_thread::sleep_for(10ms);}
        if(stopped()) throw std::runtime_error("Stopped before arm");
        if(!discovered()) throw std::runtime_error("Bridge discovery timed out");
        if(!live.drive->available || !live.drive->permitted || !live.drive->profile_supported || (!resident && live.vehicle->paused)) throw std::runtime_error("Game input is unavailable or paused");
        if(!axes()) throw std::runtime_error("Enable ACC or LCC explicitly before starting");
        if(axes()!=3 && !live.drive->independent_axes) throw std::runtime_error("Independent ACC/LCC requires the updated loader; restart the game");
        auxiliary=mpc && live.drive->auxiliary_brakes;
        if(mpc) std::cout<<"Longitudinal: MPC, retarder "<<(auxiliary?"owned":"folded into the brake (loader < 0.42)")<<std::endl;
        if(!resident) {
            // The loader refuses to arm an axis the driver is using (its reason then reads only "disabled").
            if(driver_input()) throw std::runtime_error("Driver input on a requested axis; let go of the pedals and stick, then start again");
            try {session(0);log_end(nullptr);} catch(const std::exception& error) {log_end(error.what());throw;}
        } else {
            if(!(axes()&2)) throw std::runtime_error(pilot_mode?"Autopilot needs ACC enabled":"Cruise engage needs ACC enabled");
            // The autopilot drives only while LCC steers (autopilot.hpp): it needs LCC too.
            if(pilot_mode && !(axes()&1)) throw std::runtime_error("Autopilot needs LCC enabled");
            const std::string standby_line=pilot_mode?"Standby (autopilot): the pad's "+pad_press.combo().name+" engages, also at a standstill; the game's cruise control button while moving"
                                                     :"Standby: the game's cruise control button engages";
            std::cout<<standby_line<<std::endl;
            if(pilot_mode && !pad.available()) std::cout<<"XInput is unavailable: only the game's cruise control button engages (while moving)"<<std::endl;
            bool wait_off=!(cruise_speed(live)<=0),reengage=false;
            std::optional<Clock::time_point> resume_until; // after a pause: engage again by itself until then
            auto next_off=Clock::now(),next_route=Clock::now();
            bool pad_said=false;
            // The session in autopilot mode or at the cruise speed, its end logged, the control released.
            const auto engage=[&](double speed)->End {
                taken=0;std::tie(lane,lane_side)=find_lane(live);
                // The autopilot drives: the yard session drops what it waited for, the arrival is new.
                if(pilot_mode) {yard_arrived=false;if(yard_session) yard_session->to_idle("the autopilot drives");}
                End end=End::Released;
                try {end=session(pilot_mode?NAN:speed);log_end(nullptr);}
                catch(const std::exception& error) {
                    std::cerr<<error.what()<<std::endl;log_end(error.what());
                    if(pilot_mode) {last_attempt.result="failed";last_attempt.why=error.what();}
                }
                release();taken=0;
                if(pilot_mode && end_reason=="destination_arrived") {
                    yard_arrived=true;yard_arrived_company=job_target?job_target->target_company_id:std::string();
                    if(yard_on.load() && yard_session) std::cout<<"Yard: arrived; the park waits for the spot's choice: the start button drives over the company's marker"
                                                                 " (when the yard file has one), then Enter and a difficulty"<<std::endl;
                }
                return end;
            };
            // The yard mode's epoch (yard_drive), its end logged, the control released; a maneuver or session left
            // running is cancelled with the end's reason (not after a pause: the standby engages it again within 3 s;
            // not at the hand-over: the autopilot starts at once, End::YardReady).
            bool yard_resume=false;   // the last pause ended the yard mode's epoch
            const auto engage_yard=[&](bool start)->End {
                taken=0;
                End end=End::Released;
                try {end=yard_drive(start);log_end(nullptr);}
                catch(const std::exception& error) {
                    std::cerr<<error.what()<<std::endl;log_end(error.what());
                    last_attempt.result="failed";last_attempt.why=error.what();
                }
                release();taken=0;
                yard_resume=end==End::Paused;
                if(end!=End::Paused && end!=End::YardReady)
                    yard_stop(end_reason=="driver_takeover"?std::string("the driver took over"):end_reason=="driver_brake"?std::string("the driver's brake"):
                              "the yard mode ended ("+end_reason+(end_detail.empty()?"":": "+end_detail)+")");
                return end;
            };
            // The yard mode, then (exit done on a lane) the autopilot at once.
            const auto run_yard=[&](bool start)->End {
                End end=engage_yard(start);
                if(end==End::YardReady) {
                    destination=autopilot::route_present(route_path);next_route=Clock::now()+2s;
                    std::cout<<"Autopilot engaging (the yard exit done): "<<(destination && *destination?"GPS destination set":"no GPS destination, lane following")
                             <<", target "<<offset_text(*configuration.load())<<std::endl;
                    attempted("yard exit done","engaged");
                    end=engage(NAN);
                }
                return end;
            };
            Clock::time_point next_yard_tick{},next_yard_off{};
            while(!stopped() && rclcpp::ok()) {
                rclcpp::spin_some(node);
                // Autopilot: the pad (its presses; its connection said when it changes) and the game's destination.
                bool pad_pressed=false;
                if(pilot_mode) {
                    const bool was=pad_state.connected;
                    pad_state=pad.read(Clock::now());
                    pad_pressed=pad_press.update(pad_state);
                    if(!pad_said || was!=pad_state.connected) {
                        pad_said=true;
                        std::cout<<(pad_state.connected?"Pad connected (XInput slot "+std::to_string(pad_state.slot)+")":std::string("No pad connected (XInput)"))<<std::endl;
                    }
                    if(Clock::now()>=next_route) {
                        next_route=Clock::now()+2s;
                        const auto now_destination=autopilot::route_present(route_path);
                        if(now_destination!=destination) {
                            std::cout<<(now_destination && *now_destination?"GPS destination set: the autopilot drives the route and stops there"
                                        :"No GPS destination: the autopilot follows the lane (the main road or the least turn at junctions)")<<std::endl;
                            destination=now_destination;
                        }
                    }
                }
                if(Clock::now()>=next_off) {next_off=Clock::now()+500ms;publish_off();}
                // The yard mode in the standby (10 Hz): the library, the truck's place, the route, the session (its
                // status); a park the session starts by itself (yard_auto_start_parking) engages the yard mode.
                std::optional<planning::YardSessionOutput> yard_out;
                if(pilot_mode) {
                    const auto now=Clock::now();
                    if(!yard_root.empty()) load_yards();
                    if(yard_arrived && (!job_target || !job_target->job || job_target->target_company_id!=yard_arrived_company)) {
                        yard_arrived=false;std::cout<<"Yard: the arrival no longer holds (the job changed or ended)"<<std::endl;
                    }
                    if(now>=next_yard_tick) {
                        next_yard_tick=now+100ms;
                        if(yard_session && yard_on.load()) {yard_place(live,now,false);yard_route_read(now);yard_out=yard_step(live,now,false,false,{});}
                        else if(now>=next_yard_off) {
                            next_yard_off=now+1s;
                            publish_yard_status({{"v",1},{"task","none"},{"state",!yard_on.load()?"off":"no_library"},
                                                 {"reason",!yard_on.load()?"the yard mode is off":yard_root.empty()?"no yard_library given":yard_choice.warning}});
                        }
                    }
                }
                if(yard_out && yard_out->plan) {
                    std::cout<<"Yard: the "<<planning::to_string(yard_out->task)<<" starts by itself (yard_auto_start_parking)"<<std::endl;
                    last_attempt={"yard auto start","yard","the session planned"};last_attempt_time=Clock::now();
                    const auto end=run_yard(false);
                    if(end==End::Stopped) break;
                    if(end==End::Paused) {resume_until=Clock::now()+3s;continue;}
                    reengage=end==End::Reengage;wait_off=!reengage;
                    std::cout<<(reengage?"Re-engaging":standby_line)<<std::endl;
                    continue;
                }
                // Lever changes between sessions are the driver's (nothing is pressed here).
                if(const auto lever=signal_lever(live,Clock::now())) turn_signals.observe(signal_t(Clock::now()),*lever);
                // Activate requests between sessions are seen, never pressed later.
                activate_presses.update(live.activate_requests,false);
                if(resume_until) {
                    const auto now=Clock::now();
                    const bool running=live.vehicle && live.drive && now-live.vehicle_time<=200ms && now-live.drive_time<=200ms && !live.vehicle->paused && live.drive->available;
                    if(now>resume_until) {
                        resume_until.reset();
                        if(yard_resume) {yard_resume=false;yard_stop("the game paused over 3 s");}
                        std::cout<<"The pause lasted over 3 s; "<<standby_line<<std::endl;continue;
                    }
                    if(!running || driver_input()) {std::this_thread::sleep_for(20ms);continue;}
                    resume_until.reset();
                    if(yard_resume) {std::cout<<"The game runs again: the yard mode again"<<std::endl;attempted("resume after a pause","yard");}
                    else if(pilot_mode) {std::cout<<"The game runs again: autopilot again"<<std::endl;attempted("resume after a pause","engaged");}
                    else std::cout<<"The game runs again: engaging at "<<resume_speed*3.6<<" km/h"<<std::endl;
                    const auto end=yard_resume?run_yard(false):engage(resume_speed);
                    if(end==End::Stopped) break;
                    if(end==End::Paused) {resume_until=Clock::now()+3s;continue;}
                    reengage=end==End::Reengage;wait_off=!reengage;
                    std::cout<<(reengage?"Re-engaging":standby_line)<<std::endl;
                    continue;
                }
                std::string trigger;
                if(pad_pressed) trigger="pad "+pad_press.combo().name;
                else if(!reengage) {
                    const auto cruise=cruise_speed(live);
                    if(cruise<=0) wait_off=false;
                    if(wait_off || !(cruise>0)) {std::this_thread::sleep_for(20ms);continue;}
                    trigger="cruise control button";
                } else trigger="re-engage";
                reengage=false;
                if(pad_pressed) {
                    // The pad: arm once the combination is let go and the driver's pedals and stick are free (the
                    // loader refuses to arm an axis in use); LB+RT may have set the game's cruise meanwhile (moving).
                    std::cout<<"Pad "<<pad_press.combo().name<<": autopilot requested at "<<std::lround(live.vehicle->speed_mps*3.6)<<" km/h"<<std::endl;
                    const auto give_up=Clock::now()+10s;
                    while(!stopped() && Clock::now()<give_up && (pad_press.held() || driver_input())) {
                        rclcpp::spin_some(node);pad_state=pad.read(Clock::now());pad_press.update(pad_state);std::this_thread::sleep_for(20ms);
                    }
                    if(stopped()) break;
                    if(pad_press.held()) {attempted(trigger,"refused","the pad combination was held for 10 s");continue;}
                    if(driver_input()) {attempted(trigger,"refused","the driver's pedals or stick were in use for 10 s");continue;}
                } else {
                    // Pressing LB+RT pulls the throttle, and the loader refuses to arm a used
                    // axis: the game's cruise control keeps the speed until the driver lets go.
                    const auto give_up=Clock::now()+10s;
                    while(!stopped() && Clock::now()<give_up && cruise_speed(live)>0 && driver_input()) {rclcpp::spin_some(node);std::this_thread::sleep_for(20ms);}
                    if(stopped()) break;
                    if(!(cruise_speed(live)>0)) continue;
                    if(driver_input()) {
                        std::cout<<"Driver input did not stop within 10 s; press the cruise control button again"<<std::endl;wait_off=true;
                        if(pilot_mode) attempted(trigger,"refused","the driver's pedals or stick were in use for 10 s");
                        continue;
                    }
                }
                if(live.vehicle->paused || !live.drive->available) {
                    wait_off=true;
                    if(pilot_mode) attempted(trigger,"refused",live.vehicle->paused?"the game is paused":"game input is unavailable");
                    continue;
                }
                // The yard mode (planning/yard_drive.hpp's yard_button): off a lane in a known yard the start button
                // couples, leaves the yard, or parks at the chosen spot; refused while the session waits for the player.
                if(pilot_mode && pad_pressed && yard_session && yard_on.load()) {
                    const auto now=Clock::now();
                    yard_place(live,now,true);yard_route_read(now);
                    const auto o=yard_step(live,now,false,false,{});
                    const auto d=planning::yard_button({true,yard_loaded,false,yard_on_lane,yard_in_yard,o.task,o.state,o.reason,o.marker_drive});
                    if(d.action==planning::YardButton::Start || o.plan) {
                        std::cout<<"Yard: "<<planning::to_string(o.task)<<" by the pad "<<pad_press.combo().name<<" ("<<(o.plan?std::string("the session planned"):d.why)<<")"<<std::endl;
                        last_attempt={trigger,"yard",d.why};last_attempt_time=Clock::now();
                        const auto end=run_yard(!o.plan);
                        if(end==End::Stopped) break;
                        if(end==End::Paused) {resume_until=Clock::now()+3s;continue;}
                        reengage=end==End::Reengage;wait_off=!reengage;
                        std::cout<<(reengage?"Re-engaging":standby_line)<<std::endl;
                        continue;
                    }
                    if(d.action==planning::YardButton::Refuse) {attempted(trigger,"refused","yard: "+d.why);continue;}
                    if(yard_in_yard && !yard_on_lane) std::cout<<"Yard: nothing to start ("<<d.why<<"); the autopilot instead"<<std::endl;
                }
                if(pilot_mode) {
                    destination=autopilot::route_present(route_path);next_route=Clock::now()+2s;
                    std::cout<<"Autopilot engaging ("<<trigger<<"): "<<(destination && *destination?"GPS destination set":"no GPS destination, lane following")
                             <<", target "<<offset_text(*configuration.load())<<std::endl;
                    attempted(trigger,"engaged");
                }
                const auto end=engage(cruise_speed(live));
                if(end==End::Stopped) break;
                if(end==End::Paused) {resume_until=Clock::now()+3s;continue;}
                reengage=end==End::Reengage;wait_off=!reengage;
                std::cout<<(reengage?"Re-engaging":standby_line)<<std::endl;
            }
        }
    } catch(const std::exception& error) {std::cerr<<error.what()<<std::endl;result=1;}
    release();
    rclcpp::shutdown();return result;
}
