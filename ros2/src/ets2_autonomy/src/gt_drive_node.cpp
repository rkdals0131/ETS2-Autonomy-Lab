#include "drive_speed/session.hpp"
#include "drive_speed/yard.hpp"
#include "control/node_spin.hpp"
#include <rclcpp/rclcpp.hpp>
#include <ets2_msgs/msg/drive_command.hpp>
#include <ets2_msgs/msg/drive_state.hpp>
#include <ets2_msgs/msg/vehicle_state.hpp>
#include <ets2_msgs/msg/semaphore_state.hpp>
#include <ets2_msgs/msg/traffic_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include "control/parameters.hpp"
#include "control/kinematic_axles.hpp"
#include "control/acc_mass_prior.hpp"
#include "control/lcc_mpc.hpp"
#include "control/drive_debug.hpp"
#include "planning/junction_intent.hpp"
#include "control/autopilot.hpp"
#include "control/pad_trigger.hpp"
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <ets2_msgs/msg/job_info.hpp>
#include <ets2_msgs/msg/job_target.hpp>
#include <ets2_msgs/msg/trailer_state.hpp>
#include <ets2_msgs/msg/trajectory.hpp>
#include <ets2_msgs/msg/vehicle_configuration.hpp>
#include "control/rig_configuration.hpp"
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
using namespace drive_speed;

namespace {

// The node: its parameters and subscriptions, the standby (cruise and autopilot mode) and the start.
struct GtDrive final : DriveSession, YardMode {
    int run();
};

int GtDrive::run() {
    node=std::make_shared<rclcpp::Node>("ets2_drive_speed");
    initial=declare_driving_parameters(*node);
    // Every session end, with the reason and the last 10 s of the loop (disengage_log.hpp);
    // empty: drive.log's summary line only.
    events=DisengageLog(node->declare_parameter<std::string>("event_log",""));
    configuration=std::make_shared<const DrivingParameters>(initial);
    // The lane file's speed limits ahead (control/speed_limit_preview.hpp, C4):
    // limit_preview (default false; the launcher's stop switch turns it on) lowers the speed target
    // so that the truck is at a lower limit ahead when the game changes to it, at
    // limit_preview_deceleration_mps2 (0.45, under the ACC's 0.5 m/s^2 set-speed ramp, as the curve
    // speed). Both can be set while running (ros2 param set /ets2_drive_speed limit_preview true).
    preview_on=node->declare_parameter("limit_preview",false);
    preview_deceleration=node->declare_parameter("limit_preview_deceleration_mps2",LimitPreviewSettings{}.deceleration_mps2);
    if(!std::isfinite(preview_deceleration.load()) || !(preview_deceleration.load()>0)) {
        std::cerr<<"limit_preview_deceleration_mps2 must be finite and positive"<<std::endl;rclcpp::shutdown();return 1;
    }
    // Junctions (control/junction_turn.hpp), with ACC and LCC on the lane:
    // junction_speed_cap (default false; the launcher's traffic rules switch turns it on) caps the speed
    // in a junction's span at max(8 km/h, sqrt(1.0 m/s^2 R)) on the path driven (control/junction_speed.hpp)
    // and slows for it before at the driving style's curve deceleration; junction_paths (default false; the launcher's
    // wide turn trial checkbox) lets a turn use the junction's lanes beside its own (control/turn_space.hpp).
    // Both can be set while running (ros2 param set /ets2_drive_speed junction_paths true).
    junction_cap_on=node->declare_parameter("junction_speed_cap",false);
    junction_paths_on=node->declare_parameter("junction_paths",false);
    // turn_conflicts (default false; the launcher's turn conflicts checkbox; can be set while running).
    // In a junction turn the truck's occupancy on the path followed is checked against the
    // traffic's predictions: it waits at a wait line before it leaves its lane (merged with the planner's
    // stop line, the nearer), slows (cap conflict), or creeps at CrawlSpeed to show its intent to a vehicle
    // standing for it. Without it a turn stays within its lane's outer edge.
    turn_conflicts_on=node->declare_parameter("turn_conflicts",false);
    // make_room (default true; can be set while running): the autopilot reverses along the path it drove when
    // a vehicle waits in front of it at a turn (control/make_room.hpp).
    make_room_on=node->declare_parameter("make_room",true);
    // zone_detour (default false): in a low-speed zone the autopilot holds before an obstacle the rig following the
    // lane would touch and drives round it on a zone plan (planning/zone_detour_runner.hpp); zone_detour_everywhere
    // takes every place for such a zone (planning/low_speed_zone.hpp).
    zone_detour_on=node->declare_parameter("zone_detour",false);
    zone_everywhere=node->declare_parameter("zone_detour_everywhere",false);
    zone_clock_start=Clock::now();
    drive_io::Subscription zone_grids;
    // turn_predictor ("velocity", "line" or "intent"; default junction_turn's, velocity; can be set while
    // running): the turn conflicts' prediction of the traffic, straight on at each vehicle's velocity, along
    // the scene's lanes, or along the scene's lanes the game's plan for the vehicle runs on (the traffic's E4 arrays,
    // prediction/predict.hpp's intent: line where it names none). Another value at the start: a warning, and the default.
    const std::string turn_predictor_default=junction_turn::Settings{}.predict.predictor;
    turn_predictor=std::max(0,predictor_index(turn_predictor_default));
    {
        const auto given=node->declare_parameter<std::string>("turn_predictor",turn_predictor_default);
        if(const int i=predictor_index(given);i>=0) turn_predictor=i;
        else std::cerr<<"turn_predictor "<<given<<" is not velocity, line or intent: "<<turn_predictor_default<<std::endl;
    }
    // The yard mode (planning/yard_drive.hpp, yard_session.hpp, control/maneuver.hpp), autopilot mode
    // only: off a lane in a known yard the start button couples the job's trailer and leaves the yard onto a lane
    // (then the autopilot drives on), and after the arrival and the player's choice it parks and drops the trailer.
    // yard (default false; the launcher's yard switch turns it on; can be set while running); yard_library: the C8
    // root (bridge/recordings/yards), of which the folder of yard_game_version (the game's exe version, from the
    // launcher) is read, else the newest with a warning; yard_auto_start_parking (false: the park waits for the
    // start button after the choice); yard_exit_lane_wait_s (10 s): after the exit, how long LCC's lane may take
    // to appear (the provider's follow file is written again from the new position); yard_press_enter_at_marker
    // (false): after the drive over the company's marker, press activate (Enter) once when the HUD's
    // activation reads 14 and the truck stands (else the player presses it); yard_handover (true): after the
    // autopilot's destination_arrived in or at a known yard the session's ready task (couple, park after the
    // choice, free park) starts without the start button while the truck stands (planning/yard_drive.hpp).
    yard_on=node->declare_parameter("yard",false);
    yard_handover_on=node->declare_parameter("yard_handover",true);
    yard_root=node->declare_parameter<std::string>("yard_library","");
    yard_game=node->declare_parameter<std::string>("yard_game_version","");
    yard_auto_park=node->declare_parameter("yard_auto_start_parking",false);
    yard_lane_wait=node->declare_parameter("yard_exit_lane_wait_s",10.0);
    yard_press_enter=node->declare_parameter("yard_press_enter_at_marker",false);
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
    cruise_engage=initial.engage=="cruise";
    // Autopilot mode (control/autopilot.hpp): resident like cruise mode; the pad's engage_buttons
    // (control/pad_trigger.hpp, XInput) engage and disengage, also at a standstill, the game's cruise
    // control button too while moving. resident: cruise or autopilot mode.
    pilot_mode=initial.engage=="autopilot";resident=cruise_engage || pilot_mode;
    // The lane files (lane_source.hpp: parsed once per version).
    lane_source.emplace(initial.path_file);
    if(!resident && !initial.path_file.empty()) try {road.lane=lane_source->load(0);} catch(const std::exception& e) {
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
    pad_press=PadPress(pad_combo?*pad_combo:PadCombo{});
    route_path=autopilot::route_file(initial.path_file);
    owner=controller_owner("speed");
    // The zone detour's local map and the yard mode's obstacle cells from the occupancy node's near grid
    // (world-aligned, the map's own cells; the node builds it only while it has a subscriber: this one, with the
    // zone detour or the autopilot's yard library); the maps keep what lies around the truck's latest GT pose.
    const bool yard_grid_on=pilot_mode && !yard_root.empty();
    if(zone_detour_on || yard_grid_on) zone_grids=drive_io::subscribe<nav_msgs::msg::OccupancyGrid>(*node,"/ets2/perception/occupancy_near",rclcpp::QoS(1),
        [&,yard_grid_on](nav_msgs::msg::OccupancyGrid::SharedPtr m) {
            const auto& o=m->info.origin.position;const double half=m->info.resolution/2;
            const auto f=perception::grid_frame(*m,live.pose_received?live.ego_x:o.x+m->info.width*half,live.pose_received?live.ego_y:o.y+m->info.height*half);
            if(zone_detour_on) zone_runner.on_grid(f,zone_clock());
            if(yard_grid_on) yard_grid(f,Clock::now());
        });
    auto ds=drive_io::subscribe<ets2_msgs::msg::DriveState>(*node,"/ets2/drive/state",rclcpp::QoS(1),
        [&](ets2_msgs::msg::DriveState::SharedPtr value){live.drive=std::move(value);live.drive_time=Clock::now();});
    auto vs=drive_io::subscribe<ets2_msgs::msg::VehicleState>(*node,"/ets2/vehicle/state",rclcpp::QoS(1),
        [&](ets2_msgs::msg::VehicleState::SharedPtr value){live.vehicle=std::move(value);live.vehicle_time=Clock::now();});
    // The MPC's allocator uses the engine gear (throttle map, shift freeze).
    auto as=drive_io::subscribe<ets2_msgs::msg::ActuationState>(*node,"/ets2/vehicle/actuation",rclcpp::QoS(1),
        [&](ets2_msgs::msg::ActuationState::SharedPtr value){live.actuation=std::move(value);live.actuation_time=Clock::now();});
    // The game's cruise control speed (0 when off) is the engage button in cruise mode; the
    // retarder step applied feeds the ACC's mass estimator.
    auto pts=drive_io::subscribe<ets2_msgs::msg::PowertrainState>(*node,"/ets2/vehicle/powertrain",rclcpp::QoS(1),
        [&](ets2_msgs::msg::PowertrainState::SharedPtr value){live.powertrain=std::move(value);live.powertrain_time=Clock::now();});
    // The turn signal the planner wants (-1 left, 0 off, 1 right; -2/2 a junction's turn signal, which
    // starts no lane change: turn_signal.hpp), current for 1 s.
    auto wss=drive_io::subscribe<std_msgs::msg::Int8>(*node,"/ets2/planning/turn_signal",rclcpp::QoS(1),[&](std_msgs::msg::Int8::SharedPtr value) {
        live.wanted_signal=std::clamp(int(value->data),-2,2);live.wanted_signal_time=Clock::now();
    });
    auto pcs=drive_io::subscribe<std_msgs::msg::Float64>(*node,"/ets2/planning/speed_cap",rclcpp::QoS(1),[&](std_msgs::msg::Float64::SharedPtr value) {
        road.planner_cap.receive(clock_s(),value->data);
    });
    // The planner's activate presses asked so far (a manual toll booth; activate_press.hpp).
    auto acs=drive_io::subscribe<std_msgs::msg::UInt32>(*node,"/ets2/planning/activate",rclcpp::QoS(1),[&](std_msgs::msg::UInt32::SharedPtr value) {
        live.activate_requests=value->data;
    });
    lateral_mpc=initial.lateral=="mpc";
    // GT subscriptions (frame_inputs.hpp): ego pose (base_link, the drive axle), the truck's
    // geometry and wheel contact (the rear point and wheelbase follow the grounded axles,
    // kinematic_axles.hpp, so a lowered lift axle moves them), trailer and traffic.
    using Actor=TrafficObject;
    drive_io::Subscription ps;
    drive_io::Subscription config;
    drive_io::Subscription ws;
    drive_io::Subscription ts;
    // Connected trailer (relay: SDK placement, only while connected) for the MPC's hitch angle.
    drive_io::Subscription trs;
    // The SDK job's cargo (latched) for the ACC's mass prior.
    drive_io::Subscription cargo_sub,signals_sub;
    // An invalid GT message ends a session (the exception leaves its spin). Outside a session (the
    // resident standby, discovery) it is dropped and reported at most every 5 s: one bad message
    // must not end the process.
    int gt_dropped=0;Clock::time_point gt_reported{};
    const auto invalid_gt=[&](const std::string& what) {
        if(in_session) throw std::runtime_error(what);
        ++gt_dropped;
        if(const auto now=Clock::now();now-gt_reported>=5s) {std::cerr<<"Dropped outside a session: "<<what<<" ("<<gt_dropped<<" since the last report)"<<std::endl;gt_reported=now;gt_dropped=0;}
    };
    // GT pose, geometry and traffic: for the lane, and in cruise and autopilot mode for leads without one.
    ground_truth=road.lane || resident;
    if(ground_truth) {
        ps=drive_io::subscribe<geometry_msgs::msg::PoseStamped>(*node,"/ets2/ground_truth/ego/pose",rclcpp::QoS(1),[&](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
            const auto& p=msg->pose.position;const auto& q=msg->pose.orientation;
            if(msg->header.frame_id!="world" || !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w))
                return invalid_gt("Invalid GT ego pose");
            live.ego_x=p.x;live.ego_y=p.y;live.ego_z=p.z;live.ego_yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));live.pose_received=true;live.pose_time=Clock::now();live.pose_stamp=msg->header.stamp;
        });
        // The relay's latched configuration. A copy that does not parse (2026-10-21 20:16: one
        // arrived as Foxglove connected and ended the session) is dropped: the geometry already
        // known stays, and without one the session waits for a good copy.
        config=drive_io::subscribe<std_msgs::msg::String>(*node,"/ets2/sensors/config",rclcpp::QoS(1).transient_local(),[&](std_msgs::msg::String::SharedPtr msg) {
            try {
                const auto data=nlohmann::json::parse(msg->data);
                geometry.truck=control::truck_geometry(data);
                powertrain=acc_powertrain(data);
                auto axles=geometry.truck.axles;
                std::cout<<"Truck "<<data.at("vehicle").value("truck_id","")<<": "<<control::axle_count(axles.wheels)<<" axles, "
                         <<(control::reference_tractor(axles.wheels)?"the measured rig model":"rig model from its axles")<<", powertrain "
                         <<(powertrain?std::to_string(powertrain->gears)+" gears, retarder "+std::to_string(powertrain->retarder_steps):std::string("unknown: the reference truck's"))<<std::endl;
                live.front_axle=axles.front_axle;live.axle_wheels=std::move(axles.wheels);
                live.liftable=std::any_of(live.axle_wheels.begin(),live.axle_wheels.end(),[](const auto& w){return w.second.liftable;});
            } catch(const std::exception& e) {
                std::cerr<<"Ignored /ets2/sensors/config ("<<e.what()<<"; "<<msg->data.size()<<" bytes, starts '"<<msg->data.substr(0,40)<<"'); "
                    <<(live.front_axle>0?"keeping the known geometry":"waiting for a valid one")<<std::endl;
            }
        });
        trs=drive_io::subscribe<geometry_msgs::msg::PoseStamped>(*node,"/ets2/ground_truth/trailer/pose",rclcpp::QoS(1),[&](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
            const auto& q=msg->pose.orientation;
            if(msg->header.frame_id!="world" || !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w)) return invalid_gt("Invalid GT trailer pose");
            live.trailer_yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));live.trailer_time=Clock::now();
        });
        cargo_sub=drive_io::subscribe<ets2_msgs::msg::JobInfo>(*node,"/ets2/game/job",rclcpp::QoS(1).transient_local(),[&](ets2_msgs::msg::JobInfo::SharedPtr m) {
            acc_cargo=AccCargo{m->active,m->cargo_loaded,m->cargo_mass_kg,m->cargo_unit_mass_kg};
            const auto with_trailer=mass_prior(0);
            std::cout<<"Job "<<(m->active?m->cargo_id:"none")<<", cargo "<<m->cargo_mass_kg<<" kg: ACC mass prior with a trailer "<<with_trailer.kg/1000<<" t (1-sigma "<<with_trailer.sigma_kg/1000<<" t)"<<std::endl;
        });
        ws=drive_io::subscribe<ets2_msgs::msg::WheelState>(*node,"/ets2/wheels/state",rclcpp::QoS(1),[&](ets2_msgs::msg::WheelState::SharedPtr msg) {
            if(msg->index.size()!=msg->on_ground.size()) return invalid_gt("Misaligned wheel state arrays");
            for(size_t i=0;i<msg->index.size();++i) live.grounded[msg->index[i]]=msg->on_ground[i];
            if(msg->lift.size()==msg->index.size()) for(size_t i=0;i<msg->index.size();++i) live.lift[msg->index[i]]=msg->lift[i];
            live.wheels_received=true;
            geometry.grounded=live.grounded;geometry.lift=live.lift;
        });
        signals_sub=drive_io::subscribe<ets2_msgs::msg::SemaphoreState>(*node,"/ets2/ground_truth/semaphores",rclcpp::QoS(1),[&](ets2_msgs::msg::SemaphoreState::SharedPtr msg) {
            if(auto entries=planning::semaphores_from_message(*msg)) {live.signals=std::move(*entries);live.signals_time=Clock::now();}
        });
        ts=drive_io::subscribe<ets2_msgs::msg::TrafficState>(*node,"/ets2/ground_truth/traffic",rclcpp::QoS(1),[&](ets2_msgs::msg::TrafficState::SharedPtr msg) {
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
            live.actors=std::move(fresh);live.traffic_received=true;live.traffic_time=Clock::now();live.traffic_stamp=msg->header.stamp;
            // The intent predictor's plans (only with it chosen: none otherwise).
            if(turn_predictor.load()==2) {
                if(auto intents=planning::intents_from_message(*msg)) ai_planned=std::make_shared<const prediction::PlannedPaths>(prediction::planned_paths(*intents));
                else ai_planned.reset();
            } else ai_planned.reset();
            if(pilot_mode) {
                yard_traffic.clear();
                for(size_t i=0;i<n;++i) yard_traffic.push_back({msg->id[i],msg->x[i],msg->y[i],msg->yaw[i],msg->length_m[i],msg->width_m[i],msg->speed_mps[i],
                                                                i<msg->kind.size()?msg->kind[i]:std::string()});
            }
        });
    }
    frame_pacing=FramePacing{LccMpc::step,17ms,5ms,2ms};
    drive_io::Subscription job_sub;
    drive_io::Subscription game_events_sub;
    drive_io::Subscription trailers_sub;
    drive_io::Subscription vehicle_config_sub;
    drive_io::Subscription geometry_sub,boxes_sub,coupling_sub;
    // The truck and trailer the controllers use, for the launcher's window: a line when it changes.
    std::string vehicle_said;
    rclcpp::TimerBase::SharedPtr vehicle_timer;
    if(ground_truth) {
        vehicle_timer=node->create_wall_timer(1s,[&] {
            if(geometry.truck.axles.wheels.empty()) return;
            const auto rig=geometry.model();
            nlohmann::json said{{"truck",geometry.truck.id},{"axles",control::axle_count(geometry.truck.axles.wheels)},
                {"wheelbase_m",std::round(rig.wheelbase_m*100)/100},{"powertrain",powertrain.has_value()},{"trailers",0}};
            if(const auto& c=geometry.configuration;c && !c->trailers.empty()) {
                said["trailers"]=c->trailers.size();
                said["trailer_length_m"]=std::round((rig.trailer_front_m+rig.trailer_rear_m)*10)/10;
                said["trailer_wheelbase_m"]=std::round(rig.trailer_wheelbase_m*10)/10;
                said["learnt"]=std::isfinite(geometry.learnt_wheelbase());
                said["boxes"]=geometry.boxes.trailers.size()==c->trailers.size();
            }
            said["mass_t"]=std::round(mass_prior(geometry.configuration && !geometry.configuration->trailers.empty()?0:1e9).kg/1000);
            if(auto text=said.dump();text!=vehicle_said) {vehicle_said=std::move(text);std::cout<<"Vehicle "<<vehicle_said<<std::endl;}
        });
        geometry_sub=drive_io::subscribe<ets2_msgs::msg::VehicleConfiguration>(*node,"/ets2/vehicle/configuration",rclcpp::QoS(1).transient_local(),
            [&](ets2_msgs::msg::VehicleConfiguration::SharedPtr m) {geometry.set_configuration(std::move(m));});
        boxes_sub=drive_io::subscribe<std_msgs::msg::String>(*node,"/ets2/vehicle/boxes",rclcpp::QoS(1).transient_local(),[&](std_msgs::msg::String::SharedPtr m) {
            try {geometry.boxes=control::vehicle_boxes(nlohmann::json::parse(m->data));}
            catch(const nlohmann::json::exception& e) {std::cerr<<"Ignored /ets2/vehicle/boxes: "<<e.what()<<std::endl;}
        });
        coupling_sub=drive_io::subscribe<ets2_msgs::msg::TrailerState>(*node,"/ets2/vehicle/trailers",rclcpp::QoS(1),[&](ets2_msgs::msg::TrailerState::SharedPtr m) {
            if(!live.vehicle || !live.pose_received) return;
            const double before=geometry.learnt_wheelbase();
            geometry.follow(*m,live.vehicle->speed_mps,live.ego_yaw);
            following_hitches=control::connected_trailers(*m,live.ego_yaw).following_hitches;
            if(const double now=geometry.learnt_wheelbase();std::isfinite(now) && now!=before) std::cout<<"Trailer wheelbase from its motion: "<<now<<" m"<<std::endl;
        });
    }
    if(pilot_mode) {
        job_sub=drive_io::subscribe<ets2_msgs::msg::JobTarget>(*node,"/ets2/game/job_target",rclcpp::QoS(1).transient_local(),
            [&](ets2_msgs::msg::JobTarget::SharedPtr m) {job_target=std::move(m);});
        game_events_sub=drive_io::subscribe<std_msgs::msg::String>(*node,"/ets2/game/events",rclcpp::QoS(50),[&](std_msgs::msg::String::SharedPtr m) {
            yard_events.push_back(planning::parse_game_event(m->data));
            if(yard_events.size()>200) yard_events.erase(yard_events.begin());
        });
        trailers_sub=drive_io::subscribe<ets2_msgs::msg::TrailerState>(*node,"/ets2/vehicle/trailers",rclcpp::QoS(1),
            [&](ets2_msgs::msg::TrailerState::SharedPtr m) {trailer_states=std::move(m);trailer_states_time=Clock::now();});
        vehicle_config_sub=drive_io::subscribe<ets2_msgs::msg::VehicleConfiguration>(*node,"/ets2/vehicle/configuration",rclcpp::QoS(1).transient_local(),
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
                yard_vehicle_config=std::move(m);
            });
        yard_path_pub=drive_io::advertise<ets2_msgs::msg::Trajectory>(*node,"/ets2/planning/yard_path",rclcpp::QoS(1).reliable().transient_local());
        yard_status_pub=drive_io::advertise<std_msgs::msg::String>(*node,"/ets2/planning/yard_status",rclcpp::QoS(1).reliable().transient_local());
    }
    publisher=drive_io::advertise<ets2_msgs::msg::DriveCommand>(*node,"/ets2/drive/command",rclcpp::QoS(1).best_effort());
    service=drive_io::control_client(*node,"/ets2/drive/control");
    plan_path=drive_io::advertise<nav_msgs::msg::Path>(*node,"/ets2/drive/plan",rclcpp::QoS(1).best_effort());
    mpc_plan=drive_io::advertise<nav_msgs::msg::Path>(*node,"/ets2/drive/mpc_plan",rclcpp::QoS(1).best_effort());
    const auto plan_clear=[&]() {
        nav_msgs::msg::Path path;path.header.frame_id="world";path.header.stamp=live.pose_stamp;plan_path->publish(path);mpc_plan->publish(path);
    };
    // Controller internals for recordings (50 Hz while armed) and the lane in use (1 Hz).
    assist_state=drive_io::advertise<ets2_msgs::msg::AssistState>(*node,"/ets2/drive/assist",rclcpp::QoS(10));
    junction_wait=drive_io::advertise<ets2_msgs::msg::StopPoint>(*node,"/ets2/drive/junction_wait",rclcpp::QoS(1));
    lane_path=drive_io::advertise<nav_msgs::msg::Path>(*node,"/ets2/drive/lane",rclcpp::QoS(1));
    // Why it did what it did, for recordings (control/drive_debug.hpp): one JSON object every
    // 50 ms in a session (the speed caps and the winner, the steering, the lane against the provider's
    // files, the lane change, the stop point, the frame's time), every 0.5 s in the standby and once at
    // each session end. On by default (debug:=false: none).
    debug_on=node->declare_parameter("debug",true);
    // neural_drive (default false; the launcher's choice of the neural policy): the planner's neural policy answers (its neural:=drive)
    // steer and accelerate in place of LCC and the ACC while they are fresh (neural_max_age_s), else the ACC and LCC
    // drive (control/neural_drive.hpp's gate, every change of the reason in the log). While the neural policy drives its planned path is
    // LCC's lane reference (the lane and a lane change's target stay LCC's, for the moment the neural policy hands back), make_room
    // decides no reverse, and a zone detour or make_room maneuver that drives hands the neural policy back (make_room, zone_detour).
    neural_drive=node->declare_parameter("neural_drive",false);
    neural_settings.max_age_s=node->declare_parameter("neural_max_age_s",neural_settings.max_age_s);
    if(!std::isfinite(neural_settings.max_age_s) || neural_settings.max_age_s<=0) throw std::runtime_error("neural_max_age_s must be finite and positive");
    auto neural_sub=neural_drive?drive_io::subscribe<std_msgs::msg::String>(*node,"/ets2/planning/neural",rclcpp::QoS(10),[&](std_msgs::msg::String::SharedPtr m) {
        try {neural_state.receive(nlohmann::json::parse(m->data));} catch(const std::exception& e) {neural_state.answer.reset();neural_state.invalid=true;neural_state.invalid_why=std::string("unreadable: ")+e.what();}
    }):nullptr;
    if(neural_drive) std::cout<<"Neural policy drive: the planner's answers on /ets2/planning/neural steer and accelerate while at most "<<neural_settings.max_age_s<<" s old"
                             <<" (LCC keeps the lane on the neural policy's path; no make_room reverse while the neural policy drives; a maneuver hands the neural policy back)"<<std::endl;
    debug_topic=drive_io::advertise<std_msgs::msg::String>(*node,"/ets2/drive/debug",rclcpp::QoS(10));
    // The last session's end for the standby's record.
    std::string last_end_reason,last_end_detail;Clock::time_point last_end_time{};
    int result=0;
    signal_clock=Clock::now();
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
    auto sps=drive_io::subscribe<ets2_msgs::msg::StopPoint>(*node,"/ets2/planning/stop",rclcpp::QoS(1),[&](ets2_msgs::msg::StopPoint::SharedPtr m) {
        if(road.stop_points.receive({m->path_id,m->s,m->reason,m->prefab_uid,m->number,m->other_path_id,m->other_s},signal_t(Clock::now()))) {
            stop_reason_said=road.stop_points.active()?m->reason:0;
            if(!road.stop_points.active()) {std::cout<<"Stop point cancelled"<<std::endl;return;}
            std::cout<<"Stop point: s="<<m->s<<" on path "<<m->path_id;
            for(size_t i=0;i<m->other_path_id.size() && i<m->other_s.size();++i) std::cout<<(i?", ":" (also s=")<<m->other_s[i]<<" on path "<<m->other_path_id[i]<<(i+1==std::min(m->other_path_id.size(),m->other_s.size())?")":"");
            std::cout<<stop_reason(*m)<<std::endl;
        } else if(road.stop_points.active() && m->reason!=stop_reason_said) {
            stop_reason_said=m->reason;
            std::cout<<"Stop point: the same line, now"<<stop_reason(*m)<<std::endl;
        }
    });
    // A session that ended (or failed to arm): the event file and drive.log. At the end: the
    // relay's last drive state and the ages of the game state and GT; after the yard mode its rig model and
    // the wheels' lift states.
    const auto log_end=[&](const char* failure,bool yard=false) {
        nlohmann::json at_end;
        if(live.drive) at_end["drive"]={{"armed",live.drive->armed},{"reason",live.drive->reason},{"axes",live.drive->axes},{"throttle_manual",live.drive->throttle_manual},
                                   {"brake_manual",live.drive->brake_manual},{"steering_manual",live.drive->steering_manual},{"available",live.drive->available}};
        if(live.vehicle) at_end["paused"]=bool(live.vehicle->paused);
        const auto now=Clock::now();
        const auto age=[&](Clock::time_point t) {return std::round(std::chrono::duration<double,std::milli>(now-t).count());};
        at_end["drive_age_ms"]=age(live.drive_time);at_end["vehicle_age_ms"]=age(live.vehicle_time);
        at_end["pose_age_ms"]=age(live.pose_time);at_end["traffic_age_ms"]=age(live.traffic_time);
        if(yard) at_end["yard"]=yard_at_end(live);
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
    yard_settings.auto_start_parking=yard_auto_park;yard_settings.exit_lane_wait_s=yard_lane_wait;yard_settings.press_enter_at_marker=yard_press_enter;
    yard_clock=Clock::now();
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
        auxiliary=live.drive->auxiliary_brakes;
        std::cout<<"Longitudinal: MPC, retarder "<<(auxiliary?"owned":"folded into the brake (loader < 0.42)")<<std::endl;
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
                taken=0;std::tie(road.lane,road.lane_side)=find_lane(live);
                // An explicit provider loss is different from a pending map update.
                // Keep the driver's axes until a new road request with a valid lane.
                if(pilot_mode && neural_drive && !road.lane && is_no_lane_error(road.lane_problem) &&
                   neural_state.answer && (neural_state.answer->branch=="v3-hybrid" || neural_state.answer->branch=="v3-raw")) {
                    last_attempt.result="failed";last_attempt.why=road.lane_problem;
                    std::cout<<"V3: cannot engage on this road: "<<road.lane_problem<<std::endl;
                    return End::Released;
                }
                // The autopilot drives: the yard session drops what it waited for, the arrival is new.
                if(pilot_mode) {yard_arrived=false;yard_handover_pending=false;if(yard_session) yard_session->to_idle("the autopilot drives");}
                End end=End::Released;
                try {end=session(pilot_mode?NAN:speed);log_end(nullptr);}
                catch(const std::exception& error) {
                    std::cerr<<error.what()<<std::endl;log_end(error.what());
                    if(pilot_mode) {last_attempt.result="failed";last_attempt.why=error.what();}
                }
                release();taken=0;
                if(pilot_mode && end_reason=="destination_arrived") {
                    yard_arrived_prefab=road.lane?road.lane->service_entry:std::string{};
                    yard_arrived=true;yard_arrived_job=job_target && job_target->job;yard_arrived_company=job_target?job_target->target_company_id:std::string();
                    yard_handover_pending=yard_on.load() && yard_session && yard_handover_on;yard_handover_since=Clock::now();
                    if(yard_session) yard_place(live,Clock::now(),true);
                    if(yard_on.load() && yard_session) {
                        if(yard_arrived_job) std::cout<<"Yard: arrived; the park waits for the spot's choice: the start button drives over the company's marker"
                                                        " (when the yard file has one), then Enter and a difficulty"<<std::endl;
                        else std::cout<<"Yard: arrived without a job"<<(yard_in_yard?" in a known yard":", not in a known yard")<<std::endl;
                    }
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
                try {end=yard_drive(start);log_end(nullptr,true);}
                catch(const std::exception& error) {
                    std::cerr<<error.what()<<std::endl;log_end(error.what(),true);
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
                    if(yard_arrived) {
                        const bool job_now=job_target && job_target->job;
                        const char* gone=yard_arrived_job?(!job_now || job_target->target_company_id!=yard_arrived_company?"the job changed or ended":nullptr):
                                         job_now?"a job started":yard_loaded && !yard_in_yard?"the truck is out of the known yards":nullptr;
                        if(gone) {yard_arrived=false;std::cout<<"Yard: the arrival no longer holds ("<<gone<<")"<<std::endl;}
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
                // The hand-over at the route's end (planning/yard_drive.hpp yard_handover).
                if(pilot_mode && yard_handover_pending && (yard_out || Clock::now()-yard_handover_since>5s)) {
                    planning::YardHandoverInputs hi;
                    hi.pending=true;hi.enabled=yard_on.load() && yard_out.has_value();hi.handover=yard_handover_on;hi.library=yard_loaded;hi.in_yard=yard_in_yard;
                    hi.speed_mps=live.vehicle && std::isfinite(live.vehicle->speed_mps)?live.vehicle->speed_mps:NAN;
                    if(yard_out) {hi.task=yard_out->task;hi.state=yard_out->state;hi.reason=yard_out->reason;}
                    const auto h=planning::yard_handover(hi);
                    if(h.action==planning::YardHandover::Start) {
                        yard_handover_pending=false;
                        std::cout<<"Yard: hand-over at the route's end: the "<<planning::to_string(hi.task)<<" starts ("<<h.why<<", "
                                 <<std::lround(std::abs(hi.speed_mps)*36)/10.0<<" km/h)"<<std::endl;
                        last_attempt={"yard hand-over","yard",h.why};last_attempt_time=Clock::now();
                        const auto end=run_yard(true);
                        if(end==End::Stopped) break;
                        if(end==End::Paused) {resume_until=Clock::now()+3s;continue;}
                        reengage=end==End::Reengage;wait_off=!reengage;
                        std::cout<<(reengage?"Re-engaging":standby_line)<<std::endl;
                        continue;
                    }
                    if(h.action==planning::YardHandover::None || Clock::now()-yard_handover_since>5s) {
                        yard_handover_pending=false;
                        std::cout<<"Yard: no hand-over at the route's end ("<<(h.action==planning::YardHandover::Wait?"nothing ready within 5 s: ":"")<<h.why
                                 <<"); the start button starts the yard's task"<<std::endl;
                    }
                }
                // Lever changes between sessions are the driver's (nothing is pressed here).
                if(const auto lever=signal_lever(live,Clock::now())) road.turn_signals.observe(signal_t(Clock::now()),*lever);
                // Activate requests between sessions are seen, never pressed later.
                road.activate_presses.update(live.activate_requests,false);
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

}  // namespace

int main(int argc,char** argv) {
    rclcpp::init(argc,argv,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
    const TimerResolution timer_resolution;
    std::optional<StopSignal> stop;
    try {stop.emplace(argc,argv);} catch(const std::exception& e) {std::cerr<<e.what()<<std::endl;rclcpp::shutdown();return 1;}
    const auto drive=std::make_unique<GtDrive>();drive->stop=&*stop;
    return drive->run();
}
