#include "drive_speed/yard.hpp"
#include "control/standstill.hpp"
#include "control/drive_session.hpp"
#include "control/node_spin.hpp"
#include <rclcpp/rclcpp.hpp>
#include <ets2_msgs/msg/drive_command.hpp>
#include <ets2_msgs/msg/drive_state.hpp>
#include <ets2_msgs/msg/vehicle_state.hpp>
#include <std_msgs/msg/string.hpp>
#include "control/parameters.hpp"
#include "control/kinematic_axles.hpp"
#include "control/rig_configuration.hpp"
#include "control/lcc_state.hpp"
#include "control/stale_hold.hpp"
#include "control/autopilot.hpp"
#include "control/maneuver.hpp"
#include "planning/yard_drive.hpp"
#include <ets2_msgs/msg/job_target.hpp>
#include <ets2_msgs/msg/trailer_state.hpp>
#include <ets2_msgs/msg/trajectory.hpp>
#include <ets2_msgs/msg/assist_state.hpp>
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

namespace drive_speed {

double YardMode::yard_t(Clock::time_point now) const {return std::chrono::duration<double>(now-yard_clock).count();}

void YardMode::load_yards() {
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
}

bool YardMode::lane_settled(const FrameInputs& in) {
    if(in.front_axle<=0 || !in.vehicle) return false;
    auto found=find_lane(in);
    if(!found.first) return false;
    const auto axles=kinematic_axles(in.axle_wheels,in.grounded);
    const auto [x,y]=rear_point(in);
    const double v=std::isfinite(in.vehicle->speed_mps)?in.vehicle->speed_mps:0;
    const auto goal=LateralController::update(*found.first,x,y,in.ego_yaw,v,axles.wheelbase(),lateral_settings(*configuration.load()));
    return lane_fit(goal.offset,goal.heading_error,0,found.first->width,v).settled;
}

planning::YardJobTarget YardMode::yard_job(const ets2_msgs::msg::JobTarget& m) {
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
}

control::RigModel YardMode::yard_rig() const {
    const auto ref=job_target && job_target->available && job_target->trailer_present?job_target->parking_reference_local_z_m:NAN;
    return geometry.model(ref);
}

void YardMode::yard_follow_rig(const FrameInputs& in) {
    const auto rig=yard_rig();
    if(!(rig==yard_session->model())) {
        char text[200];
        std::snprintf(text,sizeof text,"Yard: tag axle %s, %zu trailer geometry entries, L1 %.3f + %.3f d^2 m, P %.2f m behind base_link, c %.3f m, L2 %.3f m",
                      control::tag_axle_text(rig),rig.trailer_count(),rig.wheelbase_m,rig.wheelbase_per_rad2,rig.rear_point_behind_base_m,rig.hitch_offset_m,rig.trailer_wheelbase_m);
        std::cout<<text<<std::endl;
        yard_session->set_model(rig);
    }
    if(maneuver.controlling() && !(maneuver.model()==rig) && maneuver.replan("the rig geometry changed"))
        std::cout<<"Yard: plan "<<maneuver.trajectory().plan_id<<" uses different rig geometry: stop and plan again"<<std::endl;
}

YardMode::YardTrailers YardMode::yard_trailers(const FrameInputs& in,Clock::time_point now,const control::RigModel& model) const {
    YardTrailers out;
    std::size_t expected=model.trailer_count();
    if(job_target && job_target->available) {
        out.coupled=bool(job_target->trailer_coupled);
        if(*out.coupled) expected=std::max(expected,std::size_t(job_target->trailer_chain));
    }
    if(yard_vehicle_config) for(const auto& t:yard_vehicle_config->trailers) {
        expected=std::max(expected,std::size_t(t.index)+1);
        if(t.index==0 && !t.chain_type.empty() && t.chain_type!="single") expected=std::max(expected,std::size_t(2));
    }
    const auto trailers=trailer_states && now-trailer_states_time<=500ms?
        control::connected_trailers(*trailer_states,in.ego_yaw):control::ConnectedTrailers{};
    if(trailers.coupled) out.coupled=trailers.coupled;
    expected=std::max(expected,trailers.count);
    out.yaws.reserve(trailers.pose_count);
    for(std::size_t i=0;i<trailers.pose_count;++i) out.yaws.push_back(trailers.poses[i]->yaw_rad);
    out.chain_ready=expected==1 || (expected==model.trailer_count() && trailers.pose_count==expected);
    out.hitch=out.chain_ready?trailers.hitch_rad:NAN;
    out.following_hitches=trailers.following_hitches;
    if(expected>1 && out.chain_ready && yard_vehicle_config) {
        const auto& t=*trailers.poses[expected-1];
        const auto& config=yard_vehicle_config->trailers;
        const auto c=std::find_if(config.begin(),config.end(),[&](const auto& q) {return std::size_t(q.index)+1==expected;});
        if(c!=config.end() && c->hook_available && std::isfinite(t.position_m[0]) && std::isfinite(t.position_m[1])) {
            const auto& q=t.orientation_xyzw;
            const double rear=model.park_ref_behind_kingpin_m-c->hook_position_m[0];
            const double x=t.position_m[0]-rear*(1-2*(q[1]*q[1]+q[2]*q[2]));
            const double y=t.position_m[1]-rear*2*(q[0]*q[1]+q[2]*q[3]);
            if(std::isfinite(x) && std::isfinite(y)) out.park_point=control::RigPose{x,y,t.yaw_rad};
        }
    }
    return out;
}

std::optional<std::array<double,3>> YardMode::job_kingpin() const {
    if(!trailer_hook || !job_target || !job_target->available) return std::nullopt;
    const double x=job_target->trailer_x_m,y=job_target->trailer_y_m,yaw=job_target->trailer_yaw_rad;
    if(!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw)) return std::nullopt;
    const auto k=planning::trailer_kingpin(x,y,yaw,(*trailer_hook)[0],(*trailer_hook)[1]);
    return std::array<double,3>{k[0],k[1],yaw};
}

std::optional<bool> YardMode::parking_brake_of(const FrameInputs& in,Clock::time_point now) {
    return in.powertrain && now-in.powertrain_time<=1s?std::optional<bool>(bool(in.powertrain->parking_brake)):std::nullopt;
}

control::ManeuverInput YardMode::maneuver_input(const FrameInputs& in,Clock::time_point now) const {
    control::ManeuverInput m;
    m.t_s=yard_t(now);m.x_m=in.ego_x;m.y_m=in.ego_y;m.yaw_rad=in.ego_yaw;m.speed_mps=in.vehicle->speed_mps;
    m.steer_applied=std::isfinite(in.drive->steering_applied)?in.drive->steering_applied:0;
    const bool actuation=in.actuation && now-in.actuation_time<=200ms;
    m.gear_known=actuation && in.actuation->displayed_gear_available;m.gear_displayed=m.gear_known?in.actuation->displayed_gear:0;
    const auto tr=yard_trailers(in,now,maneuver.model());
    m.hitch_rad=tr.hitch;m.coupled=tr.coupled;m.following_hitches=tr.following_hitches;m.park_point=tr.park_point;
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
}

DisengageYardSample YardMode::yard_sample(const FrameInputs& in,Clock::time_point now,const control::ManeuverOutput& mo) const {
    DisengageYardSample y;
    y.hitch=yard_trailers(in,now,maneuver.model()).hitch;
    const auto r=maneuver.report();
    y.state=control::to_string(r.state);y.reason=r.reason;y.plan_id=r.plan_id;y.replans=r.replans;
    const auto& f=mo.follow;
    y.phase=control::to_string(f.phase);y.segment=f.segment;y.point=f.point;y.direction=f.direction;
    if(mo.active) y.want_steer=mo.steer_unit;
    if(f.phase==control::YardPhase::Drive) {
        y.hitch_error=f.hitch_error_rad;y.yaw_error=f.yaw_error_rad;y.lateral=f.lateral_m;y.remaining=f.remaining_m;
        const auto& pts=maneuver.trajectory().points;
        if(f.point<pts.size()) y.planned_hitch=pts[f.point].hitch_rad;
    }
    return y;
}

nlohmann::json YardMode::yard_at_end(const FrameInputs& in) const {
    const auto rig=[](const control::RigModel& m) {
        return nlohmann::json{{"tag_axle",control::tag_axle_text(m)},{"wheelbase_m",m.wheelbase_m},{"wheelbase_per_rad2",m.wheelbase_per_rad2},
                              {"rear_point_behind_base_m",m.rear_point_behind_base_m},{"hitch_offset_m",m.hitch_offset_m},{"trailer_wheelbase_m",m.trailer_wheelbase_m}};
    };
    nlohmann::json out{{"plan_model",rig(maneuver.model())},{"truck_model",rig(yard_rig())},{"maneuver",control::to_json(maneuver.report())}};
    if(yard_session) {out["session_model"]=rig(yard_session->model());out["session"]={{"task",planning::to_string(yard_session->task())},{"state",planning::to_string(yard_session->state())},{"reason",yard_session->reason()}};}
    nlohmann::json wheels=nlohmann::json::array();
    for(const auto& [index,w]:in.axle_wheels) {
        const auto g=in.grounded.find(index);const auto l=in.lift.find(index);
        wheels.push_back({{"index",index},{"x_m",w.x},{"liftable",w.liftable},{"steerable",w.steerable},
                          {"on_ground",g!=in.grounded.end()?nlohmann::json(g->second):nlohmann::json(nullptr)},
                          {"lift",l!=in.lift.end() && std::isfinite(l->second)?nlohmann::json(l->second):nlohmann::json(nullptr)}});
    }
    out["wheels"]=wheels;
    return out;
}

void YardMode::publish_yard_path(const control::Trajectory& t) {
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
}

void YardMode::publish_yard_status(nlohmann::json status) {
    status["drive"]={{"enabled",yard_on.load()},{"running",yard_running},{"library",yard_loaded?yard_choice.dir.string():std::string()},
                     {"library_version",yard_loaded?yard_choice.version:std::string()},{"library_warning",yard_choice.warning},
                     {"game_version",yard_game},{"auto_start_parking",yard_auto_park},{"press_enter_at_marker",yard_press_enter},{"on_lane",yard_on_lane},{"in_yard",yard_in_yard},
                     {"arrived",yard_arrived},{"handover",yard_handover_on},{"handover_pending",yard_handover_pending},
                     {"lidar_fresh",yard_grid_time!=Clock::time_point{} && Clock::now()-yard_grid_time<=1s},{"plans_running",yard_worker.running()}};
    yard_last_status=status;
    if(!yard_status_pub) return;
    std_msgs::msg::String text;text.data=status.dump();yard_status_pub->publish(text);
}

planning::YardSessionOutput YardMode::yard_step(const FrameInputs& in,Clock::time_point now,bool start,bool cancel,const std::string& cancel_why) {
    if(auto r=yard_worker.take()) {
        const auto kind=yard_plan_kinds.count(r->plan_id)?yard_plan_kinds[r->plan_id]:planning::YardPlanKind::Park;
        const bool pre=yard_preplans.erase(r->plan_id)>0;
        std::cout<<(pre?"Yard: pre-"+planning::yard_plan_line(*r,kind).substr(6):planning::yard_plan_line(*r,kind))<<std::endl;
        yard_plan_kinds.erase(r->plan_id);
        yard_session->on_plan(std::move(*r));
    }
    yard_follow_rig(in);
    planning::YardSessionInput y;
    y.t_s=yard_t(now);
    if(job_target) y.job=yard_job(*job_target);
    y.events.swap(yard_events);
    y.x_m=in.ego_x;y.y_m=in.ego_y;y.yaw_rad=in.ego_yaw;y.speed_mps=in.vehicle && std::isfinite(in.vehicle->speed_mps)?in.vehicle->speed_mps:0;
    const auto tr=yard_trailers(in,now,yard_session->model());
    y.hitch_rad=tr.hitch;y.trailer_yaws=tr.yaws;y.coupled=tr.coupled;
    y.following_hitches=tr.following_hitches;y.park_point=tr.park_point;y.chain_ready=tr.chain_ready;
    y.steer_applied=in.drive && std::isfinite(in.drive->steering_applied)?in.drive->steering_applied:0;
    if(yard_arrived) y.destination_prefab=yard_arrived_prefab;
    y.on_lane=yard_on_lane;y.arrived=yard_arrived;y.start=start;y.cancel=cancel;y.cancel_why=cancel_why;
    y.route=yard_route;y.traffic=yard_traffic;y.maneuver=maneuver.report();
    {
        for(const auto& c:yard_obstacles.obstacles(yard_grid_t(now),in.ego_x,in.ego_y,yard_settings.traffic_radius_m)) y.lidar_cells.push_back({c[0],c[1]});
        y.lidar_cell_m=yard_obstacles.settings().cell_m;
    }
    if(const auto k=job_kingpin()) {y.kingpin_x_m=(*k)[0];y.kingpin_y_m=(*k)[1];}
    auto o=yard_session->update(y);
    for(const auto& l:o.log) std::cout<<l<<std::endl;
    for(const auto& box:o.forget_cells) yard_obstacles.forget_if([&](double px,double py) {return planning::yard_detail::inside_box(box,px,py);});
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
        if(const auto problem=o.take_over?maneuver.take_over(*o.trajectory):maneuver.set(*o.trajectory);!problem.empty()) std::cout<<"Yard: the maneuver refused plan "<<o.trajectory->plan_id<<": "<<problem<<std::endl;
        publish_yard_path(*o.trajectory);
    }
    maneuver.stop_at(o.driven_plan,o.stop_point);
    if(o.uncouple && !maneuver.uncouple(o.reason)) std::cout<<"Yard: the maneuver could not drop the trailer (state "<<control::to_string(maneuver.state())<<")"<<std::endl;
    publish_yard_status(o.status);
    return o;
}

void YardMode::yard_place(const FrameInputs& in,Clock::time_point now,bool force) {
    if(!force && now<next_yard_lane) return;
    next_yard_lane=now+500ms;
    yard_on_lane=lane_settled(in);
    yard_in_yard=yard_loaded && in.pose_received && yard_library.find_by_position(in.ego_x,in.ego_y).found();
}

void YardMode::yard_route_read(Clock::time_point now) {
    if(now<next_yard_route) return;
    next_yard_route=now+2s;
    yard_route=planning::read_yard_route(route_path);
}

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
End YardMode::yard_drive(bool start) {
    in_session=true;struct Leave {bool& flag;bool& running;~Leave() {flag=false;running=false;}} leave{in_session,yard_running};
    yard_running=true;
    taken=0;events.start(NAN,DisengageLog::kYardKeepS);end_reason="error";end_detail.clear();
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
    for(FramePacer pacer(node,frame_pacing);!stopped() && rclcpp::ok();) {
        const auto now=pacer.wait([&](Clock::time_point since) {return frame_fresh(since);},[&] {return frame_complete();});
        const FrameInputs frame=live;
        // ---- The relay's release, the driver's brake, a paused or late game (as the autopilot's session).
        if(!frame.drive->armed || frame.drive->owner!=owner || frame.drive->epoch!=epoch) {
            if(frame.drive->reason=="paused") {std::cout<<"Yard mode: released by a game pause"<<std::endl;epoch=0;return ending(End::Paused,"game_paused","relay");}
            if(frame.drive->reason=="expired") {std::cout<<"Yard mode: no command reached the game in time"<<std::endl;epoch=0;return ending(End::Paused,"command_expired","relay");}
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
            continue;
        }
        if(stale_since) {std::cout<<"Yard mode: game state back after "<<std::chrono::duration<double>(now-*stale_since).count()<<" s"<<std::endl;stale_since.reset();previous=now;}
        const double dt=std::clamp(std::chrono::duration<double>(now-previous).count(),0.0,.1);previous=now;
        const double t=yard_t(now);
        // ---- Cancel: the start button again, or the yard switch turned off.
        if(pad_press.update(pad.read(now)) && !cancel_request) {cancel_request=true;cancel_why="cancelled by the start button";std::cout<<"Pad "<<pad_press.combo().name<<": yard mode cancelled"<<std::endl;}
        if(!yard_on.load() && !cancel_request) {cancel_request=true;cancel_why="the yard mode was switched off";std::cout<<"Yard mode switched off: cancelled"<<std::endl;}
        yard_place(frame,now,false);yard_route_read(now);
        if(const auto lever=signal_lever(frame,now)) road.turn_signals.observe(signal_t(now),*lever);
        road.activate_presses.update(frame.activate_requests,false);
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
            if(start_pending && (o.plan || o.refused || !startable)) start_pending=false;
            ready=o.autopilot_ready;
        }
        // ---- The command.
        ets2_msgs::msg::DriveCommand command;
        command.owner=owner;command.epoch=epoch;command.sequence=++sequence;command.sent_steady_ns=steady_ns();
        command.axes=enabled_axes;
        const bool driving=mo.active;
        const bool standing=std::abs(frame.vehicle->speed_mps)<standstill::maneuver;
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
                    if(st==S::Done && yard_session->task()==planning::YardTask::FreePark && !yard_arrived_prefab.empty())
                        yard_arrived=false;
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
        command.left_signal_presses=road.turn_signals.left;command.right_signal_presses=road.turn_signals.right;
        // The session's activate press at the company's marker (yard_press_enter_at_marker): one count up
        // after the epoch's first command (the relay presses counts above that); the epoch stays 1 s after.
        if(yard_press_pending && !first_command) {
            ++road.activate_presses.presses;yard_press_pending=false;press_hold_until=now+1s;
            char text[160];std::snprintf(text,sizeof text,"Yard: activate press %u at %.1f s (the company's marker, HUD activation 14)",unsigned(road.activate_presses.presses),t);
            std::cout<<text<<std::endl;
        }
        command.activate_presses=road.activate_presses.presses;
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
            e.yard=yard_sample(frame,now,mo);
            events.sample(e);
        }
        if(finish) return ending(std::string(finish->first)=="yard_ready"?End::YardReady:End::Released,finish->first,finish->second);
    }
    return ending(End::Stopped,"node_stopped");
}

// After the yard mode's epoch (not a pause, not the hand-over to the autopilot): a maneuver still driving and a
// session still busy are cancelled (the status says why), and the maneuver goes back to idle.
void YardMode::yard_stop(const std::string& why) {
    if(!yard_session) return;
    using S=planning::YardSessionState;
    const auto st=yard_session->state();
    const bool busy=st==S::Planning || st==S::Replanning || st==S::Executing || st==S::Uncoupling || st==S::WaitDelivery || st==S::WaitLane || st==S::SkipCheck || st==S::Ready ||
                    st==S::AtMarker;
    if(maneuver.controlling()) maneuver.cancel(why);
    if(busy) yard_step(live,Clock::now(),false,true,why);
    maneuver.reset();
}

}  // namespace drive_speed
