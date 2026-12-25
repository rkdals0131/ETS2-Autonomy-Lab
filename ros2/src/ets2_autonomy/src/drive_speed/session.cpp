#include "drive_speed/session.hpp"
#include "control/drive_session.hpp"
#include "control/frame_pacer.hpp"
#include "control/node_spin.hpp"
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
#include "drive_speed/drive_adapter.hpp"
#include "control/cruise_button.hpp"
#include "control/stale_hold.hpp"
#include <ets2_msgs/msg/assist_state.hpp>
#include <ets2_msgs/msg/stop_point.hpp>
#include <ets2_msgs/msg/actuation_state.hpp>
#include <ets2_msgs/msg/powertrain_state.hpp>
#include <nav_msgs/msg/path.hpp>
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

int DriveSession::predictor_index(const std::string& name) {
    for(size_t i=0;i<turn_predictors.size();++i) if(name==turn_predictors[i]) return int(i);
    return -1;
}

double DriveSession::clock_s() {return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();}

double DriveSession::zone_clock() const {return std::chrono::duration<double>(Clock::now()-zone_clock_start).count();}

std::string DriveSession::offset_text(const DrivingParameters& p) {
    std::ostringstream text;text<<"the limit";
    if(p.speed_offset_percent>0) text<<" +"<<p.speed_offset_percent<<" %";
    if(p.speed_offset_kmh>0) text<<" +"<<p.speed_offset_kmh<<" km/h";
    text<<", at most "<<p.max_speed_kmh<<" km/h";
    return text.str();
}

End DriveSession::session(double set_speed) {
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
    const auto started=previous;
    road.begin(live.vehicle->speed_mps,geometry.trailer_extension_m());
    const auto& lane=road.lane;
    const auto& lane_side=road.lane_side;
    const auto& lane_change=road.lane_change;
    const auto& turn_signals=road.turn_signals;
    uint64_t pedal_sequence=0;Clock::time_point next_hud=started,next_lane_publish=started;
    if(lane) std::cout<<"Lateral: "<<(lateral_mpc?"MPC":"pure pursuit")<<std::endl;
    DriverSteering driver_stick;
    // Cruise mode: the game's cruise control is still on at arm. A light brake cancels it
    // (as the driver's brake does); a later press of the button turns it on again, which
    // reads as the driver's switch: off while ACC runs, re-engage after a brake cancel
    // (cruise_button.hpp).
    // Autopilot: the game's cruise that comes on within 1 s of the arm is the engaging LB+RT's own.
    CruiseButton cruise_button(resident,started,pilot_mode?started+1s:started);
    std::optional<Clock::time_point> pad_off_at;
    std::optional<ets2_msgs::msg::DriveCommand> last_command;bool last_steered=false;std::optional<Clock::time_point> stale_since;
    drive_debug::HeldChange winner_said,mpc_status_said;
    Clock::time_point next_debug=started,frame_window_end=started+1s;
    double frame_ms=NAN,frame_ms_max=NAN,frame_ms_window=0,debug_ms=NAN;
    resume_speed=set_speed;
    for(FramePacer pacer(node,frame_pacing);!stopped() && rclcpp::ok();) {
        const auto now=pacer.wait([&](Clock::time_point since) {return frame_fresh(since);},[&] {return frame_complete();});
        // This frame's inputs (frame_inputs.hpp): nothing below spins, so they are the live
        // ones until the next frame.
        const FrameInputs frame=live;
        // ---- Safety and the driver's overrides: the relay's release, the driver's brake, the
        // axes, the cruise control button, the driver's steering, a late or paused game.
        if(!frame.drive->armed || frame.drive->owner!=owner || frame.drive->epoch!=epoch) {
            if(frame.drive->reason=="paused") {std::cout<<"Released by a game pause"<<std::endl;epoch=0;return ending(End::Paused,"game_paused","relay");}
            // The loader holds a command for 200 ms: a node held up longer ends as a pause, so the standby engages again.
            if(frame.drive->reason=="expired") {std::cout<<"Driving released: no command reached the game in time"<<std::endl;epoch=0;return ending(End::Paused,"command_expired","relay");}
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
        const bool acc=enabled_axes&2;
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
        // A game hitch stops the state for a moment: up to 1 s (0.5 s for the GT) the session stays armed with a
        // hold command computed each frame from the last one (stale_hold.hpp: the steering
        // input that holds the wheel angle, the last brakes, no throttle after 0.2 s; a new
        // sequence and stamp, as it is computed now) and nothing else is computed on old
        // state; longer, and a paused game, ends the session as a pause.
        if(frame.vehicle->paused) {std::cout<<"The game paused"<<std::endl;return ending(End::Paused,"game_paused");}
        const auto age=[now](auto since) {return std::chrono::duration<double>(now-since).count();};
        const auto game_s=[](const builtin_interfaces::msg::Time& stamp) {return stamp.sec+stamp.nanosec*1e-9;};
        const auto behind=[&](const builtin_interfaces::msg::Time& stamp) {return game_s(frame.vehicle->header.stamp)-game_s(stamp);};
        const InputAges ages{age(frame.drive_time),age(frame.vehicle_time),unseen_s(age(frame.pose_time),behind(frame.pose_stamp)),
                             unseen_s(age(frame.traffic_time),behind(frame.traffic_stamp))};
        const auto inputs=input_state(ages,ground_truth);
        if(!std::isfinite(frame.vehicle->speed_mps)) throw std::runtime_error("The vehicle state has no speed");
        if(inputs==InputState::Lost && std::max(ages.drive,ages.vehicle)>vehicle_lost_s) {
            std::cout<<"No game state for over 1 s"<<std::endl;return ending(End::Paused,"game_state_lost");
        }
        if(inputs==InputState::Lost) throw std::runtime_error("Current GT pose/traffic observation is unavailable for over 0.5 s");
        if(inputs==InputState::Late) {
            if(!stale_since) {stale_since=now;std::cout<<"Game state late; holding the wheel angle and the brakes"<<std::endl;}
            if(last_command) {
                auto again=stale_hold(*last_command,std::chrono::duration<double>(now-*stale_since).count(),last_steered,settings->relative_steering,
                                      frame.drive->steering_applied,frame.vehicle->speed_mps);
                again.sequence=++sequence;again.sent_steady_ns=steady_ns();publisher->publish(again);
            }
            continue;
        }
        if(stale_since) {
            std::cout<<"Game state back after "<<std::chrono::duration<double>(now-*stale_since).count()<<" s"<<std::endl;stale_since.reset();
            previous=now; // the controllers' dt skips the hitch
        }
        control::DriveInput input(neural_state,frame.actors);
        input.settings=*settings;input.axes=enabled_axes;
        input.now=now;input.signal_t=signal_t(now);
        input.dt=std::chrono::duration<double>(now-previous).count();previous=now;
        input.t=std::chrono::duration<double>(now-started).count();
        input.ground_truth=ground_truth;input.resident=resident;input.pilot_mode=pilot_mode;input.cruise_engage=cruise_engage;
        input.brake_pulse=cruise_button.brakes(acc,cruise_speed(frame));
        input.set_speed=set_speed;input.direct=neural_drive;input.policy_settings=neural_settings;
        input.map=&*lane_source;
        input.preview_on=preview_on.load();input.preview_deceleration=preview_deceleration.load();
        input.cap_on=junction_cap_on.load();input.paths_on=junction_paths_on.load();input.conflicts_on=turn_conflicts_on.load();
        input.make_room_on=pilot_mode && make_room_on.load();
        input.turn_predictor=turn_predictors[size_t(std::clamp(turn_predictor.load(),0,2))];input.planned=ai_planned.get();
        if(now-frame.signals_time<=500ms) input.signals=&frame.signals;
        input.speed=frame.vehicle->speed_mps;input.acceleration=frame.vehicle->acceleration_base_mps2[0];
        input.engine_rpm=frame.vehicle->engine_rpm;
        input.steering_applied=frame.drive->steering_applied;input.steering_manual=frame.drive->steering_manual;
        input.throttle_manual=frame.drive->throttle_manual;input.brake_manual=frame.drive->brake_manual;
        input.ego_x=frame.ego_x;input.ego_y=frame.ego_y;input.ego_z=frame.ego_z;input.ego_yaw=frame.ego_yaw;
        input.axles=ground_truth?kinematic_axles(frame.axle_wheels,frame.grounded):KinematicAxles{0,0};
        input.rig=geometry.model();input.powertrain=powertrain;
        input.trailer=now-frame.trailer_time<=200ms;input.trailer_extension_m=geometry.trailer_extension_m();
        input.hitch=std::remainder(frame.ego_yaw-frame.trailer_yaw,2*std::numbers::pi);input.following_hitches=following_hitches;
        input.mass_prior_kg=mass_prior(std::chrono::duration<double>(now-frame.trailer_time).count()).kg;
        input.lever=signal_lever(frame,now);
        if(now-frame.wanted_signal_time<=1s) input.wanted_signal=frame.wanted_signal;
        input.activate_requests=frame.activate_requests;
        if(frame.powertrain && now-frame.powertrain_time<=1s) {
            if(frame.powertrain->speed_limit_mps>0) input.speed_limit=frame.powertrain->speed_limit_mps;
            input.parking_brake=frame.powertrain->parking_brake;input.air_pressure_psi=frame.powertrain->air_pressure_psi;
            if(now-frame.powertrain_time<=200ms) {
                input.retarder_applied=frame.powertrain->retarder_step;
                if(frame.powertrain->drivetrain_available) {
                    input.engine_torque_nm=frame.powertrain->engine_torque_nm;input.output_torque_nm=frame.powertrain->output_torque_nm;
                }
            }
        }
        if(frame.actuation && now-frame.actuation_time<=200ms) {
            input.actuation_valid=true;
            input.throttle_applied=frame.actuation->throttle_applied;input.brake_applied=frame.actuation->brake_applied;
            input.gear_known=frame.actuation->engine_gear_available;
            if(input.gear_known) input.gear=frame.actuation->engine_gear;
            if(frame.actuation->displayed_gear_available) input.displayed_gear=frame.actuation->displayed_gear;
        }
        if(zone_detour_on) {
            input.zone_t=zone_clock();input.zone_everywhere=zone_everywhere;
            input.zone=[&](const control::RigModel& rig,const planning::ZoneRunnerInput& zi) {
                zone_runner.set_model(rig);
                return zone_runner.step(zi);
            };
        }
        ets2_msgs::msg::DriveCommand command;
        auto out=drive_tick(road,input,command);
        if(!out.log.empty()) std::cout<<out.log<<std::flush;
        if(out.zone_ended) zone_runner.detour_ended(*out.zone_ended);
        if(!out.release.empty()) return ending(End::Released,out.release.c_str(),out.detail);
        command.owner=owner;command.epoch=epoch;command.sequence=++sequence;command.sent_steady_ns=steady_ns();
        auto& dbg=out.debug;
        const auto& lead=out.lead;
        const auto& goal=out.goal;
        const auto& pilot=out.pilot;
        const auto& junction=out.junction;
        const auto& reference=out.reference;
        const auto& style=out.style;
        const auto& mpc_points=out.mpc_points;
        const auto lcc_state=out.lcc;
        const bool steering=out.steering,lane_frame=out.lane_frame,driver_steering=dbg.driver_steering;
        const double session_t=input.t,lead_ahead=out.lead_ahead,front_offset=out.front_offset,remaining=goal.remaining;
        const double speed_target=out.speed_target,cruise_target=out.cruise_target,steering_target=out.steering_target;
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
                for(const auto& [x,y]:hud::lane(*lane,lane->progress+ribbon_start,ribbon_end-ribbon_start,[&](double s){return road.path_offset(s);})) {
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
            state.lcc_status=lane && lateral_mpc?uint8_t(dbg.mpc_status):0;
            state.wheel_angle_target_rad=out.wheel_angle;state.wheel_rate_target_rad_s=out.wheel_rate;
            state.steering_target=steering_target;state.steering_input=command.steering;state.steering_applied=frame.drive->steering_applied;
            state.set_speed_mps=pilot_mode?pilot.mps:cruise_engage?set_speed:settings->target_speed_mps;state.target_speed_mps=mpc?cruise_target:speed_target;
            if(mpc) {state.acc_mode=out.acc.mode;state.accel_target_mps2=out.acc.a_des_mps2;state.mass_kg=out.acc.mass_kg;}
            state.lead_valid=lead.valid;state.lead_gap_m=lead.gap_m;state.lead_speed_mps=lead.speed_mps;state.grade=out.grade;
            state.acc_mark=mark && ground_truth?(lead_marked?2:1):0;
            state.acc_mark_x=mark_pose[0];state.acc_mark_y=mark_pose[1];state.acc_mark_heading=mark_pose[2];
            state.lane_width_m=lane?lane->width:0;state.driver_throttle=acc && frame.drive->throttle_manual>0;
            state.lead_id=lead_marked?lead.id:0;state.lane_change_blocker_id=lane_change.request?lane_change.blocker:0;
            state.target_gap_m=5+settings->following_time_s*v;state.curve_lateral_acceleration_mps2=out.style_lateral;
            // Truck outline: front bumper (estimate, front_overhang_m) and 1 m behind the last axle.
            double last_axle=0;for(const auto& [index,w]:frame.axle_wheels) last_axle=std::min(last_axle,w.x);
            state.truck_front_m=frame.front_axle+settings->front_overhang_m;state.truck_rear_m=last_axle-1;
            assist_state->publish(state);
            // The planner's policy sees the wait for crossing traffic as a yield line.
            ets2_msgs::msg::StopPoint wait;wait.header=state.header;wait.path_id=state.lane_path_id;wait.s=NAN;
            if(lane && !junction.creep && std::isfinite(junction.wait_line_s)) {wait.s=junction.wait_line_s;wait.prefab_uid=junction.prefab_uid;wait.reason=ets2_msgs::msg::StopPoint::REASON_YIELD;}
            junction_wait->publish(wait);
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
        dbg.frame_ms=frame_ms;dbg.frame_ms_max=frame_ms_max;dbg.debug_ms=debug_ms;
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
            if(mpc) {e.accel_target=out.acc.a_des_mps2;e.acc_mode=out.acc.mode;}
            e.throttle=command.throttle;e.brake=command.brake;e.steering=command.steering;e.steering_applied=frame.drive->steering_applied;
            e.driver_throttle=frame.drive->throttle_manual;e.driver_brake=frame.drive->brake_manual;e.driver_steering=frame.drive->steering_manual;
            e.lcc=int(lcc_state);e.lane_change=lane_change.changing;
            if(lane) {e.lane_offset=goal.offset;e.heading_error=goal.heading_error;e.lane_remaining=remaining;}
            if(lead.valid) {e.lead_gap=lead.gap_m;e.lead_speed=lead.speed_mps;}
            e.cruise=cruise_speed(frame);e.axes=frame.drive->axes;
            e.state_age_ms=std::chrono::duration<double,std::milli>(now-std::min(frame.drive_time,frame.vehicle_time)).count();
            e.limit=dbg.winner;e.lead_kind=drive_debug::lead_name(dbg.lead);
            if(lane) {e.lane_path_id=lane->path_id;e.lane_revision=lane->revision;e.lane_side=lane_side;e.lane_distance=goal.distance;}
            e.file_problem=dbg.file_problem;
            if(dbg.stop) {e.stop_reason=dbg.stop_reason;e.stop_ahead=dbg.stop_ahead_m;}
            if(!junction.plan.empty()) {e.turn_plan=junction.plan;e.turn_phase=junction.phase;e.turn_vehicle=junction.deciding;e.turn_waited_s=junction.waited_s;}
            events.sample(e);
        }
        if(now>=report) {
            std::cout<<"speed="<<frame.vehicle->speed_mps<<" target="<<speed_target<<" speed_limit="<<input.speed_limit<<" limit_preview="<<out.preview_cap<<" path_error="<<goal.distance<<" path_offset="<<goal.offset<<" remaining="<<remaining<<" lead_gap="<<lead.gap_m<<" lead_accel="<<lead.accel_mps2
                <<" steering_target="<<steering_target<<" steering_applied="<<frame.drive->steering_applied<<" steering_input="<<command.steering<<" throttle="<<command.throttle<<" brake="<<command.brake
                <<" axes="<<unsigned(frame.drive->axes)<<" accepted_sequence="<<frame.drive->sequence
                <<" driver_throttle="<<frame.drive->throttle_manual<<" driver_steering="<<frame.drive->steering_manual<<(driver_steering?" (LCC yields)":"");
            if(resident) std::cout<<" game_cruise="<<cruise_speed(frame);
            if(pilot_mode) std::cout<<" pilot_target="<<pilot.mps<<" pilot_limit="<<pilot.limit_mps<<"("<<pilot.source<<")"
                <<" pilot_start="<<dbg.pilot_start<<" pilot_started="<<dbg.pilot_started;
            std::cout<<" lcc="<<(lcc_state==Lcc::Active?"steering":lcc_state==Lcc::Yield?"yield":lcc_state==Lcc::Off?"off":"search")<<" merge_offset="<<reference.offset<<" lane_source="<<lane_side<<" lane_change="<<lane_change.changing;
            if(input.cap_on) std::cout<<" junction_cap="<<junction.cap;
            std::cout<<" style="<<settings->driving_style<<"(lat "<<out.style_lateral<<", decel "<<style.curve_deceleration_mps2<<", accel "<<style.accel_mps2<<")";
            if(input.paths_on) std::cout<<" wide_turn="<<(junction.wide.empty()?"none":"\""+junction.wide+"\"");
            if(input.conflicts_on && !junction.plan.empty()) std::cout<<" turn="<<junction.turn<<":"<<junction.plan<<(out.creeping?"(creeping)":"");
            if(lane && lateral_mpc) std::cout<<" lcc_status="<<unsigned(dbg.mpc_status)<<" trailer="<<(now-frame.trailer_time<=200ms)
                <<" hitch="<<std::remainder(frame.ego_yaw-frame.trailer_yaw,2*std::numbers::pi);
            if(mpc) std::cout<<" acc_mode="<<unsigned(out.acc.mode)<<" a_des="<<out.acc.a_des_mps2
                <<" retarder="<<int(command.retarder_step)<<" engine_brake="<<command.engine_brake
                <<" mass_t="<<out.acc.mass_kg/1000<<(out.acc.mass_valid?"":"(learning)")<<" brake_k="<<out.acc.brake_scale<<" grade="<<out.grade<<" lead="<<(!lead.valid?"none":lead.id==lane_end_id?"lane_end":lead.id==stop_point_id?"stop_point":std::to_string(lead.id));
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
    }
    return ending(End::Stopped,"node_stopped");
}

}  // namespace drive_speed
