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
#include "control/lane_change_log.hpp"
#include "control/lcc_state.hpp"
#include "control/traj_reference.hpp"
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
#include "planning/zone_detour_runner.hpp"
#include "planning/junction_yield.hpp"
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

autopilot::TargetSettings DriveSession::pilot_settings(const DrivingParameters& p) {
    return autopilot::TargetSettings{p.speed_offset_percent,p.speed_offset_kmh,p.max_speed_kmh,p.no_limit_speed_kmh};
}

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
    SpeedPid speed_pid;speed_pid.previous_speed=live.vehicle->speed_mps; // speed_pid.hpp
    VirtualEps eps;
    LeadTracker leads;AccMpc acc_mpc;LccMpc lcc_mpc;RoadGrade grade;const auto started=Clock::now();
    // Which lead the ACC gets (the vehicle or a virtual one) and the resume out of HOLD once what the
    // truck stopped for has gone (acc_leads.hpp); the lead of the last frame (its acceleration).
    acc_leads::LeadChoice lead_choice;acc_leads::HoldRelease hold_release;LeadTracker::Lead last_lead;StopPointBrake stop_brake;
    curve_lead::Gate curve_lead_gate;bool mppi_curve_floor=false,mppi_arrival_hold=false;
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
    // Each change's record (lane_change_log.hpp).
    lane_change_log::Log change_log;
    // MPPI's planned path as LCC's reference while MPPI drives (traj_reference.hpp); whether it was last frame; the
    // lane in use the truck is off sideways while MPPI drives, kept (its path, said once; 0 none).
    TrajReference mppi_ref;bool mppi_ref_last=false;long long mppi_off_path=0;
    // MPPI's steering held at a standstill, and LCC's and MPPI's joined where they jump (direct_control.hpp); the
    // answer and the hold MPPI steered with last frame.
    DirectHold mppi_hold;SteerJoin steer_join;int64_t mppi_steered_stamp=0;bool mppi_held_last=false;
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
    control::MakeRoomSettings room_settings;room_settings.rear_m=planning::body_rear_m(true)+live.trailer_extension_m;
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
    resume_speed=set_speed;mppi_driving=false;
    for(FramePacer pacer(node,frame_pacing);!stopped() && rclcpp::ok();) {
        const auto now=pacer.wait([&](Clock::time_point since) {return frame_fresh(since);},[&] {return frame_complete();});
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
            const bool mppi_keeps=lane && mppi_ref_last && !driver_steering;
            if(moved && lane_side==0 && is_no_lane_error(problem)) {
                if(problem!=file_problem) std::cout<<"Lane file: "<<problem<<"; dropping path "<<lane->path_id<<std::endl;
                lane.reset();merge.reset();lane_problem=problem;files_checked=false;
            } else if((!lane || !(was_on_lane || was_kept)) && !turn_hold_main && !mppi_keeps) {
                if(auto [fresh,side]=find_lane(frame);fresh) {lane=std::move(fresh);lane_side=side;lane_replaced=true;}
                problem.clear();files_checked=false;
            } else if(moved) {
                const auto [x,y]=rear_point(frame);
                auto over=take_over_lane(lane_source,*lane,x,y);
                const auto& seen=over.seen;
                if(over.lane) {
                    if(merge) merge->s0+=over.ds;
                    std::cout<<"Lane file: took path "<<over.lane->path_id<<" revision "<<over.lane->revision<<" from the "<<drive_debug::side_name(over.side)<<" file (path "
                             <<lane->path_id<<" revision "<<lane->revision<<": "<<problem<<")"<<std::endl;
                    lane=std::move(over.lane);lane_side=over.side;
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
                const auto& answer=mppi_state.answer;
                const double age=answer?double(steady_ns()-answer->stamp_ns)/1e9:INFINITY;
                const bool entered=turn_signals.by==2 && mppi_driving && !driver_steering && answer && answer->mode=="drive" &&
                    answer->lever==side && wanted_signal==side && !mppi_state.invalid && mppi_state.child_alive &&
                    (answer->branch=="v3-hybrid" || answer->branch=="v3-raw") &&
                    age>=0 && age<=mppi_settings.max_age_s &&
                    entered_adjacent(*lane,*target,x,y,to.s,side);
                // Once inside, V3 supplies the entry heading. A second lateral
                // launch from that heading would overshoot the target centre.
                const auto plan=plan_lane_change(*lane,*target,to.s,to.offset,entered?0.:to.heading_error,frame.vehicle->speed_mps,
                                                 settings->lane_change_lateral_acceleration_mps2,settings->lane_change_min_s,side);
                planned=plan.merge;planned_along=plan.along;planned_short=plan.shortened;
                // How long the target lane stays beside at this speed: a short room makes a gap.
                const double room_s=lane_room(*lane,*target,to.s,side,600)/std::max(1.0,frame.vehicle->speed_mps);
                return LaneChangeRequest::Target{true,to.offset,target->width,planned_along,room_s,to.heading_error,lane_change_max_heading,entered};
            },
            [&] {
                return lane_gap(frame.actors,*target,to.s,frame.front_axle+settings->front_overhang_m-target_rear_x,(now-frame.trailer_time<=200ms?lane_gap_rear_trailer_m+frame.trailer_extension_m:lane_gap_rear_cab_m),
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
        // MPPI drove the last frame: its planned path projected on the lane in use is LCC's offset reference in place
        // of the merge's, as sim_city's trajectory policy, so LCC keeps the lane (and a lane change's target) while MPPI
        // steers. A truck off the lane in use sideways keeps that lane, so MPPI's lane branch leads back to it: a lane
        // change under way has its target as the lane in use from its start, and a lane MPPI moved into on its own was
        // never confirmed above (the request waits or was withdrawn). Re-find only while the driver steers
        // or where the lane in use ends under the truck (lane_ends_under).
        int mppi_refound=0;
        const bool mppi_ref_on=mppi_driving && lane && mppi_state.answer && mppi_state.answer->path.size()>=2;
        if(mppi_ref_on) {
            const auto [x,y]=rear_point(frame);
            const auto p=lane->project(x,y,std::max(0.0,lane->progress-30),lane->progress+100);
            if(p.d>lane->width/2) {
                const double offset=lane->offset(x,y,p.s);
                const int left_to=offset>0?-1:1;
                const double front_m=frame.front_axle+settings->front_overhang_m-kinematic_axles(frame.axle_wheels,frame.grounded).rear_x;
                const bool ends=lane_ends_under(*lane,p.s,p.s+front_m,left_to,[&](double provider) {return junction_turns.lane_s(*lane,provider);});
                std::pair<std::unique_ptr<LanePath>,int> found{nullptr,0};
                if(driver_steering || ends) found=find_lane(frame);
                if(auto& [fresh,side]=found;fresh) {
                    mppi_refound=left_to;
                    std::cout<<"MPPI: the truck left path "<<lane->path_id<<" to the "<<(mppi_refound<0?"left":"right")<<" ("<<offset<<" m): lane in use path "
                             <<fresh->path_id<<" from the "<<drive_debug::side_name(side)<<" file ("<<(driver_steering?"the driver steers":"the lane ends under the truck")<<")"<<std::endl;
                    lane=std::move(fresh);lane_side=side;lane_replaced=true;mppi_off_path=0;
                } else if(mppi_off_path!=lane->path_id) {
                    mppi_off_path=lane->path_id;
                    std::cout<<"MPPI: the truck left path "<<lane->path_id<<" to the "<<(left_to<0?"left":"right")<<" ("<<offset<<" m): keeping it as the lane in use"
                             <<(lane_change.changing?" (the lane change's target)":" (no lane change to that side under way)")<<std::endl;
                }
            } else mppi_off_path=0;
            mppi_ref.project(*lane,mppi_state.answer->path);
        } else {mppi_ref.clear();mppi_off_path=0;}
        const bool mppi_handback=mppi_ref_last && !mppi_ref_on;
        mppi_ref_last=mppi_ref_on;
        const auto ref_at=[&](double s) {
            if(mppi_ref_on) if(const auto r=mppi_ref.reference(s)) return *r;
            return merge?merge->at(s):LaneMerge::Reference{0,0,0};
        };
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
        // once per lane or scene file version when a junction is within 100 m, its width chosen per case:
        // the own lane's path while the space outside the lane is taken; fixed 3 m before its start) and the speed cap through junctions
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
            // MPPI handed back while LCC steered on its path: LCC merges onto the lane in use from where the truck is.
            if(mppi_handback && lcc_state==Lcc::Active) {
                merge=LaneMerge::start(goal.s,goal.offset,goal.heading_error,frame.vehicle->speed_mps);
                std::cout<<"MPPI handed back: LCC merges onto path "<<lane->path_id<<" over "<<merge->length<<" m from "<<goal.offset<<" m"
                         <<(lane_change.changing?std::string(" (the lane change to the ")+(lane_change.changing<0?"left":"right")+" goes on)":std::string())<<std::endl;
            }
            // On the lane (the merge's path during a merge or lane change, MPPI's while it drives) and settled in it.
            fit=lane_fit(goal.offset,goal.heading_error,ref_at(goal.s).offset,lane->width,frame.vehicle->speed_mps);
        }
        // The autopilot drives: LCC keeps its lane while the truck still overlaps it and the lane goes on.
        const bool keep=pilot_mode && pilot_started && frame.vehicle->speed_mps>steer_watch.settings.standing_mps && (!lane || goal.remaining>0);
        const auto lcc_step=lcc_machine.update(lcc,bool(lane),resident,driver_steering,fit,lane_replaced,keep);
        const auto previous_lcc=lcc_step.previous;
        if(lcc_step.merge_reset) merge.reset();
        else if(lcc_step.merge_start) merge=LaneMerge::start(goal.s,goal.offset,goal.heading_error,frame.vehicle->speed_mps);
        if(merge && (merge->done(goal.s) || (lane_change.confirmed_entry && mppi_ref_on && fit.settled))) merge.reset();
        const auto change_ended=lane_change.finish(merge.has_value(),lcc_state==Lcc::Active);
        if(change_ended.side) std::cout<<"Lane change to the "<<(change_ended.side<0?"left":"right")<<(change_ended.interrupted?" interrupted":" done")<<std::endl;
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
        if(!steering && !mppi_driving) eps.reset();
        LaneMerge::Reference reference{0,0,0};
        double wheel_angle=0,wheel_rate=0;
        if(lane) {
            reference=ref_at(goal.s);
            if(lane_frame) front_offset-=axles.rear_x; // lane distances are from the rear point
            wheel_angle=goal.wheel_angle;wheel_rate=goal.wheel_rate;
            if(lateral_mpc) {
                LccMpc::Input in;
                in.enable=steering;in.speed_mps=frame.vehicle->speed_mps;
                in.lateral_error_m=goal.offset-reference.offset;in.heading_error_rad=goal.heading_error-reference.heading;
                for(int i=0;i<LccMpc::preview_points;++i) {
                    const auto s=goal.s+i*LccMpc::preview_step_m;
                    in.curvature_preview[i]=lane->curvature(s,settings->curvature_window_m)+ref_at(s).curvature;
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
                        const auto r=ref_at(s).offset+out.predicted_offset_m[i];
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
        // The planner's cap: the junction entry's Slow, approach cap or creep (junction_c9) and the low-speed
        // zone speed; a value older than 0.5 s is none, said once.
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
            // Nobody steering while driving: LCC steers, yields to the driver's stick, the driver steers off the lane,
            // or MPPI steered the last frame.
            if(pilot_started) {
                std::vector<std::string> lines;
                const bool steered=lcc && (lcc_state==Lcc::Active || lcc_state==Lcc::Yield || driver_steering || mppi_driving);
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
            const bool followed=found.id && last_lead.valid && last_lead.id==*found.id;
            if(mpc && found.id && !acc_leads::lead_given(found.gap,found.speed,frame.vehicle->speed_mps,acc_mode_last,settings->following_time_s,followed)) {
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
        const bool at_destination_stop=lead_id==stop_point_id && !turn_wait && stop_points.active() && stop_points.stop().reason==ets2_msgs::msg::StopPoint::REASON_DESTINATION;
        const bool at_lane_end=lead_id==lane_end_id && lane;
        const bool arrival_standing=pilot_mode && acc_run && acc_mpc.output().mode==AccMpc::Hold && std::abs(frame.vehicle->speed_mps)<.1 && (at_destination_stop || at_lane_end);
        // MPPI (control/mppi_drive.hpp): its controls in place of LCC's steering and the ACC's request, or why not.
        std::optional<DirectControl::Now> mppi_now;
        if(mppi_drive) {
            mppi::Frame f;
            f.drive=true;f.make_room=room && room->controlling();f.zone_detour=zone_drive && zone_drive->controlling();f.answer=mppi_state.answer.has_value();f.invalid=mppi_state.invalid;f.child_alive=mppi_state.child_alive;
            if(f.answer) {f.planner_drive=mppi_state.answer->mode=="drive";f.answer_age_s=double(steady_ns()-mppi_state.answer->stamp_ns)/1e9;}
            f.acc_run=acc_run;f.acc_mpc=mpc;f.acc_emergency=mpc && acc_mpc.output().mode==AccMpc::Emergency;
            f.lcc=lcc;f.driver_steering=driver_steering;f.relative_steering=settings->relative_steering;f.steering_feedback=std::isfinite(frame.drive->steering_applied);
            const auto why=mppi::gate(f,mppi_settings);
            if(why==mppi::Why::Drives) mppi_now=mppi_state.answer->controls.smooth_at(f.answer_age_s);
            const std::string branch=f.answer?mppi_state.answer->branch:std::string();
            if(mppi_state.changed(why)) {
                if(mppi_now) std::cout<<"MPPI drives: branch "<<branch<<", answer "<<std::lround(f.answer_age_s*1000)<<" ms old"<<std::endl;
                else {
                    std::cout<<"MPPI does not drive: "<<mppi::why_name(why);
                    if(why==mppi::Why::Stale) std::cout<<" (answer "<<std::lround(f.answer_age_s*1000)<<" ms old, at most "<<std::lround(mppi_settings.max_age_s*1000)<<")";
                    else if(why==mppi::Why::ChildExit && !mppi_state.child_error.empty()) std::cout<<" ("<<mppi_state.child_error<<")";
                    else if(why==mppi::Why::Invalid) std::cout<<" ("<<mppi_state.invalid_why<<")";
                    std::cout<<"; the ACC and LCC drive"<<std::endl;
                }
            }
            dbg.mppi={{"why",mppi::why_name(why)},{"age_s",f.answer?nlohmann::json(std::round(f.answer_age_s*1000)/1000):nlohmann::json()},{"branch",branch}};
            if(mppi_now) {
                dbg.mppi["steer"]=direct_steer(*mppi_now);dbg.mppi["accel"]=direct_accel(*mppi_now,direct_brake_max_mps2,style.accel_mps2);
                dbg.mppi["solve_ms"]=std::isfinite(mppi_state.answer->solve_ms)?nlohmann::json(mppi_state.answer->solve_ms):nlohmann::json();
            }
        }
        mppi_driving=mppi_now.has_value();
        ets2_msgs::msg::DriveCommand command;
        command.owner=owner;command.epoch=epoch;command.sequence=++sequence;
        command.sent_steady_ns=steady_ns();
        command.axes=enabled_axes;
        // The message's float32 inputs and int8 retarder step take values already clamped to
        // their range (steering [-1, 1], pedals [0, 1], step 0..5: virtual_eps, speed_pid, acc_mpc).
        // The relative steering's commands (LCC, MPPI, a maneuver below) step VirtualEps once, after the maneuvers.
        SteerCycle steer_cycle;
        command.steering=steering?float(steering_target):0.f;
        if(steering && settings->relative_steering) {
            if(!std::isfinite(frame.drive->steering_applied)) throw std::runtime_error("Applied steering feedback is unavailable");
            steer_cycle.want(SteerSource::Lcc,steering_target,steering_rate);
        } else if(!steering && steer_out.hold_wheel && lcc && !driver_steering)
            command.steering=float(wheel_hold_input(settings->relative_steering,frame.drive->steering_applied,frame.vehicle->speed_mps));
        if(mppi_now) {
            const auto held=mppi_hold.update(frame.vehicle->speed_mps,direct_accel(*mppi_now,direct_brake_max_mps2,style.accel_mps2),
                                             frame.drive->steering_applied,AccMpc::standstill_mps);
            const bool restart=mppi_state.answer->stamp_ns!=mppi_steered_stamp || held.has_value()!=mppi_held_last;
            mppi_steered_stamp=mppi_state.answer->stamp_ns;mppi_held_last=held.has_value();
            steer_cycle.want(SteerSource::Direct,held?*held:direct_steer(*mppi_now),held?0:mppi_now->rate,restart);
            if(held) dbg.mppi["held"]=*held;
        } else {mppi_hold.reset();mppi_held_last=false;}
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
            // MPPI's request goes to the allocator; one to move out of HOLD also resumes the ACC.
            if(mppi_now) {
                in.accel_request_mps2=direct_accel(*mppi_now,direct_brake_max_mps2,style.accel_mps2);
                if(dbg.vehicle_id) {
                    const auto guarded=acc_leads::protect_stopped_vehicle(in.accel_request_mps2,dbg.vehicle_gap,dbg.vehicle_speed,in.ego_speed_mps);
                    if(guarded<in.accel_request_mps2) dbg.mppi["vehicle_brake"]=guarded;
                    in.accel_request_mps2=guarded;
                }
                const bool kept_standing=arrival_standing && in.accel_request_mps2>0;
                if(kept_standing!=mppi_arrival_hold) {
                    if(kept_standing) std::cout<<"MPPI asks "<<in.accel_request_mps2<<" m/s^2 at the arrival; the truck stands until it is done"<<std::endl;
                    mppi_arrival_hold=kept_standing;
                }
                if(kept_standing) {dbg.mppi["arrival_hold"]=true;in.accel_request_mps2=0;}
                if(in.accel_request_mps2>0 && acc_mpc.output().mode==AccMpc::Hold) in.resume=true;
                const double curve_floor=clead_active?curve_lead::request_floor(clead,frame.vehicle->speed_mps,settings->curve_early_s,
                                                                          AccMpc::comfort_decel_mps2*rig_brake_factor(mass_prior_kg)):NAN;
                const bool floored=curve_floor<in.accel_request_mps2;
                if(floored!=mppi_curve_floor) {
                    if(floored) std::cout<<"MPPI braking raised for the curve: "<<curve_floor<<" m/s^2 (MPPI asked "<<in.accel_request_mps2<<", "<<clead.distance
                                         <<" m to "<<clead.speed<<" m/s at "<<frame.vehicle->speed_mps<<" m/s)"<<std::endl;
                    else std::cout<<"MPPI braking for the curve: MPPI's own again"<<std::endl;
                    mppi_curve_floor=floored;
                }
                if(floored) {dbg.mppi["curve_floor"]=curve_floor;in.accel_request_mps2=curve_floor;}
            } else {
                mppi_curve_floor=false;mppi_arrival_hold=false;
                // The stop point's line as its deceleration asks (stop_point.hpp's StopPointBrake).
                const bool was=stop_brake.on();
                const double brake=stop_brake.update(acc_run && lead.valid && lead.id==stop_point_id,lead.gap_m,frame.vehicle->speed_mps,settings->stop_margin_m,
                                                     acc_mpc.output().a_des_mps2,acc_mpc.output().mode==AccMpc::Emergency,AccMpc::comfort_decel_mps2*rig_brake_factor(mass_prior_kg));
                if(std::isfinite(brake)) in.accel_request_mps2=brake;
                if(stop_brake.on() && !was) std::cout<<"ACC braking for the stop point at "<<-brake<<" m/s^2 (the MPC asked "<<stop_brake.own()<<", "<<lead.gap_m<<" m gap at "<<frame.vehicle->speed_mps<<" m/s)"<<std::endl;
            }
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
                const bool holding=standing && (at_destination_stop || at_lane_end);
                if(holding) arrival_at=autopilot::arrival_at(at_destination_stop,lane?lane->end_reason:std::string());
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
        const bool creeping=!mppi_now && acc_run && std::isfinite(creep_end) && !(planner_line && last_stop_s<=junction.wait_line_s)
                            && !(mpc && acc_mpc.output().mode==AccMpc::Emergency)
                            && !(lead.valid && lead_id!=stop_point_id && lead_id!=lane_end_id && lead.gap_m<std::max(0.0,creep_end)+5);
        // The planner's creep (C9 junction entry, junction_yield.hpp): its yield line (reason 4) moved
        // creep_max_m on with the creep's speed as its cap (at most 1.05 m/s) and the truck within 6 m of it: the
        // same pedals, to the line given (the same exceptions).
        const double planner_creep_end=planner_line && stop_points.active() && stop_points.stop().reason==4 && planner_cap_now<=1.05 && std::isfinite(line_ahead_m)
                                       ?line_ahead_m-front_offset-settings->stop_margin_m:NAN;
        const bool planner_creeping=!mppi_now && !creeping && acc_run && std::isfinite(planner_creep_end) && planner_creep_end<=6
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
            // Not while MPPI drives: the reverse is decided on the wide turn's plan, which MPPI does not follow.
            if((!room || !room->controlling()) && !mppi_now) {
                const auto d=make_room.decide(session_t,frame.ego_x,frame.ego_y,frame.ego_yaw,hitch,v,junction.plan,junction.inside,junction.deciding,junction.turn,frame.actors);
                if(!d.text.empty()) std::cout<<"Make room: "<<d.text<<std::endl;
                if(d.call==control::MakeRoomCall::Reverse) {
                    control::ManeuverSettings ms;ms.end_gear=1;ms.park_at_end=false;ms.park_at_stop=false;
                    room=std::make_unique<control::Maneuver>(control::rig_model_for_tag_axle(lift_axle_down(frame.axle_wheels,frame.grounded,frame.lift)),ms);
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
                    steer_cycle.want(SteerSource::Maneuver,mo.steer_unit,0);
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
            const auto rig=control::rig_model_for_tag_axle(lift_axle_down(frame.axle_wheels,frame.grounded,frame.lift));
            zone_runner.set_model(rig);
            planning::ZoneRunnerInput zi;
            zi.t_s=zone_clock();zi.enabled=lane!=nullptr;zi.zone=planning::low_speed_zone_from_stop(zone_everywhere,holding);
            zi.x=frame.ego_x;zi.y=frame.ego_y;zi.yaw=frame.ego_yaw;zi.hitch=hitch;zi.front_rad=applied*rig.front_per_unit;zi.speed_mps=v;
            if(lane) {
                for(const auto& p:lane->points) if(p.s>=lane->progress-40 && p.s<=lane->progress+200) {
                    if(zi.lane.empty()) zi.lane_s0=p.s;
                    zi.lane.push_back({p.x,p.y});
                }
            }
            zi.actors=frame.actors;
            zi.driving=(zone_drive && zone_drive->controlling()) || (room && room->controlling());
            zi.barrier_stop=stop_points.active() && stop_points.stop().reason==::stop_reason::barrier;
            auto zo=zone_runner.step(zi);
            for(const auto& l:zo.log) std::cout<<l<<std::endl;
            zone_hold_s=zo.hold_s;
            if(zo.drive) {
                control::ManeuverSettings ms;ms.end_gear=1;ms.park_at_end=false;ms.park_at_stop=false;
                zone_drive=std::make_unique<control::Maneuver>(rig,ms);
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
                    steer_cycle.want(SteerSource::Maneuver,mo.steer_unit,0);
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
        if(const auto input=steer_cycle.step(eps,steer_join,frame.drive->steering_applied,frame.vehicle->speed_mps,dt,eps_settings(*settings))) command.steering=float(*input);
        // A detour that started this frame replaced MPPI's command: MPPI has handed back (the gate says so from the next frame).
        if(mppi_now && ((room && room->controlling()) || (zone_drive && zone_drive->controlling()))) {
            const auto why=room && room->controlling()?mppi::Why::MakeRoom:mppi::Why::ZoneDetour;
            if(mppi_state.changed(why)) std::cout<<"MPPI does not drive: "<<mppi::why_name(why)<<"; the maneuver drives"<<std::endl;
            dbg.mppi={{"why",mppi::why_name(why)},{"age_s",dbg.mppi.value("age_s",nlohmann::json())},{"branch",dbg.mppi.value("branch","")}};
            mppi_driving=false;
        }
        if(cruise_button.brakes(acc,cruise_speed(frame))) {command.throttle=0;command.brake=std::max(command.brake,.05f);}
        // The planner's turn signal as lever presses (the relay forwards new counts). A signal
        // the assistance turns on for a lane change (-1/1) starts the same turn signal lane change
        // as the driver's; one for a junction's turn (-2/2) does not.
        // Without a current request the assistance's own signal goes off (the planner stopped).
        if(const auto lever=signal_lever(frame,now)) turn_signals.update(signal_t(now),wanted_signal,*lever);
        command.left_signal_presses=turn_signals.left;command.right_signal_presses=turn_signals.right;
        // Each lane change's record: the planner's lane change request is MPPI's when the newest drive answer's lever
        // is that side (the planner's mppi drive publishes MPPI's lever in place of the tree's).
        {
            lane_change_log::Frame lf;
            lf.t=signal_t(now);lf.planner=wanted_signal && std::abs(*wanted_signal)==1?*wanted_signal:0;
            lf.planner_mppi=lf.planner && mppi_drive && mppi_state.answer && mppi_state.answer->mode=="drive" && mppi_state.answer->lever==lf.planner;
            lf.lever=signal;lf.lever_by=turn_signals.by;lf.started=change.start;lf.changing=lane_change.changing;lf.refound=mppi_refound;
            lf.ended=change_ended.side;lf.interrupted=change_ended.interrupted;lf.withdrawn=change.withdrawn;
            for(const auto& line:change_log.update(lf)) std::cout<<line<<std::endl;
            dbg.change_log=change_log.json();
        }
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
    }
    return ending(End::Stopped,"node_stopped");
}

}  // namespace drive_speed
