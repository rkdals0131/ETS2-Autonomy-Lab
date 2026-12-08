#pragma once
// Why the assistance turned off, without a recording (drive_speed): the control loop's last
// keep_s seconds at one sample per period_s in a ring, written with the reason as one JSON line
// per session end to the event file (the launcher: <session log dir>/disengage.jsonl), and a
// summary line for drive.log. No ROS here.
// Reasons: driver_takeover (the loader released on the driver's input), driver_brake,
// driver_steering, cruise_button_off, cruise_button_reengage, axes_disabled, lane_end,
// game_paused, relay_release (another release reason from the relay), node_stopped, acc_fault
// (the ACC MPC's output was not finite, acc_mpc.hpp), error
// (an exception: lost state, lost lane, a failed arm, ...); autopilot mode (autopilot.hpp) adds
// pad_button_off (the pad's combination pressed again), autopilot_start_failed (the start sequence
// or the wait for the lane failed, "not on a lane" standing off it; the detail says why),
// destination_arrived (stopped at the destination or the route's end, the parking brake set: the
// driver takes over) and autopilot_no_lane (P1-16: nobody steered while driving, stopped and parked);
// its lane_end comes after the parking brake too (the detail: where, the parking brake). The yard mode
// (S43, gt_drive_node.cpp's yard_drive) ends yard_done, yard_failed, yard_aborted (the maneuver saw the
// driver), yard_cancelled (the start button, the switch), yard_idle (the task's conditions are gone),
// yard_waiting (the session waits for the player: the spot's choice, a start it did not take) or
// yard_ready (the exit done on a lane: the autopilot starts at once); the detail is the session's reason.
// The yard mode keeps its whole epoch (up to kYardKeepS) and adds per sample the maneuver's part ("yard":
// the measured and the planned hitch angle, the follower's errors, where on the plan, the phase and why,
// the plan and its replans, and the steering unit the follower wants: `steering` is VirtualEps's rate
// command, not a position).
#include "stop_reason.hpp"
#include <nlohmann/json.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <deque>
#include <optional>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>

struct DisengageYardSample {
    double hitch=NAN,planned_hitch=NAN;           // rad: measured (tractor - trailer yaw), the plan's at the follower's point
    double hitch_error=NAN,yaw_error=NAN,lateral=NAN,remaining=NAN;   // the follower's (rad, rad, m, m)
    double want_steer=NAN;                        // the follower's wanted applied steering unit
    std::string state,phase,reason;               // the maneuver's state, the follower's phase, why it waits or ended
    std::uint64_t plan_id=0;int replans=0;
    std::size_t segment=0,point=0;int direction=0;
};

struct DisengageSample {
    double t=0;                                   // s since the session armed
    double speed=0,set_speed=0,target_speed=0;    // m/s
    double accel_target=NAN;int acc_mode=-1;      // MPC (NaN/-1 with the PID)
    double throttle=0,brake=0,steering=0,steering_applied=NAN;    // command, applied steering
    double driver_throttle=0,driver_brake=0,driver_steering=0;    // the driver's inputs
    int lcc=0;                                    // 0 off, 1 steering, 2 yields, 3 searching
    double lane_offset=NAN,heading_error=NAN,lane_remaining=NAN;  // m, rad, m
    int lane_change=0;                            // -1/1 while changing lanes
    double lead_gap=NAN,lead_speed=NAN;           // m, m/s (NaN without a lead)
    double cruise=NAN;                            // the game's cruise speed (0 off, NaN unknown)
    int axes=0;                                   // axes the relay reports armed
    double state_age_ms=0;                        // the older of drive and vehicle state
    // drive_speed's reasons (drive_debug.hpp, P1-10): the cap that set the speed (its winner) and
    // the lead the ACC followed (lead, lane_end, stop_line; "" none), the lane in use (path, revision,
    // which file, the reference point's distance to it) and why the followed file did not continue
    // it, and the planner's stop point (reason, the line ahead of the reference point).
    std::string limit,lead_kind;
    long long lane_path_id=0,lane_revision=0;int lane_side=0;double lane_distance=NAN;
    std::string file_problem;
    int stop_reason=0;double stop_ahead=NAN;
    // Turn conflicts (docs/43, junction_turn.hpp; written only when turn_plan is set): the decision's plan,
    // the vehicle it decides on, how long the truck stood at the wait, and the interaction's phase.
    std::string turn_plan,turn_phase;uint64_t turn_vehicle=0;double turn_waited_s=NAN;
    std::optional<DisengageYardSample> yard;
};

class DisengageLog {
public:
    static constexpr double kKeepS=10,kYardKeepS=900;
    explicit DisengageLog(std::string file,double keep_s=kKeepS,double period_s=.1):file_(std::move(file)),keep_s_(keep_s),period_s_(period_s) {}
    // A session starts: the ring empties and keeps keep_s from now on.
    void start(double set_speed,double keep_s=kKeepS) {history_.clear();set_speed_=set_speed;keep_s_=keep_s;started_=std::chrono::system_clock::now();}
    void sample(const DisengageSample& s) {
        if(!history_.empty() && s.t-history_.back().t<period_s_-1e-9) return;
        history_.push_back(s);
        while(history_.size()>1 && history_.back().t-history_.front().t>keep_s_) history_.pop_front();
    }
    const std::deque<DisengageSample>& history() const {return history_;}
    // The line for the event file (also written there when the file is set).
    nlohmann::json event(const std::string& reason,const std::string& detail,const nlohmann::json& at_end={}) const {
        nlohmann::json samples=nlohmann::json::array();
        const auto text=[](const std::string& v) {return v.empty()?nlohmann::json(nullptr):nlohmann::json(v);};
        for(const auto& s:history_) {samples.push_back({
            {"t",round(s.t,2)},{"speed",round(s.speed,2)},{"set_speed",round(s.set_speed,2)},{"target_speed",round(s.target_speed,2)},
            {"accel_target",round(s.accel_target,3)},{"acc_mode",s.acc_mode},{"throttle",round(s.throttle,3)},{"brake",round(s.brake,3)},
            {"steering",round(s.steering,4)},{"steering_applied",round(s.steering_applied,4)},{"driver_throttle",round(s.driver_throttle,3)},
            {"driver_brake",round(s.driver_brake,3)},{"driver_steering",round(s.driver_steering,4)},{"lcc",s.lcc},{"lane_offset",round(s.lane_offset,3)},
            {"heading_error",round(s.heading_error,4)},{"lane_remaining",round(s.lane_remaining,1)},{"lane_change",s.lane_change},
            {"lead_gap",round(s.lead_gap,1)},{"lead_speed",round(s.lead_speed,2)},{"cruise",round(s.cruise,2)},{"axes",s.axes},
            {"state_age_ms",round(s.state_age_ms,0)},
            {"limit",text(s.limit)},{"lead_kind",text(s.lead_kind)},
            {"lane_path_id",s.lane_path_id?nlohmann::json(s.lane_path_id):nlohmann::json(nullptr)},{"lane_revision",s.lane_path_id?nlohmann::json(s.lane_revision):nlohmann::json(nullptr)},
            {"lane_side",s.lane_side},{"lane_distance",round(s.lane_distance,3)},{"file_problem",text(s.file_problem)},
            {"stop_reason",s.stop_reason},{"stop_ahead",round(s.stop_ahead,1)}});
            if(!s.turn_plan.empty()) {
                auto& last=samples.back();
                last["turn_plan"]=s.turn_plan;last["turn_phase"]=text(s.turn_phase);
                last["turn_vehicle"]=s.turn_vehicle?nlohmann::json(s.turn_vehicle):nlohmann::json(nullptr);last["turn_waited_s"]=round(s.turn_waited_s,1);
            }
            if(s.yard) {
                const auto& y=*s.yard;
                const auto deg=[&](double rad) {return round(rad*180/3.14159265358979323846,2);};
                samples.back()["yard"]={{"hitch_deg",deg(y.hitch)},{"planned_hitch_deg",deg(y.planned_hitch)},{"hitch_error_deg",deg(y.hitch_error)},
                                        {"yaw_error_deg",deg(y.yaw_error)},{"lateral_m",round(y.lateral,3)},{"remaining_m",round(y.remaining,2)},
                                        {"want_steer",round(y.want_steer,4)},{"state",text(y.state)},{"phase",text(y.phase)},{"reason",text(y.reason)},
                                        {"plan_id",y.plan_id},{"replans",y.replans},{"segment",y.segment},{"point",y.point},{"direction",y.direction}};
            }
        }
        return {{"time",stamp(std::chrono::system_clock::now())},{"session_start",stamp(started_)},{"event","disengaged"},{"reason",reason},
                {"detail",detail},{"armed_s",history_.empty()?nlohmann::json(nullptr):nlohmann::json(round(history_.back().t,1))},
                {"set_speed_kmh",round(set_speed_*3.6,1)},{"at_end",at_end},{"history",samples}};
    }
    // Writes the event (when the file is set) and returns the summary line: the reason, how long
    // it was armed, and the last 2 s of the driver's inputs, LCC, the lead and the state age.
    std::string write(const std::string& reason,const std::string& detail,const nlohmann::json& at_end={}) {
        std::string problem;
        if(!file_.empty()) {
            std::ofstream out(file_,std::ios::app);
            if(out) out<<event(reason,detail,at_end).dump()<<'\n';
            if(!out) problem=" (could not write "+file_+")";
        }
        return summary(reason,detail)+problem;
    }
    std::string summary(const std::string& reason,const std::string& detail) const {
        std::ostringstream line;line<<std::fixed<<std::setprecision(1);
        line<<"Disengaged: "<<reason;
        if(!detail.empty()) line<<" ("<<detail<<")";
        if(history_.empty()) {line<<", before any control frame";return line.str();}
        const auto& last=history_.back();
        double throttle=0,brake=0,steering=0,age=0;int searching=0;
        for(const auto& s:history_) if(last.t-s.t<=2) {
            throttle=std::max(throttle,s.driver_throttle);brake=std::max(brake,s.driver_brake);steering=std::max(steering,std::abs(s.driver_steering));
            age=std::max(age,s.state_age_ms);searching+=s.lcc==3;
        }
        line<<" after "<<last.t<<" s at "<<last.speed*3.6<<" km/h; last 2 s: driver throttle "<<std::setprecision(2)<<throttle<<" brake "<<brake
            <<" steering "<<steering<<std::setprecision(1)<<", LCC "<<(last.lcc==1?"steering":last.lcc==2?"yields":last.lcc==3?"searching":"off");
        if(searching) line<<" (searching "<<searching<<" samples)";
        if(std::isfinite(last.lead_gap)) line<<", lead "<<last.lead_gap<<" m";
        // The reasons (drive_debug.hpp): what set the speed, the lane in use, a file that did not
        // continue it in the last 2 s, the stop point.
        if(!last.limit.empty()) line<<", speed set by "<<last.limit;
        if(last.lane_path_id) line<<", lane path "<<last.lane_path_id<<" revision "<<last.lane_revision<<(last.lane_side<0?" (left file)":last.lane_side>0?" (right file)":"");
        std::string file_problem;
        for(const auto& s:history_) if(last.t-s.t<=2 && !s.file_problem.empty()) file_problem=s.file_problem;
        if(!file_problem.empty()) line<<", lane file: "<<file_problem;
        if(last.stop_reason) line<<", stop point "<<stop_name(last.stop_reason)<<(std::isfinite(last.stop_ahead)?" "+std::to_string(std::lround(last.stop_ahead))+" m ahead":std::string());
        if(last.yard) {
            const auto& y=*last.yard;
            line<<", yard plan "<<y.plan_id<<" "<<y.state<<"/"<<y.phase<<" (replans "<<y.replans<<")";
            if(std::isfinite(y.hitch)) line<<", hitch "<<y.hitch*180/3.14159265358979323846<<" deg";
            if(std::isfinite(y.planned_hitch)) line<<" (plan "<<y.planned_hitch*180/3.14159265358979323846<<")";
            if(!y.reason.empty()) line<<": "<<y.reason;
        }
        line<<", state age max "<<std::setprecision(0)<<age<<" ms";
        if(!file_.empty()) line<<"; "<<history_.size()<<" samples in "<<file_;
        return line.str();
    }
private:
    static const char* stop_name(int reason) {return stop_reason::words(reason);}
    static nlohmann::json round(double v,int digits) {
        if(!std::isfinite(v)) return nullptr;
        const double f=std::pow(10.0,digits);return std::round(v*f)/f;
    }
    static std::string stamp(std::chrono::system_clock::time_point t) {
        const auto c=std::chrono::system_clock::to_time_t(t);std::tm local{};
#ifdef _WIN32
        localtime_s(&local,&c);
#else
        localtime_r(&c,&local);
#endif
        const auto ms=std::chrono::duration_cast<std::chrono::milliseconds>(t.time_since_epoch()).count()%1000;
        std::ostringstream out;out<<std::put_time(&local,"%Y-%m-%dT%H:%M:%S")<<'.'<<std::setw(3)<<std::setfill('0')<<ms;
        return out.str();
    }
    std::string file_;double keep_s_,period_s_;
    std::deque<DisengageSample> history_;double set_speed_=0;
    std::chrono::system_clock::time_point started_{};
};
