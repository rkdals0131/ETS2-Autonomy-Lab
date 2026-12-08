#pragma once
// MPPI driving the truck in drive_speed (mppi_drive): the planner's MPPI child answers on
// /ets2/planning/mppi (std_msgs/String, one JSON object; planner/mppi_child.hpp writes them):
//   {"kind": "answer", "mode": "shadow" | "drive", "stamp_ns": <steady ns of the scene>, "t": <scene t>,
//    "solve_ms": <the child's answer time>, "branch": "lane/go", "lever": -1 | 0 | 1,
//    "controls": {"dt": 0.1, "steer": [applied units from the scene's time], "accel": [m/s^2 per dt]}}
//   {"kind": "child", "state": "started" | "exited" | "start_failed", "error": "..."}
// The gate decides each frame whether MPPI's controls drive (MppiWhy::Drives) or why the ACC and LCC
// drive instead; the controls are then applied as sim_city --direct-control does (direct_control.hpp).
#include "control/direct_control.hpp"
#include <nlohmann/json.hpp>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace mppi {

struct Answer {
    int64_t stamp_ns=0;double t=0,solve_ms=NAN;
    std::string mode,branch;int lever=0;
    DirectControl controls;   // t0 0: seconds after stamp_ns
};

// An answer message's answer, or nullopt and why (invalid controls: fewer than two steering points, no
// request, a dt that is not positive, a value that is not finite).
inline std::optional<Answer> answer_from(const nlohmann::json& m,std::string& why) {
    try {
        if(!m.is_object() || m.value("kind","")!="answer") {why="not an answer";return std::nullopt;}
        Answer a;
        a.stamp_ns=m.at("stamp_ns").get<int64_t>();a.t=m.value("t",0.0);
        a.solve_ms=m.contains("solve_ms") && m.at("solve_ms").is_number()?m.at("solve_ms").get<double>():NAN;
        a.mode=m.value("mode","");a.branch=m.value("branch","");a.lever=m.value("lever",0);
        if(!m.contains("controls") || !m.at("controls").is_object()) {why="no controls";return std::nullopt;}
        const auto& u=m.at("controls");
        if(!a.controls.set(0.0,u.value("dt",0.0),u.value("steer",std::vector<double>{}),u.value("accel",std::vector<double>{}))) {why="invalid controls";return std::nullopt;}
        return a;
    } catch(const std::exception& e) {why=std::string("unreadable: ")+e.what();return std::nullopt;}
}

enum class Why {Drives,Off,NotDriveMode,ChildExit,NoAnswer,Invalid,Stale,AccOff,AccNotMpc,AccEmergency,LccOff,DriverSteering,AbsoluteSteering,NoSteeringFeedback};
inline const char* why_name(Why w) {
    switch(w) {
        case Why::Drives: return "drives";
        case Why::Off: return "off";
        case Why::NotDriveMode: return "planner_not_in_drive";
        case Why::ChildExit: return "child_exit";
        case Why::NoAnswer: return "no_answer";
        case Why::Invalid: return "invalid";
        case Why::Stale: return "stale";
        case Why::AccOff: return "acc_off";
        case Why::AccNotMpc: return "acc_not_mpc";
        case Why::AccEmergency: return "acc_emergency";
        case Why::LccOff: return "lcc_off";
        case Why::DriverSteering: return "driver_steering";
        case Why::AbsoluteSteering: return "absolute_steering";
        case Why::NoSteeringFeedback: return "no_steering_feedback";
    }
    return "?";
}

// One frame's facts. answer_age_s: now minus the answer's scene time; child_alive: no "exited" or
// "start_failed" since the last "started" or answer; invalid: the last message was an answer that did not
// parse (newer than the answer kept); acc_run: drive_speed's ACC runs this frame (armed, not taken back, the
// autopilot's start done); lcc: the steering axis is armed and not taken back.
struct Frame {
    bool drive=false;bool answer=false;bool planner_drive=false;bool invalid=false;bool child_alive=true;double answer_age_s=INFINITY;
    bool acc_run=false,acc_mpc=false,acc_emergency=false;
    bool lcc=false,driver_steering=false,relative_steering=false,steering_feedback=false;
};
struct Settings {double max_age_s=.3;};

// The first reason in this order that the ACC and LCC drive, else Drives.
inline Why gate(const Frame& f,const Settings& s) {
    if(!f.drive) return Why::Off;
    if(!f.child_alive) return Why::ChildExit;
    if(f.invalid) return Why::Invalid;
    if(!f.answer) return Why::NoAnswer;
    if(!f.planner_drive) return Why::NotDriveMode;
    if(!(f.answer_age_s<=s.max_age_s) || f.answer_age_s<-s.max_age_s) return Why::Stale;
    if(!f.acc_run) return Why::AccOff;
    if(!f.acc_mpc) return Why::AccNotMpc;
    if(f.acc_emergency) return Why::AccEmergency;
    if(!f.lcc) return Why::LccOff;
    if(f.driver_steering) return Why::DriverSteering;
    if(!f.relative_steering) return Why::AbsoluteSteering;
    if(!f.steering_feedback) return Why::NoSteeringFeedback;
    return Why::Drives;
}

// What drive_speed keeps between frames: the answer in use, the child's state, and the reason last said (to
// log each change once).
struct State {
    std::optional<Answer> answer;bool invalid=false;std::string invalid_why;bool child_alive=true;std::string child_error;
    Why said=Why::Off;bool said_once=false;
    // A message from /ets2/planning/mppi.
    void receive(const nlohmann::json& m) {
        const std::string kind=m.is_object()?m.value("kind",""):"";
        if(kind=="child") {
            const std::string state=m.value("state","");
            child_alive=state=="started";child_error=m.value("error","");
            if(!child_alive) answer.reset();
            return;
        }
        std::string why;
        if(auto a=answer_from(m,why)) {answer=std::move(a);invalid=false;invalid_why.clear();child_alive=true;}
        else {invalid=true;invalid_why=why;}
    }
    // Whether the reason changed since the last call (the caller logs it then).
    bool changed(Why now) {
        const bool c=!said_once || now!=said;
        said=now;said_once=true;
        return c;
    }
};

} // namespace mppi
