#pragma once
// The neural policy driving the truck in drive_speed (neural_drive): the planner's neural policy child answers on
// /ets2/planning/neural (std_msgs/String, one JSON object; planner/neural_child.hpp writes them):
//   {"kind": "answer", "mode": "shadow" | "drive", "stamp_ns": <steady ns of the scene>, "t": <scene t>,
//    "solve_ms": <the child's answer time>, "branch": "lane/go", "lever": -1 | 0 | 1,
//    "controls": {"dt": 0.1, "steer": [applied units from the scene's time], "accel": [m/s^2 per dt]},
//    "traj": [[t, x, y, yaw, v], ...], "pose": [x, y, yaw]}
//   {"kind": "child", "state": "started" | "exited" | "start_failed", "error": "..."}
// The gate decides each frame whether the neural policy's controls drive (Why::Drives) or why the ACC and LCC
// drive instead; the controls are then applied as sim_city --direct-control does (direct_control.hpp).
#include "control/direct_control.hpp"
#include <nlohmann/json.hpp>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace neural {

struct Answer {
    int64_t stamp_ns=0;double t=0,solve_ms=NAN;
    std::string mode,branch;int lever=0;
    DirectControl controls;   // t0 0: seconds after stamp_ns
    // The planned drive axle path in the world (the answer's "traj" rows [t, x, y, yaw, v] in the frame of its
    // "pose" [x, y, yaw], the scene's drive axle), in increasing time; empty without both.
    struct Point {double t,x,y;};
    std::vector<Point> path;
};

// The "traj" rows moved from the frame of pose into the world; rows that are not five finite numbers or not later
// than the last are dropped.
inline std::vector<Answer::Point> world_path(const nlohmann::json& rows,const nlohmann::json& pose) {
    std::vector<Answer::Point> out;
    if(!rows.is_array() || !pose.is_array() || pose.size()<3 || !pose[0].is_number() || !pose[1].is_number() || !pose[2].is_number()) return out;
    const double x0=pose[0].get<double>(),y0=pose[1].get<double>(),yaw=pose[2].get<double>(),c=std::cos(yaw),s=std::sin(yaw);
    for(const auto& r:rows) {
        if(!r.is_array() || r.size()<5 || !r[0].is_number() || !r[1].is_number() || !r[2].is_number()) continue;
        const double t=r[0].get<double>(),px=r[1].get<double>(),py=r[2].get<double>();
        if(!std::isfinite(t) || !std::isfinite(px) || !std::isfinite(py) || (!out.empty() && t<=out.back().t)) continue;
        out.push_back({t,x0+px*c-py*s,y0+px*s+py*c});
    }
    return out;
}

// An answer message's answer, or nullopt and why (invalid controls: fewer than two steering points, no
// request, a dt that is not positive, a value that is not finite).
inline std::optional<Answer> answer_from(const nlohmann::json& m,std::string& why) {
    try {
        if(!m.is_object() || m.value("kind","")!="answer") {why="not an answer";return std::nullopt;}
        Answer a;
        a.stamp_ns=m.at("stamp_ns").get<int64_t>();a.t=m.value("t",0.0);
        a.solve_ms=m.contains("solve_ms") && m.at("solve_ms").is_number()?m.at("solve_ms").get<double>():NAN;
        a.mode=m.value("mode","");a.branch=m.value("branch","");a.lever=m.value("lever",0);
        if(m.contains("traj") && m.contains("pose")) a.path=world_path(m.at("traj"),m.at("pose"));
        if(!m.contains("controls") || !m.at("controls").is_object()) {why="no controls";return std::nullopt;}
        const auto& u=m.at("controls");
        if(!a.controls.set(0.0,u.value("dt",0.0),u.value("steer",std::vector<double>{}),u.value("accel",std::vector<double>{}))) {why="invalid controls";return std::nullopt;}
        return a;
    } catch(const std::exception& e) {why=std::string("unreadable: ")+e.what();return std::nullopt;}
}

enum class Why {Drives,Off,MakeRoom,ZoneDetour,NotDriveMode,ChildExit,NoAnswer,Invalid,Stale,AccOff,AccNotMpc,AccEmergency,LccOff,DriverSteering,AbsoluteSteering,NoSteeringFeedback,NoLane,TollPlaza};
inline const char* why_name(Why w) {
    switch(w) {
        case Why::TollPlaza: return "toll_plaza";
        case Why::NoLane: return "no_lane";
        case Why::Drives: return "drives";
        case Why::Off: return "off";
        case Why::MakeRoom: return "make_room";
        case Why::ZoneDetour: return "zone_detour";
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
// autopilot's start done); lcc: the steering axis is armed and not taken back (LCC's own state, Search included, is
// no reason: the neural policy steers itself); make_room, zone_detour: that maneuver drives the truck (it reverses or leaves the
// lane, which the neural policy's forward lane branches do not).
struct Frame {
    bool drive=false;bool make_room=false,zone_detour=false;bool answer=false;bool planner_drive=false;bool invalid=false;bool child_alive=true;double answer_age_s=INFINITY;
    bool acc_run=false,acc_mpc=false,acc_emergency=false,toll_plaza=false;
    bool lcc=false,driver_steering=false,relative_steering=false,steering_feedback=false,no_lane=false;
};
struct Settings {double max_age_s=.3;};

// The first reason in this order that the ACC and LCC drive, else Drives.
inline Why gate(const Frame& f,const Settings& s,bool zone_hold=false) {
    if(!f.drive) return Why::Off;
    if(f.make_room) return Why::MakeRoom;
    // 우회 기동을 시작하기 전에도 정지 요청은 ACC가 맡는다.
    if(f.zone_detour || zone_hold) return Why::ZoneDetour;
    if(f.toll_plaza) return Why::TollPlaza;
    if(f.no_lane) return Why::NoLane;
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
    // A message from /ets2/planning/neural.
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
        else {answer.reset();invalid=true;invalid_why=why;}
    }
    // Whether the reason changed since the last call (the caller logs it then).
    bool changed(Why now) {
        const bool c=!said_once || now!=said;
        said=now;said_once=true;
        return c;
    }
};

// The planner's view of the neural policy's lever (planning::Context::planner_lever in neural drive): the newest answer's lever
// (-1, 0, 1; an answer without one counts as 0) while its scene is at most max_age_s old (drive_speed's gate,
// Settings::max_age_s), none after an answer with an error or the child's exit.
struct LeverWatch {
    std::optional<int> lever;int64_t stamp_ns=0;std::string branch;
    void receive(const nlohmann::json& m) {
        const std::string kind=m.is_object()?m.value("kind",""):"";
        if(kind=="child") {lever.reset();return;}
        if(kind!="answer" || m.contains("error") || !m.contains("stamp_ns") || !m.at("stamp_ns").is_number_integer()) {lever.reset();return;}
        const auto& l=m.contains("lever")?m.at("lever"):nlohmann::json(0);
        const int side=l.is_number()?l.get<int>():0;
        lever=side<0?-1:side>0?1:0;stamp_ns=m.at("stamp_ns").get<int64_t>();branch=m.value("branch","");
    }
    std::optional<int> at(int64_t now_ns,const Settings& s) const {
        if(!lever) return std::nullopt;
        const double age=double(now_ns-stamp_ns)/1e9;
        return age<=s.max_age_s && age>=-s.max_age_s?lever:std::nullopt;
    }
};

} // namespace neural
