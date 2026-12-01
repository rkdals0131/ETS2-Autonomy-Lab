#pragma once
// Stop signs (P2-8, contract C4: the junction event's stop_sign, docs/32 and docs/39). At a junction
// with a stop sign facing the path the truck comes to a full stop at the junction's stop position
// (Junction::stop_s, the yield's: its stop_line_s, else before its first conflict point, world.hpp's
// junction_conflict_stops, else its s), and then the yield decision
// (junction_yield.hpp, stop reason 4) decides when to go: at once when no flow it watches overlaps.
// A function of the world model, the settings and the previous tick's decision, as junction_yield.hpp.
// No ROS here.
//
// Which junction: the nearest by stop position with a stop sign whose stop position the front bumper
// (path_s + gap_front_m) has not passed and is within range_m (250 m, the lights' range: 1.3 m/s^2
// from 90 km/h, so the ACC's approach to the stop point starts on time); the one being stopped for
// (the previous decision's stop) stays while the front bumper is up to passed_m past it (a stop that
// runs a little long).
// The stop (stop: true, reason "stopping", StopPoint reason 5 at that stop position):
//   new: not taken when it needs more than decel_mps2 (v^2 / (2 (d - stop_margin_m)), d the front
//     bumper's distance to the stop position; the yield's and SignalStop's "too close to stop"):
//     reason "too close to stop", the truck goes through. Checked every tick until taken or passed.
//   taken: held however close, until the stop is made.
//   made: the truck below stopped_mps (0.3 m/s) for hold_s (1.0 s) with the front bumper within
//     near_m (6 m: drive_speed stops it stop_margin_m, 2 m, before the stop position) of the stop
//     position or past it. A stop farther back (behind a queue) does not count: the truck stops
//     again at the line.
// Once made, that junction is done: the stop sign never stops the truck there again (the yield may,
// with its own reason), and the status says "stopped, checking the junction" until the front bumper
// passes the stop position. A done junction (by prefab uid: a new path from the provider moves s) is
// kept while a junction of that prefab is not passed_m behind the front bumper, and forget_s (5 s)
// after (a lane file read that fails for a moment does not ask for a second stop).
#include "planning/junction_yield.hpp"
#include "planning/world.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace planning {

struct StopSignSettings {
    double range_m=250;
    double stopped_mps=.3,hold_s=1;
    double near_m=6,passed_m=2;
    double decel_mps2=2.5,stop_margin_m=2;
    double forget_s=5;
};

struct StopSignDecision {
    bool stop=false;
    bool junction=false;            // a junction with a stop sign ahead (the fields below are its)
    double s=NAN;                   // its stop position (provider arc length)
    uint64_t prefab_uid=0;
    double distance_m=NAN;          // front bumper to the stop position
    std::string reason;             // "stopping", "stopped, checking the junction", "too close to stop"; "" without one
    double still_since=NAN;         // the truck stopped near the stop position since (World::t), NaN otherwise
    // The junctions where the stop was made (prefab uid) and when each was last ahead (World::t).
    std::vector<std::pair<uint64_t,double>> done;
    bool made(uint64_t uid) const {
        return std::any_of(done.begin(),done.end(),[uid](const auto& d) {return d.first==uid;});
    }
};

inline StopSignDecision stop_sign(const World& w,const StopSignSettings& s,const StopSignDecision& previous) {
    StopSignDecision out;
    out.done=previous.done;
    const double front=w.path_s+w.gap_front_m,v=std::abs(w.speed);
    if(w.lane && w.lane->points.size()>=2)
        for(auto& [uid,seen]:out.done)
            for(const auto& j:w.junctions)
                if(j.prefab_uid==uid && front<=j.stop_s()+s.passed_m) {seen=w.t;break;}
    std::erase_if(out.done,[&](const auto& d) {return w.t-d.second>s.forget_s;});
    if(!w.lane || w.lane->points.size()<2) return out;
    std::vector<const Junction*> order;
    for(const auto& j:w.junctions) if(j.stop_sign) order.push_back(&j);
    std::stable_sort(order.begin(),order.end(),[](const Junction* a,const Junction* b) {return a->stop_s()<b->stop_s();});
    for(const auto* j:order) {
        const double stop=j->stop_s();
        const bool held=previous.stop && previous.prefab_uid==j->prefab_uid;
        if(!std::isfinite(stop) || front>stop+(held?s.passed_m:0)) continue;     // passed
        if(stop-front>s.range_m) return out;                                    // the nearest is beyond the range
        out.junction=true;out.s=stop;out.prefab_uid=j->prefab_uid;out.distance_m=stop-front;
        if(out.made(j->prefab_uid)) {out.reason="stopped, checking the junction";return out;}
        if(!held) {
            const double margin=out.distance_m-s.stop_margin_m;
            const double decel=margin>0?v*v/(2*margin):v<.1?0:INFINITY;
            if(decel>s.decel_mps2) {out.reason="too close to stop";return out;}
        }
        out.stop=true;out.reason="stopping";
        if(v<s.stopped_mps && out.distance_m<=s.near_m) {
            out.still_since=held && std::isfinite(previous.still_since)?previous.still_since:w.t;
            if(w.t-out.still_since>=s.hold_s) {
                out.done.push_back({j->prefab_uid,w.t});
                out.stop=false;out.still_since=NAN;out.reason="stopped, checking the junction";
            }
        }
        return out;
    }
    return out;
}

// The stop sign's stop on the lane files beside the followed one: the yield's rule
// (yield_side_stop_lines: the same prefab's junction whose stop position is the nearest to this one,
// within side_match_m). Empty without a stop.
inline std::vector<SideStopLine> stop_sign_side_stop_lines(const World& w,const StopSignDecision& d,const YieldSettings& settings) {
    YieldDecision as_yield;
    as_yield.stop=d.stop;as_yield.s=d.s;as_yield.prefab_uid=d.prefab_uid;
    return yield_side_stop_lines(w,as_yield,settings);
}

} // namespace planning
