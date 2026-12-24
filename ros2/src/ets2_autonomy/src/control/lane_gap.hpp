#pragma once
// The lane change gap rule, one function for drive_speed (the executor: its turn signal lane
// change waits on it) and the planner's world model (planning/world.hpp: WaitGap, LaneFree), so
// the shadow planner says "gap free" exactly when the executor would start. The executor's
// numbers are the rule: the caller gives the reference point's lane distance s on the target
// lane and the truck's front and rear from it (drive_speed: the rear point, the front bumper,
// 15 m behind with a trailer, 3 m without).
// A lane change waits for a gap on the target lane: nobody beside the truck, the vehicle ahead
// at least 5 m + 0.5 s + 3 s of closing ahead of the front bumper, the one behind at least
// 5 m + 3 s of its closing behind the rear (trailer included). Vehicles within 200 m along the
// lane, in it (centre within half the lane plus half the vehicle's width of the centre line),
// going its way and on its level count; the first one in the traffic list that is too close
// is the answer.
// A vehicle on another level (an overpass, or the road under the truck's bridge) crosses the
// lane in plan view: its underside is more than 4 m from the road height expected there, the
// truck's height carried along the current grade. Road surfaces of grade-separated crossings
// are 6 m or more apart; the grade's error over a crest is about 1 m at 80 m and 2-3 m at
// 150 m. Without heights (core before 0.47.1) none is. No ROS here.
#include "path_following.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

// A vehicle of the traffic (GT today): centre (ROS world), heading, speed along it, size; z the
// centre height and height its height, NaN when unknown. An AI trailer is an object of its own
// (core 0.65.0): towed_by is the id of the vehicle or trailer in front of it, 0 for a vehicle.
// Every rule here treats it as one more box (the gap sees the trailer beside the truck).
// accel: along the heading (m/s^2, TrafficState.accel_mps2; NaN unknown); parked: the GT's kind is
// parked_vehicle or parked_trailer. Both only for the predictions of docs/43 (prediction/predict.hpp).
struct TrafficObject {uint64_t id;double x,y,yaw,speed,length,width,z=NAN,height=NAN;uint64_t towed_by=0;double accel=NAN;bool parked=false;uint8_t blinker_state=128;};

// The front vehicle of the combination id belongs to (a trailer's tractor; a vehicle itself):
// towed_by followed through objects, at most 8 links.
inline uint64_t combination_of(const std::vector<TrafficObject>& objects,uint64_t id) {
    for(int link=0;link<8;++link) {
        const auto it=std::find_if(objects.begin(),objects.end(),[&](const TrafficObject& o){return o.id==id;});
        if(it==objects.end() || !it->towed_by) return id;
        id=it->towed_by;
    }
    return id;
}

inline constexpr double other_level_m=4;
// underside_z: the vehicle's underside height (NaN unknown: the truck's level); ego_z: the truck's
// height; grade: rad (NaN unknown: level); ahead: distance from the truck to the vehicle along the
// truck's way.
inline bool other_level_at(double underside_z,double ego_z,double grade,double ahead,double level_m=other_level_m) {
    if(!std::isfinite(underside_z) || !std::isfinite(ego_z)) return false;
    const double road=ego_z+std::tan(std::isfinite(grade)?grade:0.0)*ahead;
    return std::abs(underside_z-road)>level_m;
}
inline bool other_level(const TrafficObject& a,double ego_z,double grade,double ahead) {
    if(!std::isfinite(a.z) || !std::isfinite(a.height)) return false;
    return other_level_at(a.z-a.height/2,ego_z,grade,ahead);
}

struct LaneGap {
    enum Kind {Free,Ahead,Behind,Beside};
    Kind kind=Free;
    double distance=0;  // m, ahead of the front bumper or behind the rear (Ahead, Behind)
    uint64_t id=0;      // the vehicle in the way
    double speed=NAN;   // its speed, m/s (S49: the lane change's gap making, lane_change_request.hpp)
    bool free() const {return kind==Free;}
    // Without the distance (the planner's note, which must not change every metre).
    const char* what() const {return kind==Ahead?"vehicle ahead":kind==Behind?"vehicle behind":kind==Beside?"vehicle beside":"";}
};

// drive_speed's wait text: "vehicle ahead at 23 m" (whole metres, truncated), "" when free.
inline std::string lane_gap_text(const LaneGap& g) {
    if(g.kind==LaneGap::Ahead || g.kind==LaneGap::Behind) return std::string(g.what())+" at "+std::to_string(int(g.distance))+" m";
    return g.what();
}

// The room from the front bumper to a vehicle ahead and from the rear end to one behind (m).
inline double gap_ahead_m(double speed,double other) {return 5+.5*speed+3*std::max(0.0,speed-other);}
inline double gap_behind_m(double speed,double other) {return 5+3*std::max(0.0,other-speed);}

// The vehicles that go the truck's way on target within 200 m of s: f(vehicle, its lane distance less s),
// until f returns true.
template<class F>
void lane_traffic(const std::vector<TrafficObject>& objects,const LanePath& target,double s,double ego_z,double grade,F&& f) {
    for(const auto& a:objects) {
        const auto p=target.project(a.x,a.y,std::max(0.0,s-200),s+200);
        if(!(p.d<=(target.width+a.width)/2) || other_level(a,ego_z,grade,p.s-s)) continue;
        const auto& A=target.points[p.segment];const auto& B=target.points[p.segment+1];
        if(std::cos(a.yaw-std::atan2(B.y-A.y,B.x-A.x))<=0) continue;
        if(f(a,p.s-s)) return;
    }
}

// s: the reference point's lane distance on target; front, rear: the front bumper ahead of it and
// the rear end behind it (m); speed: the truck's (m/s, negative as 0).
inline LaneGap lane_gap(const std::vector<TrafficObject>& objects,const LanePath& target,double s,double front,double rear,double speed,
                        double ego_z,double grade) {
    const double v=std::max(0.0,speed);
    LaneGap gap;
    lane_traffic(objects,target,s,ego_z,grade,[&](const TrafficObject& a,double at) {
        const auto ahead=at-a.length/2-front,behind=-rear-(at+a.length/2);
        if(ahead>=0) {if(ahead<gap_ahead_m(v,a.speed)) gap={LaneGap::Ahead,ahead,a.id,a.speed};}
        else if(behind>=0) {if(behind<gap_behind_m(v,a.speed)) gap={LaneGap::Behind,behind,a.id,a.speed};}
        else gap={LaneGap::Beside,0,a.id,a.speed};
        return !gap.free();
    });
    return gap;
}

// The first time at or after from (s) at which the gap is free, the truck at speed from now on and every
// vehicle keeping its own; infinite when one stays in the way.
inline double gap_time(const std::vector<TrafficObject>& objects,const LanePath& target,double s,double front,double rear,double speed,
                       double ego_z,double grade,double from=0) {
    struct Span {double begin,end;};
    std::vector<Span> taken;
    lane_traffic(objects,target,s,ego_z,grade,[&](const TrafficObject& a,double at) {
        const double most=front+a.length/2+gap_ahead_m(speed,a.speed),least=-rear-a.length/2-gap_behind_m(speed,a.speed),closing=a.speed-speed;
        if(closing==0) {if(at>least && at<most) taken.push_back({-INFINITY,INFINITY});}
        else taken.push_back({std::min((least-at)/closing,(most-at)/closing),std::max((least-at)/closing,(most-at)/closing)});
        return false;
    });
    std::sort(taken.begin(),taken.end(),[](const Span& a,const Span& b) {return a.begin<b.begin;});
    for(const auto& span:taken) if(span.begin<from && span.end>from) from=span.end;
    return from;
}
