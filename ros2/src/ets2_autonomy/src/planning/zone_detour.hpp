#pragma once
#include "control/standstill.hpp"
// The detour in a low-speed zone: when the rig following the lane would touch an obstacle of the local
// map (or a standing vehicle) within look_ahead_m, the truck holds before the contact, and once it
// stands a zone plan (planning/zone_planner.hpp) takes it through the free space back onto the lane.
// run_zone_request does the work of one request (no threads, no ROS); ZoneDetour decides when.
#include "control/lane_gap.hpp"
#include "control/stop_point.hpp"
#include "control/rig_model.hpp"
#include "control/trajectory.hpp"
#include "perception/local_map.hpp"
#include "planning/low_speed_zone.hpp"
#include "planning/yard_map.hpp"
#include "planning/yard_planner.hpp"
#include "planning/zone_planner.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace planning {

struct ZoneDetourSettings {
    double standing_mps=standstill::detour,standing_s=1;
    double hold_before_m=40;              // P stops this far before where the sweep first touches: room to steer round
    double look_ahead_m=60,behind_m=25,rejoin_past_m=25;
    double sweep_margin_m=.15;
    double vehicle_margin_m=.3,vehicle_radius_m=90;
    int max_tries=2;double retry_s=5;
    double fresh_s=3;                     // a sweep older than this is not used
    ZonePlannerSettings planner;
    ZoneWorldSettings world;
};

struct ZoneRequest {
    std::uint64_t id=0;
    bool plan=false;                      // false: the sweep only
    double t_s=0;
    std::vector<std::array<double,2>> lane;double lane_s0=0;
    LowSpeedZone zone;
    perception::LocalObstacleMap map;
    std::vector<YardPolygon> vehicles;
    YardStart start;bool trailer=true;
    control::RigModel model;
    ZoneDetourSettings settings;
};

struct ZoneResult {
    std::uint64_t id=0;
    bool planned=false;
    double s_now=NAN;                     // P's lane s at the request
    LaneSweep sweep;
    double goal_s=NAN;
    ZonePlan plan;
    double world_ms=0,sweep_ms=0;
    std::string why;                      // the plan's why, or why none was tried
};

inline std::vector<YardPolygon> vehicle_polygons(const std::vector<TrafficObject>& objects,double x,double y,double radius,double margin) {
    std::vector<YardPolygon> out;
    for(const auto& o:objects) {
        if(!std::isfinite(o.x) || !std::isfinite(o.y) || !std::isfinite(o.yaw) || !(o.length>0) || !(o.width>0)) continue;
        if(std::hypot(o.x-x,o.y-y)>radius) continue;
        out.push_back(yard_box_polygon({o.x,o.y,o.yaw,o.length/2+margin,o.length/2+margin,o.width/2+margin}));
    }
    return out;
}

inline ZoneResult run_zone_request(const ZoneRequest& r) {
    using Clock=std::chrono::steady_clock;
    ZoneResult out;out.id=r.id;
    const auto& st=r.settings;
    const ZoneLane lane(r.lane,r.lane_s0);
    if(!lane.valid()) {out.why="no lane";return out;}
    const auto s0=control::state_from_base(r.start.x_m,r.start.y_m,r.start.yaw_rad,r.trailer?r.start.hitch_rad:0.0,r.model);
    out.s_now=lane.project(s0.x,s0.y).s;
    double ahead=st.look_ahead_m;
    if(std::isfinite(r.zone.end_s)) ahead=std::max(ahead,r.zone.end_s-out.s_now);
    const double s_to=out.s_now+ahead+st.rejoin_past_m+st.planner.settle_m+10;
    ZoneWorldInput in;in.map=&r.map;in.t_s=r.t_s;in.blocked=r.vehicles;
    const auto zw=build_zone_world(lane,out.s_now-st.behind_m,s_to,in,st.world);
    out.world_ms=zw.build_ms;
    const auto t0=Clock::now();
    out.sweep=sweep_lane(zw,lane,r.model,s0,r.start.front_rad,r.trailer,std::max(0.0,std::min(lane.s_end(),out.s_now+ahead+30)-out.s_now),st.sweep_margin_m);
    out.sweep_ms=std::chrono::duration<double,std::milli>(Clock::now()-t0).count();
    if(!out.sweep.hit) {out.why="the lane is clear";return out;}
    if(!r.plan) return out;
    out.goal_s=std::min(out.sweep.last_s+st.rejoin_past_m,lane.s_end()-1);
    if(!(out.goal_s>out.sweep.last_s)) {out.why="the lane ends before the rig clears the obstacle";return out;}
    out.planned=true;
    ZonePlanner planner(r.model,st.planner);
    out.plan=planner.plan(zw,lane,r.start,r.trailer,out.goal_s,r.id,out.sweep.first_s,out.sweep.last_s);
    out.why=out.plan.ok?"":out.plan.why;
    return out;
}

enum class ZoneCall : std::uint8_t {None=0,Hold=1,Plan=2,Handover=3};
inline const char* to_string(ZoneCall c) {
    switch(c) {
    case ZoneCall::None: return "none";case ZoneCall::Hold: return "hold";case ZoneCall::Plan: return "plan";case ZoneCall::Handover: return "handover";
    }
    return "?";
}

struct ZoneDetourInput {
    double t_s=0;
    bool enabled=false;
    LowSpeedZone zone;
    double speed_mps=0;
    double decel_mps2=1.5,margin_m=2,planner_hold_m=NAN;
    double s_now=NAN;                     // P's lane s now
    bool driving=false;                   // a maneuver controls the truck
    bool plan_running=false;
    bool barrier_stop=false;              // the planner's barrier stop is in force: hold, never plan round its arm
    const ZoneResult* sweep=nullptr;double sweep_t_s=NAN;
};

struct ZoneDecision {
    ZoneCall call=ZoneCall::None;
    double hold_m=NAN;                    // Hold, Plan: how far P may still travel along the lane, 0 or more (0: stop where it is)
    std::string text;
};

class ZoneDetour {
public:
    explicit ZoneDetour(const ZoneDetourSettings& s={}):s_(s) {}
    const ZoneDetourSettings& settings() const {return s_;}

    ZoneDecision decide(const ZoneDetourInput& in) {
        ZoneDecision d;
        if(!in.enabled || !in.zone.inside) {reset();return d;}
        if(std::abs(in.speed_mps)>=s_.standing_mps || !std::isfinite(in.speed_mps)) still_since_=NAN;
        else if(std::isnan(still_since_)) still_since_=in.t_s;
        if(in.driving) {hold_s_=NAN;return d;}
        if(!in.sweep || !(in.t_s-in.sweep_t_s<=s_.fresh_s) || !in.sweep->sweep.hit || !std::isfinite(in.s_now)) {hold_s_=NAN;return d;}
        const double contact=in.sweep->sweep.first_s-in.s_now;
        if(!std::isfinite(contact) || contact>s_.look_ahead_m) {hold_s_=NAN;return d;}
        // 접촉점은 차체를 따라 훑은 결과이므로 앞 범퍼 길이를 다시 빼지 않는다.
        const double limit=std::max(0.,contact-in.margin_m);
        const double room=std::max(0.,contact-s_.hold_before_m);
        const double braking=stop_reaction_m(in.speed_mps,stop_reaction_s)+braking_distance_m(in.speed_mps,in.decel_mps2);
        if(in.barrier_stop && in.planner_hold_m<=limit) {hold_s_=NAN;return d;}   // the planner's line at the barrier comes first
        // 제동 중 속도가 줄어도 최초 정지선을 매 프레임 다시 앞당기지 않는다.
        if(!std::isfinite(hold_s_)) {
            const bool planned=in.planner_hold_m>=0 && in.planner_hold_m<=limit;
            const double target=room>=braking?room:(planned?in.planner_hold_m:braking);
            hold_s_=in.s_now+std::clamp(target,0.,limit);
        }
        // The contact moved away (what stood there drove on): stop hold_before_m before the one left.
        hold_s_=std::max(hold_s_,in.s_now+room);
        const double cap=std::isfinite(in.planner_hold_m)?std::clamp(in.planner_hold_m,0.,limit):limit;
        d.hold_m=std::clamp(hold_s_-in.s_now,0.,cap);
        hold_s_=in.s_now+d.hold_m;
        d.call=ZoneCall::Hold;
        char text[200];
        std::snprintf(text,sizeof text,"the rig on the lane touches an obstacle %.1f m ahead%s",contact,in.barrier_stop?" (a barrier stop in force: no plan)":"");
        d.text=text;
        const bool standing=std::isfinite(still_since_) && in.t_s-still_since_>=s_.standing_s;
        if(!standing || in.plan_running || in.barrier_stop) return d;
        if(tries_>=s_.max_tries) {
            d.call=ZoneCall::Handover;
            d.text="no path through the zone after "+std::to_string(tries_)+" plan(s): "+last_why_;
            return d;
        }
        if(in.t_s-last_end_<s_.retry_s) return d;
        d.call=ZoneCall::Plan;
        return d;
    }
    void plan_started() {++tries_;}
    void plan_finished(double t_s,bool ok,const std::string& why) {last_end_=t_s;if(!ok) last_why_=why;}
    void detour_done() {hold_s_=NAN;tries_=0;last_why_.clear();}
    int tries() const {return tries_;}
    void reset() {hold_s_=NAN;still_since_=NAN;tries_=0;last_end_=-1e300;last_why_.clear();}

private:
    ZoneDetourSettings s_;
    double hold_s_=NAN,still_since_=NAN,last_end_=-1e300;
    int tries_=0;
    std::string last_why_;
};

// A vehicle whose box comes within clearance_m of the trajectory's base_link points between from_s and
// from_s + ahead_m; its id, 0 when none.
inline std::uint64_t vehicle_on_path(const control::Trajectory& t,double from_s,double ahead_m,const std::vector<TrafficObject>& objects,double clearance_m) {
    for(const auto& o:objects) {
        if(!std::isfinite(o.x) || !std::isfinite(o.y) || !std::isfinite(o.yaw)) continue;
        const double c=std::cos(o.yaw),s=std::sin(o.yaw);
        for(const auto& p:t.points) {
            if(p.s_m<from_s || p.s_m>from_s+ahead_m) continue;
            const double dx=p.x_m-o.x,dy=p.y_m-o.y;
            const double a=std::abs(dx*c+dy*s)-o.length/2,b=std::abs(-dx*s+dy*c)-o.width/2;
            if(std::hypot(std::max(a,0.0),std::max(b,0.0))<clearance_m) return o.id;
        }
    }
    return 0;
}

} // namespace planning
