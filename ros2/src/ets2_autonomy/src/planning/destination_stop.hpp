#pragma once
// Whether to stop at the end of the GPS route (docs/35 P1-4): the world model's route goal
// (world.hpp's RouteGoal, from the provider's <out>.route.json) placed on the followed lane. A
// function of the world model, the settings and the previous tick's decision. No ROS here.
//
// The truck's projection on the route polyline gives the polyline length left to its end; only
// at most remaining_max_m from the end does the rule act (a route that passes near its own end
// earlier must not stop there). On the followed lane, from the truck's position to the path's end,
// the point nearest to the goal (d_min at s_min) is the destination's stop line when d_min <=
// near_m and the minimum is a real one: s_min at least end_guard_m before the path's end (the path
// goes on past it), or a path that does not continue (end_reason not distance_limit). Otherwise
// the goal may be farther than the path reaches: no stop yet.
// 경로를 따라 남은 거리와 맞고 도중에 필요한 출구를 놓치지 않는 위치만 사용한다.
// A stop once decided is kept while
// the path_id is the same (recomputed after a path change). Standing (below arrived_speed_mps)
// within arrived_m of the line: arrived, the driver takes over; the stop stays in force.
//
// The route gone near its end (P1-16): the game ends its GPS route as the truck comes near the goal
// (the fifth drive, 2026-12-01 23:47:03.3: 14 m before the destination line, 13 m of route left; the
// stop was cancelled and the truck drove on to the lane's end). A route that disappears while a stop is
// decided within vanished_keep_m (100 m) of the front bumper leaves its goal remembered (route_gone): the
// stop stays on the same path, and on another path it is placed anew as with a route (the lane point
// nearest to the goal ahead of the truck, within near_m; without the remaining guard, which needs the
// route). It is forgotten when a route comes again (decided from it), when the front bumper is passed_m
// (10 m) past the line on its path, when the truck is more than forget_m (300 m) from the goal, or on
// another path once the truck arrived at it (the driver took over there: leaving a yard by its entry
// must not meet the old stop again). A route cancelled farther from the stop (or before one was
// decided) cancels it, as before.
#include "planning/signal_stop.hpp"
#include "planning/world.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <vector>

namespace planning {

struct DestinationStopSettings {
    double near_m=150,remaining_max_m=2000,end_guard_m=10;
    double arrived_m=5,arrived_speed_mps=.1;
    double vanished_keep_m=100,passed_m=10,forget_m=300;   // the route gone near its end (the header's rule)
};

struct DestinationStopDecision {
    bool stop=false;
    double s=NAN;                   // the stop line (provider arc length on path_id)
    long long path_id=0;
    double distance_m=NAN;          // front bumper to the stop line
    double goal_m=NAN;              // the stop line to the goal, plan view
    double remaining_m=NAN;         // route polyline left to its end (NaN without a route)
    bool arrived=false;
    std::string reason;             // why, short; "" without a route
    double goal_x=NAN,goal_y=NAN;   // the goal the stop was decided for
    bool route_gone=false;          // the goal remembered after the route ended near it (also while not placed)
    bool reached=false;             // arrived at this goal once (remembered: then forgotten on another path)
};

// The polyline length from the point nearest to (x, y) to the polyline's end.
inline double polyline_remaining(const std::vector<std::array<double,2>>& line,double x,double y) {
    if(line.size()<2) return NAN;
    double best=INFINITY,along=0,at=0;
    for(size_t i=0;i+1<line.size();++i) {
        const double dx=line[i+1][0]-line[i][0],dy=line[i+1][1]-line[i][1],length=std::hypot(dx,dy);
        const double t=length>0?std::clamp(((x-line[i][0])*dx+(y-line[i][1])*dy)/(length*length),0.0,1.0):0;
        const double d=std::hypot(x-line[i][0]-t*dx,y-line[i][1]-t*dy);
        if(d<best) {best=d;at=along+t*length;}
        along+=length;
    }
    return along-at;
}

// 계획 주기의 거리 한 개를 정지 판단과 정책이 공유한다. 개별 장면에는 주행 이력이 없을 수 있다.
inline double route_remaining(const World& w,double x,double y) {
    return std::isnan(w.route_remaining_m)?polyline_remaining(w.route_goal->polyline,x,y):w.route_remaining_m;
}

// 그대로 가면 정지선보다 먼저 경로 출구를 놓치는 차로는 목적지로 이어지지 않는다.
inline bool misses_exit_before(const LanePath& lane,double line) {
    return std::any_of(lane.route_needs.begin(),lane.route_needs.end(),[&](const auto& need) {
        return !need.lanes_ok.empty() && need.s<line;
    });
}

// The point of a lane nearest to (x, y) from local arc length from on: local s and distance.
struct NearestOnLane {double s=NAN,d=INFINITY;};
inline NearestOnLane nearest_on_lane(const LanePath& lane,double x,double y,double from) {
    NearestOnLane out;
    if(lane.points.size()<2) return out;
    from=std::clamp(from,0.0,lane.points.back().s);
    // project() searches from the segment holding from, whose start may lie behind it.
    const auto p=lane.project(x,y,from);
    if(p.s<from) {
        const auto a=lane.at(from);
        out.s=from;out.d=std::hypot(x-a.x,y-a.y);
    } else {out.s=p.s;out.d=p.d;}
    return out;
}

DestinationStopDecision destination_stop(const World& w,const DestinationStopSettings& s,const DestinationStopDecision& previous);

// The destination on the lane files beside the followed one: each one's point nearest to the goal
// (their own path_id and arc length). Empty without a stop. The goal is the decision's (the route's, or
// the one remembered after the route ended).
inline std::vector<SideStopLine> destination_side_stop_lines(const World& w,const DestinationStopDecision& d) {
    std::vector<SideStopLine> out;
    if(!d.stop || !w.lane || !std::isfinite(d.goal_x) || !std::isfinite(d.goal_y)) return out;
    for(const int side:{-1,1}) {
        const auto& lane=w.side(side);
        if(!lane || lane->path_id==w.lane->path_id || lane->points.size()<2) continue;
        const auto p=lane->project(d.goal_x,d.goal_y);
        if(!misses_exit_before(*lane,lane->start_s+p.s))
            out.push_back({uint64_t(lane->path_id),lane->start_s+p.s,side,0});
    }
    return out;
}

} // namespace planning
