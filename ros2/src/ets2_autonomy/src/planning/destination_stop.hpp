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
// the goal may be farther than the path reaches: no stop yet. A stop once decided is kept while
// the path_id is the same (recomputed after a path change). Standing (below arrived_speed_mps)
// within arrived_m of the line: arrived, the driver takes over; the stop stays in force.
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
};

struct DestinationStopDecision {
    bool stop=false;
    double s=NAN;                   // the stop line (provider arc length on path_id)
    long long path_id=0;
    double distance_m=NAN;          // front bumper to the stop line
    double goal_m=NAN;              // the stop line to the goal, plan view
    double remaining_m=NAN;         // route polyline left to its end
    bool arrived=false;
    std::string reason;             // why, short; "" without a route
    double goal_x=NAN,goal_y=NAN;   // the goal the stop was decided for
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

inline DestinationStopDecision destination_stop(const World& w,const DestinationStopSettings& s,const DestinationStopDecision& previous) {
    DestinationStopDecision out;
    if(!w.lane || !w.route_goal || w.lane->points.size()<2) return out;
    const auto& goal=w.route_goal->goal;
    const auto& lane=*w.lane;
    const double front=w.path_s+w.gap_front_m;
    out.remaining_m=polyline_remaining(w.route_goal->polyline,w.x,w.y);
    const auto finish=[&](double line) {
        out.stop=true;out.s=line;out.path_id=lane.path_id;out.distance_m=line-front;out.goal_x=goal[0];out.goal_y=goal[1];
        const auto p=lane.at(line-lane.start_s);
        out.goal_m=std::hypot(p.x-goal[0],p.y-goal[1]);
        out.arrived=std::abs(w.speed)<s.arrived_speed_mps && std::abs(out.distance_m)<=s.arrived_m;
        out.reason=out.arrived?"arrived at the destination: take over":"destination";
        return out;
    };
    // Kept while the path (and the goal: a new route decides anew) is the same.
    if(previous.stop && previous.path_id==lane.path_id && std::isfinite(previous.s) && std::hypot(previous.goal_x-goal[0],previous.goal_y-goal[1])<1)
        return finish(previous.s);
    if(!(out.remaining_m<=s.remaining_max_m)) {out.reason="destination far";return out;}
    const double from=w.path_s-lane.start_s,end=lane.points.back().s;
    const auto nearest=nearest_on_lane(lane,goal[0],goal[1],from);
    if(!(nearest.d<=s.near_m)) {out.reason="destination not near the lane";return out;}
    if(nearest.s>end-s.end_guard_m && w.lane_end_reason=="distance_limit") {out.reason="destination beyond the lane's end";return out;}
    return finish(lane.start_s+nearest.s);
}

// The destination on the lane files beside the followed one: each one's point nearest to the goal
// (their own path_id and arc length). Empty without a stop.
inline std::vector<SideStopLine> destination_side_stop_lines(const World& w,const DestinationStopDecision& d) {
    std::vector<SideStopLine> out;
    if(!d.stop || !w.lane || !w.route_goal) return out;
    for(const int side:{-1,1}) {
        const auto& lane=w.side(side);
        if(!lane || lane->path_id==w.lane->path_id || lane->points.size()<2) continue;
        const auto p=lane->project(w.route_goal->goal[0],w.route_goal->goal[1]);
        out.push_back({uint64_t(lane->path_id),lane->start_s+p.s,side,0});
    }
    return out;
}

} // namespace planning
