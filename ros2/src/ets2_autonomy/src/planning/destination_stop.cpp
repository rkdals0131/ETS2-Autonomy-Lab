#include "planning/destination_stop.hpp"

namespace planning {

DestinationStopDecision destination_stop(const World& w,const DestinationStopSettings& s,const DestinationStopDecision& previous) {
    DestinationStopDecision out;
    // The goal: the route's, else the one remembered after the route ended near it (the header's rule).
    const bool remembered=!w.route_goal && std::isfinite(previous.goal_x) && std::isfinite(previous.goal_y) &&
        (previous.route_gone || (previous.stop && std::isfinite(previous.distance_m) && previous.distance_m<=s.vanished_keep_m));
    if(!w.route_goal && !remembered) return out;
    const std::array<double,2> goal=w.route_goal?w.route_goal->goal:std::array<double,2>{previous.goal_x,previous.goal_y};
    if(remembered) {
        if(std::hypot(w.x-goal[0],w.y-goal[1])>s.forget_m) {out.reason="destination forgotten: the truck is far from it";return out;}
        out.route_gone=true;out.goal_x=goal[0];out.goal_y=goal[1];out.reached=previous.reached;out.reason="destination remembered";
    }
    if(!w.lane || w.lane->points.size()<2) return out;
    const auto& lane=*w.lane;
    const double front=w.path_s+w.gap_front_m;
    if(w.route_goal) out.remaining_m=polyline_remaining(w.route_goal->polyline,w.x,w.y);
    const auto finish=[&](double line) {
        out.stop=true;out.s=line;out.path_id=lane.path_id;out.distance_m=line-front;out.goal_x=goal[0];out.goal_y=goal[1];
        const auto p=lane.at(line-lane.start_s);
        out.goal_m=std::hypot(p.x-goal[0],p.y-goal[1]);
        out.arrived=std::abs(w.speed)<s.arrived_speed_mps && std::abs(out.distance_m)<=s.arrived_m;
        out.reason=out.arrived?"arrived at the destination: take over":out.route_gone?"destination (the game's route ended near it)":"destination";
        // Arrived at this goal at some tick since it was decided (with the route too: the game may clear it later).
        out.reached=out.arrived || (previous.reached && std::hypot(previous.goal_x-goal[0],previous.goal_y-goal[1])<1);
        return out;
    };
    // Kept while the path (and the goal: a new route decides anew) is the same.
    const bool same=previous.stop && previous.path_id==lane.path_id && std::isfinite(previous.s) && std::hypot(previous.goal_x-goal[0],previous.goal_y-goal[1])<1;
    const double from=w.path_s-lane.start_s,end=lane.points.back().s;
    if(remembered) {
        if(same) {
            if(previous.s-front< -s.passed_m) {
                out.route_gone=false;out.goal_x=out.goal_y=NAN;out.reason="destination passed after the route ended";
                return out;
            }
            return finish(previous.s);
        }
        // Arrived at it already: the truck left that path (into the yard, back out of it), done with it.
        if(previous.reached) {out.route_gone=false;out.goal_x=out.goal_y=NAN;out.reason="destination reached, forgotten on another path";return out;}
        // Another path: the lane point nearest to the goal ahead of the truck.
        const auto nearest=nearest_on_lane(lane,goal[0],goal[1],from);
        if(!(nearest.d<=s.near_m) || !(nearest.s>from)) {out.reason="destination remembered, not ahead on this lane";return out;}
        if(nearest.s>end-s.end_guard_m && w.lane_end_reason=="distance_limit") {out.reason="destination remembered, beyond the lane's end";return out;}
        return finish(lane.start_s+nearest.s);
    }
    if(same) return finish(previous.s);
    if(!(out.remaining_m<=s.remaining_max_m)) {out.reason="destination far";return out;}
    const auto nearest=nearest_on_lane(lane,goal[0],goal[1],from);
    if(!(nearest.d<=s.near_m)) {out.reason="destination not near the lane";return out;}
    if(nearest.s>end-s.end_guard_m && w.lane_end_reason=="distance_limit") {out.reason="destination beyond the lane's end";return out;}
    return finish(lane.start_s+nearest.s);
}

} // namespace planning
