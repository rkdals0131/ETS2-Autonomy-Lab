#pragma once
// The planner's view of the world (docs: plan stage 2). Filled from ground truth today
// (planner_node.cpp's GT adapter); perception fills the same struct later, so the behavior
// tree and the maneuver state machine never see where it came from. No ROS types here.
#include "control/lane_gap.hpp"
#include "control/path_following.hpp"
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace planning {

using Object=TrafficObject;

// A route event on the followed lane (map_lane_provider --route) at provider arc length s:
// the walker could not reach the route's exit from this lane; lanes_ok are the entry lanes
// that can, ranked from the left, lane the current one.
struct RouteEvent {double s;std::vector<int> lanes_ok;int lane;};

struct World {
    double t=0;                       // s, steady
    // Ego (ROS world) and the assistance drive_speed runs.
    double x=0,y=0,z=0,yaw=0,speed=0,grade=0;
    // The lane change gap's front bumper ahead of (x, y) and the rear end behind it, m:
    // drive_speed's truck front (AssistState) and 15 m with a trailer, 3 m without; 6 and 15
    // until known.
    double gap_front_m=6,gap_rear_m=15;
    bool acc=false,lcc=false;
    double set_speed=0;
    bool lead=false;double lead_gap=0,lead_speed=0;uint64_t lead_id=0;
    // The turn signal lever: -1 left, 1 right, 0 off (both on: hazards, 0); who set it (0 off,
    // 1 the driver, 2 the assistance) and whether the driver turned the assistance's off.
    int signal=0,signal_by=0;bool signal_cancelled=false;
    // drive_speed's lane change: requested side (waiting for a gap), side in progress, side of
    // the last one if it was interrupted (LCC stopped steering before the merge was done).
    int change_request=0,change_active=0,change_interrupted=0;
    std::vector<Object> objects;
    // The followed lane and the same-direction lanes beside it (provider files), and the
    // truck's arc length on the provider's path (the events' s).
    std::optional<LanePath> lane;std::optional<LanePath> left,right;
    double path_s=0;
    std::vector<RouteEvent> route;
    // LiDAR (perception/occupancy.hpp): distance along the lane to the first obstacle no GT
    // vehicle explains; inf clear, NaN without LiDAR.
    double blocked_m=NAN;
    const std::optional<LanePath>& side(int s) const {return s<0?left:right;}
};

// Time to collision with the lead (s), infinite when not closing.
inline double lead_ttc(const World& w) {
    if(!w.lead) return INFINITY;
    const double closing=w.speed-w.lead_speed;
    return closing>.1?w.lead_gap/closing:INFINITY;
}

// Why a lane change to the target lane cannot start now ("" when the gap is free): drive_speed's
// gap rule (control/lane_gap.hpp), so the shadow planner and the executor agree. drive_speed
// measures from the rear point, the planner from (x, y) (base_link: the drive axle), so the rear
// limit is the rear point's offset (0 to 0.5 m) further back in drive_speed.
inline std::string gap_problem(const World& w,const LanePath& target) {
    return lane_gap(w.objects,target,target.project(w.x,w.y).s,w.gap_front_m,w.gap_rear_m,w.speed,w.z,w.grade).what();
}

// The side to move to for the nearest route event within range: towards the nearest lane
// that reaches the route's exit (lanes ranked from the left), 0 when none or already there.
inline int route_side(const World& w,double range=1500) {
    for(const auto& e:w.route) {
        const double ahead=e.s-w.path_s;
        if(ahead<0 || ahead>range || e.lanes_ok.empty()) continue;
        int best=e.lanes_ok.front();
        for(int k:e.lanes_ok) if(std::abs(k-e.lane)<std::abs(best-e.lane)) best=k;
        return best>e.lane?1:best<e.lane?-1:0;
    }
    return 0;
}

// A lead slower than the set speed (by margin) within range, continuously for hold seconds:
// worth passing. Feed it every tick.
struct SlowLead {
    double margin_mps=10/3.6,range_m=100,hold_s=8;
    double since=NAN;
    bool update(const World& w) {
        const bool slow=w.acc && w.lead && w.lead_gap<range_m && w.lead_speed<w.set_speed-margin_mps;
        if(!slow) {since=NAN;return false;}
        if(std::isnan(since)) since=w.t;
        return w.t-since>=hold_s;
    }
};

} // namespace planning
