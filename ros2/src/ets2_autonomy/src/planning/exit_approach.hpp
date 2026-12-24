#pragma once
// The speed on the way to an exit whose lanes are still to be crossed: the distance over which the
// lane to enter runs beside the truck's has to last for every change, the settling and a gap to come.
// While a gap comes in time at a speed near that lane's traffic it goes no slower: slower still, the
// vehicles behind close the gaps. It only lowers the speed (Context::speed_cap). No ROS here.
#include "control/lane_change_request.hpp"
#include "control/speed_limit_preview.hpp"
#include "planning/world.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace planning {

struct ExitApproachSettings {
    double change_s=4,settle_s=2,gap_s=4;   // for each lane, once after the last, for a gap to come beside
    double floor_mps=5;
    // Below the mean speed of the lane to enter, as when falling back to a gap there.
    double below_flow_mps=LaneChangeRequest{}.gap_below_mps,flow_range_m=100;
    double decel_mps2=LimitPreviewSettings{}.deceleration_mps2;
};

struct ExitApproach {
    double cap=std::numeric_limits<double>::infinity();
    double speed=NAN,opens_m=NAN,room_m=NAN;   // the speed where that lane begins, the distance to there, its length
    int lanes=0;
};

// The mean speed of the vehicles that go the truck's way on a lane within range of it, NaN without one.
inline double lane_flow(const World& w,const LanePath& lane,double range) {
    if(lane.points.size()<2) return NAN;
    const double s=lane.project(w.x,w.y).s;
    double sum=0;int n=0;
    for(const auto& a:w.objects) {
        const auto p=lane.project(a.x,a.y,std::max(0.0,s-range),s+range);
        if(!(p.d<=lane.width/2) || std::abs(p.s-s)>range || p.segment+1>=lane.points.size() || other_level(a,w.z,w.grade,p.s-s)) continue;
        const auto& A=lane.points[p.segment];const auto& B=lane.points[p.segment+1];
        if(std::cos(a.yaw-std::atan2(B.y-A.y,B.x-A.x))<=0) continue;
        sum+=std::max(0.0,a.speed);++n;
    }
    return n?sum/n:NAN;
}

inline ExitApproach exit_approach(const World& w,const ExitApproachSettings& s={},double range=1500) {
    ExitApproach out;
    const int lanes=std::abs(route_lanes(w,range));
    const double due=route_distance(w,range);
    if(!lanes || !std::isfinite(due)) return out;
    const double start=route_lane_start_distance(w,range);
    out.lanes=lanes;out.opens_m=std::isfinite(start)?start:0;out.room_m=std::max(0.0,due-out.opens_m);
    out.speed=std::max(s.floor_mps,out.room_m/(s.change_s*lanes+s.settle_s+s.gap_s));
    if(const auto& lane=w.side(route_side(w,range))) {
        const double near_flow=lane_flow(w,*lane,s.flow_range_m)-s.below_flow_mps;
        if(near_flow>out.speed) {
            const double opens=out.opens_m/near_flow,ends=(out.opens_m+out.room_m)/near_flow;
            const double gap=gap_time(w.objects,*lane,lane->ego_projection(w.x,w.y,NAN,0,w.yaw).s,w.gap_front_m,w.gap_rear_m,near_flow,w.z,w.grade,opens);
            if(gap+s.change_s*lanes<=ends) out.speed=near_flow;
        }
    }
    out.cap=std::sqrt(out.speed*out.speed+2*s.decel_mps2*out.opens_m);
    return out;
}

} // namespace planning
