#pragma once
// A game barrier's arm from its SemaphoreState entry (kind barrier): the pivot (x, y, ROS world) and the
// actor's forward axis (yaw). No ROS here.
//
// Game fact (toll prefab 4cd14de44866b317 both ways, company gate 4cd14de4a9e6ad28): the forward axis runs
// along the lane the arm closes and the arm reaches from the pivot to the right of that axis, across the
// lane. The toll plaza's pivots stand 5.4 to 5.5 m apart, one lane each; reach_m covers one lane.
#include "perception/occupancy.hpp"
#include <cmath>
#include <cstdint>
#include <numbers>

namespace perception {

// SemaphoreState's state of a barrier entry (the game's barrier semaphore states).
namespace barrier_state {
inline constexpr uint32_t closing=0,closed=1,opening=2,open=3,unknown=4;
}
// The arm is up or going up: the game lets traffic through once open.
inline bool arm_raised(uint32_t state) {return state==barrier_state::opening || state==barrier_state::open;}

struct BarrierArm {
    double reach_m=6;                     // from the pivot along the arm
    double along_m=2;                     // a point this far before or after the arm's line still meets it
    double band_m=1;                      // the ground band under the arm, its width along the forward axis
};

// How far along the arm, from the pivot, the point (px, py) lies; NaN when it is more than along_m from
// the arm's line or an input is not finite. Negative: on the pivot's other side, away from the arm.
inline double arm_across(double x,double y,double yaw,double px,double py,double along_m) {
    if(!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) || !std::isfinite(px) || !std::isfinite(py)) return NAN;
    const double dx=px-x,dy=py-y,c=std::cos(yaw),s=std::sin(yaw);
    if(std::abs(dx*c+dy*s)>along_m) return NAN;
    return dx*s-dy*c;
}

// Whether the arm crosses the point (px, py): within along_m of its line and 0 to reach_m out from the pivot.
inline bool arm_crosses(double x,double y,double yaw,double px,double py,const BarrierArm& arm={}) {
    const double a=arm_across(x,y,yaw,px,py,arm.along_m);
    return a>0 && a<=arm.reach_m;
}

// The ground band the arm covers, closed or raised about the pivot: reach_m out from it along the arm,
// band_m wide.
inline Box arm_band(double x,double y,double yaw,const BarrierArm& arm={}) {
    const double r=arm.reach_m/2;
    return {x+r*std::sin(yaw),y-r*std::cos(yaw),yaw-std::numbers::pi/2,arm.reach_m,arm.band_m};
}

} // namespace perception
