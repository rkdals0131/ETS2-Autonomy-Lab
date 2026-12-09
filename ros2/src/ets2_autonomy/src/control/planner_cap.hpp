#pragma once
// The planner's speed cap in drive_speed: /ets2/planning/speed_cap
// (std_msgs/Float64, m/s; NaN none), the lower of the planner's junction entry on C9 (junction_yield.hpp:
// Slow, the approach cap, the creep) and its low-speed zone speed (low_speed_zone.hpp). A value counts for
// fresh_s (0.5 s) after it arrived; an older one is no cap, and the first frame without a fresh value after
// one counted says so once (lapse) for the log. The planner publishes every tick (10 Hz): without messages
// (no planner) there is no cap and nothing to say. No ROS here.
#include <cmath>

struct PlannerCap {
    double fresh_s=.5;
    double value=NAN;     // the last value received (NaN: none)
    double at=NAN;        // when it arrived (the caller's clock, s)
    bool counted=false;   // the last update had a fresh value (finite or none)
    bool lapse=false;     // this update: the value went stale after counting

    void receive(double t,double v) {value=v;at=t;}
    // The cap at t (INFINITY none or stale).
    double update(double t) {
        const bool fresh=std::isfinite(at) && t-at<=fresh_s && t>=at-1e-9;
        lapse=counted && !fresh;
        counted=fresh;
        return fresh && std::isfinite(value) && value>=0?value:INFINITY;
    }
};
