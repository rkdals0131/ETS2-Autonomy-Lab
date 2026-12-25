#pragma once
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
