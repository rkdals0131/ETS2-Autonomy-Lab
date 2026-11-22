#pragma once
// drive_speed's PID speed controller (longitudinal:=pid; with the MPC it still runs, unused): one
// effort in [-1, 1], throttle above 0 and brake below, from the speed error. The proportional gain
// is the throttle gain when below the target and the brake gain above it; the derivative acts on
// the measured speed (no kick on a target step); the integral is reset at a zero target, and
// takes a step only while the unclamped effort stays within [-1, 1] or the step works against it
// (conditional anti-windup). The caller resets integral while ACC is off. No ROS here.
#include <algorithm>
#include <cmath>

struct SpeedPid {
    struct Gains {double throttle,brake,integral,derivative;};
    double integral=0;
    double previous_speed=0;  // the last update's speed (the session's first frame: the speed at arm)
    // target, speed: m/s; dt: s since the last update (0: no derivative).
    double update(double target,double speed,double dt,const Gains& gains) {
        const auto error=target-speed;
        const auto kp=(error>=0?gains.throttle:gains.brake);
        if(target==0) integral=0;
        const auto candidate=integral+error*gains.integral*dt;
        const auto derivative=dt>0?-(speed-previous_speed)/dt*gains.derivative:0;
        if(target>0 && (std::abs(kp*error+candidate+derivative)<=1 || error*(kp*error+candidate+derivative)<0)) integral=candidate;
        const auto effort=std::clamp(kp*error+integral+derivative,-1.0,1.0);
        previous_speed=speed;
        return effort;
    }
};
