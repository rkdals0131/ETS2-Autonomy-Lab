#pragma once
#include "control/acc_mpc.hpp"
#include <algorithm>

namespace sim {
// CitySim's 12-speed approximation for the ACC throttle allocator.
inline void gearbox(AccMpc::Input& in) {
    const double v=in.ego_speed_mps;
    in.gear=std::clamp(1+int(v/2.2),1,12);
    in.engine_rpm=std::clamp(700+(v-(in.gear-1)*2.2)/2.2*900,700.,1800.);
}

// At low speed, during HOLD and in emergency the generated controller
// acts through the pedals. a_des alone can stay zero during a launch.
inline double pedal_accel(double v,double throttle,double brake) {
    const double idle=v>.05 && throttle==0?14000/20300.0:0;
    return throttle*1.2-brake*8.1+idle;
}
inline double acc_target(double v,const AccMpc::Output& out) {
    if(v<2 || out.mode==AccMpc::Hold || out.mode==AccMpc::Emergency)
        return pedal_accel(v,out.throttle,out.brake);
    return out.a_des_mps2;
}
// The road plant receives only the selected actuator output. CrawlSpeed owns the pedals during a creep.
inline void advance(double& speed,double& accel,const AccMpc::Output& command,double dt,bool crawl=false) {
    const double target=crawl?pedal_accel(speed,command.throttle,command.brake):acc_target(speed,command);
    accel+=(target-accel)*dt/.4;
    speed=std::max(0.0,speed+accel*dt);
    if(speed==0) accel=std::max(0.0,accel);
}
} // namespace sim
