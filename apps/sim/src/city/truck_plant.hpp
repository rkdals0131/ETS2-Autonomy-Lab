#pragma once
// The ego truck's lateral plant in the city simulator (S36): the measured steering system and the
// measured articulated kinematics of the reference Scania S with the scs.box trailer (docs/29,
// "트레일러 저속 선회·후진", 2026-12-01, tag axle raised). The game stack's lateral chain
// (city_sim.cpp, drive_speed's order) steers it with the relative steering input u in [-1, 1].
//
// Steering after command delivery: d(applied)/dt = a(v) u - c(v) applied, |d(applied)/dt| at most
// 0.83 /s (the fastest measured), applied held within the measured limit 1.0; the front wheel angle
// is 0.707 applied (40.5 deg at 1.0). a(v) at 0, 5, 10, 15 km/h from the low speed turns (2026-12-01:
// 0.74, 0.63, 0.60, 0.61), at 20-80 km/h from the 2026-10-20 sysid with the tag axle raised (0.569,
// 0.488, 0.404, 0.315), at 88.2 and 96.8 km/h from VirtualEps' table (0.284, 0.261); c(v) from the
// same sysid (0 at standstill, 0.933, 1.622, 2.009, 2.095 at 20-80 km/h, 2.084, 2.093 beyond), linear
// between 0 and 20 km/h where the low speed tests did not fit it. An independent copy of the
// measurements, not VirtualEps::plant (which the controller inverts), as lateral_sim_test.cpp does.
//
// Kinematics: the tractor a bicycle about its no-slip point (the drive axle, base_link: 4 mm from the
// measured point) with the effective wheelbase L1 = 3.126 + 0.276 delta^2 (delta the wheel angle, rad);
// the trailer kinematic from the fifth wheel c = 0.513 m behind it, its no-slip point L2 = 7.937 m
// behind the kingpin. Hitch angle beta = tractor yaw - trailer yaw (contract C7's sign).
#include "longitudinal.hpp"
#include "control/rig_model.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace city {

struct TruckPlant {
    // Measured (docs/29); the controller's own values differ (wheelbase 3.158, 0.70 rad per unit).
    double wheel_per_unit=.707,applied_limit=1.0,rate_limit=.83;
    double l1_0=3.126,l1_k=.276,hitch_m=.513,trailer_axle_m=7.937;
    sim::CommandDelay<double> delay;
    void configure(bool trailer,bool lowered,double delay_s,double dt) {
        *this=TruckPlant{};
        const auto rig=control::rig_model_for_tag_axle(lowered);
        l1_0=rig.wheelbase_m;l1_k=rig.wheelbase_per_rad2;
        hitch_m=trailer?rig.hitch_offset_m:0;
        trailer_axle_m=trailer?rig.trailer_wheelbase_m:0;
        delay.reset(delay_s,dt);
    }
    // State.
    double x=0,y=0,yaw=0,hitch=0,applied=0;
    double yaw_rate=0;            // the last step's tractor yaw rate (rad/s)

    static std::array<double,2> steering(double speed) {
        static constexpr double kmh[]{0,5,10,15,20,40,60,80,88.2,96.8};
        static constexpr double a[]{.74,.63,.60,.61,.569,.488,.404,.315,.284,.261};
        static constexpr double c[]{0,.233,.467,.700,.933,1.622,2.009,2.095,2.084,2.093};
        constexpr int n=int(std::size(kmh));
        const double v=std::min(std::isfinite(speed)?std::abs(speed)*3.6:0.0,kmh[n-1]);
        int i=0;while(i<n-2 && v>kmh[i+1]) ++i;
        const double f=(v-kmh[i])/(kmh[i+1]-kmh[i]);
        return {a[i]+f*(a[i+1]-a[i]),c[i]+f*(c[i+1]-c[i])};
    }
    double wheel_angle() const {return wheel_per_unit*applied;}
    double wheelbase(double delta) const {return l1_0+l1_k*delta*delta;}
    // One step of dt at speed v (>= 0) with the input u.
    void step(double u,double v,double dt) {
        u=delay.apply(u);
        const auto [a,c]=steering(v);
        const double rate=std::clamp(a*std::clamp(u,-1.0,1.0)-c*applied,-rate_limit,rate_limit);
        applied=std::clamp(applied+rate*dt,-applied_limit,applied_limit);
        const double delta=wheel_angle();
        yaw_rate=v*std::tan(delta)/wheelbase(delta);
        const double turn=yaw_rate*dt;
        // Midpoint heading (explicit Euler would bias the heading against the travel).
        x+=v*std::cos(yaw+turn/2)*dt;y+=v*std::sin(yaw+turn/2)*dt;
        if(trailer_axle_m>0) hitch+=(yaw_rate-(v*std::sin(hitch)-hitch_m*yaw_rate*std::cos(hitch))/trailer_axle_m)*dt;
        yaw=std::remainder(yaw+turn,2*std::numbers::pi);
        hitch=std::remainder(hitch,2*std::numbers::pi);
    }
};

} // namespace city
