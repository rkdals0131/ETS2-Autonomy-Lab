#pragma once
// How briskly the autopilot drives: the curve and junction speeds, how early and how hard it slows for
// them, and the ACC's acceleration ceiling and set-speed ramp. drive_speed and the planner take a set by
// the parameter driving_style and the rig's mass (at_mass). No ROS here.
//
// The mass: up to light_mass_kg the set as named; from there to rig_brake_full_mass_kg each value moves
// linearly to the relaxed one (a payload raises the centre of gravity and lowers the rollover threshold);
// above it the relaxed values with the curve decelerations times rig_brake_factor. Unknown mass: as at
// rig_brake_full_mass_kg.
#include "junction_speed.hpp"
#include "rig_braking.hpp"
#include <algorithm>
#include <cmath>
#include <optional>
#include <string_view>

namespace driving_style {

struct Values {
    double curve_lateral_mps2,curve_lateral_solo_mps2;
    double curve_deceleration_mps2,curve_braking_mps2;
    double junction_narrow_mps2,junction_tight_mps2,junction_wide_mps2;
    double accel_mps2,set_speed_down_mps2;
    double launch_mps2;   // the planner's model of the truck's launch (junction_yield.hpp YieldProfile)
};

inline constexpr Values relaxed{2.5,3.0,.45,1.0,1.0,1.5,2.5,.8,.5,.7};
inline constexpr Values brisk{3.0,3.5,.55,1.2,1.0,1.5,3.0,1.2,.8,1.0};
inline constexpr double light_mass_kg=30000;
static_assert(light_mass_kg<rig_brake_full_mass_kg);
static_assert(brisk.curve_braking_mps2>=brisk.curve_deceleration_mps2 && relaxed.curve_braking_mps2>=relaxed.curve_deceleration_mps2);
static_assert(brisk.set_speed_down_mps2>=brisk.curve_deceleration_mps2 && relaxed.set_speed_down_mps2>=relaxed.curve_deceleration_mps2);

inline std::optional<Values> named(std::string_view name) {
    if(name=="brisk") return brisk;
    if(name=="relaxed") return relaxed;
    return std::nullopt;
}

inline Values at_mass(const Values& style,double mass_kg) {
    const double m=std::isfinite(mass_kg) && mass_kg>0?mass_kg:rig_brake_full_mass_kg;
    const double w=std::clamp((m-light_mass_kg)/(rig_brake_full_mass_kg-light_mass_kg),0.0,1.0);
    const auto mix=[w](double a,double b) {return a+w*(b-a);};
    Values v{mix(style.curve_lateral_mps2,relaxed.curve_lateral_mps2),mix(style.curve_lateral_solo_mps2,relaxed.curve_lateral_solo_mps2),
             mix(style.curve_deceleration_mps2,relaxed.curve_deceleration_mps2),mix(style.curve_braking_mps2,relaxed.curve_braking_mps2),
             mix(style.junction_narrow_mps2,relaxed.junction_narrow_mps2),mix(style.junction_tight_mps2,relaxed.junction_tight_mps2),
             mix(style.junction_wide_mps2,relaxed.junction_wide_mps2),mix(style.accel_mps2,relaxed.accel_mps2),
             mix(style.set_speed_down_mps2,relaxed.set_speed_down_mps2),mix(style.launch_mps2,relaxed.launch_mps2)};
    const double brakes=rig_brake_factor(m);
    v.curve_deceleration_mps2*=brakes;v.curve_braking_mps2*=brakes;
    return v;
}

// The larger of the known masses (the prior from the job and the trailer, the ACC's estimate); NaN: neither.
inline double rig_mass_kg(double prior_kg,double estimate_kg) {
    const auto known=[](double m) {return std::isfinite(m) && m>0;};
    if(known(prior_kg) && known(estimate_kg)) return std::max(prior_kg,estimate_kg);
    return known(prior_kg)?prior_kg:known(estimate_kg)?estimate_kg:NAN;
}

inline double curve_lateral(const Values& v,bool trailer) {return trailer?v.curve_lateral_mps2:v.curve_lateral_solo_mps2;}

inline JunctionCapSettings junction_cap(const Values& v,JunctionCapSettings s={}) {
    s.narrow_lateral_acceleration_mps2=v.junction_narrow_mps2;s.lateral_acceleration_mps2=v.junction_tight_mps2;
    s.wide_lateral_acceleration_mps2=v.junction_wide_mps2;
    return s;
}

} // namespace driving_style
