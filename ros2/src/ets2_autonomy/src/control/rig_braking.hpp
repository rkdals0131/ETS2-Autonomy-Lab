#pragma once
// The game's service brake torques do not grow with the load: per unit of brake input a rig of mass m
// decelerates rig_reference_mass_kg / m as much as the reference rig (a 86.6 t rig braked at 0.26 of
// the reference rig's map, 20.3 / 86.6 = 0.23).
#include <cmath>

inline constexpr double rig_reference_mass_kg=20300;
// The stack's own decelerations (the stop rules' "can stop" limits, the planned stops) stand as set up to
// this mass; above it each keeps the share of the full service brake it has here.
inline constexpr double rig_brake_full_mass_kg=44000;

// The factor on those decelerations for a rig of mass_kg; 1 when not known (NaN, 0).
inline double rig_brake_factor(double mass_kg) {
    return std::isfinite(mass_kg) && mass_kg>rig_brake_full_mass_kg?rig_brake_full_mass_kg/mass_kg:1;
}
// A factor as given, within (0, 1]; 1 when not usable.
inline double rig_brake_share(double factor) {
    return std::isfinite(factor) && factor>0?std::fmin(factor,1.0):1;
}
