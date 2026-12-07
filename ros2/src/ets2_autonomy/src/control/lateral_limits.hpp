#pragma once
// How hard a planned change of the truck's lateral place may be at a speed.
// - Lateral acceleration: the truck's lateral response (kinematic bicycle, the trailer following the
//   tractor's yaw rate with a lag of its wheelbase over the speed) was identified in steady turns of
//   1.1-2.0 m/s^2 only, and a loaded trailer was not measured: a plan stays within that range.
// - Lateral jerk: the front wheels turn at most rate(v) * front_per_unit rad/s at full stick (the
//   measured relative steering, VirtualEps::plant), so the tractor's lateral jerk is at most
//   v^2 * rate(v) * front_per_unit / L1. Half of it is planned; the other half is the lane keeping's.
#include "rig_model.hpp"
#include "virtual_eps.hpp"
#include <algorithm>
#include <cmath>

namespace control {

inline constexpr double identified_lateral_mps2=2.0;
inline constexpr double planned_jerk_share=.5;

struct LateralLimit {double acceleration_mps2,jerk_mps3;};

inline double steering_jerk_mps3(double speed,const RigModel& rig=RigModel{}) {
    const double v=std::isfinite(speed)?std::abs(speed):0;
    return v*v*VirtualEps::plant(v).rate*rig.front_per_unit/rig.wheelbase_m;
}

inline LateralLimit planned_lateral_limit(double speed,const RigModel& rig=RigModel{}) {
    return {identified_lateral_mps2,planned_jerk_share*steering_jerk_mps3(speed,rig)};
}

} // namespace control
