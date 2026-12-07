#pragma once
// Curve speed for ACC while LCC follows the lane: the highest speed from which the truck can slow to
// v_c = sqrt(a_lat/|kappa|) at every point ahead, early_s v_c before it, at the given deceleration;
// the curvature is the lane's mean over window_m. The ACC lowers a reduced set speed at most at
// min(0.5, 0.8 (coasting + retarder 4)) m/s^2 (apps/control/matlab/acc C.fol.vset_down_rate) and
// lags its set speed while it does; curve_lead.hpp brakes where that is too late.
#include "path_following.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

inline double curve_speed(const LanePath& lane,double from_s,double lateral_acceleration,double deceleration,
                          double horizon_m=700,double step_m=5,double window_m=10,double early_s=0) {
    auto limit=std::numeric_limits<double>::infinity();
    const auto end=std::min(from_s+horizon_m,lane.points.back().s);
    for(double s=from_s;s<=end;s+=step_m) {
        const auto k=std::abs(lane.curvature(s,window_m));
        if(!(k>1e-6)) continue;
        const double v_c=std::sqrt(lateral_acceleration/k);
        limit=std::min(limit,std::sqrt(v_c*v_c+2*deceleration*std::max(0.0,s-from_s-early_s*v_c)));
    }
    return limit;
}
