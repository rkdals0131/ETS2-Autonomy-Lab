#pragma once
// The junction speed cap (P2-4c, docs/36; research/junction_turn, P2-4a): one rule for drive_speed
// (control/junction_turn.hpp, parameter junction_speed_cap) and the planner's yield timing
// (planning/junction_yield.hpp, YieldSettings::junction_speed_cap), so the planner's interval in a
// conflict zone is the one drive_speed then drives. No ROS here.
//
// Within a junction event's span on the followed lane (contract C3: s to s_end) the reference point
// (the drive axle) goes no faster than
//   v = max(floor_mps, sqrt(lateral_acceleration_mps2 * R))     (junction_path::junction_speed_cap)
// with R the smallest unblended radius of the path driven through the span (junction_radius: the
// headings fitted over +-2 m and the curvature over 3 m, the P2-4a "R_min", not the +-8 m fitted lane
// that the curve speed rule smooths), a_lat 1.0 m/s^2 and the floor 8 km/h (the LCC MPC hands over
// to its fallback under 7.2 km/h). R 8.5 m: 10.5 km/h; R 4.6 m and under: 8 km/h. Before the span
// the speed comes down to it at the curve speed rule's deceleration (curve_deceleration_mps2, 0.45
// m/s^2, under the ACC's 0.5 m/s^2 set-speed ramp): sqrt(v^2 + 2 * 0.45 * distance to the span).
//
// Only spans whose radius is under below_radius_m (30 m) are capped. P2-4a studied city turns and
// roundabouts (radius 3.5 to 21.6 m), where the curve rule (2 m/s^2 on the 10 m mean of the +-8 m
// fitted lane) gave 13-26 km/h and the tracking error grew 1.2-2.8 times over 10 km/h. The junction
// events also cover motorway interchanges and lane split pieces (radius 40 m and more): capping those
// at sqrt(1.0 R) would take a 150 m connector from the curve rule's 62 km/h to 44 km/h, a case the
// study did not look at, so they keep the curve rule alone (its own docs: leave the fast curves).
#include "junction_path.hpp"
#include "path_following.hpp"
#include <cmath>
#include <vector>

struct JunctionCapSettings {
    double lateral_acceleration_mps2=1;   // P2-4a
    double floor_mps=8/3.6;               // P2-4a: the MPC's fallback below 7.2 km/h
    double below_radius_m=30;             // spans at or above this radius keep the curve rule alone
};

// The cap for a span of radius R (m/s); infinite when the span is not capped (R at or above
// below_radius_m, or no curvature).
inline double junction_cap(double radius_m,const JunctionCapSettings& s={}) {
    if(!(radius_m<s.below_radius_m)) return INFINITY;
    return junction_path::junction_speed_cap(radius_m,s.lateral_acceleration_mps2,s.floor_mps);
}

// The smallest unblended radius of the lane polyline between lane distances from and to (its own
// arc length, LanePath::points' s), measured as junction_path::plan measures paths; infinite when
// the stretch is straight or not on the lane.
inline double junction_radius(const LanePath& lane,double from,double to) {
    if(lane.points.size()<2 || !std::isfinite(from) || !std::isfinite(to) || to<from) return INFINITY;
    // The plan's sampling needs the polyline from fit_half_m + curvature_window_m (5 m) before from to as
    // far after to (beyond the given points it continues straight).
    constexpr double margin=8;
    std::vector<junction_path::Xy> xy;double first=NAN;
    for(const auto& p:lane.points) {
        if(p.s<from-margin) continue;
        if(p.s>to+margin) break;
        if(xy.empty()) first=p.s;
        xy.push_back({p.x,p.y});
    }
    if(xy.size()<2) return INFINITY;
    try {return junction_path::min_radius(xy,from-first,to-first);} catch(const std::exception&) {return INFINITY;}
}
