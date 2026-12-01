#pragma once
// The junction speed cap (P2-4c, docs/36; research/junction_turn, P2-4a; by radius P1-13): one rule for
// drive_speed (control/junction_turn.hpp, parameter junction_speed_cap) and the planner's yield timing
// (planning/junction_yield.hpp, YieldSettings::junction_speed_cap), so the planner's interval in a
// conflict zone is the one drive_speed then drives. No ROS here.
//
// Within a junction event's span on the followed lane (contract C3: s to s_end) the reference point
// (the drive axle) goes no faster than
//   v = max(floor_mps, sqrt(a(R) * R))     (junction_path::junction_speed_cap)
// with R the smallest unblended radius of the path driven through the span (junction_radius: the
// headings fitted over +-2 m and the curvature over 3 m, the P2-4a "R_min", not the +-8 m fitted lane
// that the curve speed rule smooths) and the floor 8 km/h (the LCC MPC hands over to its fallback under
// 7.2 km/h). Before the span the speed comes down to it at the curve speed rule's deceleration
// (curve_deceleration_mps2, 0.45 m/s^2, under the ACC's 0.5 m/s^2 set-speed ramp): sqrt(v^2 + 2 * 0.45 *
// distance to the span).
//
// The lateral acceleration a(R) (P1-13): 1.0 m/s^2 up to tight_radius_m (8 m), 2.0 m/s^2 (the curve
// speed rule's) from wide_radius_m (12 m), linear between. R 8.5 m: 11.1 km/h (was 10.5); R 11.4 m (the
// fourth drive's roundabout 2f99e818f9874f92, which the user found slow at 12.1 km/h): 16.5 km/h; R 15
// m: 19.7 km/h. P2-4a set 1.0 for all radii from city turns and roundabouts studied at 8-15 km/h
// (radius 3.5 to 21.6 m). Re-run with the 2026-12-01 kinematics (research/junction_turn --plant
// measured, out/p113: no steering delay, applied steering to 1.0, the fitted wheelbase, fifth wheel and
// trailer axle; docs/29 "trailer low speed turning and reversing") on the same lanes, the curve rule
// with this cap at a fixed a and at a(R) (mpc_jcapR); per radius band the drive axle's tracking error,
// the share of time the steering input sat at its limit and the tractor body beyond the lane's outer
// edge (each the band's max), the 41 turns and arcs on 4.5 m lanes:
//   radius       a 1.0               a 1.5               a 2.0               a(R)
//   under 6 m    0.40 m, 12 %, +1.04  0.48 m, 22 %, +1.12  0.69 m, 45 %, +1.31  as 1.0
//   6-8 m        0.34 m,  1 %, +0.28  0.39 m,  6 %, +0.28  0.42 m, 15 %, +0.28  as 1.0
//   8-10 m       0.32 m,  1 %, +0.13  0.36 m,  6 %, +0.15  0.40 m,  9 %, +0.19  0.34 m, 4 %, +0.14
//   10-12 m      0.28 m,  0 %, -0.07  0.32 m,  2 %, -0.07  0.35 m,  4 %, -0.06  as 2.0
//   12-15 m      0.16 m,  0 %, -0.26  0.18 m,  0 %, -0.25  0.19 m,  0 %, -0.25  as 2.0
//   15 m and up  0.21 m,  0 %, -0.36  0.23 m,  0 %, -0.37  0.24 m,  0 %, -0.36  as 2.0
// The trailer's cut-in over the inner lane edge does not change with the speed in any band (10-12 m:
// 1.50 m max at every a). a(R) stays within P2-4a's bounds for an ordinary turn (10 km/h: error
// 0.09-0.34 m, the input at its limit 5 % of the time or less); a fixed 1.5 already saturates 6 % at 6-10
// m. The roundabouts (radius 10.7-21.6 m) then pass at 15.1-23.7 km/h instead of 11.7-16.7 (the least
// speed in the span). The 3 m lanes are all under 8 m (1.0 as before).
//
// Only spans whose radius is under below_radius_m (30 m) are capped. The junction events also cover
// motorway interchanges and lane split pieces (radius 40 m and more): capping those at sqrt(a R) would
// take a 150 m connector from the curve rule's 62 km/h down, a case the study did not look at, so they
// keep the curve rule alone (its own docs: leave the fast curves).
#include "junction_path.hpp"
#include "path_following.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

struct JunctionCapSettings {
    double lateral_acceleration_mps2=1;        // P2-4a: radius at or below tight_radius_m
    double wide_lateral_acceleration_mps2=2;   // P1-13: radius at or above wide_radius_m (linear between)
    double tight_radius_m=8,wide_radius_m=12;
    double floor_mps=8/3.6;                    // P2-4a: the MPC's fallback below 7.2 km/h
    double below_radius_m=30;                  // spans at or above this radius keep the curve rule alone
};

// The lateral acceleration of the cap at radius R (the header's a(R)).
inline double junction_lateral_acceleration(double radius_m,const JunctionCapSettings& s={}) {
    if(!(s.wide_radius_m>s.tight_radius_m)) return radius_m>=s.wide_radius_m?s.wide_lateral_acceleration_mps2:s.lateral_acceleration_mps2;
    const double f=std::clamp((radius_m-s.tight_radius_m)/(s.wide_radius_m-s.tight_radius_m),0.0,1.0);
    return s.lateral_acceleration_mps2+f*(s.wide_lateral_acceleration_mps2-s.lateral_acceleration_mps2);
}

// The cap for a span of radius R (m/s); infinite when the span is not capped (R at or above
// below_radius_m, or no curvature).
inline double junction_cap(double radius_m,const JunctionCapSettings& s={}) {
    if(!(radius_m<s.below_radius_m)) return INFINITY;
    return junction_path::junction_speed_cap(radius_m,junction_lateral_acceleration(radius_m,s),s.floor_mps);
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
