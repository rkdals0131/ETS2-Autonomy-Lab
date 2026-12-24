#pragma once
#include "junction_geometry.hpp"
#include "path_following.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

struct JunctionCapSettings {
    double narrow_lateral_acceleration_mps2=1,narrow_radius_m=6;
    double lateral_acceleration_mps2=1.5,tight_radius_m=8;
    double wide_lateral_acceleration_mps2=2.5,wide_radius_m=12;
    double floor_mps=8/3.6;
    double below_radius_m=30;
};

inline double junction_lateral_acceleration(double radius_m,const JunctionCapSettings& s={}) {
    const auto between=[radius_m](double r0,double a0,double r1,double a1) {
        if(!(r1>r0)) return radius_m>=r1?a1:a0;
        return a0+std::clamp((radius_m-r0)/(r1-r0),0.0,1.0)*(a1-a0);
    };
    if(radius_m<=s.tight_radius_m) return between(s.narrow_radius_m,s.narrow_lateral_acceleration_mps2,s.tight_radius_m,s.lateral_acceleration_mps2);
    return between(s.tight_radius_m,s.lateral_acceleration_mps2,s.wide_radius_m,s.wide_lateral_acceleration_mps2);
}

inline double junction_cap(double radius_m,const JunctionCapSettings& s={}) {
    if(!(radius_m<s.below_radius_m)) return INFINITY;
    return junction_geometry::junction_speed_cap(radius_m,junction_lateral_acceleration(radius_m,s),s.floor_mps);
}

inline double junction_radius(const LanePath& lane,double from,double to) {
    if(lane.points.size()<2 || !std::isfinite(from) || !std::isfinite(to) || to<from) return INFINITY;
    constexpr double margin=8;
    std::vector<junction_geometry::Xy> xy;double first=NAN;
    for(const auto& p:lane.points) {
        if(p.s<from-margin) continue;
        if(p.s>to+margin) break;
        if(xy.empty()) first=p.s;
        xy.push_back({p.x,p.y});
    }
    if(xy.size()<2) return INFINITY;
    try {return junction_geometry::min_radius(xy,from-first,to-first);} catch(const std::exception&) {return INFINITY;}
}
