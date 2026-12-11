#pragma once
#include "acc_leads.hpp"
#include "path_following.hpp"
#include "stop_point.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

inline constexpr uint64_t curve_lead_id=std::numeric_limits<uint64_t>::max()-2;
static_assert(curve_lead_id!=lane_end_lead_id && curve_lead_id!=stop_point_lead_id);

namespace curve_lead {

struct Point {double distance,speed;};

struct Lead {
    double gap=std::numeric_limits<double>::infinity();
    double speed=0;
    double distance=NAN;
    double aim=std::numeric_limits<double>::infinity();
    double asks=std::numeric_limits<double>::infinity();
    bool found() const {return std::isfinite(gap);}
};

inline double gap_for(double v_c,double asks,double th) {
    const double c=acc_leads::approach_mps2/acc_leads::gap_slope_per_s;
    const double r=std::max(0.0,asks-v_c)+c;
    return acc_standstill_gap_m+acc_leads::time_gap(th)*v_c+(r*r-c*c)/(2*acc_leads::approach_mps2);
}

inline Lead choose(const std::vector<Point>& points,double braking_mps2,double th,double early_s=0) {
    Lead best;
    for(const auto& p:points) {
        if(!std::isfinite(p.speed) || !(p.speed>=0)) continue;
        const double v_c=std::max(p.speed,acc_leads::lead_moving_mps),d=std::max(0.0,p.distance);
        const double aim=std::sqrt(v_c*v_c+2*braking_mps2*std::max(0.0,d-early_s*v_c));
        if(aim<best.aim) {best.aim=aim;best.asks=std::sqrt(v_c*v_c+2*braking_mps2*d);best.speed=v_c;best.distance=p.distance;}
    }
    if(std::isfinite(best.aim)) best.gap=gap_for(best.speed,best.aim,th);
    return best;
}

inline double brake_need(const Lead& lead,double v,double early_s) {
    if(!lead.found() || !(v>lead.speed)) return 0;
    const double room=lead.distance-early_s*lead.speed;
    return room>0?(v*v-lead.speed*lead.speed)/(2*room):0;
}

inline double request_floor(const Lead& lead,double v,double early_s,double limit_mps2) {
    const double need=brake_need(lead,v,early_s);
    return need>0?-std::min(need,limit_mps2):NAN;
}

struct Gate {
    double margin_mps=.3,hysteresis_mps=.5;
    bool on=false;
    bool update(const Lead& lead,double speed) {
        return on=lead.found() && (lead.asks+margin_mps<speed || (on && lead.aim<speed+hysteresis_mps));
    }
};

inline void lane_points(const LanePath& lane,double from_s,double lateral_acceleration,std::vector<Point>& out,
                        double horizon_m=700,double step_m=5,double window_m=10) {
    if(lane.points.empty()) return;
    const auto end=std::min(from_s+horizon_m,lane.points.back().s);
    for(double s=std::ceil(from_s/step_m)*step_m;s<=end;s+=step_m) {
        const auto k=std::abs(lane.curvature(s,window_m));
        if(k>1e-6) out.push_back({s-from_s,std::sqrt(lateral_acceleration/k)});
    }
}

} // namespace curve_lead
