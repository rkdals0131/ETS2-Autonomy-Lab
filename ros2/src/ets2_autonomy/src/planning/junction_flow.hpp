#pragma once
#include "control/driving_style.hpp"
#include "control/junction_geometry.hpp"
#include "control/junction_speed.hpp"
#include "planning/signal_stop.hpp"
#include "planning/world.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace planning {

struct FlowSettings {
    double lateral_m=2.5,heading_deg=30,extend_m=20;
    double approach_full_m=80,approach_join_m=1;
    double merge_straight_deg=junction_straight_deg,merge_winding_deg=45,merge_long_m=30;
    double side_match_m=25;
};

struct JunctionWait {
    long long path_id=0;
    double s=NAN;
    uint64_t prefab_uid=0;
    double distance_m=NAN;
    bool active() const {return std::isfinite(s) && std::isfinite(distance_m);}
};

std::vector<SideStopLine> junction_side_stop_lines(const World& w,double s,uint64_t prefab_uid,const FlowSettings& settings);

inline double body_rear_m(bool trailer) {const junction_geometry::Vehicle v;return trailer?v.hitch+v.trailer_rear:v.cab_rear;}
inline double blinker_start(const World& w,const JunctionBlinker& b,double lead,double opposite_deg=15) {
    double start=b.s-lead;
    if(!w.lane || w.lane->points.size()<2) return start;
    const auto& lane=*w.lane;
    const double toward=b.side<0?1:-1,limit=opposite_deg*std::numbers::pi/180;
    double against=0;
    for(double s=b.s;s-2>=start-1e-9;s-=2) {
        const double a=s-2-lane.start_s,e=s-lane.start_s;
        if(a<0 || e>lane.points.back().s) break;
        against+=std::max(0.0,-toward*std::remainder(lane.heading(e)-lane.heading(a),2*std::numbers::pi));
        if(against>limit) return s;
    }
    return start;
}
inline int junction_blinker(const World& w,double before_m=30,double before_s=3,JunctionBlinker* span=nullptr,double opposite_deg=15) {
    const double front=w.path_s+w.gap_front_m;
    const double lead=std::max(before_m,before_s*(std::isfinite(w.speed)?std::max(0.0,w.speed):0.0));
    for(const auto& j:w.junctions)
        for(const auto& b:j.blinkers)
            if(front>=b.s-lead && w.path_s<=b.s_end && front>=blinker_start(w,b,lead,opposite_deg)) {
                if(span) *span=b;
                return b.side;
            }
    return 0;
}
struct JunctionSignal {
    double before_m=30,before_s=3,match_m=1,opposite_deg=15;
    int side=0;JunctionBlinker span;
    int update(const World& w) {
        if(side!=0)
            for(const auto& j:w.junctions)
                for(const auto& b:j.blinkers)
                    if(b.side==side && std::abs(b.s-span.s)<=match_m && std::abs(b.s_end-span.s_end)<=match_m && w.path_s<=b.s_end) {
                        span=b;
                        // A span nearer in path order whose window is open comes first.
                        JunctionBlinker first;
                        if(const int other=junction_blinker(w,before_m,before_s,&first,opposite_deg);other!=0 && first.s<b.s-match_m) {side=other;span=first;}
                        return side;
                    }
        side=junction_blinker(w,before_m,before_s,&span,opposite_deg);
        return side;
    }
};
namespace junction_flow {
struct FlowLine {
    std::vector<std::array<double,2>> points;
    double conflict_at=0;                         // arc length of the conflict point along points
    double extend_m=0;                            // straight past the last point
    double bridge_from=INFINITY,bridge_to=-INFINITY;   // the bridge's arc span, none when empty
    double bridge_lateral_m=0,bridge_heading_deg=0;     // added to the tolerances on it
};
inline double polyline_length(const std::vector<std::array<double,2>>& line) {
    double total=0;
    for(size_t i=0;i+1<line.size();++i) total+=std::hypot(line[i+1][0]-line[i][0],line[i+1][1]-line[i][1]);
    return total;
}
FlowLine flow_line(const LanePath* followed,const FlowSettings& s,const Conflict& c,const ConflictFlow& f);
// (x, y) against a flow line: the length left along it to the conflict point (negative past it), the
// distance from it, its heading there and whether that is on the bridge.
struct OnFlow {double left=NAN,d=INFINITY,heading=0;bool bridge=false;};
OnFlow on_flow(const FlowLine& f,double x,double y);
// The same for a vehicle heading yaw; none when it is not on the flow (lateral_m, heading_deg, more on the bridge).
std::optional<OnFlow> flow_match(const FlowLine& f,const FlowSettings& s,double x,double y,double yaw);
inline double winding_deg(const LanePath& lane,const Junction& j) {
    double total=0,previous=NAN;
    for(double s=j.s;s<=j.s_end+1e-9;s+=2) {
        const double h=lane.heading(s-lane.start_s);
        if(std::isfinite(previous)) total+=std::abs(h-previous);
        previous=h;
    }
    return total*180/std::numbers::pi;
}
inline bool on_ramp_merge(const LanePath& lane,const Junction& j,const Conflict& c,const FlowSettings& s) {
    return c.kind=="merge" && std::abs(j.turn_deg)<s.merge_straight_deg && (!j.blinkers.empty() || c.radius_m>=s.merge_long_m) &&
           winding_deg(lane,j)<s.merge_winding_deg;
}

} // namespace junction_flow
} // namespace planning
