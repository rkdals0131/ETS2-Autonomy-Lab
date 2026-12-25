#pragma once
// Low-speed zones: the places where the truck goes slowly among things that no map or GT data has
// (toll plazas, barriers and gates, security checkpoints, company yards with their entrances and exits,
// ports, the route's end). A local path may leave the lane there (drive_speed's zone detour), and on the
// followed lane's spans the truck keeps to the zone speed (zone_speed_cap, zone_speed_spans). No ROS here.
//
// What the stack knows of them, as a ZoneMap (zone_map):
//   - a stretch of the followed lane (ZoneSpan, provider s) around each barrier on it (World::barriers:
//     the lane file's toll_gate events, which are toll booths, level crossings and the other barrier
//     kinds, and the game's gates without an event, add_gate_barriers): from barrier_before_m before the
//     barrier to barrier_after_m past it;
//   - an area in plan view (ZoneArea, ROS world) for each company yard of the yard library (C8 index
//     bbox, yard_areas) grown by yard_margin_m, and a circle of route_end_m around the GPS route's end.
// Ports and checkpoints are the gates and barriers above: the game has no zone of its own for them.
//
// Use: build the map once per tick (zone_map), then ask for a place (zone_at: s on the followed lane,
// NaN when the place is not on it, and x, y). A caller without a World fills ZoneMap's vectors itself.
// The zone detour takes a LowSpeedZone (low_speed_zone with a map, low_speed_zone_from_stop without one).
//
// The zone speed (LowSpeedZoneSettings::speed_mps, 0 none) holds on the spans (barriers and gates; the yards
// and the route's end are areas off the lane and have their own drives): the planner's speed cap for
// drive_speed (zone_speed_cap: speed_mps from a span's start to its end, before it the speed from which
// approach_decel_mps2 brings the truck to speed_mps at the start) and the neural policy scene's speed limits
// (neural_scene.hpp: the spans as limits ahead).
#include "planning/world.hpp"
#include "planning/yard_library.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace planning {

enum class ZoneKind : uint8_t {barrier,gate,yard,route_end};
inline const char* zone_kind_name(ZoneKind k) {
    switch(k) {case ZoneKind::barrier: return "barrier";case ZoneKind::gate: return "gate";case ZoneKind::yard: return "yard";default: return "route end";}
}

struct LowSpeedZoneSettings {
    // Around a barrier: barrier_stop.hpp's range_m before it (a toll plaza widens over about that), and a
    // truck and trailer length (16.5 m) plus the plaza's narrowing after it.
    double barrier_before_m=150,barrier_after_m=50;
    // A yard's bbox (its outlines, spots and entrances) grown by the entrance road: a rig length plus the
    // distance to stop from 30 km/h at 1.5 m/s^2 (23 m).
    double yard_margin_m=40;
    // The zone speed on the spans and the deceleration down to it before a span (drive_speed's limit
    // preview's, under the ACC's set-speed ramp).
    double speed_mps=30/3.6,approach_decel_mps2=LimitPreviewSettings{}.deceleration_mps2;
    // The route's end: the company gate or the yard it leads to.
    double route_end_m=150;
};

// A stretch of the followed lane, provider s (the lane's path_id: ZoneMap::path_id).
struct ZoneSpan {ZoneKind kind=ZoneKind::barrier;double from_s=NAN,to_s=NAN;std::string what;};
// An area in plan view (ROS world): a box (x_min, y_min, x_max, y_max), or a circle when radius_m is finite.
struct ZoneArea {
    ZoneKind kind=ZoneKind::yard;
    std::array<double,4> box{NAN,NAN,NAN,NAN};
    double x=NAN,y=NAN,radius_m=NAN;
    std::string what;
    bool holds(double px,double py) const {
        if(std::isfinite(radius_m)) return std::hypot(px-x,py-y)<=radius_m;
        return px>=box[0] && px<=box[2] && py>=box[1] && py<=box[3];
    }
};
struct ZoneMap {
    long long path_id=0;               // the lane the spans are on (0: no lane, no spans)
    std::vector<ZoneSpan> spans;
    std::vector<ZoneArea> areas;
};
// The zone a place is in; in false: none.
struct ZoneHit {
    bool in=false;ZoneKind kind=ZoneKind::barrier;std::string what;
    explicit operator bool() const {return in;}
};

// A company yard of the library as an area (its C8 bbox, not grown).
struct YardArea {std::array<double,4> bbox{};std::string what;};
inline std::vector<YardArea> yard_areas(std::span<const YardIndexEntry> yards) {
    std::vector<YardArea> out;
    for(const auto& y:yards) out.push_back({y.bbox,y.company+(y.city.empty()?"":" "+y.city)});
    return out;
}

inline ZoneMap zone_map(const World& w,std::span<const YardArea> yards,const LowSpeedZoneSettings& s={}) {
    ZoneMap m;
    if(w.lane) {
        m.path_id=w.lane->path_id;
        if(w.lane->service_end() && !w.lane->points.empty()) {
            const auto& end=w.lane->points.back();
            ZoneArea a;a.kind=ZoneKind::route_end;a.what="service stop";
            a.x=end.x;a.y=end.y;a.radius_m=s.route_end_m;
            m.areas.push_back(std::move(a));
        }
        for(const auto& b:w.barriers) {
            const double at=std::isfinite(b.s_locator)?b.s_locator:b.s;
            std::string what=b.gate?"gate":b.semaphore_type.empty()?"barrier":"barrier ("+b.semaphore_type+")";
            m.spans.push_back({b.gate?ZoneKind::gate:ZoneKind::barrier,at-s.barrier_before_m,at+s.barrier_after_m,std::move(what)});
        }
    }
    for(const auto& y:yards) {
        ZoneArea a;a.kind=ZoneKind::yard;a.what="yard "+y.what;
        a.box={y.bbox[0]-s.yard_margin_m,y.bbox[1]-s.yard_margin_m,y.bbox[2]+s.yard_margin_m,y.bbox[3]+s.yard_margin_m};
        m.areas.push_back(std::move(a));
    }
    if(w.route_goal) {
        ZoneArea a;a.kind=ZoneKind::route_end;a.what="the route's end";
        a.x=w.route_goal->goal[0];a.y=w.route_goal->goal[1];a.radius_m=s.route_end_m;
        m.areas.push_back(std::move(a));
    }
    return m;
}

// s: provider s on the map's lane (NaN: not on it); x, y: ROS world. Spans first, then areas, in order.
inline ZoneHit zone_at(const ZoneMap& m,double s,double x,double y) {
    if(std::isfinite(s)) for(const auto& z:m.spans) if(s>=z.from_s && s<=z.to_s) return {true,z.kind,z.what};
    if(std::isfinite(x) && std::isfinite(y)) for(const auto& a:m.areas) if(a.holds(x,y)) return {true,a.kind,a.what};
    return {};
}

// The spans on the map's lane as [from_s, to_s] intervals, sorted and with the overlapping ones joined.
inline std::vector<std::array<double,2>> zone_speed_spans(const ZoneMap& m) {
    std::vector<std::array<double,2>> v;
    for(const auto& z:m.spans) if(std::isfinite(z.from_s) && std::isfinite(z.to_s) && z.to_s>z.from_s) v.push_back({z.from_s,z.to_s});
    std::sort(v.begin(),v.end());
    std::vector<std::array<double,2>> out;
    for(const auto& z:v) {
        if(!out.empty() && z[0]<=out.back()[1]) out.back()[1]=std::max(out.back()[1],z[1]);
        else out.push_back(z);
    }
    return out;
}
// The zone speed's cap for the front bumper at front_s (provider s on the map's lane): cap (m/s, INFINITY
// none) and the span that gives it (what; distance_m from the front bumper to its start, negative inside).
struct ZoneSpeedCap {double cap=INFINITY,distance_m=NAN;std::string what;};
inline ZoneSpeedCap zone_speed_cap(const ZoneMap& m,double front_s,const LowSpeedZoneSettings& s) {
    ZoneSpeedCap out;
    if(!(s.speed_mps>0) || !std::isfinite(front_s)) return out;
    for(const auto& z:m.spans) {
        if(!(front_s<=z.to_s)) continue;
        const double d=z.from_s-front_s;
        const double cap=d<=0?s.speed_mps:std::sqrt(s.speed_mps*s.speed_mps+2*s.approach_decel_mps2*d);
        if(cap<out.cap) out={cap,d,z.what};
    }
    return out;
}

// The plaza of a barrier on the followed lane that holds the truck's body (gap_rear_m behind (x, y) to the front
// bumper): the barrier's prefab span (the junction event of its prefab whose span holds the barrier: a toll plaza
// from where its lanes fan out to the booths to where they merge back, a level crossing; also for a game gate
// keyed with that prefab when the file has no toll_gate event for it), else (a gate without a prefab, or no such
// junction event in the file) the barrier's zone span above. Between toll booths, islands and railings stand
// between the lanes and the lane beside leads to another booth's arm, so no lane change starts in a plaza
// (behavior.hpp's NotInBarrierPlaza, the planner's hold of the neural policy's lever). None when the body is in no plaza.
struct BarrierPlaza {double from_s=NAN,to_s=NAN;uint64_t prefab_uid=0;uint32_t number=0;bool gate=false,prefab=false;};
inline std::optional<BarrierPlaza> barrier_plaza(const World& w,const LowSpeedZoneSettings& s={}) {
    if(!w.lane) return std::nullopt;
    const double front=w.path_s+w.gap_front_m,rear=w.path_s-w.gap_rear_m;
    for(const auto& b:w.barriers) {
        const double at=std::isfinite(b.s_locator)?b.s_locator:b.s;
        if(!std::isfinite(at)) continue;
        BarrierPlaza p{at-s.barrier_before_m,at+s.barrier_after_m,b.prefab_uid,b.number,b.gate,false};
        if(b.prefab_uid!=0)
            for(const auto& j:w.junctions)
                if(j.prefab_uid==b.prefab_uid && at>=j.s && at<=j.s_end) {p.from_s=j.s;p.to_s=j.s_end;p.prefab=true;break;}
        if(front>=p.from_s && rear<=p.to_s) return p;
    }
    return std::nullopt;
}

// The zone detour's view (zone_detour.hpp): whether the truck is in a low-speed zone, and where the zone
// ends on the followed lane (provider s; NaN unknown, an area's end is not on the lane).
struct LowSpeedZone {
    bool inside=false;
    double end_s=NAN;
};
// From a map: the zone holding the truck's place (s on the map's lane, x, y), the end of a span holding it.
inline LowSpeedZone low_speed_zone(const ZoneMap& m,double s,double x,double y) {
    LowSpeedZone out;
    out.inside=bool(zone_at(m,s,x,y));
    if(std::isfinite(s)) for(const auto& z:m.spans) if(s>=z.from_s && s<=z.to_s) out.end_s=std::isfinite(out.end_s)?std::max(out.end_s,z.to_s):z.to_s;
    return out;
}
// drive_speed's, without the map: forced (every place a zone), or the planner's obstacle stop in force (which
// the planner puts in force wherever its line is reachable, obstacle_stop.hpp).
inline LowSpeedZone low_speed_zone_from_stop(bool forced,bool obstacle_stop_in_force) {
    return {forced || obstacle_stop_in_force,NAN};
}

} // namespace planning
