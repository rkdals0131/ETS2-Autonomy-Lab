#pragma once
// The planner's view of the world (docs: plan stage 2). Filled from ground truth today
// (planner_node.cpp's GT adapter); perception fills the same struct later, so the behavior
// tree and the maneuver state machine never see where it came from. No ROS types here.
#include "control/lane_gap.hpp"
#include "control/path_following.hpp"
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace planning {

using Object=TrafficObject;

// A route event on the followed lane (map_lane_provider --route) at provider arc length s:
// the walker could not reach the route's exit from this lane; lanes_ok are the entry lanes
// that can, ranked from the left, lane the current one.
struct RouteEvent {double s;std::vector<int> lanes_ok;int lane;};

// A traffic light on the followed lane: the provider's traffic_light event (its stop line at
// provider arc length s and the key to the game's semaphore: prefab uid and number) and, when a
// fresh /ets2/ground_truth/semaphores entry has that key, the game's state and signal plan
// (SemaphoreState's values: state 0 off, 1 amber to red, 2 red, 4 amber to green, 8 green,
// 32 asleep; times in s).
struct TrafficLight {
    double s=0;
    uint64_t prefab_uid=0;uint32_t number=0;
    std::string semaphore_type;
    bool known=false;                 // the last SemaphoreState had this key
    uint32_t state=0;double time_remaining_s=NAN;
    double green_s=NAN,amber_s=NAN,red_s=NAN,red_amber_s=NAN,cycle_s=NAN,offset_s=NAN;
};
// One SemaphoreState entry (the topic's arrays at one index), without ROS types.
struct SemaphoreEntry {
    uint64_t prefab_uid=0;uint32_t number=0;uint8_t kind=0;uint32_t state=0;
    double time_remaining_s=NAN,green_s=NAN,amber_s=NAN,red_s=NAN,red_amber_s=NAN,cycle_s=NAN,offset_s=NAN;
};

struct World {
    double t=0;                       // s, steady
    // Ego (ROS world) and the assistance drive_speed runs.
    double x=0,y=0,z=0,yaw=0,speed=0,grade=0;
    // The lane change gap's front bumper ahead of (x, y) and the rear end behind it, m:
    // drive_speed's truck front (AssistState) and 15 m with a trailer, 3 m without; 6 and 15
    // until known.
    double gap_front_m=6,gap_rear_m=15;
    bool acc=false,lcc=false;
    double set_speed=0;
    bool lead=false;double lead_gap=0,lead_speed=0;uint64_t lead_id=0;
    // The turn signal lever: -1 left, 1 right, 0 off (both on: hazards, 0); who set it (0 off,
    // 1 the driver, 2 the assistance) and whether the driver turned the assistance's off.
    int signal=0,signal_by=0;bool signal_cancelled=false;
    // drive_speed's lane change: requested side (waiting for a gap), side in progress, side of
    // the last one if it was interrupted (LCC stopped steering before the merge was done).
    int change_request=0,change_active=0,change_interrupted=0;
    std::vector<Object> objects;
    // The followed lane and the same-direction lanes beside it (provider files), and the
    // truck's arc length on the provider's path (the events' s).
    std::optional<LanePath> lane;std::optional<LanePath> left,right;
    double path_s=0;
    std::vector<RouteEvent> route;
    // LiDAR (perception/occupancy.hpp): distance along the lane to the first obstacle no GT
    // vehicle explains; inf clear, NaN without LiDAR.
    double blocked_m=NAN;
    const std::optional<LanePath>& side(int s) const {return s<0?left:right;}
    // The traffic lights on the followed lane (provider events, in path order) with their state
    // when known, and the age of the last SemaphoreState (s; infinite before the first).
    std::vector<TrafficLight> lights;
    double semaphores_age_s=INFINITY;
    // The traffic light events of the lane files beside (left, right; their own path_id and s),
    // for the stop point on those lanes (signal_stop.hpp's side_stop_lines). No state is joined.
    std::vector<TrafficLight> left_lights,right_lights;
    const std::vector<TrafficLight>& side_lights(int s) const {return s<0?left_lights:right_lights;}
};

// The provider's prefab uid ("57be2c3c76b0001": hex without leading zeros) as SemaphoreState's
// prefab_uid; none for an empty, non-hex or longer than 64-bit string.
inline std::optional<uint64_t> prefab_uid_from_hex(const std::string& hex) {
    if(hex.empty() || hex.size()>16) return std::nullopt;
    uint64_t value=0;
    for(const char c:hex) {
        const int digit=c>='0' && c<='9'?c-'0':c>='a' && c<='f'?c-'a'+10:c>='A' && c<='F'?c-'A'+10:-1;
        if(digit<0) return std::nullopt;
        value=value<<4|uint64_t(digit);
    }
    return value;
}

// A lane file event as a traffic light (type traffic_light with a parseable key), else none.
// toll_gate events have the same fields and are not traffic lights here.
inline std::optional<TrafficLight> traffic_light_event(const nlohmann::json& e) {
    if(!e.is_object() || e.value("type","")!="traffic_light" || !e.contains("s") || !e.contains("prefab") || !e.contains("semaphore")) return std::nullopt;
    const auto& prefab=e.at("prefab");const auto& number=e.at("semaphore");
    if(!prefab.is_string() || !number.is_number_integer() || !e.at("s").is_number()) return std::nullopt;
    const auto uid=prefab_uid_from_hex(prefab.get<std::string>());
    if(!uid || number.get<long long>()<0) return std::nullopt;
    TrafficLight light;
    light.s=e.at("s").get<double>();light.prefab_uid=*uid;light.number=uint32_t(number.get<long long>());
    light.semaphore_type=e.value("semaphore_type","");
    return light;
}

// The game's state for each light from the entries with its key (the topic's latest message);
// lights without one become unknown.
inline void join_semaphores(std::vector<TrafficLight>& lights,const std::vector<SemaphoreEntry>& entries) {
    for(auto& light:lights) {
        light.known=false;light.state=0;light.time_remaining_s=light.green_s=light.amber_s=light.red_s=light.red_amber_s=light.cycle_s=light.offset_s=NAN;
        for(const auto& e:entries) {
            if(e.prefab_uid!=light.prefab_uid || e.number!=light.number) continue;
            light.known=true;light.state=e.state;light.time_remaining_s=e.time_remaining_s;
            light.green_s=e.green_s;light.amber_s=e.amber_s;light.red_s=e.red_s;light.red_amber_s=e.red_amber_s;
            light.cycle_s=e.cycle_s;light.offset_s=e.offset_s;
            break;
        }
    }
}

// Time to collision with the lead (s), infinite when not closing.
inline double lead_ttc(const World& w) {
    if(!w.lead) return INFINITY;
    const double closing=w.speed-w.lead_speed;
    return closing>.1?w.lead_gap/closing:INFINITY;
}

// Why a lane change to the target lane cannot start now ("" when the gap is free): drive_speed's
// gap rule (control/lane_gap.hpp), so the shadow planner and the executor agree. drive_speed
// measures from the rear point, the planner from (x, y) (base_link: the drive axle), so the rear
// limit is the rear point's offset (0 to 0.5 m) further back in drive_speed.
inline std::string gap_problem(const World& w,const LanePath& target) {
    return lane_gap(w.objects,target,target.project(w.x,w.y).s,w.gap_front_m,w.gap_rear_m,w.speed,w.z,w.grade).what();
}

// The first vehicle ahead on a lane (in it and going its way as lane_gap counts them, on the
// truck's level) whose rear is 0 to range m ahead of the front bumper and that is slower than
// below_mps; its id, none when there is none. AI trailers are boxes of their own (their
// tractor's speed).
inline std::optional<uint64_t> slower_vehicle_ahead(const World& w,const LanePath& lane,double range,double below_mps) {
    const double s=lane.project(w.x,w.y).s;
    for(const auto& a:w.objects) {
        const auto p=lane.project(a.x,a.y,std::max(0.0,s-50),s+w.gap_front_m+range+50);
        if(!(p.d<=(lane.width+a.width)/2) || other_level(a,w.z,w.grade,p.s-s) || p.segment+1>=lane.points.size()) continue;
        const auto& A=lane.points[p.segment];const auto& B=lane.points[p.segment+1];
        if(std::cos(a.yaw-std::atan2(B.y-A.y,B.x-A.x))<=0) continue;
        const double ahead=p.s-a.length/2-(s+w.gap_front_m);
        if(ahead>=0 && ahead<=range && a.speed<below_mps) return a.id;
    }
    return std::nullopt;
}

// The side to move to for the nearest route event within range: towards the nearest lane
// that reaches the route's exit (lanes ranked from the left), 0 when none or already there.
inline int route_side(const World& w,double range=1500) {
    for(const auto& e:w.route) {
        const double ahead=e.s-w.path_s;
        if(ahead<0 || ahead>range || e.lanes_ok.empty()) continue;
        int best=e.lanes_ok.front();
        for(int k:e.lanes_ok) if(std::abs(k-e.lane)<std::abs(best-e.lane)) best=k;
        return best>e.lane?1:best<e.lane?-1:0;
    }
    return 0;
}

// A lead slower than the set speed (by margin) within range, continuously for hold seconds:
// worth passing. Feed it every tick.
struct SlowLead {
    double margin_mps=10/3.6,range_m=100,hold_s=8;
    double since=NAN;
    bool update(const World& w) {
        const bool slow=w.acc && w.lead && w.lead_gap<range_m && w.lead_speed<w.set_speed-margin_mps;
        if(!slow) {since=NAN;return false;}
        if(std::isnan(since)) since=w.t;
        return w.t-since>=hold_s;
    }
};

} // namespace planning
