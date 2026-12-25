#pragma once
// The planner's view of the world (docs: plan stage 2). Filled from ground truth today
// (planner_node.cpp's GT adapter); perception fills the same struct later, so the behavior
// tree and the maneuver state machine never see where it came from. No ROS types here.
#include "control/lane_change_request.hpp"
#include "control/lane_gap.hpp"
#include "control/lane_merge.hpp"
#include "control/path_following.hpp"
#include "control/rig_braking.hpp"
#include "control/speed_limit_preview.hpp"
#include "perception/barrier_arm.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

namespace planning {

using Object=TrafficObject;

// A route event on the followed lane (map_lane_provider --route) at provider arc length s:
// the walker could not reach the route's exit from this lane; lanes_ok are the entry lanes
// that can, ranked from the left, lane the current one.
struct RouteEvent {
    double s;std::vector<int> lanes_ok;int lane;double leave_s=NAN;
    double deadline_s() const {return std::isfinite(leave_s)?leave_s:s;}
};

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
// One SemaphoreState entry (the topic's arrays at one index), without ROS types. x, y, yaw: its
// position (ROS world, m) and its actor's forward axis (rad), NaN when the message did not carry them.
struct SemaphoreEntry {
    uint64_t prefab_uid=0;uint32_t number=0;uint8_t kind=0;uint32_t state=0;
    double time_remaining_s=NAN,green_s=NAN,amber_s=NAN,red_s=NAN,red_amber_s=NAN,cycle_s=NAN,offset_s=NAN;
    double x=NAN,y=NAN,yaw=NAN;
};
// The game's lights and barriers from its message (SemaphoreState). None for one that is not available or misaligned: no
// list of what the game has. Places and headings are NaN when the message lacks them.
template<class M> std::optional<std::vector<SemaphoreEntry>> semaphores_from_message(const M& m) {
    const auto n=m.prefab_uid.size();
    if(!m.available || m.number.size()!=n || m.kind.size()!=n || m.state.size()!=n || m.time_remaining_s.size()!=n || m.green_s.size()!=n ||
       m.amber_s.size()!=n || m.red_s.size()!=n || m.red_amber_s.size()!=n || m.cycle_s.size()!=n || m.offset_s.size()!=n) return std::nullopt;
    const bool placed=m.x.size()==n && m.y.size()==n,turned=placed && m.yaw.size()==n;
    std::vector<SemaphoreEntry> out;
    for(size_t i=0;i<n;++i)
        out.push_back({m.prefab_uid[i],m.number[i],m.kind[i],m.state[i],m.time_remaining_s[i],m.green_s[i],m.amber_s[i],
                       m.red_s[i],m.red_amber_s[i],m.cycle_s[i],m.offset_s[i],placed?m.x[i]:NAN,placed?m.y[i]:NAN,turned?m.yaw[i]:NAN});
    return out;
}

// A barrier on the followed lane (toll gate booth, level crossing, ...): the provider's toll_gate
// event (s where the first curve carrying the semaphore starts, s_locator where the barrier
// itself projects onto the path, NaN in older files; the key prefab uid and number; the resolved
// semaphore type, BarrierManualTimed for a manual booth) and, when a fresh SemaphoreState entry
// of kind barrier joins it (join_barriers), the game's state (0 closing, 1 closed, 2 opening,
// 3 open, 4 unknown). booths: the event's booths of that row (each number with its semaphore type), for
// the type when the join takes another booth's arm.
struct BarrierBooth {uint32_t number=0;std::string semaphore_type;bool usable=true;};
struct Barrier {
    double s=0,s_locator=NAN;
    uint64_t prefab_uid=0;uint32_t number=0;
    std::string semaphore_type;
    std::vector<BarrierBooth> booths;
    bool known=false;                 // an entry of the last SemaphoreState joins it
    uint32_t state=4;
    // A gate: a game entry without a lane file event (add_gate_barriers), at x, y (ROS world).
    bool gate=false;
    double x=NAN,y=NAN;
    // Without an entry joined: the plan distance from the lane's point at the barrier to the nearest
    // barrier entry the game opens and closes (kind 2, states 0 to 3, any key); infinite without one.
    double entry_near_m=INFINITY;
};

// The end of the GPS route (map_lane_provider's <out>.route.json): the goal point and the route's
// polyline in plan view (for the distance left to its end).
struct RouteGoal {
    std::array<double,2> goal{};
    std::vector<std::array<double,2>> polyline;
};

// A prefab the followed lane crosses (the provider's junction event, contract C3, docs/39): the path's
// span in it (s to s_end), the heading change from entry to exit (left positive, degrees), the path
// curves' first non-zero priority (0 none), the spans of path curves with a turn signal (side -1
// left, 1 right) and the start of a path curve with a stop line rule (cross_line; NaN none); whether
// a stop sign or a give way sign faces the path's entry (contract C4: stop_sign, give_way_sign, only
// written when true).
struct JunctionBlinker {double s=0,s_end=0;int side=0;};
struct Junction {
    double s=0,s_end=0;
    uint64_t prefab_uid=0;
    double turn_deg=0;int priority=0;
    std::vector<JunctionBlinker> blinkers;
    double stop_line_s=NAN;
    bool stop_sign=false,give_way_sign=false;
    // Without a stop line: where the truck stops before the junction's first conflict point
    // (junction_conflict_stops below); NaN when not computed or the junction has no conflict.
    double conflict_stop_s=NAN;
    // Where the truck stops at the junction (a stop sign, giving way): the stop line, else before the
    // first conflict point (conflict_stop_s), else where the path enters the prefab.
    double stop_s() const {return std::isfinite(stop_line_s)?stop_line_s:std::isfinite(conflict_stop_s)?conflict_stop_s:s;}
};
// A junction whose path turns less than this either way goes straight through it. On the game's map
// motorway merges turn less (junction_yield.hpp's merge rule), and so do the prefabs that hold
// acceleration lanes' lane_end events on the provider's paths.
inline constexpr double junction_straight_deg=20;
// A flow of other traffic through a conflict point (one of the conflict event's others): its curve's
// priority; the key of the first traffic light up that flow in the prefab (signal false: none) and,
// when a fresh SemaphoreState entry has that key (join_conflict_signals), its state (SemaphoreState's
// values); the flow's centre line towards the conflict point (ROS world, about 3 m apart, the last
// point the conflict point). curve: the descriptor curve of the flow's intersection record (-1 when the
// file has none); in_prefab_m: the flow's length inside the prefab from its entry to the record point
// (the descriptor curves walked back, NaN when the file has none). Both for the AI's exit intent
// (junction_intent.hpp, P1-17).
struct ConflictFlow {
    int priority=0;
    bool signal=false;uint64_t signal_prefab_uid=0;uint32_t signal_number=0;
    bool signal_known=false;uint32_t signal_state=0;
    std::vector<std::array<double,2>> approach;
    int curve=-1;double in_prefab_m=NAN;
};
// A point where the followed lane crosses or merges with other flows in a prefab (the provider's
// conflict event): its s on the path, the prefab, the kind (cross, merge, cross_same_flow), the zone's
// length (radius_m, the record's radius: the zone is s +- radius_m / 2), the path curve's priority
// there and the other flows.
struct Conflict {
    double s=0;
    uint64_t prefab_uid=0;
    std::string kind;
    double radius_m=0;int own_priority=0;
    std::vector<ConflictFlow> others;
};

// What the game has planned for one AI vehicle (TrafficState 0.8.0 from core 0.69.0, docs/34 "AI
// intent", docs/41 E4 and E5): its path segments ahead in path order (segment 0 the lane or prefab part
// it is on; a prefab part with its map prefab, the map node indices where it enters and leaves that
// prefab, -1 inside, and its first and last descriptor curve), the junction conflict slots it will pass
// (segment index, the record's descriptor curve; the game drops a slot once the vehicle has passed it)
// and its turn signal spans (side -1 left, 1 right; metres from the start of segment 0). progress_m: how
// far it is along segment 0, NaN unknown (core 0.69.0). At most max_segments segments and max_slots
// slots: a list at the limit may have been cut.
struct AiIntent {
    static constexpr uint8_t road_lane=1,prefab_part=2;
    static constexpr size_t max_segments=8,max_slots=8,max_blinkers=4;
    struct Segment {uint8_t kind=0;double length=NAN;uint64_t item_uid=0;int node_in=-1,node_out=-1,curve_first=-1,curve_last=-1;};
    struct Slot {int segment=0,curve=0;};
    struct Blinker {int side=0;double start=NAN,end=NAN;};
    uint64_t id=0;
    std::vector<Segment> segments;
    std::vector<Slot> slots;
    std::vector<Blinker> blinkers;
    double progress_m=NAN;
};

struct World {
    double t=0;                       // s, steady
    // Ego (ROS world) and the assistance drive_speed runs.
    double x=0,y=0,z=0,yaw=0,speed=0,accel=NAN,grade=0;
    // The lane change gap's front bumper ahead of (x, y) and the rear end behind it, m:
    // drive_speed's truck front (AssistState) and 15 m with a trailer, 3 m without; 6 and 15
    // until known.
    double gap_front_m=6,gap_rear_m=15;
    // C9 (junction_yield.hpp): the body's real rear end behind (x, y), m: junction_geometry::Vehicle's
    // hitch + trailer rear with a trailer, its cab's rear without, as EgoSweep's rear_m
    // (junction_yield.hpp's body_rear_m); NaN unknown (the yield then takes gap_rear_m).
    double body_rear_m=NAN;
    bool acc=false,lcc=false;
    double set_speed=0;
    // The factor on the truck's own stop decelerations for its mass (control/rig_braking.hpp): 1 up to
    // 44 t, below it for a heavier rig, whose brake decelerates it less.
    double brake_factor=1;
    bool lead=false;double lead_gap=0,lead_speed=0;uint64_t lead_id=0;
    // The turn signal lever: -1 left, 1 right, 0 off (both on: hazards, 0); who set it (0 off,
    // 1 the driver, 2 the assistance) and whether the driver turned the assistance's off.
    int signal=0,signal_by=0;bool signal_cancelled=false;
    // drive_speed's lane change: requested side (waiting for a gap), side in progress, side of
    // the last one if it was interrupted (LCC stopped steering before the merge was done).
    int change_request=0,change_active=0,change_interrupted=0;
    std::vector<Object> objects;
    // The age of the traffic in objects (s): the planner node's time since its last usable
    // TrafficState (infinite before the first; it also empties objects after 0.5 s). 0 for a world
    // filled without one (the simulator, the tests): its objects are current. The junction yield
    // and the toll booth's payment do not take a stale traffic for an empty road.
    double traffic_age_s=0;
    // The followed lane and the same-direction lanes beside it (provider files), and the
    // truck's arc length on the provider's path (the events' s).
    std::optional<LanePath> lane;std::optional<LanePath> left,right;
    double path_s=0;
    std::vector<RouteEvent> route;
    // LiDAR (perception/occupancy.hpp): distance along the lane from (x, y) to where the front bumper is
    // when the rig's swept body first meets an obstacle no GT vehicle explains; inf clear, NaN without LiDAR.
    double blocked_m=NAN;
    // The driver presses the throttle while the ACC drives (AssistState::driver_throttle).
    bool driver_throttle=false;
    const std::optional<LanePath>& side(int s) const {return s<0?left:right;}
    // The traffic lights on the followed lane (provider events, in path order) with their state
    // when known, and the age of the last SemaphoreState (s; infinite before the first).
    std::vector<TrafficLight> lights;
    double semaphores_age_s=INFINITY;
    // How far the last SemaphoreState reaches (semaphore_reach below): infinite when it lists every
    // semaphore the game has near the truck, else the plan distance of its farthest entry.
    double semaphores_reach_m=INFINITY;
    // The traffic light events of the lane files beside (left, right; their own path_id and s),
    // for the stop point on those lanes (signal_stop.hpp's side_stop_lines). No state is joined.
    std::vector<TrafficLight> left_lights,right_lights;
    const std::vector<TrafficLight>& side_lights(int s) const {return s<0?left_lights:right_lights;}
    // The barriers on the followed lane (toll_gate events, path order) joined with the game's
    // state, and those of the lane files beside (no state joined), as the lights above.
    std::vector<Barrier> barriers,left_barriers,right_barriers;
    const std::vector<Barrier>& side_barriers(int s) const {return s<0?left_barriers:right_barriers;}
    // The GPS route's end (none without a route) and the followed lane file's end_reason
    // (distance_limit: the provider can extend the path further).
    std::optional<RouteGoal> route_goal;
    double route_remaining_m=NAN;  // 구동축부터 GPS 끝점까지의 경로 거리. 미추적은 NaN, 경로 밖은 무한대
    std::string lane_end_reason;
    // The junctions (junction events, path order) and conflict points (conflict events) on the
    // followed lane, the flows' traffic light states joined (join_conflict_signals); the junctions of
    // the lane files beside (their own s), for the yield's stop line there.
    std::vector<Junction> junctions,left_junctions,right_junctions;
    std::vector<Conflict> conflicts;
    const std::vector<Junction>& side_junctions(int s) const {return s<0?left_junctions:right_junctions;}
    // The ids among objects of parked vehicles and trailers (traffic GT kind parked_vehicle,
    // parked_trailer): boxes, not traffic that moves.
    std::vector<uint64_t> parked;
    // The AI vehicles' intent from the same TrafficState as objects (AiIntent: the nearest 48 with a
    // path), and whether that message carried the intent arrays at all (ets2_msgs 0.8.0 from core
    // 0.69.0; false for older recordings and relays, and when the arrays did not line up).
    std::vector<AiIntent> intents;
    bool intents_known=false;
    // The game's speed limit now (PowertrainState speed_limit_mps within 1 s: m/s, 0 none; NaN
    // unknown) and the followed lane's speed_limit events (contract C4, s order), for the status's
    // limit ahead (limit_ahead). drive_speed acts on them itself (control/speed_limit_preview.hpp).
    double speed_limit_mps=NAN;
    std::vector<SpeedLimitEvent> speed_limits;
};

// A number of a JSON object's member (NaN when missing or not a number), its integer (fallback when
// missing or not an integer), its string ("" when missing or not a string): the event parsers never
// throw on a field of another type.
inline double json_number(const nlohmann::json& e,const char* key) {
    return e.is_object() && e.contains(key) && e.at(key).is_number()?e.at(key).get<double>():NAN;
}
inline long long json_integer(const nlohmann::json& e,const char* key,long long fallback=0) {
    return e.is_object() && e.contains(key) && e.at(key).is_number_integer()?e.at(key).get<long long>():fallback;
}
inline std::string json_string(const nlohmann::json& e,const char* key) {
    return e.is_object() && e.contains(key) && e.at(key).is_string()?e.at(key).get<std::string>():"";
}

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
// toll_gate events have the same fields and are not traffic lights here. Nor is an event whose
// semaphore_type is "UseProfile": the provider found no slot for that number in the junction's
// semaphore profile, and the game spawns no semaphore for such a number (measured at signal
// junctions: those keys were absent from the game's list), so a stop for it would never end.
inline std::optional<TrafficLight> traffic_light_event(const nlohmann::json& e) {
    if(!e.is_object() || e.value("type","")!="traffic_light" || !e.contains("s") || !e.contains("prefab") || !e.contains("semaphore")) return std::nullopt;
    if(e.contains("semaphore_type") && e.at("semaphore_type").is_string() && e.at("semaphore_type").get<std::string>()=="UseProfile") return std::nullopt;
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

// The topic lists at most the semaphore_list_limit nearest semaphores (lights and barriers) to the
// truck, nearest first (SemaphoreState.msg; the schema's traffic_semaphores.publish_limit). How far a
// message reaches from (x, y): with fewer entries every semaphore the game has near the truck is in it
// (infinite); a full list ends at its farthest entry (plan distance), and a light beyond that may be
// one the list left out. Entries without a position do not count; a full list without any is 0.
inline constexpr size_t semaphore_list_limit=64;
inline double semaphore_reach(const std::vector<SemaphoreEntry>& entries,double x,double y,size_t limit=semaphore_list_limit) {
    if(entries.size()<limit) return INFINITY;
    double reach=0;
    for(const auto& e:entries) if(std::isfinite(e.x) && std::isfinite(e.y)) reach=std::max(reach,std::hypot(e.x-x,e.y-y));
    return reach;
}

// A lane file event as a barrier (type toll_gate, which the provider uses for every barrier kind,
// with a parseable key), else none. s_locator is optional (older files).
inline std::optional<Barrier> barrier_event(const nlohmann::json& e) {
    if(!e.is_object() || e.value("type","")!="toll_gate" || !e.contains("s") || !e.contains("prefab") || !e.contains("semaphore")) return std::nullopt;
    const auto& prefab=e.at("prefab");const auto& number=e.at("semaphore");
    if(!prefab.is_string() || !number.is_number_integer() || !e.at("s").is_number()) return std::nullopt;
    const auto uid=prefab_uid_from_hex(prefab.get<std::string>());
    if(!uid || number.get<long long>()<0) return std::nullopt;
    Barrier barrier;
    barrier.s=e.at("s").get<double>();barrier.prefab_uid=*uid;barrier.number=uint32_t(number.get<long long>());
    if(e.contains("s_locator") && e.at("s_locator").is_number()) barrier.s_locator=e.at("s_locator").get<double>();
    if(e.contains("semaphore_type") && e.at("semaphore_type").is_string()) barrier.semaphore_type=e.at("semaphore_type").get<std::string>();
    if(e.contains("booths") && e.at("booths").is_array())
        for(const auto& b:e.at("booths")) {
            const long long n=json_integer(b,"semaphore",-1);
            if(n>=0) barrier.booths.push_back({uint32_t(n),json_string(b,"semaphore_type"),
                (!b.contains("trucks") || b.at("trucks")==true) && (!b.contains("usable") || b.at("usable")==true)});
        }
    return barrier;
}

// The game's state for each barrier on the followed lane. First by key (prefab uid and number)
// among the barrier entries (kind 2), checked against the arm's place (perception/barrier_arm.hpp):
// when the keyed entry's arm does not cross the lane's point at the barrier's s_locator (s when absent)
// and another barrier entry of the same prefab's does, that entry is the barrier (the nearest pivot
// among those that cross), and the barrier takes its number and its booth's semaphore type ("" when
// the event lists no such booth). An entry without a place or yaw keeps the key's join. Without a key:
// the nearest barrier entry without a prefab (prefab_uid 0: the game lists some barriers that way)
// within match_m, in plan view, of the lane's point at the barrier. Only uid-0 entries take part in
// the position match, so a keyed entry of another barrier is never taken for this one. Barriers
// without either become unknown, with entry_near_m.
void join_barriers(std::vector<Barrier>& barriers,const std::vector<SemaphoreEntry>& entries,const std::optional<LanePath>& lane,double match_m,
                   const perception::BarrierArm& arm={});

// Which game barriers without a lane file event are on the followed lane: the entry within the lane's
// half width plus side_m of its centre line (the arm's pivot stands beside the lane it closes) and
// its axis within heading_rad of the lane's, either way round: the game lists one company gate entry
// for both directions of its road, while the gates of a crossing road lie across the lane.
struct GateMatch {double side_m=1.5,heading_rad=std::numbers::pi/4;};

// The game's barriers on the followed lane that no lane file event gives (company and depot gates
// come without a prefab), as barriers at their place on the lane, replacing those of the last call.
// An entry is one when it is a barrier (kind 2) in a state the game opens and closes (0 to 3; the
// game also lists an entry of kind 2 in state 4 with the key and place of each traffic light, which
// closes nothing), it does not belong to a lane file barrier already (a keyed entry of the same prefab:
// the plaza's other booths close the lanes beside, and join_barriers picks this lane's arm among them;
// an entry without a prefab within match_m of the barrier's point), it projects between the lane's
// ends and gate matches it. s and s_locator: its projection (provider arc length).
void add_gate_barriers(std::vector<Barrier>& barriers,const std::vector<SemaphoreEntry>& entries,const std::optional<LanePath>& lane,
                              double match_m,const GateMatch& gate={});

// A lane file event as a junction (type junction with s, s_end and a parseable prefab), else none.
// Blinker spans without both ends or with a side other than left or right are left out; stop_line_s
// null is NaN; stop_sign and give_way_sign are true only when the field is the boolean true.
std::optional<Junction> junction_event(const nlohmann::json& e);

// A lane file event as a conflict point (type conflict with s and a parseable prefab), else none.
// A flow whose approach is not a line of at least two finite points cannot be watched and is left
// out; a signal without a parseable key is none.
std::optional<Conflict> conflict_event(const nlohmann::json& e);

// The game's state for each conflict flow's traffic light from the entry with its key (the topic's
// latest message, as join_semaphores); flows without one become unknown.
inline void join_conflict_signals(std::vector<Conflict>& conflicts,const std::vector<SemaphoreEntry>& entries) {
    for(auto& c:conflicts)
        for(auto& f:c.others) {
            f.signal_known=false;f.signal_state=0;
            if(!f.signal) continue;
            for(const auto& e:entries)
                if(e.prefab_uid==f.signal_prefab_uid && e.number==f.signal_number) {f.signal_known=true;f.signal_state=e.state;break;}
        }
}

// Where the truck stops at a junction without a stop line (Junction::conflict_stop_s; stop signs and
// giving way, P1-8, P1-13). The prefab entry (the old stop position) can be far from where the traffic
// actually crosses: 70.4 m before the merge at the stop sign of 4cd14de4dfa67fb5 (2026-12-01 drive,
// a slip road onto the main road), where the truck could neither see the other flow nor reach the
// zone quickly. The position is the farther back of two, never before the prefab entry (s):
//   Before the zone the game's AI keeps clear: the junction's first conflict point on the path (the
//     provider's conflict events of that prefab within the junction's span, match_m either side) less
//     its radius_m and zone_standoff_m (3.0 m). In the fourth drive (2026-12-01 21:06-21:31, eight
//     roundabout entries with a give way sign) the AI waiting on an entry stopped its front bumper
//     3.0-3.8 m before the conflict point less its radius (r 7.1-19.9 m, 15 waits), while the
//     priority traffic on the circle drove past it. The truck's front at r + 1.7 m and r - 1.7 m
//     (P1-8's position less drive_speed's 2 m margin) made the AI on the circle stop 12 m short of the
//     merge, 4-5 s each, and the yield waited for those stopped vehicles: 42 s at 2f99e818f9874f92.
//     3.0 is the closest the AI came; drive_speed stops about stop_margin_m (2 m, measured 0.9-3.3 m)
//     before the position. At crossings only two AI waits were seen (r + 1.1 and r + 2.4 m); they
//     take the same standoff, so the truck there stands a little farther back than the AI.
//   Beside, not in, another flow's lane: from the first conflict point less half its zone, back in
//     step_m steps while a front corner of the truck is within the other lane's half width
//     (other_half_width_m; NaN: the followed lane's width / 2, the provider's lane width) plus
//     side_margin_m (1.0 m) of any other flow's centre line of the junction's conflicts (approach,
//     plan view). The corners are truck_half_width_m (1.275 m: 2.55 m, the EU limit) either side of the
//     front bumper, across the heading of the chord heading_m (5 m) back along the path, so a skewed
//     approach counts: the bumper centre's clearance is half lane + truck half width * |cos| of the
//     angle between the truck and the flow + margin. 1.0 m: the AI's own waits had their corners 4.4 m
//     and more from the circle's centre line (2.15 m beyond its lane edge), the truck's 2.99-4.42 m.
// The truck's length does not enter: the stop is for the front bumper and the first conflict is the
// first place the truck meets the other traffic. NaN for a junction with a stop line or no conflict.
struct JunctionStopSettings {
    double zone_standoff_m=3.0,side_margin_m=1.0,other_half_width_m=NAN;
    double truck_half_width_m=1.275,heading_m=5,step_m=.5,match_m=1;
};
// The plan distance from (x, y) to a polyline (infinite for fewer than two points).
inline double polyline_distance(const std::vector<std::array<double,2>>& line,double x,double y) {
    double best=INFINITY;
    for(size_t i=0;i+1<line.size();++i) {
        const double dx=line[i+1][0]-line[i][0],dy=line[i+1][1]-line[i][1],l2=dx*dx+dy*dy;
        const double t=l2>0?std::clamp(((x-line[i][0])*dx+(y-line[i][1])*dy)/l2,0.0,1.0):0.0;
        best=std::min(best,std::hypot(x-line[i][0]-t*dx,y-line[i][1]-t*dy));
    }
    return best;
}
void junction_conflict_stops(std::vector<Junction>& junctions,const std::vector<Conflict>& conflicts,const LanePath& lane,
                                    const JunctionStopSettings& s={});

// The route file (map_lane_provider's <out>.route.json) as the route's end: goal when present,
// else the polyline's last point. None for a file with "unavailable" or without a polyline of at
// least two points.
std::optional<RouteGoal> route_goal_from_json(const nlohmann::json& data);

// The lower speed limit ahead that the status shows ("limit 60 in 180 m"; drive_speed's preview,
// control/speed_limit_preview.hpp, acts on the lane file it follows itself). Among the followed lane's
// events whose s less settings.sdk_lead_m is ahead of the front bumper (path_s + gap_front_m), with a
// limit more than 0.1 m/s below the game's limit now: the one whose preview cap is the lowest, from
// lead_m before its slowing starts, i.e. within (target(game)^2 - target(event)^2) /
// (2 deceleration_mps2) + lead_m of it (target: limit_target); without a game limit (none or unknown)
// within unknown_m. distance_m: from the front bumper to the event's s. None without one.
struct LimitAhead {double limit_mps=NAN,s=NAN,distance_m=NAN;};
std::optional<LimitAhead> limit_ahead(const World& w,const LimitPreviewSettings& settings={},double lead_m=100,double unknown_m=300);
// "limit 60 in 180 m": the limit in km/h and the distance to 10 m.
inline std::string limit_ahead_text(const LimitAhead& a) {
    char text[64];std::snprintf(text,sizeof text,"limit %.0f in %.0f m",a.limit_mps*3.6,std::round(a.distance_m/10)*10);
    return text;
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
    return lane_gap(w.objects,target,target.ego_projection(w.x,w.y,NAN,0,w.yaw).s,w.gap_front_m,w.gap_rear_m,w.speed,w.z,w.grade).what();
}

// Provider arc length on the same stretch as the last tick, also during a lane change.
// With no history and two nearby stretches (a loop), take the earlier compatible one.
inline double lane_path_s(const LanePath& lane,double x,double y,double last_s=NAN,double back_m=20,double yaw=NAN) {
    if(lane.points.size()<2) return lane.start_s;
    const auto p=lane.ego_projection(x,y,last_s-lane.start_s,back_m,yaw);
    if(!std::isfinite(last_s) && p.d<=lane.width && p.s>LanePath::track_window_m) {
        const auto before=lane.project(x,y,0,p.s-LanePath::track_window_m,yaw);
        if(before.d<=lane.width && (!std::isfinite(yaw) || std::cos(lane.heading(before.s)-yaw)>std::abs(std::sin(lane.heading(before.s)-yaw))))
            return lane.start_s+before.s;
    }
    return lane.start_s+p.s;
}

// The truck on the followed lane: (x, y) within half the lane's width of it. After a lane change
// it holds once the provider's file (read once a second) is the new lane. False without a lane.
inline bool on_followed_lane(const World& w) {
    return w.lane && w.lane->points.size()>=2 && w.lane->project(w.x,w.y).d<=w.lane->width/2;
}

// Why the target lane is no target because of how it runs beside the followed one ("" when it
// stays one lane over): drive_speed's check (lane_change_request.hpp, lane_along) over the merge
// it would plan from here (LaneMerge::start from the truck's offset and heading against the target
// with drive_speed's default lane_change_lateral_acceleration_mps2 and lane_change_min_s,
// defaults.hpp; plan_lane_change: shortened for a lane that leaves), so the planner shows the reason
// the executor's request waits for. "" without a followed lane. A lane that leaves with the merge's
// path on the two lanes (LeavesAfterMerge, S48: an exit lane before it splits off) is no problem here:
// the route's change into it starts; the overtake and keep right never ask for one
// (lane_beside_problem below).
inline std::string lane_along_problem(const World& w,const LanePath& target,int side,double a_max=.9,double t_min=4) {
    if(!w.lane || w.lane->points.size()<2 || target.points.size()<2 || side==0) return "";
    const auto p=target.ego_projection(w.x,w.y,NAN,0,w.yaw);
    const double heading_error=std::remainder(w.yaw-target.heading(p.s),2*std::numbers::pi);
    return lane_along_text(plan_lane_change(*w.lane,target,p.s,target.offset(w.x,w.y,p.s),heading_error,w.speed,a_max,t_min,side).along);
}

// The same check for a manoeuvre longer than one lane change (P1-12 F), with lane_beside (a lane that
// leaves is refused whatever the merge's path, S48): over changes lane changes of
// that merge's length plus beyond_m. An overtake moves over, passes the lead (at least to where it is
// now) and moves back: 2 changes and the lead's gap; the third drive's replay (11:12:08.6) started one
// toward a lane beside the followed one for the 63 m change that merged into it at about 90 m, and
// withdrew it 1.6 s later. "" when the lane stays one lane over, else why ("that lane merges with this
// one within 148 m").
// The manoeuvre's length along target: changes lane changes of the merge's length from the truck plus beyond_m.
inline double lane_beside_length(const World& w,const LanePath& target,int changes,double beyond_m,double a_max=.9,double t_min=4) {
    const auto p=target.ego_projection(w.x,w.y,NAN,0,w.yaw);
    const double heading_error=std::remainder(w.yaw-target.heading(p.s),2*std::numbers::pi);
    const auto merge=LaneMerge::start(p.s,target.offset(w.x,w.y,p.s),heading_error,w.speed,a_max,t_min);
    return std::max(1,changes)*merge.length+(std::isfinite(beyond_m)?std::max(0.0,beyond_m):0.0);
}
inline std::string lane_beside_problem(const World& w,const LanePath& target,int side,int changes,double beyond_m,double a_max=.9,double t_min=4) {
    if(!w.lane || w.lane->points.size()<2 || target.points.size()<2 || side==0) return "";
    const auto p=target.ego_projection(w.x,w.y,NAN,0,w.yaw);
    const double length=lane_beside_length(w,target,changes,beyond_m,a_max,t_min);
    const auto along=lane_beside(*w.lane,target,p.s,length,side);   // never into a lane that leaves (S48: lane_along takes one)
    if(along==LaneAlong::Beside) return "";
    char text[96];
    std::snprintf(text,sizeof text,"that lane %s within %.0f m",along==LaneAlong::Leaves?"leaves this one":along==LaneAlong::Merges?"merges with this one":"ends",length);
    return text;
}

// Whether provider s lies inside a junction where the followed lane turns (junction_straight_deg or
// more either way).
inline bool inside_turning_junction(const World& w,double s) {
    for(const auto& j:w.junctions)
        if(j.s<s && s<j.s_end && std::abs(j.turn_deg)>=junction_straight_deg) return true;
    return false;
}

// The end of the turning junction the truck (path_s to its front bumper) is in, NaN when it is in none. Turning
// junctions that follow it closer than join_m (a roundabout's prefabs with short roads between them) count as one
// with it: their end is the end.
inline double turning_junction_end(const World& w,double join_m) {
    double end=NAN;
    for(const auto& j:w.junctions)
        if(std::abs(j.turn_deg)>=junction_straight_deg && j.s<w.path_s+w.gap_front_m && w.path_s<j.s_end) end=std::isfinite(end)?std::max(end,j.s_end):j.s_end;
    for(bool grew=std::isfinite(end);grew;) {
        grew=false;
        for(const auto& j:w.junctions)
            if(std::abs(j.turn_deg)>=junction_straight_deg && j.s_end>end && j.s-end<join_m) {end=j.s_end;grew=true;}
    }
    return end;
}

// A route lane change does not start inside a turning junction (turning_junction_end, joined over fit_m) when it fits
// after it: fit_m (the signal's time and the change's length at the speed) between the junction's end and the
// route's deadline (deadline_m ahead of the truck). Inside, the lane files beside are other flows through the
// junction, and a signal there reads as the junction's exit.
inline bool route_change_waits_for_junction(const World& w,double deadline_m,double fit_m) {
    const double end=turning_junction_end(w,fit_m);
    return std::isfinite(end) && std::isfinite(deadline_m) && w.path_s+deadline_m-end>=fit_m;
}

// Keep right applies on a motorway or an expressway, in towns too, and on roads outside urban areas: the followed
// lane's road at the truck (LanePath::road_at). A lane file without them keeps it.
inline bool keep_right_road(const World& w) {
    if(!w.lane) return true;
    const auto road=w.lane->road_at(w.path_s);
    return road.road_class=="motorway" || road.road_class=="expressway" || road.urban!=1;
}

// Whether the lead (lead_id among objects) waits in a queue at a stop on the followed lane. From the lead forward,
// the vehicles in the lane (as slower_vehicle_ahead counts them) below moving_mps, each with its rear within
// queue_gap_m of the front before it, end with a front from queue_gap_m before a stop to its end: a traffic light's
// stop line, a barrier (to its arm), a junction (from its stop position or entry to its end: a vehicle waiting to
// turn stands in it). True too when the lead is not found in the lane: no lane change for a lead not placed.
// lead_queue_stop: the stop the queue ends at ("light", "barrier", "junction <turn> deg", "lead not in the lane"), "" none.
inline std::string lead_queue_stop(const World& w,double queue_gap_m,double moving_mps) {
    if(!w.lane || w.lane->points.size()<2) return "lead not in the lane";
    const auto& lane=*w.lane;
    const double truck_s=lane.project(w.x,w.y).s;
    // The front of a vehicle in the lane and going its way (provider s), NaN otherwise.
    const auto front_of=[&](const Object& a)->double {
        const auto p=lane.project(a.x,a.y,std::max(0.0,truck_s-50),INFINITY);
        if(!(p.d<=(lane.width+a.width)/2) || other_level(a,w.z,w.grade,p.s-truck_s) || p.segment+1>=lane.points.size()) return NAN;
        const auto& A=lane.points[p.segment];const auto& B=lane.points[p.segment+1];
        if(std::cos(a.yaw-std::atan2(B.y-A.y,B.x-A.x))<=0) return NAN;
        return lane.start_s+p.s+a.length/2;
    };
    const auto lead=std::find_if(w.objects.begin(),w.objects.end(),[&](const Object& a) {return a.id==w.lead_id;});
    if(lead==w.objects.end()) return "lead not in the lane";
    double front=front_of(*lead);
    if(!std::isfinite(front)) return "lead not in the lane";
    for(bool grew=true;grew;) {
        grew=false;
        for(const auto& a:w.objects) {
            if(!(a.speed<moving_mps)) continue;
            const double f=front_of(a);
            if(std::isfinite(f) && f>front && f-a.length-front<=queue_gap_m) {front=f;grew=true;}
        }
    }
    const auto at=[&](double from,double to) {return front>=from-queue_gap_m && front<=to;};
    for(const auto& l:w.lights) if(at(l.s,l.s)) return "light";
    for(const auto& b:w.barriers) if(at(b.s,std::isfinite(b.s_locator)?std::max(b.s,b.s_locator):b.s)) return "barrier";
    for(const auto& j:w.junctions) if(at(std::min(j.s,j.stop_s()),j.s_end)) return "junction "+std::to_string(int(std::lround(j.turn_deg)))+" deg";
    return "";
}
inline bool lead_queued(const World& w,double queue_gap_m,double moving_mps) {return !lead_queue_stop(w,queue_gap_m,moving_mps).empty();}

// The followed lane's nearest end ahead of the truck (path_s) that merges into a lane beside
// (LanePath::lane_ends with a side): that side and the distance, m; side 0 without one.
struct LaneEndAhead {int side=0;double distance_m=INFINITY;};
inline LaneEndAhead lane_end_ahead(const World& w) {
    LaneEndAhead out;
    if(!w.lane) return out;
    for(const auto& e:w.lane->lane_ends) {
        const double ahead=e.s-w.path_s;
        if(e.merge!=0 && ahead>0 && ahead<out.distance_m) out={e.merge,ahead};
    }
    return out;
}

// Whether a lane merges back towards the followed one within range_m of the truck: a change into it would have to
// be undone. side: where that lane lies.
inline bool merges_back(const World& w,const LanePath& target,int side,double range_m) {
    const double on_target=target.start_s+target.ego_projection(w.x,w.y,NAN,0,w.yaw).s;
    return std::any_of(target.lane_ends.begin(),target.lane_ends.end(),
                       [&](const auto& e) {return e.merge==-side && e.s>on_target && e.s-on_target<range_m;});
}

// Moving over early out of a lane that ends by merging into the lane beside (an acceleration lane):
// the side to change to, else 0. The end within range_m ahead of the truck and the lane on its
// side one lane over the truck now (the truck's offset from it 0.5 to 1.6 of its width on the far
// side, drive_speed's start rule), so the change is asked for as soon as the lanes run side by
// side, and the gap rule decides when it starts; or, with signal_m (the signal before the lane is
// there), the end within signal_m. holding: a change for it under way to that side, which keeps the
// side while the end is ahead and the lane there (a lane briefly out of the start rule's band does
// not withdraw it). An end inside a junction where the followed lane turns is a turning lane joining
// the others in the junction, not an acceleration lane: 0. No change starts while the truck (path_s to
// its front bumper) is inside such a junction: the lane files beside it there are other flows through
// the junction. Nor into a lane beside that itself ends, merging back towards the followed lane, before
// the followed lane's end: the change there would have to be undone.
inline int lane_end_side(const World& w,double range_m,double signal_m=0,int holding=0) {
    const auto end=lane_end_ahead(w);
    if(end.side==0 || !(end.distance_m<=range_m)) return 0;
    if(inside_turning_junction(w,w.path_s+end.distance_m)) return 0;
    const auto& target=w.side(end.side);
    const bool there=target && target->points.size()>=2;
    if(holding==end.side && there) return end.side;
    if(inside_turning_junction(w,w.path_s) || inside_turning_junction(w,w.path_s+w.gap_front_m)) return 0;
    if(there && merges_back(w,*target,end.side,end.distance_m)) return 0;
    if(end.distance_m<=signal_m) return end.side;
    if(!there) return 0;
    const auto p=target->ego_projection(w.x,w.y,NAN,0,w.yaw);
    const double off=target->offset(w.x,w.y,p.s)*end.side;
    return off>.5*target->width && off<1.6*target->width?end.side:0;
}

// The first vehicle ahead on a lane (in it and going its way as lane_gap counts them, on the
// truck's level; up to one and a half lanes to its right, too, where the lane is the road's rightmost by
// the time that vehicle has driven within_s: an entry joins it there) whose rear is 0 to range m ahead of the front bumper and that the truck, picking up
// speed towards its set speed at free_accel_mps2, comes up to (lane_gap's distance ahead) within
// within_s; its id, none when there is none. AI trailers are boxes of their own (their tractor's speed).
inline std::optional<uint64_t> vehicle_reached_ahead(const World& w,const LanePath& lane,double range,double within_s,double free_accel_mps2) {
    const double s=lane.project(w.x,w.y).s,v=std::max(0.0,w.speed),gain=std::max(0.0,w.set_speed-v);
    const double up=std::min(within_s,gain/free_accel_mps2);
    const double way=v*within_s+free_accel_mps2*up*(within_s-up/2);
    for(const auto& a:w.objects) {
        const auto p=lane.project(a.x,a.y,std::max(0.0,s-50),s+w.gap_front_m+range+50);
        const auto lanes=lane.lanes_at(p.s+lane.start_s+std::max(0.,a.speed)*within_s);
        const bool entry=p.offset<0 && p.d<=1.5*lane.width && lanes.rank>=0 && lanes.rank==lanes.count-1;
        if(!(entry || p.d<=(lane.width+a.width)/2) || other_level(a,w.z,w.grade,p.s-s) || p.segment+1>=lane.points.size()) continue;
        const auto& A=lane.points[p.segment];const auto& B=lane.points[p.segment+1];
        if(std::cos(a.yaw-std::atan2(B.y-A.y,B.x-A.x))<=(entry?.7:0)) continue;
        const double ahead=p.s-a.length/2-(s+w.gap_front_m);
        if(ahead>=0 && ahead<=range && way-a.speed*within_s>ahead-(5+.5*v)) return a.id;
    }
    return std::nullopt;
}

// Whether the lane numbers at path s `to` (a route event's ranks, numbered at its prefab) number
// the lanes at `from` the same way: the followed lane keeps its rank from the left between them, by
// the lane file's lane_rank and "lanes" events (LanePath::lane_counts). Lanes added or ending on the
// right keep them (S49: stuttgart's exit lane added on the right after a short lane there had
// ended; a dropped count held the change and the truck missed the exit); unknown numbers (an older
// provider) keep them too. So do lanes added on the left (the rank and the count up by the same number):
// the lanes there keep their order, and the event's lane on the left is one of the new lanes.
inline bool route_lanes_hold(const LanePath& lane,double from,double to) {
    int rank=lane.lane_rank,count=lane.lane_count;
    for(const auto& c:lane.lane_counts) {
        if(c.s<=from) {rank=c.rank;count=c.count;continue;}
        if(c.s>=to) break;
        const bool added_left=c.rank>rank && count>0 && c.count-count==c.rank-rank;
        if(rank>=0 && c.rank!=rank && !added_left) return false;
        rank=c.rank;count=c.count;
    }
    return true;
}

// Where the lane the route wants appears beside the followed one between path s `from` and the route
// event at `to` (its lanes event: a lane added on the left for side -1, the count up with the rank kept
// for side 1), NaN when it is there already or unknown. The last such place before the event: the lane
// that reaches it.
inline double route_lane_start(const LanePath& lane,double from,double to,int side) {
    int rank=lane.lane_rank,count=lane.lane_count;
    double start=NAN;
    for(const auto& c:lane.lane_counts) {
        if(c.s<=from) {rank=c.rank;count=c.count;continue;}
        if(c.s>=to) break;
        const bool added=count>0 && (side<0?c.rank>rank && c.count-count==c.rank-rank:side>0 && c.rank==rank && c.count>count);
        if(added) start=c.s;
        else if(c.count<count) start=NAN;
        rank=c.rank;count=c.count;
    }
    return start;
}

struct RouteMiss {double ahead=INFINITY;const LanePath::RouteNeed* need=nullptr;};
inline RouteMiss route_miss(const LanePath& lane,double s,double range) {
    for(const auto& need:lane.route_needs) {
        const double end_s=std::isfinite(need.leave_s)?need.leave_s:need.s;
        const double ahead=end_s-s;
        if(ahead>=0 && ahead<=range && !need.lanes_ok.empty()) return {ahead,&need};
    }
    return {};
}
inline bool same_exit(const LanePath::RouteNeed* a,const LanePath::RouteNeed* b) {
    return a && b && !a->prefab.empty() && !a->exit_node.empty() && a->prefab==b->prefab && a->exit_node==b->exit_node;
}
inline bool route_allows(const World& w,int side,double range=1500) {
    const auto& lane=w.side(side);
    if(!lane || lane->points.size()<2) return true;
    const auto there=route_miss(*lane,lane->start_s+lane->project(w.x,w.y).s,range);
    const auto here=w.lane?route_miss(*w.lane,w.path_s,range):RouteMiss{};
    return same_exit(there.need,here.need) || !(there.ahead<here.ahead);
}

// The lanes the route needs crossed for its next exit within range: positive to the right, 0 none.
inline int route_lanes(const World& w,double range=1500) {
    for(const auto& e:w.route) {
        const double ahead=e.deadline_s()-w.path_s;
        if(ahead<0 || ahead>range || e.lanes_ok.empty()) continue;
        if(w.lane && !route_lanes_hold(*w.lane,w.path_s,e.s)) return 0;
        int best=e.lanes_ok.front();
        for(int k:e.lanes_ok) if(std::abs(k-e.lane)<std::abs(best-e.lane)) best=k;
        const int side=best>e.lane?1:best<e.lane?-1:0;
        if(side!=0 && !route_allows(w,side,range)) return 0;
        return best-e.lane;
    }
    return 0;
}
inline int route_side(const World& w,double range=1500) {
    const int lanes=route_lanes(w,range);
    return (lanes>0)-(lanes<0);
}

inline double route_distance(const World& w,double range=1500) {
    if(route_side(w,range)==0) return INFINITY;
    for(const auto& e:w.route) {
        const double ahead=e.deadline_s()-w.path_s;
        if(ahead<0 || ahead>range || e.lanes_ok.empty()) continue;
        return ahead;
    }
    return INFINITY;
}

// The distance from the truck to where the lane route_side() wants appears beside the followed lane
// (route_lane_start for route_side's event), infinite when it is there already, unknown or no side is wanted.
inline double route_lane_start_distance(const World& w,double range=1500) {
    const int side=route_side(w,range);
    if(side==0 || !w.lane) return INFINITY;
    for(const auto& e:w.route) {
        const double ahead=e.deadline_s()-w.path_s;
        if(ahead<0 || ahead>range || e.lanes_ok.empty()) continue;
        const double start=route_lane_start(*w.lane,w.path_s,e.s,side);
        return std::isfinite(start)?std::max(0.0,start-w.path_s):INFINITY;
    }
    return INFINITY;
}

// Whether the lane beside now is the one route_side() wants: it runs beside the followed lane up to the route's
// event. Where the wanted lane begins farther on (route_lane_start), the lane beside before it is another road's:
// one that leaves, or merges back first.
inline bool route_lane_beside(const World& w,double range=1500) {
    const int side=route_side(w,range);
    const auto& target=w.side(side);
    if(side==0 || !target || target->points.size()<2 || !w.lane) return false;
    for(const auto& e:w.route) {
        const double ahead=e.deadline_s()-w.path_s;
        if(ahead<0 || ahead>range || e.lanes_ok.empty()) continue;
        if(merges_back(w,*target,side,ahead)) return false;
        const double start=route_lane_start(*w.lane,w.path_s,e.s,side);
        if(!std::isfinite(start)) return true;
        const auto beside=[side](const LanePath::LaneCount& c) {return side<0?c.rank>0:c.rank+1<c.count;};
        if(!beside(w.lane->lanes_at(w.path_s))) return false;
        return std::all_of(w.lane->lane_counts.begin(),w.lane->lane_counts.end(),
                           [&](const auto& c) {return c.s<=w.path_s || c.s>=start || beside(c);});
    }
    return true;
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
