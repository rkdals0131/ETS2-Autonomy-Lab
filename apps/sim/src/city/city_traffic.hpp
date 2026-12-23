#pragma once
// AI traffic of the city simulator (P3-3a) on the lane graph (city/graph.hpp). Each vehicle drives
// along a plan of lanes chosen as it goes (at a lane's end one of its next lanes, straight ahead
// preferred), its speed from IDM (sim::idm_accel, the highway simulator's) behind the nearest vehicle
// on its plan, a stop target or the curve ahead. Before a junction it decides at the stop line of
// the prefab's entry:
//   - traffic lights: red and red-amber stop, amber stops when it can at amber_decel_mps2;
//   - right of way: for each conflict (city/graph.hpp) of its lanes through the prefab with a lane of
//     higher priority (or equal priority and the other arrives first), the vehicles (AI and ego)
//     whose plan reaches that lane are timed into the conflict zone; overlapping intervals with
//     yield_margin_s either side mean wait. A flow whose own light is red is empty. A flow of lower
//     priority counts only with the vehicles already in the prefab (past their stop line) or too fast
//     to stop before the zone (over 2.5 m/s^2). A vehicle that has waited wait_force_s goes (no
//     gridlock).
// Once its front passes the stop line it is committed to the junction (it still follows leaders).
// Vehicles enter at the graph's entries (Poisson, a rate per entry) and leave at lanes without a
// next lane. The ego takes part through Mover entries the simulator sets each step: AI vehicles
// follow it and time it at conflicts like any other vehicle; it is never moved here.
// S47 (README "AI 규칙과 충돌 원인 (S47)"): no vehicle on a road whose traffic lane type is no_vehicles
// (C1 class; the game runs no AI traffic there), nor on a prefab curve that only leads to one. The ego's boxes and the area it sweeps in the next 3 s (Mover::swept)
// are looked at as boxes, whatever lane the ego is on (or none): a vehicle holds at its stop line while
// that area covers its path through the prefab ("ego"), and on the way it stops short of the ego's boxes
// in its path and of the predicted ones it would meet; an oncoming ego that comes into its lane makes it
// move aside within its lane (Vehicle::shift). Right of way leaves out the vehicles queued behind on the
// vehicle's own lanes and a vehicle holding at its stop line that started waiting later; the time waited
// for right of way survives a brief release while stopped. Boxes more than level_dz_m apart in height
// (an overpass) never meet. The ego is timed for right of way as game 1.62.3.3 times the player
// (TrafficParams::ego_game_timing), and a hold for right of way or for the ego stops short of the ego's path ahead
// (Mover::path, TrafficParams::stop_short).
#include "city/graph.hpp"
#include "city/signals.hpp"
#include "control/lane_gap.hpp"
#include "traffic.hpp"
#include <array>
#include <cmath>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

namespace city {

enum class AiStyle : uint8_t { Yielding = 0, Normal = 1, Assertive = 2 };

struct TrafficParams {
    double density_per_km=10;                        // initial vehicles per km of lane
    double entry_radius_m=0,exit_radius_m=0;          // optional truck-centred traffic window (0: entire map)
    double spawn_per_hour_route=420,spawn_per_hour_branch=180;
    double speed_limit_kmh=50;                       // default when the road class has no speed
    bool road_speed=false;                          // C1 routing speeds, not posted limits
    double v0_factor[2]{.9,1.1};
    double van_share=.15,bus_share=.05;
    double car_length[2]{3.9,4.9},van_length[2]{5.2,6.8},bus_length[2]{10,12};
    double lateral_accel_mps2=2.5;                   // the curve speed of AI drivers
    // wait_force_s: the simulator's deadlock guard. Game 1.62.3.3 has no timeout for a vehicle waiting for the player.
    double yield_margin_s=1.5,wait_force_s=25,amber_decel_mps2=3.0;
    double launch_mps2=1.5;                          // a waiting vehicle's start, for the timing
    double stopped_mps=.5,waiting_far_m=15;          // stopped this far from a zone: a waiting vehicle, not traffic
    double lookahead_m=160,stop_margin_m=1.0;
    double keep_clear_m=40;                          // no vehicle is placed this close to the ego
    // No vehicle enters at an entry this close to the ego (P1-12): entries at the strip's edge can be
    // inside a junction (de-start's prefab 4cd14de47826a1d4), and a vehicle appearing there 26-30 m from
    // the truck 3 s before the conflict hit it (de-start seeds 1 and 2), which no planner could see coming.
    // 150 m: the planner's World holds objects from 150 m behind to 250 m ahead, a flow's approach line 80 m.
    double spawn_clear_m=150;
    bool spawn=true;
    // S47: a predicted ego box (Mover::swept) counts where the vehicle would be within this of its time;
    // the ego is looked for this far ahead (at least; more at speed, to stop at 2 m/s^2).
    double sweep_margin_s=1.0,ego_look_m=30;
    // S47: along the vehicle's path (a merge, a turn into the ego's road) it goes ahead of the ego's predicted
    // boxes only this much before the ego gets there.
    double merge_headway_s=3.0;
    double level_dz_m=3.0;                           // boxes this far apart in height are on different levels
    double shift_rate_mps=.6,shift_clear_m=.3;       // the move aside in the lane: speed, clearance it wants
    // The ego in right of way as game 1.62.3.3 times the player (junction judge 0x12FB380, the player's arrival
    // 0x12BE100). Standing (below ego_still_mps: the game takes the player's speed below 0.01 m/s as 0) more than
    // ego_far_m short of the conflict: not coming. Braking harder than ego_braking_mps2: arriving at d/v; otherwise
    // accelerating at ego_accel_mps2 up to max(v, ego_vmax_mps). Overlap within ego_yield_margin_s (the game's 2.0 s;
    // the AI among themselves keep yield_margin_s). A standing ego's predicted boxes (Mover::swept) are not looked
    // at, its boxes now are. false: the ego timed as an AI vehicle (launch_mps2 to 8 m/s, yield_margin_s; a waiting
    // ego more than 3 m short not coming).
    bool ego_game_timing=true;
    double ego_still_mps=.01,ego_far_m=5,ego_braking_mps2=1,ego_accel_mps2=.7,ego_vmax_mps=25,ego_yield_margin_s=2;
    // The move aside for an oncoming ego (Vehicle::shift). false: never.
    bool ego_shift=true;
    // false: a vehicle waiting for the truck never gives up (wait_force_s counts only between AI vehicles), as
    // game 1.62.3.3: it honks and waits.
    bool ego_force=true;
    // A vehicle holding for right of way or for the ego (not a light) stops short of the ego's path ahead
    // (Mover::path, ego_path_m of the ego's travel along its plan): before the first point of its way to the stop
    // line that path comes within short_clear_m of (each side of the vehicle), when it can stop there at
    // short_decel_mps2 or stands already. The path's boxes within short_parallel_deg of the way's heading (either
    // direction: the truck passing in the next lane, or ahead in this one) count within short_pass_m only (0: only
    // where the two cannot pass at all). false: at the stop line.
    bool stop_short=true;double ego_path_m=60,short_decel_mps2=3.0,short_clear_m=.5,short_parallel_deg=25,short_pass_m=0;
    bool yield_to_swept=true;
    std::string ai_style="normal";
};

// Something on the lanes: an AI vehicle or the ego. s: its front on plan[0]; back: the lanes before
// plan[0], the latest first (its rear may still be on them).
struct Mover {
    uint64_t id=0;bool ego=false;
    std::vector<int> plan;double s=0,v=0,length=4.5,width=1.9;std::vector<int> back;
    bool waiting=false;
    std::vector<std::array<double,5>> boxes;   // its boxes (x, y, yaw, length, width), for the AI's corridor check
    // S47: its boxes predicted ahead (x, y, yaw, length, width, seconds ahead): the area it sweeps.
    std::vector<std::array<double,6>> swept;
    // Its boxes along its plan ahead, whatever its speed (x, y, yaw, length, width): the space its turn takes
    // (TrafficParams::stop_short).
    std::vector<std::array<double,5>> path;
    double z=NAN;                              // the height of its road (NaN: unknown)
    double a=0;                                // its acceleration along its heading (the ego's, for its timing)
};

struct Vehicle {
    uint64_t id=0;int kind=0;            // 0 car, 1 van, 2 bus or rigid truck
    std::vector<int> plan;double s=0,v=0,a=0;std::vector<int> back;   // back: lanes passed, latest first
    int lane_at(int index) const {return index<0?back[-index-1]:plan[index];}
    double length=4.5,width=1.9,v0=13.9;
    double road_factor=0;               // fixed driver preference across lanes, zero for fixed-speed traffic
    sim::IdmParams idm;
    uint64_t committed_prefab=0;         // the prefab whose stop line it passed (or was forced past)
    bool forced=false;                   // gave up waiting: goes into the prefab ahead
    bool waiting=false;                  // held at a stop line (red or giving way)
    std::string why;                     // "red", "amber", "yield <id>", "forced", ""
    double wait_since=-1;                // holding for right of way (or the ego) since; -1 not
    double stop_dist=INFINITY;           // the stop line ahead it holds for (decided at 10 Hz)
    double blocked_since=-1;             // standing inside a junction for another vehicle since; -1 not
    double shift=0,shift_target=0;       // S47: its offset in the lane (left positive), away from an oncoming ego
    bool merge_ahead=false;              // S47: gives way at a merge ahead: looks at the ego's predicted boxes
    // S51 (43-1s): put in by an injection (CityTraffic::inject): it may drive no_vehicles roads; standing:
    // it never moves (a stopped or parked car, speed and acceleration 0).
    bool injected=false,standing=false;
    // S51: what set its following gap this step when that was the ego (bookkeeping only, it changes nothing):
    // 0 not the ego, 1 the ego ahead on its lanes (behind), 2 the ego's box in its path, 3 a predicted ego box
    // (the sweep), 4 holding at its stop line for the ego (why "ego"), 5 giving way to the ego there (why "yield 0":
    // the ego is mover 0).
    int for_ego=0;
    // Its stop line held short of the ego's path (TrafficParams::stop_short) at the last decision.
    bool short_of_ego=false;
    AiStyle style=AiStyle::Normal;
};

// S51 (43-1s): an AI vehicle put on the lanes at a set time for a scene (sim_city --inject). Where: on lane
// (a C1 lane id) back_m before its end, walking back over the lanes before it (the first of prev), or s from
// its start; or on the lane nearest (x, y) heading within 45 degrees. Its plan goes forward through lane. When:
// at sim time at_s, or delay_s after the ego's front bumper first comes within near_m of (near_x, near_y). Only
// an injected vehicle may drive no_vehicles roads (the S47 rule keeps the others off them).
struct Injection {
    std::string name;
    bool after_toll=false;
    std::string lane;double back_m=NAN,s=NAN;
    double x=NAN,y=NAN,heading_deg=NAN;
    double at_s=NAN,near_x=NAN,near_y=NAN,near_m=NAN,delay_s=0;
    double wait_s=20;        // how long it waits for room at its place
    double speed_kmh=40;int kind=0;double length_m=NAN;bool standing=false;
    double initial_kmh=NAN;  // measured initial state, independent of the desired speed
};
// "lane=<id>;back=<m>|s=<m>|pos=<x>,<y>,<heading_deg>;at=<s>|near=<x>,<y>,<m>;delay=<s>;wait=<s>;speed=<km/h>;kind=car|van|bus;
// length=<m>;initial=<km/h>;stand=1;name=<text>"; throws on a bad key or value.
Injection parse_injection(const std::string& text);

class CityTraffic {
public:
    void reset(const Graph* graph,const Signals* signals,const TrafficParams& params,uint64_t seed);
    void make_assertive() {
        p_.ai_style="assertive";
        for(auto& vehicle:vehicles) assign_style(vehicle);
    }
    void bind_signals(const Signals& signals) {sig_=&signals;}
    // Fill the lanes at the initial density, away from the ego's movers.
    void populate(const std::vector<Mover>& ego);
    // One step: the ego's movers this step (empty without an ego), time t (signals).
    void step(double dt,double t,const std::vector<Mover>& ego);
    // Boxes as the game's traffic ground truth gives them (control/lane_gap.hpp), within radius.
    uint8_t blinker_state(const Vehicle& v) const;
    void objects(double x,double y,double radius,std::vector<TrafficObject>& out) const;
    // Box of one vehicle: centre (its in-lane shift included), yaw, z of its front.
    Pose box(const Vehicle& v) const;
    std::vector<Vehicle> vehicles;
    // Counts. S51: injected vehicles put on and gone (not in spawned, despawned).
    long long spawned=0,despawned=0,forced_goes=0,red_passes=0,injected=0,injected_gone=0;
    // Holds for right of way given up because the ego stopped coming (TrafficParams::ego_game_timing: it stands
    // more than ego_far_m short; why "released"), holds moved short of the ego's path (each time a vehicle's stop
    // line moves there).
    long long ego_releases=0,short_stops=0;
    // AI-AI box overlaps (pairs counted once per contact) and the first ones: time, ids, place, lanes.
    long long ai_contacts=0;
    struct Contact {double t;uint64_t a,b;double x,y;std::string lane_a,lane_b,why_a,why_b;};
    std::vector<Contact> contact_list;
    // Distance along a plan from its front at s on plan[0] to s_lane on lane (the first occurrence),
    // or NaN when the plan does not reach it.
    double along(const std::vector<int>& plan,double s,int lane,double s_lane) const;
    // A lane's curve speed (m/s) at s, from the precomputed profile.
    double curve_speed(int lane,double s,int entry=-1) const;
    // S51: put the injection's vehicle on the lanes now with this id (its own random draws: the other traffic
    // is not changed); false when there is no room at its place yet (the caller tries again) or no such lane
    // (error says which).
    bool inject(const Injection& spec,uint64_t id,const std::vector<Mover>& ego,std::string* error=nullptr);
private:
    struct Occ {double rear,front,v;int mover;};   // mover: >= 0 AI index, < 0 ego entry -1-i
    const Graph* g_=nullptr;const Signals* sig_=nullptr;
    TrafficParams p_;
    TrafficParams yielding_,assertive_;
    const TrafficParams& effective(const Vehicle& v) const {
        return v.style==AiStyle::Normal?p_:v.style==AiStyle::Yielding?yielding_:assertive_;
    }
    void assign_style(Vehicle& v);
    std::mt19937_64 rng_;
    uint64_t next_id_=1;
    double t_=0;long long steps_=0;
    std::vector<std::vector<Occ>> occ_;            // per lane, sorted by front
    std::vector<int> occ_lanes_;                   // the lanes whose occ_ is not empty
    mutable std::vector<Pose> corridor_path_;      // corridor()'s path samples
    // Negative plan indices address the lanes already traversed, latest first.
    int entry_of(const Vehicle& v,int index) const;
    Pose on_plan(const Vehicle& v,int index,double s) const;
    size_t entry_history_=0;
    std::vector<std::vector<std::vector<float>>> vcurve_;  // lane, entry+1 (0 original), every 2.5 m
    std::vector<double> spawn_rate_;               // per entry, vehicles per second
    std::vector<char> ai_lane_;                    // per lane: the AI may drive it (S47: not a no_vehicles road)
    std::vector<std::pair<uint64_t,uint64_t>> contacts_;
    double boundary_x_=0,boundary_y_=0,boundary_time_=-1;
    void boundary_flow(double t,const std::vector<Mover>& ego);
    void build_occupancy(const std::vector<Mover>& ego);
    // The vehicles on or before each junction lane: a mover (as Occ) and the distance from its front to
    // the lane's start, negative once past it.
    struct Approach {int mover;double to;};
    std::vector<std::vector<Approach>> approaches_;
    std::vector<int> approach_lanes_;
    void build_approaches(const std::vector<Mover>& ego);
    // Inside a junction the vehicle that reaches a merge or a crossing first goes first and the other follows
    // it, as SUMO's link leaders do: the acceleration that reaches the shared stretch once the first has left it.
    // INFINITY: nobody to follow. ego_first: the ego gives it.
    double follow_through_junction(const Vehicle& v,int self,const std::vector<Mover>& ego,bool& ego_first) const;
    void extend_plan(Vehicle& v);
    int choose_next(int lane,bool any_road=false);
    Vehicle make_vehicle(int lane,double s);
    bool free_at(int lane,double s,double length) const;
    // The leader on the plan: gap (front to its rear) and speed; infinite gap without one. who: the mover
    // (>= 0 AI index, < 0 ego entry -1-i), untouched without one.
    void leader(const Vehicle& v,int self,double& gap,double& speed,int* who=nullptr) const;
    // source (S51 bookkeeping): set to 2 (the ego's box) or 3 (a predicted one) when the ego gives the gap,
    // to 0 when an AI box does.
    void corridor(const Vehicle& v,int self,double& gap,double& speed,int* source=nullptr) const;
    bool admit(Vehicle& v) const;
    struct Obstacle {double x,y,z,yaw,length,width,v;};
    const std::vector<Mover>* ego_=nullptr;       // this step's ego movers
    struct Reach {double x,y,r;};
    std::vector<Reach> ego_reach_;                 // per ego mover: a circle around all its boxes
    // S47: the first point of the vehicle's path between from and to m ahead of its front (every 2 m, its
    // width plus 0.2 m, its shift) an ego box covers: a box now always (speed: the ego's along the path);
    // with swept a predicted one (speed 0) when the vehicle would be there within sweep_margin_s of the
    // box's time, or for a box along the path less than merge_headway_s before it; not those of an ego
    // queued behind the vehicle on its lanes. Distance (INFINITY: none).
    // pad: the width added to the vehicle's.
    double ego_in_path(const Vehicle& v,double from,double to,bool swept,double& speed,bool* predicted=nullptr,double pad=.2) const;
    // The first point of the vehicle's path between 0 and to m ahead of its front (every 2 m, its width plus
    // short_clear_m each side) a box of an ego's path (Mover::path) covers, not of an ego queued behind it;
    // INFINITY: none.
    double ego_path_in_way(const Vehicle& v,double to) const;
    // The stop line of a hold (d_entry ahead) moved short of the ego's path (TrafficParams::stop_short).
    double short_of_ego(Vehicle& v,double d_entry);
    std::vector<Reach> path_reach_;                // per ego mover: a circle around its path's boxes
    // S47: whether the vehicle gives way at a merge within 60 m (Vehicle::merge_ahead).
    bool merging(const Vehicle& v) const;
    // S47: the in-lane offset that keeps the vehicle clear of an oncoming ego's boxes (0: none needed).
    double shift_for_ego(const Vehicle& v) const;
    unsigned long long debug_id_=0;double debug_from_=0;   // ETS2_CITY_DEBUG=<id>:<t>: one vehicle's following, 6 s
    std::vector<Obstacle> obstacles_;
    std::vector<int> by_x_;
    mutable std::vector<int> nearby_;
    void build_obstacles();
    const std::vector<int>& nearby(double x,double y,double radius) const;
    // The stop line the vehicle holds for (signal or yield), distance from its front; infinite: none.
    double decide_stop(Vehicle& v,int self,const std::vector<Mover>& ego);
    double desired_speed(const Vehicle& v,int lane) const;
    double free_speed(const Vehicle& v) const;
    void count_contacts();
};

// Time to cover distance d from speed v accelerating at a up to vmax (d <= 0: 0).
double travel_time(double d,double v,double a,double vmax);

} // namespace city
