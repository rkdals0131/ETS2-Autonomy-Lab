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
#include "city/graph.hpp"
#include "city/signals.hpp"
#include "control/lane_gap.hpp"
#include "traffic.hpp"
#include <array>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

namespace city {

struct TrafficParams {
    double density_per_km=10;                        // initial vehicles per km of lane
    double spawn_per_hour_route=420,spawn_per_hour_branch=180;
    double speed_limit_kmh=50;                       // desired speed basis (C1 has no speed limits)
    double v0_factor[2]{.9,1.1};
    double van_share=.15,bus_share=.05;
    double car_length[2]{3.9,4.9},van_length[2]{5.2,6.8},bus_length[2]{10,12};
    double lateral_accel_mps2=2.5;                   // the curve speed of AI drivers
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
};

// Something on the lanes: an AI vehicle or the ego. s: its front on plan[0]; back: the lanes before
// plan[0], the latest first (its rear may still be on them).
struct Mover {
    uint64_t id=0;bool ego=false;
    std::vector<int> plan;double s=0,v=0,length=4.5,width=1.9;std::vector<int> back;
    bool waiting=false;
    std::vector<std::array<double,5>> boxes;   // its boxes (x, y, yaw, length, width), for the AI's corridor check
};

struct Vehicle {
    uint64_t id=0;int kind=0;            // 0 car, 1 van, 2 bus or rigid truck
    std::vector<int> plan;double s=0,v=0,a=0;std::vector<int> back;   // back: lanes passed, latest first
    double length=4.5,width=1.9,v0=13.9;
    sim::IdmParams idm;
    uint64_t committed_prefab=0;         // the prefab whose stop line it passed (or was forced past)
    bool forced=false;                   // gave up waiting: goes into the prefab ahead
    bool waiting=false;                  // held at a stop line (red or giving way)
    std::string why;                     // "red", "amber", "yield <id>", "forced", ""
    double wait_since=-1;
    double stop_dist=INFINITY;           // the stop line ahead it holds for (decided at 10 Hz)
};

class CityTraffic {
public:
    void reset(const Graph* graph,const Signals* signals,const TrafficParams& params,uint64_t seed);
    // Fill the lanes at the initial density, away from the ego's movers.
    void populate(const std::vector<Mover>& ego);
    // One step: the ego's movers this step (empty without an ego), time t (signals).
    void step(double dt,double t,const std::vector<Mover>& ego);
    // Boxes as the game's traffic ground truth gives them (control/lane_gap.hpp), within radius.
    void objects(double x,double y,double radius,std::vector<TrafficObject>& out) const;
    // Box of one vehicle: centre, yaw.
    Pose box(const Vehicle& v) const;
    // The point r along a plan from plan[0]'s start (negative: back over the lanes passed).
    Pose rear_pose(int lane,double r,const std::vector<int>& back) const;
    std::vector<Vehicle> vehicles;
    // Counts.
    long long spawned=0,despawned=0,forced_goes=0,red_passes=0;
    // AI-AI box overlaps (pairs counted once per contact) and the first ones: time, ids, place, lanes.
    long long ai_contacts=0;
    struct Contact {double t;uint64_t a,b;double x,y;std::string lane_a,lane_b,why_a,why_b;};
    std::vector<Contact> contact_list;
    // Distance along a plan from its front at s on plan[0] to s_lane on lane (the first occurrence),
    // or NaN when the plan does not reach it.
    double along(const std::vector<int>& plan,double s,int lane,double s_lane) const;
    // A lane's curve speed (m/s) at s, from the precomputed profile.
    double curve_speed(int lane,double s) const;
private:
    struct Occ {double rear,front,v;int mover;};   // mover: >= 0 AI index, < 0 ego entry -1-i
    const Graph* g_=nullptr;const Signals* sig_=nullptr;
    TrafficParams p_;
    std::mt19937_64 rng_;
    uint64_t next_id_=1;
    double t_=0;long long steps_=0;
    std::vector<std::vector<Occ>> occ_;            // per lane, sorted by front
    std::vector<std::vector<float>> vcurve_;       // per lane, every 2.5 m
    std::vector<double> spawn_rate_;               // per entry, vehicles per second
    std::vector<std::pair<uint64_t,uint64_t>> contacts_;
    void build_occupancy(const std::vector<Mover>& ego);
    void extend_plan(Vehicle& v);
    int choose_next(int lane);
    Vehicle make_vehicle(int lane,double s);
    bool free_at(int lane,double s,double length) const;
    // The leader on the plan: gap (front to its rear) and speed; infinite gap without one.
    void leader(const Vehicle& v,int self,double& gap,double& speed) const;
    void corridor(const Vehicle& v,int self,double& gap,double& speed) const;
    bool admit(Vehicle& v) const;
    struct Obstacle {double x,y,yaw,length,width,v;int mover;};
    unsigned long long debug_id_=0;double debug_from_=0;   // ETS2_CITY_DEBUG=<id>:<t>: one vehicle's following, 6 s
    std::vector<Obstacle> obstacles_;
    // The stop line the vehicle holds for (signal or yield), distance from its front; infinite: none.
    double decide_stop(Vehicle& v,int self,const std::vector<Mover>& ego);
    double free_speed(const Vehicle& v) const;
    void count_contacts();
};

// Time to cover distance d from speed v accelerating at a up to vmax (d <= 0: 0).
double travel_time(double d,double v,double a,double vmax);

} // namespace city
