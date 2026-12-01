#pragma once
// The city simulator (P3-3a): a real map strip (contract C1 lane graph), AI traffic on it with
// traffic lights and right of way (city/city_traffic.hpp), and the ego truck driven by the game
// stack's own code in closed loop:
//   lanes     the map provider in offline follow mode writes the ego's lane files from the ego's
//             placement every 0.5 s (city/lane_source.hpp), as in the game
//   planner   planning::Context and the repo's behavior tree (config/behavior.xml) at 10 Hz over a
//             World filled as planner_node.cpp fills it: the lane files (read once a second, every
//             event kind), the AI boxes as traffic ground truth and the simulated traffic lights
//             as SemaphoreState entries; every stop kind on (traffic lights, barriers, destination,
//             junction yields, stop signs), junction turn signals, the yield's junction speed cap
//   speed     drive_speed's chain at 50 Hz (gt_drive_node.cpp's order): set speed, the speed limit,
//             curve speed (control/curve_speed.hpp), the junction speed cap (control/junction_turn.hpp,
//             cap only), the lane end and the planner's stop point as virtual leads
//             (control/stop_point.hpp), the limit preview (control/speed_limit_preview.hpp), the lead
//             from the traffic (control/lead_selection.hpp, control/lead_tracker.hpp) and the
//             generated ACC MPC (control/acc_mpc.hpp) on the highway simulator's plant (acceleration
//             follows the request with a 0.4 s lag)
//   lateral   kinematic: the drive axle on the followed lane (the smoothed LanePath::local), the
//             trailer by the kinematic hitch model of sim.cpp
// The ACC leaves HOLD by itself only for a lead that pulls away within 3 s; in the game the driver
// taps the accelerator otherwise. Here a simulated tap does that after 1 s in HOLD with nothing to
// wait for, and is counted (driver_taps).
#include "city/city_traffic.hpp"
#include "city/graph.hpp"
#include "city/lane_source.hpp"
#include "city/signals.hpp"
#include "planning/junction_yield.hpp"
#include <nlohmann/json.hpp>
#include <chrono>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace city {

struct CityConfig {
    std::string graph_file,junction_dump,signal_plans;
    // Lane files: the provider (dotnet, provider_dll, game_dir, its files under work_dir) or a fixed
    // file (static_lane_file; tests).
    std::string dotnet,provider_dll,game_dir,work_dir,route_file,static_lane_file;
    std::string behavior_tree;                 // default: the repo's config/behavior.xml
    // Start (ROS world, heading counterclockwise from +x, degrees); NaN: the strip's route start
    // placed on its first route lane.
    double start_x=NAN,start_y=NAN,start_heading_deg=NAN;
    double start_speed_kmh=30;
    // Destination: NaN: goal_back_m before the strip's end along its route lanes. route_goal off:
    // no destination (the planner has no route end).
    double goal_x=NAN,goal_y=NAN,goal_back_m=60;bool route_goal=true;
    double set_speed_kmh=60;                   // the cruise set speed (the limit caps it)
    double episode_s=900;
    uint64_t seed=1;
    bool traffic=true;TrafficParams traffic_params;
    std::string out_dir;double log_dt=.2,log_radius_m=160;bool samples=true;
    double sample_every_s=1,sample_future_s=8,sample_step_s=.5,sample_radius_m=80;
    // The planner's switches (all of the launcher's traffic rules switch).
    bool signals=true,barriers=true,destination=true,yields=true,stop_signs=true,turn_blinkers=true;
    bool junction_cap=true,limit_preview=true;
    bool driver_taps=true;                     // the simulated accelerator tap out of HOLD
    // The lane end's and the stop point's virtual leads also only this close (the P3-3a workaround from
    // before drive_speed's rules in control/acc_leads.hpp); 0: drive_speed's rules alone.
    double virtual_lead_range_m=0;
    // The AI's exit intent in the planner's junction yield (P1-17, planning/junction_intent.hpp): off (as
    // before), shadow or on. The simulator gives the planner, as TrafficState 0.8.0 would, the nearest
    // intent_vehicles AI vehicles' plans (CitySim::ai_intent); intent_uid false leaves the map uids 0 (the
    // planner then finds the prefab by position alone). This intent is exact (the vehicle drives that
    // plan): results with it are an upper bound of what the game's intent can give.
    std::string yield_intent="off",intent_match="auto";
    bool intent_uid=true;size_t intent_vehicles=48;
    // The planner's debug record (planner_debug.hpp, with the yield's trace) on every tick with a junction
    // watched, to <out>/planner_debug.jsonl.
    bool planner_debug=false;
    // Graph::load's complete_prefabs: a strip prefab's curves the strip left out (a roundabout's exits)
    // from the junction dump, so the AI can leave a roundabout before the ego's entry.
    bool complete_prefabs=false;
};

struct StopEvent {
    double t=0,x=0,y=0,duration=0,distance_m=0;
    std::string cause;                         // traffic light, junction yield, stop sign, destination, barrier, vehicle ahead, lane end, other
    std::string detail;
};

struct CityMetrics {
    double sim_s=0,wall_s=0,distance_m=0,max_speed_mps=0,min_accel_mps2=0;
    int collisions=0,red_violations=0,driver_taps=0;
    int launch_blocks=0;                       // starts out of HOLD a far virtual lead (drive_speed's) would have stopped
    int acc_emergencies=0;                     // entries into the ACC's EMERGENCY mode
    int stack_resumes=0;                       // resumes out of HOLD by drive_speed's rule (acc_leads.hpp's HoldRelease)
    long long planner_ticks=0,provider_calls=0,lane_reloads=0,control_steps=0,planner_lane_loads=0;
    // With the yield's intent looked at: planner ticks whose yield decision the other way differs (shadow:
    // with the intent the truck would go / wait; on: without it), ticks with a junction watched.
    long long intent_differs_ticks=0,intent_junction_ticks=0;
    // CitySim::check_intents: verdicts watched and the wrong ones (leaves but passed, passes but did not).
    long long intent_leaves_checked=0,intent_leaves_passed=0,intent_passes_checked=0,intent_passes_left=0;
    std::vector<nlohmann::json> intent_wrong;
    double provider_ms=0,planner_ms=0,traffic_ms=0,acc_ms=0,provider_start_ms=0,control_ms=0,match_ms=0,log_ms=0;
    std::vector<StopEvent> stops;
    std::string end_reason;
    double realtime_factor() const {return wall_s>0?sim_s/wall_s:0;}
};

class CitySim {
public:
    explicit CitySim(CityConfig config);
    ~CitySim();
    CitySim(const CitySim&)=delete;CitySim& operator=(const CitySim&)=delete;
    void reset();
    bool step();                               // one 50 Hz frame; false once the episode is over
    void run();                                // to the end, then write metrics (and samples)
    void finish();                             // metrics.json, samples.jsonl, close logs

    const Graph& graph() const {return graph_;}
    Signals& signals() {return signals_;}
    CityTraffic& traffic() {return traffic_;}
    const CityMetrics& metrics() const {return metrics_;}
    double time() const {return t_;}
    struct Ego {double x,y,z,yaw,v,a,hitch;};
    Ego ego() const {return {x_,y_,z_,yaw_,v_,a_,hitch_};}
    // The planner's stop in force (reason 0 none) and its decision words.
    int stop_reason() const;
    std::string decision() const;
    bool done() const {return done_;}
    int ego_lane() const {return c1_lane_;}
    const std::vector<int>& ego_plan() const {return c1_plan_;}
    // An AI vehicle's plan as the game's intent (TrafficState 0.8.0's path_* and slot_* arrays, P1-17).
    planning::AiIntent ai_intent(const Vehicle& v) const;
    // The planner's yield decision and the one the other way (Context::yield_other).
    const planning::YieldDecision& yield_decision() const;
    const planning::YieldDecision& yield_other() const;
private:
    struct Planner;std::unique_ptr<Planner> planner_;
    CityConfig cfg_;
    Graph graph_;Signals signals_;CityTraffic traffic_;
    std::unique_ptr<LaneSource> lanes_;
    double t_=0;long long frame_=0;bool done_=false;
    // Ego.
    double x_=0,y_=0,z_=0,yaw_=0,v_=0,a_=0,hitch_=0,lane_s_=0,travelled_=0;
    double hold_since_=-1,free_since_=-1,tap_until_=-1,launch_block_until_=-1,off_strip_since_=-1,tap_x_=NAN,tap_y_=NAN;int failed_taps_=0;
    // The C1 lanes the ego is on (its front) and its plan ahead, for the AI traffic.
    int c1_lane_=-1;double c1_s_=0;std::vector<int> c1_plan_,c1_back_;
    std::vector<TrafficObject> objects_;
    CityMetrics metrics_;
    // Stop event being measured.
    bool stopped_=false;StopEvent stop_now_;double moving_since_=0;
    double last_front_s_=NAN;long long last_front_path_=0;
    std::chrono::steady_clock::time_point wall_start_;
    struct Log;std::unique_ptr<Log> log_;
    void start_pose();
    void provider_update();
    void reload_ego_lane();
    void control();
    void plan_tick();
    void match_c1();
    std::vector<Mover> ego_movers() const;
    bool collides() const;
    void measure_stops();
    // The yield's intent verdicts against what the AI then does (city_sim.cpp).
    struct IntentCheck {uint64_t id;double x,y,t0;bool leaves;std::string prefab,why;};
    std::vector<IntentCheck> intent_checks_;std::set<std::string> intent_keys_;
    void check_intents();
    void write_log();
    void sample_scene();
};

} // namespace city
