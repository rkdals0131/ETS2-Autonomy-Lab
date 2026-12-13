#pragma once
// The game-free simulator for the decision layer. It is one more adapter
// that fills planning::World: the behavior tree, the lane change state machine and a learned
// policy see the same World as in the game, and the ego executes decisions through drive_speed's
// own code:
//   speed     the generated ACC MPC (control/acc_mpc.hpp) on longitudinal_test's plant (a point
//             mass whose acceleration follows the request with a 0.4 s lag), the lead from
//             control/lead_selection.hpp and control/lead_tracker.hpp
//   lanes     the turn signal lane change of control/lane_change_request.hpp with the gap rule of
//             control/lane_gap.hpp, merged over control/lane_merge.hpp's reference, called as
//             gt_drive_node.cpp calls them
//   lateral   kinematic: the tractor follows the merge reference exactly (LCC tracks it to
//             centimetres in lateral_sim_test), so a lane change lasts as long as the real merge;
//             a kinematic trailer (lateral_sim_test's hitch model) swings behind it
//   planning  planning::Context (behavior.hpp) ticked at 10 Hz: the real behavior tree
//             (config/behavior.xml) as the baseline, or a policy's lane change intent fed to the
//             same lane change state machine, whose turn signal the executor follows (command mode)
// Control runs at 50 Hz, the planner at 10 Hz, decisions every decision_dt_s (1 s).
#include "control/acc_leads.hpp"
#include "control/acc_mpc.hpp"
#include "control/defaults.hpp"
#include "control/lane_change_request.hpp"
#include "control/lane_merge.hpp"
#include "control/lead_tracker.hpp"
#include "observation.hpp"
#include "planning/behavior.hpp"
#include "road.hpp"
#include "traffic.hpp"
#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace sim {

// Discrete tactical actions, C2 (the enum is planning::policy::Action, see
// observation.hpp). change_left / change_right mean "the side wanted now", held until the next
// decision: the lane change state machine signals (3 s), waits for the gap and moves over while
// the policy keeps choosing that side; keep (and actions 3-6) withdraws the wish, which cancels a
// change not yet moving over (Signal, WaitGap); one in Execute finishes. A side still chosen once
// a change is over (the truck on the new lane, the lever off) starts another change to that side
// with a full signal time (lane_change_fsm.hpp, Done -> Signal): to cross one lane, the policy
// chooses keep once the truck moves over.
const char* action_name(int action);

// Discretionary choice on idle ticks. Both simulators supply their own
// admissible directions and pass the choice through the lane-change FSM.
int mobil_choice(const planning::World& w,bool left,bool right,double time_gap,double front_m,double back);

// Domain randomization: when enabled, reset() draws these per episode
// from the seed (randomized() below) over the scenario's own values. Off by default: today's
// behaviour. Each pair is a uniform range [min, max].
struct Randomization {
    bool enabled=false;
    double density_per_km_lane[2]{4,18};
    double truck_share[2]{.15,.5};
    // Desired speeds: the low end of each range drawn, the range's width drawn.
    double car_v0_low_kmh[2]{90,110},car_v0_width_kmh[2]{20,40};
    double truck_v0_low_kmh[2]{65,75},truck_v0_width_kmh[2]{6,14};
    double van_share[2]{.05,.3};
    double length_scale[2]{.9,1.1};          // car, tractor and trailer length ranges scaled
    double ego_mass_kg[2]{15000,40000};      // the plant's mass
    double mass_prior_error=.2;              // the MPC's prior = mass x (1 + U(-e, e))
    double time_gap_s[2]{1.0,2.2};           // the start time gap (rounded to its step)
};

struct Scenario {
    int lanes=3;bool curves=true;double road_length_m=30000;
    bool traffic=true;Traffic::Params traffic_params;
    int ego_lane=0;double ego_start_s=600,ego_speed_kmh=80;
    // Optional observed leader at reset. Gap is bumper to bumper, irrespective of vehicle type.
    double lead_gap_m=-1,lead_speed_mps=0,lead_length_m=0;
    Traffic::Follower follower;
    bool lead_trailer=false;
    int lead_side=0;   // -1 left, 0 followed, 1 right. Measured relative to the initial lane.
    std::vector<double> lead_trace_mps;  // Simulator only: the same lead at +0.5, +1.0, ... s.
    // The road's speed limit for the truck (0: none) and drive_speed's ceiling over it
    // (speed_limit_tolerance, speed_limit_margin_mps): the set speed stays at or
    // below min(set_speed_max_kmh, limit x (1 + tolerance) - margin). The traffic's desired speeds
    // (Traffic::Params, given for 80 km/h) scale with limit / 80.
    double speed_limit_kmh=80,speed_limit_tolerance=DrivingParameters{}.speed_limit_tolerance,speed_limit_margin_mps=DrivingParameters{}.speed_limit_margin_mps;
    double set_speed_kmh=85,set_speed_min_kmh=40,set_speed_max_kmh=100,set_speed_step_kmh=5;
    double time_gap_s=DrivingParameters{}.following_time_s,time_gap_min_s=1.0,time_gap_max_s=3.0,time_gap_step_s=.3;
    double episode_s=600,decision_dt_s=1.0;
    // Action set "lane": actions 3-6 always masked off.
    bool lane_only=false;
    bool check_lane_entries=false;  // Optional forecast for tactical requests outside the tree.
    // The traffic the World holds (the game's GT range), along the road from the truck.
    double objects_back_m=150,objects_front_m=250;
    // Reward: progress_weight x the distance along the followed lane's centre in the decision over
    // the distance at the speed limit (the ceiling without a limit), at most 1; each lane change
    // started costs lane_change_cost; TTC with the lead under ttc_limit_s costs ttc_weight per
    // second, scaled by how far under (0 at the limit, 1 at 0 s); signal_cost per second with the
    // turn signal on and no lane change moving over (Signal, WaitGap); setting_cost per speed or
    // time gap action taken; collision and leaving the road end the episode with terminal_penalty.
    double progress_weight=1,lane_change_cost=.1,ttc_limit_s=2,ttc_weight=1,terminal_penalty=10;
    double signal_cost=.02,setting_cost=.01;
    // Keep right: keep_right_cost per second out of the rightmost lane while the lane to the right
    // has a free gap (planning::gap_problem) and no vehicle slower than the truck is ahead in it
    // within keep_right_clear_m (box centre along that lane from the truck's reference point).
    // Checked at the planner's 10 Hz, not during a lane change.
    double keep_right_cost=.15,keep_right_clear_m=150;
    // The ego's mass: 0 keeps today's plant (no traction limit) and an unknown prior for the MPC.
    // Above 0 the plant's acceleration is limited to ego_power_w / (m v) (v at least 5 m/s).
    // ego_mass_prior_kg goes to the MPC as its mass prior (0: unknown, the MPC starts at 20.3 t).
    double ego_mass_kg=0,ego_mass_prior_kg=0,ego_power_w=330000;
    Randomization randomization;
};
// The scenario with its randomization drawn for this seed (itself when not enabled).
Scenario randomized(const Scenario& s,uint64_t seed);
// 0 default (3 lanes, gentle curves, 10 vehicles/km/lane), 1 two lanes, 2 four lanes and dense,
// 3 empty road (no traffic), 4 randomized from the seed (lanes 2-4, density, truck share, curves,
// start lane, set speed).
Scenario preset(int id,uint64_t seed);

// The ego: a Scania S-like tractor (reference point = the drive axle, base_link) with a 13.6 m
// semitrailer; the gap rule's front and rear come from World::gap_front_m and gap_rear_m.
struct EgoGeometry {
    double front=5.2,rear_overhang=1.0,width=2.5,wheelbase=3.7;   // front: front axle 3.7 + overhang 1.5
    double hitch=.478,trailer_axle=7.851,trailer_front=1.2,trailer_length=13.6,trailer_width=2.55;
    double gap_rear=15;                                            // planner_node's value with a trailer
};

struct Metrics {
    double time_s=0,distance_m=0,min_ttc_s=INFINITY,reward=0;
    int lane_changes_started=0,lane_changes_done=0,lane_changes_interrupted=0;
    double last_start_s=-1,last_start_m=-1,last_done_s=-1,last_done_m=-1;
    int collisions=0,offroad=0;
    double out_of_right_s=0;   // time with the followed lane not the rightmost
    double keep_right_s=0;     // the part of it the keep-right term charged
    double signal_idle_s=0;    // time with the turn signal on and no lane change moving over
    double follower_braking_mps=0,peak_follower_braking_mps2=0,accel_variation_mps2=0;
    double traffic_delay_s=0,traffic_vehicle_s=0;
    int setting_actions=0;     // speed and time gap actions taken
    long long decisions=0,control_steps=0,planner_ticks=0;
    double mean_speed() const {return time_s>0?distance_m/time_s:0;}
};

struct StepResult {double reward=0;bool terminated=false,truncated=false;};

class Sim {
public:
    // External: step(action) applies the caller's action. BehaviorTree: the repo's tree drives.
    // IdmMobil: idm_mobil_action() is applied each decision (the caller's action is ignored).
    enum class Policy {External,BehaviorTree,IdmMobil};
    struct Config {
        Policy policy=Policy::External;
        std::string behavior_tree;          // the tree file (BehaviorTree policy); default: the repo's
        std::string overtake_policy="auto"; // the tree's overtake branch changes lanes itself
    };
    explicit Sim(Config config={});
    ~Sim();
    Sim(const Sim&)=delete;Sim& operator=(const Sim&)=delete;

    void reset(uint64_t seed,const Scenario& scenario);
    // One decision: the action (External; ignored by the behavior tree), then decision_dt_s of
    // control. A masked action is still passed on: the executor refuses or waits as in the game.
    // An optional temporary target until the merge starts. The driver's setting stays intact.
    StepResult step(int action,double cruise_cap_mps=INFINITY,double accel_cap_mps2=INFINITY);
    const std::vector<float>& observation() const {return obs_;}
    const std::array<uint8_t,ActionCount>& mask() const {return mask_;}
    const Metrics& metrics() const {return metrics_;}
    bool done() const {return done_;}
    // The last step's decision in policy terms (the teacher signal for behavior cloning): for the
    // behavior tree, the side its ChangeLane wanted at the first planner tick of the step that
    // wanted one (ChangeLeft, ChangeRight), else Keep: with the sustained meaning this is the
    // policy action that does what the tree did. Ticks that begin with the state machine in
    // Execute do not count (2026-12-01): moving over finishes under keep, and a wish held
    // to its end would start another change to the same side; Signal and WaitGap ticks count, and
    // so do Idle, Done and Abort ticks in which the tree wants a side. For IdmMobil the action it
    // applied; for External the caller's action. Keep after reset.
    int teacher_action() const {return teacher_;}
    // The second baseline's decision now: MOBIL (European, keep right) over IDM accelerations of
    // the truck and its neighbours, from the World (lanes and boxes) as a policy sees it. Only
    // change_left / change_right / keep. A change starts only when the mask allows it; one the
    // state machine signals or waits for for a policy (Signal, WaitGap) is wished on, except that
    // a wait for the gap longer than idm_mobil_wait_s is given up (keep). Moving over (Execute) it
    // is keep: the change finishes, and MOBIL decides again from the new lane instead of a held
    // wish starting another change to the same side. The speed is the ACC's at the scenario's set
    // speed and time gap.
    int idm_mobil_action() const;
    double idm_mobil_wait_s=10;
    // The set speed's upper bound now (observation index 18), m/s.
    double set_speed_ceiling() const;
    double speed_limit() const {return scenario_.speed_limit_kmh>0?scenario_.speed_limit_kmh/3.6:0;}
    // What the observation and the mask take beyond World and Context, now.
    ObservationExtras observation_extras() const;

    // Below: for tests and tools.
    void apply(int action);                    // the action alone, no stepping
    void control_step(double cruise_cap_mps=INFINITY,double accel_cap_mps2=INFINITY);  // one 50 Hz frame (the planner every 5th)
    double time() const {return t_;}
    Traffic& traffic() {return traffic_;}
    const Road& road() const {return *road_;}
    const planning::World& world() const {return ctx_.w;}
    const planning::Context& context() const {return ctx_;}
    const LaneChangeRequest& lane_change() const {return lane_change_;}
    const LeadTracker::Lead& lead() const {return lead_;}
    const Scenario& scenario() const {return scenario_;}
    const EgoGeometry& geometry() const {return geometry_;}
    int lane_index() const {return lane_;}
    double set_speed() const {return set_speed_;}
    double time_gap() const {return time_gap_;}
    struct Ego {double s,d,x,y,yaw,v,a,hitch,front_s,rear_s,rear_d;};
    Ego ego() const;
    const std::vector<std::string>& stubbed_nodes() const {return stubbed_;}
    void refresh();                            // World, observation and mask now (after editing traffic)
private:
    void rebuild_windows(double from);
    void update_ego_agent();
    void plan_tick();
    void build_world();
    void compute_mask();
    bool collides() const;
    bool keep_right_due() const;
    Config config_;
    Scenario scenario_;
    EgoGeometry geometry_;
    std::unique_ptr<Road> road_;
    Traffic traffic_;
    planning::Context ctx_;
    struct Tree;std::unique_ptr<Tree> tree_;
    std::vector<std::string> stubbed_;
    std::unique_ptr<AccMpc> acc_;
    acc_leads::HoldRelease release_;
    LeadTracker tracker_;LeadTracker::Lead lead_;
    LaneChangeRequest lane_change_;
    std::optional<LaneMerge> merge_;
    std::vector<TrafficObject> objects_;
    Agent ego_agent_;
    // Ego state: reference line (s, d), speed, acceleration, yaw, hitch angle (truck - trailer).
    double s_=0,d_=0,v_=0,a_=0,yaw_=0,hitch_=0,x_=0,y_=0;
    double lane_s_=0,lane_offset_=0;bool on_lane_=true;
    int lane_=0;double window_from_=0;
    double set_speed_=0,time_gap_=1.3;
    int signal_=0;            // the turn signal lever (the planner's command)
    int intent_=0;            // the policy's wished side until the next decision (-1, 0, 1)
    double t_=0;long long frame_=0;
    bool done_=false;
    // This decision's reward terms.
    double progress_=0,ttc_cost_=0,keep_right_=0,signal_idle_=0;int started_=0;bool collided_=false,offroad_=false;
    int teacher_=0;bool teacher_set_=false;
    std::vector<float> obs_;
    std::array<uint8_t,ActionCount> mask_{};
    Metrics metrics_;
};

} // namespace sim
