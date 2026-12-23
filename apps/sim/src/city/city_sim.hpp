#pragma once
// 게임과 동일한 DriveCore에서 조향과 페달, 보조 제동을 계산한다.
// 어댑터는 실제 시계와 관측을 가상 시간과 지도·교통·차량 관측으로 대체한다.
// 차로 중심을 따라가는 snap은 규칙 주행의 기하 시험에서만 쓴다.
#include "city/city_traffic.hpp"
#include "city/graph.hpp"
#include "city/lane_source.hpp"
#include "city/near_sensor.hpp"
#include "city/recorded_traffic.hpp"
#include "city/signals.hpp"
#include "city/truck_plant.hpp"
#include "city/policy_clock.hpp"
#include "control/road_grade.hpp"
#include "planning/junction_yield.hpp"
#include <nlohmann/json.hpp>
#include <chrono>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace planning {class ZoneDetourRunner;}

namespace city {

struct CityConfig {
    std::string graph_file,junction_dump,signal_plans;
    // Lane files: the provider (dotnet, provider_dll, game_dir, its files under work_dir) or a fixed
    // file (static_lane_file; tests). provider_pipe: a resident provider's pipe in place of the child (lane_source.hpp).
    std::string dotnet,provider_dll,game_dir,work_dir,route_file,static_lane_file,provider_pipe;
    std::string behavior_tree;                 // default: the repo's config/behavior.xml
    // Start (ROS world, heading counterclockwise from +x, degrees); NaN: the strip's route start
    // placed on its first route lane.
    double start_x=NAN,start_y=NAN,start_heading_deg=NAN;
    double start_speed_kmh=30;
    double start_offset_m=0;  // positive left of the snapped lane centre
    // --start-base uses measured base_link x/y, yaw and applied steering.
    std::optional<double> start_applied;
    double start_hitch_deg=0; // tractor yaw minus trailer yaw
    std::optional<double> speed_offset_percent,start_limit_kmh;
    // Destination: NaN: goal_back_m before the end of the route file's polyline,
    // or the strip's route lanes when no polyline is supplied. route_goal off:
    // no destination (the planner has no route end).
    double goal_x=NAN,goal_y=NAN,goal_back_m=60;bool route_goal=true;
    double set_speed_kmh=60;                   // the cruise set speed (the limit caps it)
    // drive_speed's and the planner's driving_style (control/driving_style.hpp) at the rig's mass.
    std::string driving_style="brisk";
    double rig_mass_kg=0;  // 0이면 현재 차량의 공차 질량
    bool trailer=true,tag_down=false;
    int start_gear=0;
    double actuation_delay_ms=0,policy_latency_ms=0;
    std::shared_ptr<const std::vector<int64_t>> policy_service_ns;
    double episode_s=900;
    uint64_t seed=1;
    bool traffic=true;TrafficParams traffic_params;
    std::string static_world;                  // 지도 고정 물체 (city_strips.py objects). 접촉하면 주행이 끝난다.
    bool near_grid=true;                       // static_world를 가상 라이다로 본 점유 격자와 막힌 거리를 계획에 준다.
    std::string recorded_traffic;              // 녹화한 주변 차량 (python/bag_replay.py). AI 교통과 함께 쓰지 않는다.
    std::string out_dir;double log_dt=.2,log_radius_m=160;bool samples=true;
    // Training samples (C7 v2): a scene every sample_every_s with the future every
    // sample_step_s to sample_future_s, the objects' past every sample_past_step_s to sample_past_s;
    // objects within sample_radius_m, lanes within sample_lane_radius_m, junctions within
    // sample_junction_m along the path, the route line to sample_route_ahead_m ahead. map_name (default:
    // the graph file's stem) and commit (default: git rev-parse HEAD of the repo) for samples.meta.json.
    double sample_every_s=.5,sample_future_s=8,sample_step_s=.1,sample_radius_m=80;
    double sample_past_step_s=.5,sample_past_s=1,sample_lane_radius_m=80,sample_junction_m=150,sample_route_ahead_m=120;
    std::string map_name,commit;
    bool commit_dirty=false;   // samples.meta.json's commit_dirty when commit is given
    // The ego's lateral model: "drive" (drive_speed's chain on the measured plant) or "snap" (the drive axle on the lane).
    std::string lateral="drive";
    // drive_speed's junction_paths (the launcher's wide turn trial switch, off by default) and the
    // planner's overtake_policy (confirm: proposed only, the launcher's default; auto: also back to the
    // right lane by itself). Lane changes are executed with lateral "drive" only.
    bool junction_paths=false;
    std::string overtake_policy="confirm";
    // LCC not steering (searching: the truck off the lane it follows) for this long while moving ends the
    // episode (lane_departure): the autopilot brakes to a stop and hands over when nobody steers.
    double lane_departure_s=1;
    // End the episode ("standing") after standing still this long; 0 off.
    double max_standing_s=0;
    // The planner's switches (all of the launcher's traffic rules switch).
    bool closed_tolls=false; // Development gates, initially closed.
    double manual_toll_delay_s=4;
    bool signals=true,barriers=true,destination=true,yields=true,stop_signs=true,turn_blinkers=true;
    bool junction_cap=true,limit_preview=true;
    // The lane end's and the stop point's virtual leads also only this close; 0: drive_speed's rules alone
    // (control/acc_leads.hpp).
    double virtual_lead_range_m=0;
    // The AI's exit intent in the planner's junction yield (planning/junction_intent.hpp): off (as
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
    // AI vehicles put on the lanes at set times (sim_city --inject, CityTraffic::inject); only these
    // drive no_vehicles roads.
    std::vector<Injection> injections;
    // drive_speed's turn_conflicts (C9: the space a turn takes outside the own lane, the traffic predicted
    // into it, go / slow / wait / creep / blocked). Needs the prediction headers.
    bool turn_conflicts=false;
    // drive_speed's turn_predictor ("velocity", "line", "intent"; junction_turn::Inputs::predictor); empty: L3's default.
    std::string turn_predictor;
    // The planner's junction_c9 (junction_yield.hpp's C9 rules, the speed cap drive_speed applies as
    // "planner" and its creep).
    bool junction_c9=false;
    // Making room at a turn: reverse along the driven path (control/make_room.hpp).
    bool make_room=false;
    // st_plan.hpp SpeedSettings::inside_yield_decel_mps2 (0 off); NaN: its default.
    double inside_yield_decel=NAN;
    // st_plan.hpp SpeedSettings::first_yield_decel_mps2 (0 off); NaN: its default.
    double first_yield_decel=NAN;
    // 외부 정책은 traj와 controls를 같이 보낸다. 주행 명령은 DriveCore에서만 정한다.
    std::string traj_policy;
    bool direct_control=false,ets2_parity=false,in_process=false;
    const char* control_mode() const {return traj_policy.empty()?"stack":"direct";}
};

struct StopEvent {
    double t=0,x=0,y=0,duration=0,distance_m=0;
    std::string cause;                         // traffic light, junction yield, stop sign, destination, barrier, vehicle ahead, lane end, other
    std::string detail;
};

struct CityMetrics {
    struct Toll {
        int number=-1,openings=0,ai_openings=0,reclosures=0,post_emergency=0,post_unconstrained=0;
        bool manual=false,wrong_booth=false,unpaid_pass=false,booth_contact=false,toll_deadlock=false;
        double request_s=-1,open_s=-1,passed_s=-1,still_s=0;
    } toll;
    struct Quality {
        double launch_s=-1,launch_throttle=0;
        int launch_frames=0;
        std::array<double,4> launch_times={-1,-1,-1,-1};
        double open_s=0,slow_s=0,open_m=0,target_m=0,corner_open_s=0;
        int hesitations=0,requests=0,pending=0;
        bool hesitating=false;
        std::map<std::string,int> withdrawn;
        void launch(double t,double speed,double throttle) {
            if(launch_times.back()>=0) return;
            if(launch_s<0) {
                if(speed<0 || speed*3.6>=1 || throttle<=.05) return;
                launch_s=t;
            }
            launch_throttle+=throttle;++launch_frames;
            constexpr double levels[]={1,5,10,15};
            for(int i=0;i<4;++i) if(speed*3.6>=levels[i] && launch_times[i]<0) launch_times[i]=t-launch_s;
        }
        void sample(double dt,double speed,double target,bool clear,bool corner) {
            const bool open=clear && target>0;
            const bool hesitation=open && corner && speed<5./3.6;
            if(hesitation && !hesitating) ++hesitations;
            hesitating=hesitation;
            if(!open) return;
            open_s+=dt;open_m+=speed*dt;target_m+=target*dt;
            if(speed<target*.5) slow_s+=dt;
            if(corner) corner_open_s+=dt;
        }
    } quality;
    double sim_s=0,wall_s=0,distance_m=0,max_speed_mps=0,min_accel_mps2=0;
    int collisions=0,red_violations=0;
    int launch_blocks=0;                       // starts out of HOLD a far virtual lead (drive_speed's) would have stopped
    double max_acc_request=0;
    int acc_emergencies=0;                     // entries into the ACC's EMERGENCY mode
    int stack_resumes=0;                       // resumes out of HOLD by drive_speed's rule (acc_leads.hpp's HoldRelease)
    long long planner_ticks=0,provider_calls=0,lane_reloads=0,control_steps=0,planner_lane_loads=0;
    // With the yield's intent looked at: planner ticks whose yield decision the other way differs (shadow:
    // with the intent the truck would go / wait; on: without it), ticks with a junction watched.
    long long intent_differs_ticks=0,intent_junction_ticks=0;
    // junction_c9: planner ticks with a junction decided, with a Slow, a creep, a defence, the approach cap,
    // the deadlock rule's change (and its episodes: runs of such ticks).
    long long make_room_reverses=0,make_room_stuck=0,make_room_cancelled=0,make_room_failed=0;double make_room_m=0,make_room_driven_m=0;
    long long c9_junction_ticks=0,c9_slow_ticks=0,c9_creep_ticks=0,c9_defend_ticks=0,c9_approach_ticks=0,c9_deadlock_ticks=0,c9_deadlocks=0;
    // CitySim::check_intents: verdicts watched and the wrong ones (leaves but passed, passes but did not).
    long long intent_leaves_checked=0,intent_leaves_passed=0,intent_passes_checked=0,intent_passes_left=0;
    std::vector<nlohmann::json> intent_wrong;
    // The lateral measures (every 0.1 s while moving faster than 1 m/s): the reference point's error
    // against the path LCC steers on (the lane, the merge's path in a merge or lane change) and its offset
    // from the followed lane's centre; how far the tractor's corners and the trailer's sides go past the
    // followed lane's edge (in junction spans and on roads) and past every lane of the graph (outside the
    // strip's lanes: the curb, the junction's inner corner where the strip has no lane); seconds with
    // any of it over 0.3 m; LCC not steering, the steering at its limit; the LCC MPC's statuses; lane changes.
    struct Lateral {
        std::vector<float> error_m;                 // |offset - merge offset|, every 0.1 s moving
        double offset_max_m=0;                      // |offset| from the lane centre outside merges
        double tractor_out_max_m=0,tractor_out_s=0;
        double trailer_lane_junction_max_m=0,trailer_lane_road_max_m=0,trailer_lane_s=0;
        double trailer_graph_max_m=0,trailer_graph_s=0;
        double trailer_lane_junction_max_t=NAN,trailer_lane_road_max_t=NAN,trailer_graph_max_t=NAN;   // when each maximum was
        double lcc_search_s=0,saturated_s=0,max_hitch_rad=0,max_wheel_rad=0;
        double max_lateral_accel_mps2=0;            // the tractor's speed times yaw rate
        std::vector<float> steer_rate;              // |applied steering change| / dt per control cycle, units/s
        long long mpc_status[5]{};                  // frames per LccMpc status (Off, Mpc, QpFallback, LowSpeed, BadInput)
        int changes_started=0,changes_done=0,changes_interrupted=0,lane_takeovers=0,lane_finds=0;
        // 차로 변경 중 목표 차로를 유지한 횟수와 변경 없이 기존 차로를 유지한 횟수.
        int changes_kept=0,lanes_kept=0;
        double lateral_ms=0,mpc_ms=0,junction_ms=0;
    } lateral;
    long long samples_written=0;
    // The trajectory policy's answers, their time (sim_city waits for each) and the slowest.
    long long policy_calls=0;double policy_ms=0,policy_max_ms=0,policy_first_ms=0;
    double provider_ms=0,planner_ms=0,traffic_ms=0,acc_ms=0,provider_start_ms=0,control_ms=0,match_ms=0,log_ms=0;
    // Outside the step loop: reset() (provider start included), the samples' futures written by finish().
    // scene_ms: sample_scene (its policy call included), inside log_ms.
    double reset_ms=0,scene_ms=0,samples_ms=0;
    std::vector<StopEvent> stops;
    std::string end_reason;
    nlohmann::json collision;                  // The collision's record (who, which part, where); null without
    std::map<std::string,std::string> knocked;  // 밀어낸 가벼운 물체: 지도 uid와 이름
    double near_ms=0;
    // Per junction span of the followed lane the truck drove through (CitySim::watch_turns, every 0.1 s
    // from its front 40 m before the span until its rear is past it). The truck's outline (tractor corners and side
    // middles, trailer sides every 2.3 m) against the C1 lanes: its own (every lane the C1 tracker was on, had
    // behind it or planned 6 ahead while the record was open) and the others (inside another lane's band: their space; oncoming: heading over 120 deg
    // from its own lane there). out: past the own lanes' band, any side.
    struct Turn {
        std::string prefab;double s=0,s_end=0,radius_m=INFINITY;
        double t_first=NAN,t_last=NAN;
        double out_m=0,tractor_out_m=0,trailer_out_m=0,others_m=0,oncoming_m=0,others_s=0,t_in=NAN,t_out=NAN;
        double lane_tractor_out_m=0,lane_trailer_out_m=0,error_max_m=0;   // against the followed lane (CityMetrics::Lateral's)
        // C9 (turn_conflicts): the turn's EgoSweeps while the record was open, their largest out_m (any space, 0 when
        // inside) and their largest out in someone else's space (EgoSweep::max_out_m); NaN without.
        double planned_out_m=NAN,planned_others_m=NAN;
        // The AI boxes against the truck's points in the others' space: closest box distance (to the truck's boxes,
        // while it is in their space), the least time between a point and a box over it (raw, grown 2 m along and
        // 0.5 m aside), the 0.1 s samples with a grown box over a point within 1 s.
        double min_distance_m=INFINITY,time_gap_s=INFINITY,time_gap_grown_s=INFINITY;uint64_t distance_ai=0,gap_ai=0;
        int inside_margin=0;
        bool open=true;double closing_t=NAN;
        struct Point {float t,x,y;};
        struct AiBox {float t,x,y,yaw,length,width;uint64_t id;};
        std::vector<Point> points;std::vector<AiBox> ai;std::vector<int> own;
        int own_seeds=0;                       // 1 once the lanes along the followed path were added to own
        std::vector<std::string> own_ids;      // own's lane ids, kept at the close (metrics: own_lanes)
        nlohmann::json c9;                     // C9's record of the turn (plans seen, waits), null without
    };
    std::vector<Turn> turns;
    // AI vehicles whose following gap the ego set (Vehicle::for_ego 2-5: the ego's box or its predicted one in
    // the path, holding at the stop line for it, giving way to it) while they slowed or stood: one event per vehicle
    // until 1 s without it.
    struct ForEgo {uint64_t id=0;int source=0;double t0=0,t1=0,max_decel=0;bool stopped=false,injected=false;};
    std::vector<ForEgo> for_ego;
    int hard_brakes() const {
        int count=0;
        for(const auto& event:for_ego) count+=event.max_decel>3.;
        return count;
    }
    // The truck standing over 10 s for an AI vehicle (its ACC lead, the junction yield's or the turn conflict's vehicle)
    // while that vehicle, held by the truck (as above), stands over 10 s: waiting for each other.
    // How it ended: "forced" (the vehicle's forced go, TrafficParams::wait_force_s, the simulator's deadlock guard),
    // "released" (it gave up its hold because the truck stopped coming: TrafficParams::ego_game_timing), "creep" (the
    // truck moved creeping, C9), "truck went", "ai went", "ai gone", "other" (the truck
    // waits no more for it, standing); "" still open at the end (never resolved).
    struct Deadlock {double t0=0,t1=0;uint64_t ai=0;std::string end;};
    std::vector<Deadlock> deadlocks;
    std::vector<nlohmann::json> injections;    // What each injection did
    double prediction_ms=0;std::vector<float> prediction_call_ms;   // C9's own time (turn_conflicts)
    // C9's time of every span decided per update (junction_turn::Frame::cost_ms), updates with any; and the
    // frames whose deciding span's body was in someone else's space (Frame::inside).
    double span_cost_ms=0;std::vector<float> span_cost_call_ms;long long inside_frames=0;bool span_cost_known=false;
    double realtime_factor() const {return wall_s>0?sim_s/wall_s:0;}
};

struct BodyBoxes {
    std::array<std::array<double,5>,2> parts{};
    size_t count=1;
    auto begin() const {return parts.begin();}
    auto end() const {return begin()+count;}
};

CityConfig parse_options(int argc,const char* const* argv,bool batch=false);
struct LiveMap;

// 분기에서 함께 보존하는 물리·세계·교통·시계와 누적 지표.
// 지도 핸들, 제어기 바인딩, 파일 스트림처럼 별도로 처리할 자원만 CitySim에 둔다.
class CityState {
protected:
    CityState(CityConfig config,std::shared_ptr<const Graph> graph);
    CityConfig cfg_;
    double graph_load_ms_=0;
    std::shared_ptr<const Graph> graph_owner_;
    const Graph& graph_;
    std::shared_ptr<const StaticWorld> static_world_;
    NearSensor near_;
    double near_travelled_=0;                  // near_를 잰 때의 travelled_
    Signals signals_;CityTraffic traffic_;RecordedTraffic recorded_;
    struct GateCycle {int index;uint64_t owner=0;double open_at=INFINITY,previous=NAN;};
    std::vector<GateCycle> gates_;
    double t_=0;long long frame_=0;bool done_=false;
    // Ego.
    double x_=0,y_=0,z_=0,yaw_=0,v_=0,a_=0,hitch_=0,lane_s_=0,travelled_=0,yaw_rate_=0;
    sim::Powertrain powertrain_;
    double grade_=0,ego_front=0,ego_rear_overhang=0,ego_length=0,control_wheelbase=0;
    RoadGrade road_grade_;             // the scenes' ego grade, from the path driven as the game's
    bool drive_=true;                 // lateral "drive" (else "snap")
    TruckPlant plant_;                 // lateral "drive": the steering and the articulated kinematics
    double hitch_m_=0,trailer_axle_m_=0;
    double lcc_off_since_=-1;
    double launch_block_until_=-1,off_strip_since_=-1,standing_since_=-1;
    // The C1 lanes the ego is on (its front) and its plan ahead, for the AI traffic.
    int c1_lane_=-1;double c1_s_=0;std::vector<int> c1_plan_,c1_back_;
    // The strip exit lane the front has just run past (the ego stays at its end for the AI), or -1.
    int exit_lane_=-1;
    std::vector<TrafficObject> objects_;
    CityMetrics metrics_;
    // Stop event being measured.
    bool stopped_=false;StopEvent stop_now_;double moving_since_=0;
    double last_front_s_=NAN;long long last_front_path_=0;
    std::chrono::steady_clock::time_point wall_start_;
    mutable std::vector<std::array<double,5>> path_cache_;mutable double path_cache_t_=-1;
    // The yield's intent verdicts against what the AI then does (city_sim.cpp).
    struct IntentCheck {uint64_t id;double x,y,t0;bool leaves;std::string prefab,why;};
    std::vector<IntentCheck> intent_checks_;std::set<std::string> intent_keys_;
    // The injections due (CityConfig::injections), the turns' measures (CityMetrics::Turn), the AI held
    // by the ego and the deadlocks.
    struct Injecting {Injection spec;uint64_t id=0;double due=NAN,trigger_t=NAN;bool done=false;std::string last_error;};
    std::vector<Injecting> injecting_;
    struct Held {size_t event=0;double last=-1e9,stand_since=-1;};
    std::map<uint64_t,Held> held_;
    double ego_stand_since_=-1;std::map<uint64_t,size_t> deadlock_open_;
    // The lateral measures' last 0.1 s values (lateral_measures), for watch_turns.
    struct LatTick {double t=-1,error=0,tractor=0,trailer=0;} lat_tick_;
    bool stack_turn_=false;
    PolicyClock policy_clock_;
};

class CitySim : private CityState {
public:
    explicit CitySim(CityConfig config);
    CitySim(CityConfig config,std::shared_ptr<const Graph> graph,std::unique_ptr<LiveMap> map);
    ~CitySim();
    CitySim& operator=(const CitySim&)=delete;
    std::shared_ptr<CitySim> fork(std::shared_ptr<CitySim> previous) const;
    void record_branch(std::string directory,double duration);
    void reset();
    bool step();                               // one 50 Hz frame; false once the episode is over
    // 직접 제어에서만 정책 입력 경계에 멈춘다. 장면은 응답 제출 전까지 참조할 수 있다.
    const PolicyClock::Scene* requested() const {return policy_clock_.request();}
    void submit(nlohmann::json reply);
    void run();                                // to the end, then write metrics (and samples)
    void finish();                             // metrics.json, samples.jsonl, close logs
    // Each path is [seconds from now, local x, local y, relative yaw, speed, optional hitch].
    nlohmann::json run_branches(const nlohmann::json& branches,double duration_s=8.) const;

    const Graph& graph() const {return graph_;}
    Signals& signals() {return signals_;}
    CityTraffic& traffic() {return traffic_;}
    const CityMetrics& metrics() const {return metrics_;}
    double graph_load_ms() const {return graph_load_ms_;}
    const sim::Powertrain& powertrain() const {return powertrain_;}
    double time() const {return t_;}
    struct Ego {double x,y,z,yaw,v,a,hitch;};
    Ego ego() const {return {x_,y_,z_,yaw_,v_,a_,hitch_};}
    // The lateral chain now (lateral "drive"; tests): the reference point's offset from the lane in use and
    // the merge's offset there, the side file the lane came from (0 the followed file), LCC steering,
    // drive_speed's lane change (request, changing), the applied steering and the front wheel angle, the
    // yaw rate, the lane in use's path id.
    struct LateralNow {double offset=0,merge_offset=0;int lane_side=0;bool steering=false;int request=0,changing=0;double applied=0,wheel=0,yaw_rate=0;long long path_id=0;int lever=0;};
    LateralNow lateral_now() const;
    // Place the ego (tests): at (x, y) heading yaw, the trailer in line.
    void place(double x,double y,double yaw);
    // The planner's stop in force (reason 0 none) and its decision words.
    uint32_t activate_presses() const;
    int stop_reason() const;
    std::string decision() const;
    bool done() const {return done_;}
    int ego_lane() const {return c1_lane_;}
    const std::vector<int>& ego_plan() const {return c1_plan_;}
    // An AI vehicle's plan as the game's intent (TrafficState 0.8.0's path_* and slot_* arrays).
    planning::AiIntent ai_intent(const Vehicle& v) const;
    // The planner's yield decision and the one the other way (Context::yield_other).
    const planning::YieldDecision& yield_decision() const;
    const planning::YieldDecision& yield_other() const;
private:
    CitySim(const CitySim& src,CitySim* previous);
    struct Planner;std::unique_ptr<Planner> planner_;
    std::unique_ptr<planning::ZoneDetourRunner> zone_;   // 가상 라이다 격자가 있을 때만. 분기한 미래에는 없다.
    std::unique_ptr<LiveMap> live_;
    std::unique_ptr<LaneSource> lanes_;
    struct Log;std::unique_ptr<Log> log_;
    void open_logs();
    void start_pose();
    void provider_update();
    void reload_ego_lane();
    void reverse_step();
    void plant_step(double input);
    void lateral_measures();
    void control();
    void update_tolls(bool pressed,bool emergency);
    void plan_tick();
    void match_c1();
    std::vector<Mover> ego_movers() const;
    // The truck's boxes (tractor, trailer: x, y, yaw, length, width) at a pose with a hitch angle.
    BodyBoxes ego_boxes_at(double x,double y,double yaw,double hitch) const;
    // The boxes the truck sweeps in the next 3 s (Mover::swept).
    void predict_sweep(Mover& m) const;
    // The truck's boxes along its plan ahead (Mover::path), made every 0.1 s.
    void predict_path(Mover& m) const;
    bool collides();                           // fills metrics_.collision
    // z: 앞범퍼가 놓인 차로의 높이. 닿은 {부분, 물체}. moving이면 밀리는 물체만 본다.
    std::optional<std::array<int,2>> static_contact(const BodyBoxes& boxes,double x,double y,double yaw,double z,double grade,bool moving=false) const;
    bool touches_static(const BodyBoxes& boxes);
    double base_z() const;
    void sense_near();
    RecordedTraffic::Truck recorded_truck() const;
    void refresh_objects();
    void measure_stops();
    void check_intents();
    void inject_due();
    void watch_ai_for_ego();
    void watch_turns();
    void observe_ego();
    void close_turn(CityMetrics::Turn& turn);
    void write_log();
    bool scene_due() const;
    void record_observation();
    void sample_scene();
    void write_samples_meta() const;
    std::unique_ptr<LineProcess> policy_;
    bool has_policy() const {return cfg_.in_process || policy_;}
    void advance_policy();
    nlohmann::json ask_policy(const nlohmann::json& scene);
    void receive_policy(PolicyClock::Answer answer);
};

// SHA-256 of a byte string as 64 hex digits (samples.meta.json's behavior_xml_sha256).
std::string sha256_hex(const std::string& data);

} // namespace city
