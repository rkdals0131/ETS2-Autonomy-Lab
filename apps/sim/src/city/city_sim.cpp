#include "city/city_sim.hpp"
#include "city/live_map.hpp"
#include "city/drive_adapter.hpp"
#include "city/planner_adapter.hpp"
#include "control/drive_files.hpp"
#include "control/junction_speed.hpp"
#include "planning/behavior.hpp"
#include "planning/lane_files.hpp"
#include "planning/neural_scene.hpp"
#include "planning/planner_debug.hpp"
#include "planning/zone_detour_runner.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <numbers>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>

#include "control/defaults.hpp"
#include "control/planner_cap.hpp"
#include "control/yard_follow.hpp"
#include "prediction/st_plan.hpp"
#include <memory>

#ifndef ETS2_BEHAVIOR_TREE
#define ETS2_BEHAVIOR_TREE ""
#endif
#ifndef ETS2_REPO
#define ETS2_REPO ""
#endif

namespace city {

namespace {
constexpr double control_dt=.02;
constexpr int planner_every=5;              // 10 Hz
constexpr int provider_every=25;            // every 0.5 s on the 50 Hz control clock
constexpr double ego_width=2.5,ego_trailer_front=1.2,ego_trailer_length=13.6,ego_trailer_width=2.55;
// drive_speed's settings: their defaults.
const DrivingParameters drive_defaults;
constexpr double front_axle=3.158;

std::string read_file(const std::string& path) {
    std::ifstream in(path,std::ios::binary);
    if(!in) throw std::runtime_error("Cannot open "+path);
    std::stringstream s;s<<in.rdbuf();return s.str();
}

// A lane can end at the very first fork even when the supplied route continues
// for kilometres. Use the same GPS line as planner_node, independent of the
// chosen starting lane. A graph-only strip need not have a GPS line.
std::optional<planning::RouteGoal> file_destination(const CityConfig& cfg) {
    if(cfg.route_file.empty()) return std::nullopt;
    auto route=planning::route_goal_from_json(planning::read_map_json(cfg.route_file));
    if(!route) return std::nullopt;
    if(std::isfinite(cfg.goal_x) && std::isfinite(cfg.goal_y)) {
        route->goal={cfg.goal_x,cfg.goal_y};
    } else if(cfg.goal_back_m>0) {
        auto& line=route->polyline;
        double back=cfg.goal_back_m;
        for(size_t i=line.size()-1;i>0;--i) {
            const auto& a=line[i-1];const auto& b=line[i];
            const double length=std::hypot(b[0]-a[0],b[1]-a[1]);
            if(length>=back) {
                const double t=back/length;
                route->goal={b[0]+t*(a[0]-b[0]),b[1]+t*(a[1]-b[1])};
                line.resize(i+1);
                line.back()=route->goal;
                return route;
            }
            back-=length;
        }
        throw std::runtime_error("--goal-back exceeds the supplied route length");
    }
    return route;
}
std::string side_file(const std::string& path,const char* side) {
    const auto dot=path.rfind('.');
    return path.substr(0,dot)+"."+side+(dot==std::string::npos?"":path.substr(dot));
}
driving_style::Values city_style(const CityConfig& cfg) {
    const auto style=driving_style::named(cfg.driving_style);
    if(!style) throw std::runtime_error("driving style must be brisk or relaxed");
    return driving_style::at_mass(*style,cfg.rig_mass_kg);
}
// drive_speed's junction_turns settings: the defaults with the simulator's options and the driving style's cap.
junction_turn::Settings turn_settings(const CityConfig& cfg) {
    junction_turn::Settings s;
    s.cap=driving_style::junction_cap(city_style(cfg),s.cap);
    if(std::isfinite(cfg.inside_yield_decel)) s.speed.inside_yield_decel_mps2=cfg.inside_yield_decel;
    if(std::isfinite(cfg.first_yield_decel)) s.speed.first_yield_decel_mps2=cfg.first_yield_decel;
    return s;
}

std::optional<LanePath> read_lane(const std::string& file) {
    try {return LanePath(file);} catch(const std::exception&) {return std::nullopt;}
}
const char* stop_name(int reason) {
    switch(reason) {
    case 1: return "traffic light";case 2: return "barrier";case 3: return "destination";case 4: return "junction yield";case 5: return "stop sign";
    default: return "none";
    }
}
double round_to(double v,double step) {return std::round(v/step)*step;}
} // namespace

struct PlannerState {
    std::string behavior_xml;
    planning::PlanningInput obs;
    nlohmann::json scene;
    std::vector<std::string> stubbed;
    control::DriveCore drive;
    control::DriveOutput out;
    std::optional<double> initial_limit;
    double limit_origin=NAN;
    long long limit_path=-1;
    int lever=0;                       // the turn signal lever the planner commands
    std::string last_decision;
    std::string ego_stamp,lane_stamp;            // sizes and times of the lane files last parsed
    double change_start_t=-INFINITY;
    int game_lever=0,wanted=0,gear=1;
    uint32_t presses_left=0,presses_right=0,room_reverse=0,room_up=0;
    std::vector<std::pair<double,int>> gear_due;
    neural::State answers;
    std::map<neural::Why,int> gates;
    std::map<std::string,int> events;
    bool mismatch=false,barrier_stop=false;
    std::map<int,int> age_ms;
    std::shared_ptr<const prediction::PlannedPaths> planned;
    std::string last_c9_change,prediction_seen;
};

struct CitySim::Planner : PlannerState {
    std::unique_ptr<planning::PlannerCore> binding;
    planning::PlannerCore& core=*binding;
    planning::Context& c=core.context;
    std::unique_ptr<control::DriveFiles> files;
    control::DriveMap* map=nullptr;

    Planner():binding(std::make_unique<planning::PlannerCore>()) {}
    Planner(const Planner& src,LiveMap* live,Planner* previous):PlannerState(src),
        binding(previous?std::move(previous->binding):std::make_unique<planning::PlannerCore>()),
        files(src.files?std::make_unique<control::DriveFiles>(*src.files):nullptr),
        map(live?static_cast<control::DriveMap*>(live):files.get()) {
        if(!previous) core.tree=core.factory.createTreeFromText(behavior_xml);
        core.restore(src.core);
    }
};

struct CitySim::Log {
    std::ofstream episode,decisions,planner_debug,branches;
    double next=0;
    struct Trace {double t,x,y,yaw,v,hitch;bool stack;};
    std::vector<Trace> trace;          // every control frame
    std::vector<std::pair<double,nlohmann::json>> scenes;
};

CitySim::CitySim(CityConfig config):CitySim(std::move(config),{},{}) {}

CityState::CityState(CityConfig config,std::shared_ptr<const Graph> graph):
    cfg_(std::move(config)),graph_owner_(std::move(graph)),graph_([this]() -> const Graph& {
        if(!graph_owner_) {
            const auto t0=std::chrono::steady_clock::now();
            graph_owner_=std::make_shared<const Graph>(Graph::load(cfg_.graph_file,cfg_.junction_dump,cfg_.complete_prefabs));
            graph_load_ms_=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
        }
        return *graph_owner_;
    }()) {
    if(!cfg_.traj_policy.empty()) cfg_.direct_control=true;
    if(cfg_.rig_mass_kg==0) cfg_.rig_mass_kg=cfg_.trailer?20300:11967;
    if(!(cfg_.rig_mass_kg>0 && std::isfinite(cfg_.rig_mass_kg)) ||
       (cfg_.start_gear && (cfg_.start_gear<2 || cfg_.start_gear>13)))
        throw std::invalid_argument("차량 질량은 양수, 시작 기어는 자동 선택 0 또는 SDK 2~13이어야 합니다.");
    for(double delay:{cfg_.actuation_delay_ms,cfg_.policy_latency_ms})
        if(!(delay>=0 && delay<=cfg_.episode_s*1000 && std::isfinite(delay)))
            throw std::invalid_argument("지연은 0 이상이며 주행 시간 이내여야 합니다.");
    if(!cfg_.recorded_traffic.empty()) {
        recorded_=RecordedTraffic(cfg_.recorded_traffic);
        if(cfg_.episode_s>recorded_.duration()) throw std::invalid_argument("주행 시간이 녹화 구간보다 깁니다.");
    }
    if(!cfg_.static_world.empty()) static_world_=StaticWorld::shared(cfg_.static_world);
}

CitySim::CitySim(CityConfig config,std::shared_ptr<const Graph> graph,std::unique_ptr<LiveMap> map):
    CityState(std::move(config),std::move(graph)),live_(std::move(map)) {}

CitySim::CitySim(const CitySim& src,CitySim* previous):CityState(src),live_(src.live_?src.live_->fork():nullptr) {
    // 원본의 출력 스트림과 통신은 분기가 공유하지 않는다.
    cfg_.out_dir.clear();cfg_.work_dir.clear();
    if(!live_) lanes_=std::make_unique<StaticLaneSource>(cfg_.static_lane_file);
    traffic_.bind_signals(signals_);
    planner_=std::make_unique<Planner>(*src.planner_,live_.get(),previous?previous->planner_.get():nullptr);
}

std::shared_ptr<CitySim> CitySim::fork(std::shared_ptr<CitySim> previous) const {
    if(!cfg_.in_process || !planner_) throw std::logic_error("실행 중인 도시 풀에서만 분기할 수 있습니다.");
    // 이전 분기가 이 슬롯에만 남았을 때 같은 행동 트리의 노드와 메모리를 재사용한다.
    const bool reuse=previous.use_count()==1 && previous->planner_ && previous->planner_->behavior_xml==planner_->behavior_xml;
    return std::shared_ptr<CitySim>(new CitySim(*this,reuse?previous.get():nullptr));
}

CitySim::~CitySim()=default;

uint32_t CitySim::activate_presses() const {return planner_?planner_->out.command.activate_presses:0;}
int CitySim::stop_reason() const {return planner_?planner_->c.stop_in_force().reason:0;}
const planning::YieldDecision& CitySim::yield_decision() const {return planner_->c.yield_stop;}
const planning::YieldDecision& CitySim::yield_other() const {return planner_->c.yield_other;}
std::string CitySim::decision() const {return planner_?planner_->c.decision:"";}

void CitySim::open_logs() {
    log_.reset();
    if(!cfg_.out_dir.empty()) {
        std::filesystem::create_directories(cfg_.out_dir);
        log_=std::make_unique<Log>();
        log_->episode.open((std::filesystem::path(cfg_.out_dir)/"episode.jsonl").string(),std::ios::binary);
        log_->decisions.open((std::filesystem::path(cfg_.out_dir)/"decisions.jsonl").string(),std::ios::binary);
        if(cfg_.planner_debug) log_->planner_debug.open((std::filesystem::path(cfg_.out_dir)/"planner_debug.jsonl").string(),std::ios::binary);
        log_->next=t_>0?t_+cfg_.log_dt:0;
        if(cfg_.samples) log_->trace.reserve(size_t((cfg_.episode_s-t_)/control_dt)+2);
    }
}

void CitySim::record_branch(std::string directory,double duration) {
    cfg_.out_dir=std::move(directory);
    cfg_.episode_s=t_+duration;
    wall_start_=std::chrono::steady_clock::now();
    open_logs();
}

void CitySim::reset() {
    const auto reset_start=std::chrono::steady_clock::now();
    signals_.reset(graph_,cfg_.seed,cfg_.signal_plans);
    gates_.clear();
    if(cfg_.closed_tolls) for(int k=0;k<int(graph_.signals.size());++k) {
        const auto& key=graph_.signals[k];
        if(key.barrier && (key.type=="BarrierManualTimed" || key.type=="BarrierAutomatic")) {
            signals_.force(k,Signals::BarrierClosed);
            gates_.push_back({k});
        }
    }
    planner_=std::make_unique<Planner>();
    auto& P=*planner_;
    auto& c=P.c;
    if(cfg_.lateral!="drive" && cfg_.lateral!="snap") throw std::runtime_error("lateral must be drive or snap");
    if(cfg_.overtake_policy!="confirm" && cfg_.overtake_policy!="auto") throw std::runtime_error("overtake policy must be confirm or auto");
    drive_=cfg_.lateral=="drive";
    // The snap model has no lane change executor: the planner only proposes.
    c.overtake_policy=drive_?cfg_.overtake_policy:"confirm";
    plant_.configure(cfg_.trailer,cfg_.tag_down,cfg_.actuation_delay_ms/1000,control_dt);
    control_wheelbase=front_axle+(cfg_.tag_down?1.295*kLiftAxleWeight/(1+kLiftAxleWeight):0);
    ego_front=control_wheelbase+drive_defaults.front_overhang_m;
    ego_rear_overhang=2.295-(control_wheelbase-front_axle);
    hitch_m_=plant_.hitch_m;trailer_axle_m_=plant_.trailer_axle_m;
    ego_length=ego_front+(cfg_.trailer?hitch_m_+ego_trailer_length-ego_trailer_front:ego_rear_overhang);
    c.toll_activate=cfg_.closed_tolls;
    c.signals=cfg_.signals;c.barriers=cfg_.barriers;c.destination_stops=cfg_.destination;c.yields=cfg_.yields;c.stop_signs=cfg_.stop_signs;
    c.turn_blinkers=cfg_.turn_blinkers;c.commands_signal=true;
    c.obstacles=static_world_ && cfg_.near_grid;
    c.yield_settings.junction_speed_cap=cfg_.junction_cap;
    const auto style=driving_style::named(cfg_.driving_style);
    if(!style) throw std::runtime_error("driving style must be brisk or relaxed");
    P.obs.style=*style;
    P.obs.graph_samples=!cfg_.direct_control;
    auto& reach=P.obs.scene_settings;
    if(cfg_.traj_policy.empty()) reach=planning::scene::Settings{};
    reach.route_ahead_m=cfg_.sample_route_ahead_m;reach.lane_radius_m=cfg_.sample_lane_radius_m;
    reach.object_radius_m=cfg_.sample_radius_m;reach.junction_m=cfg_.sample_junction_m;
    reach.past_step_s=cfg_.sample_past_step_s;reach.past_s=cfg_.sample_past_s;
    P.obs.pilot_rule=cfg_.direct_control;
    auto& settings=P.obs.speed_settings;
    settings.driving_style=cfg_.driving_style;settings.target_speed_mps=cfg_.set_speed_kmh/3.6;
    if(cfg_.speed_offset_percent) settings.speed_offset_percent=*cfg_.speed_offset_percent;
    if(cfg_.start_limit_kmh) P.initial_limit=*cfg_.start_limit_kmh/3.6;
    settings.max_speed_kmh=settings.no_limit_speed_kmh=cfg_.set_speed_kmh;
    c.yield_settings.c9=cfg_.junction_c9;
    {
        const auto use=planning::intent_use_from(cfg_.yield_intent);
        const auto match=planning::intent_match_from(cfg_.intent_match);
        if(!use) throw std::runtime_error("yield intent must be off, shadow or on");
        if(!match) throw std::runtime_error("intent match must be auto, uid or position");
        c.yield_settings.intent=*use;c.yield_settings.intent_match=*match;
    }
    const auto tree_file=cfg_.behavior_tree.empty()?std::string(ETS2_BEHAVIOR_TREE):cfg_.behavior_tree;
    if(cfg_.in_process) {
        P.behavior_xml=read_file(tree_file);
        P.core.tree=P.core.factory.createTreeFromText(P.behavior_xml);
    } else if(cfg_.direct_control) P.core.tree=P.core.factory.createTreeFromFile(tree_file);
    else {
        const auto xml=read_file(tree_file);
        // Nodes this build does not know become conditions that fail (as sim.cpp does).
        static const std::set<std::string> structural{"root","BehaviorTree","TreeNodesModel","include","SubTree"};
        const std::regex tag(R"(<\s*([A-Za-z_][A-Za-z0-9_]*)([^>]*)>)"),attribute(R"(([A-Za-z_][A-Za-z0-9_]*)\s*=)");
        for(auto it=std::sregex_iterator(xml.begin(),xml.end(),tag);it!=std::sregex_iterator();++it) {
            const std::string name=(*it)[1],attributes=(*it)[2];
            if(structural.count(name) || P.core.factory.manifests().count(name)) continue;
            BT::PortsList ports;
            for(auto a=std::sregex_iterator(attributes.begin(),attributes.end(),attribute);a!=std::sregex_iterator();++a) {
                const std::string port=(*a)[1];
                if(port!="name" && port!="ID" && port[0]!='_') ports.insert(BT::InputPort<BT::AnyTypeAllowed>(port));
            }
            P.core.factory.registerSimpleCondition(name,[](BT::TreeNode&) {return BT::NodeStatus::FAILURE;},ports);
            P.stubbed.push_back(name);
        }
        P.core.tree=P.core.factory.createTreeFromText(xml);
    }
    t_=0;frame_=0;done_=false;metrics_={};stopped_=false;launch_block_until_=-1;travelled_=0;moving_since_=-1;off_strip_since_=-1;standing_since_=-1;
    c1_lane_=-1;exit_lane_=-1;c1_plan_.clear();c1_back_.clear();last_front_s_=NAN;yaw_rate_=0;lcc_off_since_=-1;
    // The injections (ids from 900001, far above the traffic's own) and the measures' state.
    injecting_.clear();
    for(size_t k=0;k<cfg_.injections.size();++k) {Injecting in;in.spec=cfg_.injections[k];in.id=900001+k;injecting_.push_back(std::move(in));}
    held_.clear();deadlock_open_.clear();ego_stand_since_=-1;lat_tick_={};path_cache_.clear();path_cache_t_=-1;
    if(cfg_.turn_conflicts && cfg_.lateral!="drive") throw std::runtime_error("turn conflicts need lateral drive");
    start_pose();
    near_={};near_travelled_=0;
    zone_=static_world_ && cfg_.near_grid?std::make_unique<planning::ZoneDetourRunner>(control::rig_model_for_tag_axle(cfg_.tag_down),
        planning::ZoneDetourSettings{},near_.map().settings()):nullptr;
    road_grade_.reset();grade_=0;
    powertrain_.reset(v_,cfg_.start_gear,cfg_.rig_mass_kg,cfg_.trailer,cfg_.tag_down,cfg_.actuation_delay_ms/1000,control_dt);
    policy_clock_={};policy_clock_.latency=std::llround(cfg_.policy_latency_ms*1e6);
    policy_clock_.service_ns=cfg_.policy_service_ns;
    policy_.reset();stack_turn_=false;
    if(!cfg_.in_process && !cfg_.traj_policy.empty()) {
        if(!drive_) throw std::runtime_error("a trajectory policy needs lateral drive");
        if(cfg_.out_dir.empty()) throw std::runtime_error("a trajectory policy needs an output folder (its scenes)");
        std::filesystem::create_directories(cfg_.out_dir);
        // "pipe:<name> <command>" keeps the standalone invocation in the run metadata.
        if(cfg_.traj_policy.starts_with("pipe:")) {
            const auto end=cfg_.traj_policy.find(' ');
            policy_=LineProcess::connect(cfg_.traj_policy.substr(5,end-5),120);
        } else policy_=std::make_unique<LineProcess>(cfg_.traj_policy,(std::filesystem::path(cfg_.out_dir)/"policy.log").string());
    }
    // Lane files.
    if(live_) lanes_.reset();
    else if(!cfg_.static_lane_file.empty()) lanes_=std::make_unique<StaticLaneSource>(cfg_.static_lane_file);
    else {
        ProviderLaneSource::Options o;
        o.dotnet=cfg_.dotnet;o.dll=cfg_.provider_dll;o.game=cfg_.game_dir;o.route_file=cfg_.route_file;o.pipe=cfg_.provider_pipe;
        o.out_file=(std::filesystem::path(cfg_.work_dir)/"lane"/"follow-lane.json").string();
        o.log_file=(std::filesystem::path(cfg_.work_dir)/"provider.log").string();
        // The wide turns plan in the provider's scene file (the game's default radius).
        o.scene_radius_m=drive_ && (cfg_.direct_control || cfg_.junction_paths)?180:0;
        lanes_=std::make_unique<ProviderLaneSource>(o);
    }
    P.drive.begin(v_);
    P.drive.junction_turns=junction_turn::Turns(turn_settings(cfg_));
    if(drive_ && !live_) P.files=std::make_unique<control::DriveFiles>(lanes_->path_file());
    P.map=live_?static_cast<control::DriveMap*>(live_.get()):P.files.get();
    {
        const auto t0=std::chrono::steady_clock::now();
        provider_update();
        metrics_.provider_start_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
        metrics_.provider_ms=0;metrics_.provider_calls=0;
    }
    if(drive_) {
        std::tie(P.drive.lane,P.drive.lane_side)=P.map->find(x_,y_,yaw_,P.drive.lane_problem);
        if(P.drive.lane) ++metrics_.lateral.lane_finds;
        else if(!cfg_.direct_control) throw std::runtime_error("No lane file at the start ("+P.drive.lane_problem+")");
        plant_.x=x_;plant_.y=y_;plant_.yaw=yaw_;plant_.hitch=hitch_;
        if(P.drive.lane) {
            const auto p=P.drive.lane->track(x_,y_,yaw_);
            plant_.applied=std::clamp(std::atan(control_wheelbase*P.drive.lane->curvature(p.s,6))/plant_.wheel_per_unit,-1.0,1.0);
            lane_s_=P.drive.lane->progress;
        }
        if(cfg_.start_applied) plant_.applied=*cfg_.start_applied;
    } else {
        if(!P.drive.lane) throw std::runtime_error("No lane file at the start ("+P.drive.lane_problem+")");
        lane_s_=P.drive.lane->project(x_,y_).s;
    }
    match_c1();
    if(cfg_.route_goal) P.obs.nav_route=file_destination(cfg_);
    if(cfg_.route_goal && !P.obs.nav_route) {
        planning::RouteGoal goal;
        // The route polyline: the ego's C1 plan walked to the strip's end.
        std::vector<int> chain=c1_plan_;
        const auto continuation=[&](int lane) {
            int best=-1;
            for(const int n:graph_.lanes[size_t(lane)].next)
                if(graph_.lanes[size_t(n)].route_item && !graph_.lanes[size_t(n)].player_blocked() &&
                   (best<0 || std::abs(graph_.lanes[size_t(n)].turn_deg)<std::abs(graph_.lanes[size_t(best)].turn_deg))) best=n;
            return best;
        };
        for(int guard=0;guard<4000 && !chain.empty();++guard) {
            int best=continuation(chain.back());
            if(best<0) {
                // A route that needs a lane change (a route file's exit only some lanes reach): the
                // nearest same-direction lane of this road that goes on along the strip takes the last
                // lane's place (the polyline steps sideways at that road's start).
                int swap=-1;
                for(const bool left:{true,false})
                    for(int k=0,n=chain.back();k<6 && swap<0;++k) {
                        n=left?graph_.lanes[size_t(n)].left:graph_.lanes[size_t(n)].right;
                        if(n<0) break;
                        if(continuation(n)>=0 && (swap<0)) swap=n;
                    }
                if(swap<0 || std::find(chain.begin(),chain.end(),swap)!=chain.end()) break;
                chain.back()=swap;
                best=continuation(swap);
            }
            if(best<0 || std::find(chain.begin(),chain.end(),best)!=chain.end()) break;
            chain.push_back(best);
        }
        for(const int l:chain) for(const auto& p:graph_.lanes[size_t(l)].points) goal.polyline.push_back({p.x,p.y});
        if(std::isfinite(cfg_.goal_x) && std::isfinite(cfg_.goal_y)) goal.goal={cfg_.goal_x,cfg_.goal_y};
        else if(!goal.polyline.empty()) {
            // goal_back_m before the polyline's end.
            double left=cfg_.goal_back_m;size_t i=goal.polyline.size()-1;
            while(i>0 && left>0) {left-=std::hypot(goal.polyline[i][0]-goal.polyline[i-1][0],goal.polyline[i][1]-goal.polyline[i-1][1]);--i;}
            goal.goal=goal.polyline[i];
            goal.polyline.resize(i+1);
        }
        if(goal.polyline.size()>=2) P.obs.nav_route=goal;
    }
    traffic_.reset(&graph_,&signals_,cfg_.traffic_params,cfg_.seed);
    if(cfg_.traffic) traffic_.populate(ego_movers());
    else {auto p=cfg_.traffic_params;p.spawn=false;traffic_.reset(&graph_,&signals_,p,cfg_.seed);}
    open_logs();
    // The trace also for the intent's self-check (check_intents).
    c.trace=cfg_.planner_debug || c.yield_settings.intent!=planning::YieldSettings::Intent::Off;
    intent_checks_.clear();intent_keys_.clear();
    // 직접 제어는 첫 관측부터 추론을 예약한다. 응답이 도착하기 전에는 같은 게이트가 ACC를 선택한다.
    const bool direct=has_policy() && cfg_.direct_control;
    if(direct) inject_due();
    recorded_.start(recorded_truck());
    refresh_objects();
    plan_tick();
    if(direct) record_observation();
    wall_start_=std::chrono::steady_clock::now();
    metrics_.reset_ms=std::chrono::duration<double,std::milli>(wall_start_-reset_start).count();
}

// The yield's intent verdicts against what the AI then does, each planner tick: every vehicle the
// trace judged "passes" or "leaves" (not kept near the zone; the on mode drops those), once per vehicle and
// conflict point (the followed lane's point at the conflict's s), is watched until its box centre comes within
// 3 m of that point (it passed), it has gone (left the strip) or 60 s have passed.
void CitySim::check_intents() {
    const auto& c=planner_->c;const auto& w=c.w;
    if(c.yield_settings.intent==planning::YieldSettings::Intent::Off || !w.lane || w.lane->points.size()<2) return;
    for(const auto& j:c.yield_trace.junctions)
        for(const auto& ct:j.conflicts) {
            const double ls=ct.s-w.lane->start_s;
            if(ls<0 || ls>w.lane->points.back().s) continue;
            const auto p=w.lane->at(ls);
            for(const auto& f:ct.flows)
                for(const auto& v:f.vehicles) {
                    const bool leaves=v.intent=="leaves" && !v.intent_kept,passes=v.intent=="passes";
                    if(!leaves && !passes) continue;
                    const auto key=std::to_string(v.id)+":"+std::to_string(std::lround(p.x))+":"+std::to_string(std::lround(p.y))+(leaves?":l":":p");
                    if(!intent_keys_.insert(key).second) continue;
                    intent_checks_.push_back({v.id,p.x,p.y,t_,leaves,uid_hex(j.prefab_uid),v.intent_why});
                    (leaves?metrics_.intent_leaves_checked:metrics_.intent_passes_checked)++;
                }
        }
    for(size_t i=0;i<intent_checks_.size();) {
        const auto& k=intent_checks_[i];
        const Vehicle* v=nullptr;
        for(const auto& a:traffic_.vehicles) if(a.id==k.id) {v=&a;break;}
        bool done=false,passed=false;
        if(v) {
            const auto b=traffic_.box(*v);
            if(std::hypot(b.x-k.x,b.y-k.y)<=3) done=passed=true;
        }
        if(!v || t_-k.t0>60) done=true;
        if(!done) {++i;continue;}
        if(k.leaves && passed) {
            ++metrics_.intent_leaves_passed;
            if(metrics_.intent_wrong.size()<10) metrics_.intent_wrong.push_back({{"t",round_to(k.t0,.1)},{"vehicle",k.id},{"prefab",k.prefab},{"said","leaves"},{"why",k.why}});
        }
        if(!k.leaves && !passed) {
            ++metrics_.intent_passes_left;
            if(metrics_.intent_wrong.size()<10) metrics_.intent_wrong.push_back({{"t",round_to(k.t0,.1)},{"vehicle",k.id},{"prefab",k.prefab},{"said","passes"},{"why",k.why}});
        }
        intent_checks_.erase(intent_checks_.begin()+ptrdiff_t(i));
    }
}

void CitySim::start_pose() {
    double x=cfg_.start_x,y=cfg_.start_y;
    double heading=std::isfinite(cfg_.start_heading_deg)?cfg_.start_heading_deg*std::numbers::pi/180:NAN;
    if(!std::isfinite(x) || !std::isfinite(y)) {x=graph_.route_start[0];y=graph_.route_start[1];}
    // The nearest lane (a route lane first) whose heading agrees.
    Graph::Hit best;double best_score=1e9;
    for(const auto& h:graph_.near(x,y,8)) {
        const auto& lane=graph_.lanes[size_t(h.lane)];
        if(std::isfinite(heading) && std::abs(std::remainder(h.heading-heading,2*std::numbers::pi))>std::numbers::pi/4) continue;
        const double score=h.d+(lane.route_item?0:5);
        if(score<best_score) {best_score=score;best=h;}
    }
    if(best.lane<0) throw std::runtime_error("No lane at the start position");
    const auto p=graph_.at(best.lane,best.s,best.entry);
    z_=p.z;
    if(cfg_.start_applied) {
        // SDK placement is base_link. The plant integrates the rear no-slip point.
        const double rear=front_axle-control_wheelbase;
        yaw_=heading;x_=x+rear*std::cos(yaw_);y_=y+rear*std::sin(yaw_);
    } else {
        yaw_=graph_.heading(best.lane,best.s,best.entry);
        x_=p.x-cfg_.start_offset_m*std::sin(yaw_);
        y_=p.y+cfg_.start_offset_m*std::cos(yaw_);
    }
    v_=cfg_.start_speed_kmh/3.6;a_=0;hitch_=cfg_.start_hitch_deg*std::numbers::pi/180;
}

void CitySim::provider_update() {
    const auto t0=std::chrono::steady_clock::now();
    const double rear=front_axle-control_wheelbase;
    const double x=x_-rear*std::cos(yaw_),y=y_-rear*std::sin(yaw_);
    if(live_) live_->update(x,y,z_,yaw_,t_);
    else lanes_->update(x,y,z_,yaw_,t_);
    metrics_.provider_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
    ++metrics_.provider_calls;
    // 주행 모드에서는 DriveCore가 차로를 갱신한다.
    if(!drive_) reload_ego_lane();
}

// 기어 명령을 받은 뒤의 후진 물리와 계측. 후진 판단과 제어는 DriveCore가 맡는다.
void CitySim::reverse_step() {
    auto& P=*planner_;
    const auto& o=P.out.command;
    constexpr double gear_delay_s=.25;
    for(;P.room_reverse<o.gear_reverse_presses;++P.room_reverse) P.gear_due.push_back({t_+gear_delay_s,-1});
    for(;P.room_up<o.gear_up_presses;++P.room_up) P.gear_due.push_back({t_+gear_delay_s,1});
    const double drive=P.gear*o.throttle*1.2,brake=o.brake*8.1;
    double target=drive;
    if(std::abs(v_)>.01) target-=std::copysign(brake,v_);
    else target=std::abs(drive)>brake?drive-std::copysign(brake,drive):0.0;
    a_+=(target-a_)*control_dt/.4;
    const double v=v_+a_*control_dt;
    if(brake>0 && v*v_<0) {v_=0;a_=0;} else v_=v;
    if(std::abs(v_)<1e-4 && brake>0) {v_=0;a_=0;}
    plant_step(P.out.command.steering);
    x_=plant_.x;y_=plant_.y;yaw_=plant_.yaw;hitch_=plant_.hitch;yaw_rate_=plant_.yaw_rate;
    if(v_<0) metrics_.make_room_driven_m+=-v_*control_dt;
    if(P.out.reverse_end) {
        if(*P.out.reverse_end==control::ManeuverState::Cancelled) ++metrics_.make_room_cancelled;
        else if(*P.out.reverse_end!=control::ManeuverState::Done) ++metrics_.make_room_failed;
        v_=std::abs(v_)<.05?0.0:v_;a_=0;
        powertrain_.reset(std::max(0.,v_),0,cfg_.rig_mass_kg,cfg_.trailer,cfg_.tag_down,cfg_.actuation_delay_ms/1000,control_dt);
    }
}

void CitySim::plant_step(double input) {
    const double before=plant_.applied;
    plant_.step(input,v_,control_dt);
    metrics_.lateral.steer_rate.push_back(float(std::abs(plant_.applied-before)/control_dt));
}

// The lateral measures every 0.1 s while moving (CityMetrics::Lateral), after the plant's step.
void CitySim::lateral_measures() {
    auto& P=*planner_;auto& m=metrics_.lateral;
    if(!P.drive.lane || v_<=1 || int(std::lround(t_*100))%10!=0) return;
    const auto& lane=*P.drive.lane;
    constexpr double dt=.1,over=.3;
    lat_tick_={t_,0,0,0};
    const double c=std::cos(yaw_),n=std::sin(yaw_);
    // The reference point against the path LCC steers on (drive) or the followed lane (snap).
    const double offset=lane.offset(x_,y_,lane_s_);
    const double error=drive_?std::abs(P.out.goal.offset-P.out.reference.offset):std::abs(offset);
    m.error_m.push_back(float(error));
    lat_tick_.error=error;
    if(!P.drive.merge) m.offset_max_m=std::max(m.offset_max_m,std::abs(offset));
    m.max_hitch_rad=std::max(m.max_hitch_rad,std::abs(hitch_));
    m.max_lateral_accel_mps2=std::max(m.max_lateral_accel_mps2,std::abs(v_*yaw_rate_));
    if(drive_) {
        m.max_wheel_rad=std::max(m.max_wheel_rad,std::abs(plant_.wheel_angle()));
        if(std::abs(plant_.applied)>=plant_.applied_limit-1e-9) m.saturated_s+=dt;
    }
    // Past the followed lane's edge (not during a lane change: the truck crosses it on purpose); in a
    // junction span of the lane or on a road.
    const auto in_span=[&](double s) {
        const double ps=drive_?P.drive.junction_turns.provider_s(lane,s):lane.start_s+s;
        for(const auto& sp:P.drive.spans) if(ps>=sp.s && ps<=sp.s_end) return true;
        return false;
    };
    // A point whose nearest lane point is the window's or the lane's end (behind the start of the lane in
    // use: a new path starts at the truck) is not compared (NaN).
    const auto lane_out=[&](double x,double y,bool* junction) {
        const double from=std::max(0.0,lane_s_-30),to=std::min(lane.points.back().s,lane_s_+15);
        const auto p=lane.project(x,y,from,to);
        if(p.s<=from+1e-3 || p.s>=to-1e-3) return std::numeric_limits<double>::quiet_NaN();
        if(junction) *junction=in_span(p.s);
        return std::abs(p.offset)-lane.width/2;
    };
    // Past every lane of the graph: NaN with no lane within 8 m (outside the strip: behind its start).
    const auto graph_out=[&](double x,double y) {
        const double best=graph_.nearest_edge(x,y,8);
        return std::isfinite(best)?std::max(0.0,best):best;
    };
    const bool changing=drive_ && P.drive.lane_change.changing!=0;
    if(!changing) {
        double worst=0;
        for(const double along:{ego_front,-ego_rear_overhang})
            for(const double side:{ego_width/2,-ego_width/2})
                if(const double out=lane_out(x_+along*c-side*n,y_+along*n+side*c,nullptr);std::isfinite(out)) worst=std::max(worst,out);
        m.tractor_out_max_m=std::max(m.tractor_out_max_m,worst);
        if(worst>over) m.tractor_out_s+=dt;
        lat_tick_.tractor=worst;
    }
    if(!cfg_.trailer) return;
    // The trailer's sides: front, middle, its axle and rear, both sides.
    const double ty=yaw_-hitch_,tc=std::cos(ty),tn=std::sin(ty);
    const double kx=x_-hitch_m_*c,ky=y_-hitch_m_*n;
    double lane_worst=0,graph_worst=0;
    for(const double along:{ego_trailer_front,ego_trailer_front-ego_trailer_length/2,-trailer_axle_m_,ego_trailer_front-ego_trailer_length})
        for(const double side:{ego_trailer_width/2,-ego_trailer_width/2}) {
            const double px=kx+along*tc-side*tn,py=ky+along*tn+side*tc;
            // Not in the first 25 m: the trailer starts behind the strip's first lanes.
            if(const double out=travelled_>25?graph_out(px,py):std::numeric_limits<double>::quiet_NaN();std::isfinite(out)) graph_worst=std::max(graph_worst,out);
            if(changing) continue;
            bool junction=false;
            const double out=lane_out(px,py,&junction);
            if(!std::isfinite(out)) continue;
            lane_worst=std::max(lane_worst,out);
            double& max=junction?m.trailer_lane_junction_max_m:m.trailer_lane_road_max_m;
            if(out>max) {max=out;(junction?m.trailer_lane_junction_max_t:m.trailer_lane_road_max_t)=t_;}
        }
    if(lane_worst>over) m.trailer_lane_s+=dt;
    lat_tick_.trailer=lane_worst;
    if(graph_worst>m.trailer_graph_max_m) {m.trailer_graph_max_m=graph_worst;m.trailer_graph_max_t=t_;}
    if(graph_worst>over) m.trailer_graph_s+=dt;
}

CitySim::LateralNow CitySim::lateral_now() const {
    const auto& P=*planner_;
    LateralNow out;
    out.offset=drive_?P.out.goal.offset:(P.drive.lane?P.drive.lane->offset(x_,y_,lane_s_):0);out.merge_offset=P.out.reference.offset;out.lane_side=P.drive.lane_side;
    out.steering=drive_?P.out.steering:true;out.request=P.drive.lane_change.request;out.changing=P.drive.lane_change.changing;
    out.applied=plant_.applied;out.wheel=plant_.wheel_angle();out.yaw_rate=yaw_rate_;out.path_id=P.drive.lane?P.drive.lane->path_id:0;out.lever=P.lever;
    return out;
}

void CitySim::place(double x,double y,double yaw) {
    x_=x;y_=y;yaw_=yaw;hitch_=0;
    plant_.x=x;plant_.y=y;plant_.yaw=yaw;plant_.hitch=0;plant_.applied=0;
}

// drive_speed's lane: a newer revision of the same path extends it, another path replaces it (the
// truck's place found again on it).
void CitySim::reload_ego_lane() {
    auto& P=*planner_;
    const auto file=lanes_->path_file();
    {
        // Unchanged since the last read (the provider rewrites the files only when the path changes).
        std::error_code e;
        const auto size=std::filesystem::file_size(file,e);
        const auto time=std::filesystem::last_write_time(file,e);
        const auto stamp=std::to_string(e?0:size)+":"+std::to_string(e?0:time.time_since_epoch().count());
        if(P.drive.lane && stamp==P.ego_stamp) return;
        P.ego_stamp=stamp;
    }
    nlohmann::json data;
    try {std::ifstream in(file);if(!in) {P.drive.lane_problem="no lane file";return;}in>>data;}
    catch(const std::exception& e) {P.drive.lane_problem=e.what();return;}
    const long long path=data.value("path_id",0LL),revision=data.value("revision",0LL);
    bool replaced=false;
    if(P.drive.lane && P.drive.lane->path_id==path) {
        if(revision>P.drive.lane->revision) {
            try {P.drive.lane->extend(file);} catch(const std::exception&) {P.drive.lane.reset();}
        }
    }
    if(!P.drive.lane || P.drive.lane->path_id!=path) {
        auto lane=read_lane(file);
        if(!lane) {P.drive.lane_problem="lane file unreadable";return;}
        P.drive.lane=std::make_unique<LanePath>(std::move(*lane));replaced=true;++metrics_.lane_reloads;
        P.drive.junction_turns=junction_turn::Turns(turn_settings(cfg_));
        lane_s_=P.drive.lane->project(x_,y_).s;
        P.drive.start_limit=data.contains("speed_limit_mps") && data.at("speed_limit_mps").is_number()?data.at("speed_limit_mps").get<double>():NAN;
    }
    P.drive.lane->progress=lane_s_;P.drive.lane->tracked=true;
    // The events of the file for drive_speed (speed limits, junction spans), this path only.
    const auto events=data.value("events",nlohmann::json::array());
    P.drive.limits=speed_limit_events(events);
    P.drive.spans=junction_turn::span_events(events);
    (void)replaced;
    P.drive.lane_problem.clear();
}

// 앞범퍼가 놓인 교통 차로와 앞으로 움직일 경로를 구한다.
void CitySim::match_c1() {
    const auto& lane=planner_->drive.lane;
    const double fx=x_+ego_front*std::cos(yaw_),fy=y_+ego_front*std::sin(yaw_);
    const double from=lane?lane->progress:0;
    // How well a C1 lane follows the ego's path: the largest distance of two of its points (2 and 6 m
    // in, or its end) from the path ahead.
    const auto score=[&](int c,double s0) {
        if(!lane) return 0.0;
        const auto& L=graph_.lanes[size_t(c)];
        double best=INFINITY;
        for(int entry=-1;entry<int(L.entries.size());++entry) {
            double worst=0;
            for(const double d:{2.0,6.0}) {
                const auto p=graph_.at(c,std::min(L.length,s0+d),entry);
                worst=std::max(worst,lane->project(p.x,p.y,std::max(0.0,from-5),from+80).d);
            }
            best=std::min(best,worst);
        }
        return best;
    };
    const auto best_next=[&](int c,double& best_score) {
        int best=-1;best_score=1e9;
        // A lane the player's truck is stopped on (player_blocked) only when nothing else follows the path.
        for(const int n:graph_.lanes[size_t(c)].next) {
            const double sc=score(n,0)+(graph_.lanes[size_t(n)].player_blocked()?5:0);
            if(sc<best_score) {best_score=sc;best=n;}
        }
        return best;
    };
    bool found=false;
    int entry=-1;
    if(c1_lane_>=0) {
        for(int k=0;k<6;++k) {
            const auto& L=graph_.lanes[size_t(c1_lane_)];
            const auto h=graph_.project(c1_lane_,fx,fy,c1_s_-5,c1_s_+40);
            if(h.d<2.5 && h.s<L.length-.05) {c1_s_=h.s;entry=h.entry;found=true;break;}
            if(h.d<2.5 || h.s>=L.length-.05) {
                double sc;const int n=best_next(c1_lane_,sc);
                if(n<0 || sc>2.0) break;
                c1_back_.insert(c1_back_.begin(),c1_lane_);if(c1_back_.size()>8) c1_back_.pop_back();
                c1_lane_=n;c1_s_=0;continue;
            }
            break;
        }
    }
    if(!found) {
        // 교통 차량이 보는 현재 위치는 앞범퍼로 결정한다. 제어 중인 차로는 갈림길 예측에만 쓴다.
        // 이웃 차로로 넘어가는 동안에도 실제 차로 중심까지 3 m, 방향 차이 0.6 rad 한계는 유지한다.
        int best=-1;double best_s=0;
        for(const auto& h:graph_.near(fx,fy,3)) {
            if(h.d>=3 || std::abs(std::remainder(h.heading-yaw_,2*std::numbers::pi))>.6) continue;
            if(std::abs(graph_.at(h.lane,h.s,h.entry).z-z_)>cfg_.traffic_params.level_dz_m) continue;
            best=h.lane;best_s=h.s;entry=h.entry;
            break;  // near는 거리가 가까운 순서로 반환한다.
        }
        if(best>=0) {
            if(best!=c1_lane_) {c1_back_.clear();for(const int p:graph_.lanes[size_t(best)].prev) {c1_back_.push_back(p);break;}}
            c1_lane_=best;c1_s_=best_s;found=true;
        } else {
            // The front has run past the end of a strip exit lane (no next). The ego stays at that lane's
            // end for the AI traffic until the front is 30 m past it; otherwise the AI behind loses it and
            // drives into its trailer (a road that ends just past the strip, README "경로 띠와 병렬 배치").
            // left_strip still counts from here (c1_lane_ -1).
            const int last=c1_lane_>=0?c1_lane_:exit_lane_;
            exit_lane_=-1;
            if(last>=0 && graph_.lanes[size_t(last)].next.empty()) {
                const auto& L=graph_.lanes[size_t(last)];
                const auto end=graph_.at(last,L.length);
                if(std::hypot(fx-end.x,fy-end.y)<30) exit_lane_=last;
            }
            c1_lane_=-1;c1_plan_.clear();return;
        }
    }
    exit_lane_=-1;
    // z for the provider's placement.
    z_=graph_.at(c1_lane_,c1_s_,entry).z;
    // The plan ahead (150 m).
    c1_plan_={c1_lane_};
    double ahead=graph_.lanes[size_t(c1_lane_)].length-c1_s_;
    while(ahead<150 && c1_plan_.size()<64) {
        double sc;const int n=best_next(c1_plan_.back(),sc);
        if(n<0 || sc>2.5 || std::find(c1_plan_.begin(),c1_plan_.end(),n)!=c1_plan_.end()) break;
        c1_plan_.push_back(n);ahead+=graph_.lanes[size_t(n)].length;
    }
}

BodyBoxes CitySim::ego_boxes_at(double x,double y,double yaw,double hitch) const {
    const double c=std::cos(yaw),n=std::sin(yaw),ty=yaw-hitch;
    const double mid=(ego_front-ego_rear_overhang)/2;
    const double kx=x-hitch_m_*c,ky=y-hitch_m_*n,back=ego_trailer_length/2-ego_trailer_front;
    BodyBoxes result;
    result.parts[0]={x+mid*c,y+mid*n,yaw,ego_front+ego_rear_overhang,ego_width};
    if(cfg_.trailer) result.parts[result.count++]={kx-back*std::cos(ty),ky-back*std::sin(ty),ty,ego_trailer_length,ego_trailer_width};
    return result;
}

// The area the truck sweeps in the next 3 s, every 0.5 s: its drive axle steered at the C1 plan ahead
// (pure pursuit, the point 4 m + 0.6 s past the front bumper's place on it, the wheel within its 40.5 deg),
// the trailer by the plant's kinematics; off the plan its yaw rate held. Speed: the current one with its
// acceleration kept, within 0 and the larger of the current speed and 14 m/s.
void CitySim::predict_sweep(Mover& m) const {
    std::vector<std::array<double,2>> path;   // the plan's centre line from the front's place, every 1 m
    if(c1_lane_>=0 && !c1_plan_.empty()) {
        double base=-c1_s_;size_t idx=0;
        const double ahead=std::max(v_,0.0)*3+30;
        for(double d=0;d<=ahead;d+=1) {
            while(idx<c1_plan_.size() && base+graph_.lanes[size_t(c1_plan_[idx])].length<d) {base+=graph_.lanes[size_t(c1_plan_[idx])].length;++idx;}
            if(idx>=c1_plan_.size()) break;
            const auto p=graph_.at(c1_plan_[idx],d-base);path.push_back({p.x,p.y});
        }
    }
    double x=x_,y=y_,yaw=yaw_,hitch=hitch_,v=std::max(0.0,v_);
    const double vcap=std::max(v_,14.0),kmax=std::tan(.707)/3.26;
    constexpr double dt=.1;
    size_t near=0;
    for(int k=1;k<=30;++k) {
        double rate=yaw_rate_;
        if(path.size()>=2) {
            const double fx=x+ego_front*std::cos(yaw),fy=y+ego_front*std::sin(yaw);
            double bd=1e9;size_t best=near;
            for(size_t i=near;i<path.size() && i<near+40;++i) {const double d=std::hypot(path[i][0]-fx,path[i][1]-fy);if(d<bd) {bd=d;best=i;}}
            near=best;
            const size_t ti=std::min(path.size()-1,near+size_t(std::lround(4+.6*v)));
            const double dx=path[ti][0]-x,dy=path[ti][1]-y,ld=std::max(1.0,std::hypot(dx,dy));
            const double alpha=std::remainder(std::atan2(dy,dx)-yaw,2*std::numbers::pi);
            rate=v*std::clamp(2*std::sin(alpha)/ld,-kmax,kmax);
        }
        const double turn=rate*dt;
        x+=v*std::cos(yaw+turn/2)*dt;y+=v*std::sin(yaw+turn/2)*dt;
        if(cfg_.trailer) hitch+=(rate-(v*std::sin(hitch)-hitch_m_*rate*std::cos(hitch))/trailer_axle_m_)*dt;
        yaw+=turn;
        v=std::clamp(v+a_*dt,0.0,vcap);
        if(k%5==0) for(const auto& b:ego_boxes_at(x,y,yaw,hitch)) m.swept.push_back({b[0],b[1],b[2],b[3],b[4],k*dt});
    }
}

// The truck's boxes along the path it steers on ahead (Mover::path), whatever its speed: TrafficParams::ego_path_m
// of the drive axle's travel from where it is, a pair every 2 m: its boxes now, then the drive axle on the followed
// lane (as LCC steers it and L3's sweep places it) with the trailer's kinematics. Made anew every 0.1 s (the AI
// decides at 10 Hz); none with TrafficParams::stop_short off.
void CitySim::predict_path(Mover& m) const {
    const auto& tp=cfg_.traffic_params;
    if((!tp.stop_short && tp.ai_style!="yielding" && tp.ai_style!="mixed") || !(tp.ego_path_m>0)) return;
    if(path_cache_t_>=0 && t_>=path_cache_t_ && t_-path_cache_t_<.1-1e-9) {m.path=path_cache_;return;}
    path_cache_t_=t_;path_cache_.clear();
    for(const auto& b:ego_boxes_at(x_,y_,yaw_,hitch_)) path_cache_.push_back(b);
    // The path the truck steers on (the followed lane, which goes on where the strip's lanes end: a turn-off onto a
    // road the strip has only the incoming lane of; past its end straight on), the drive axle on it as LCC and L3's
    // sweep have it (LanePath::local: point, heading, curvature) every 0.25 m, the trailer's kinematics from the
    // hitch angle now; boxes every 2 m. Without a followed lane the C1 plan's lanes the same way.
    constexpr double ds=.25,every=2;
    const int per=int(std::lround(every/ds));
    double hitch=hitch_,prev_yaw=NAN;
    const auto put=[&](int k,double x,double y,double yaw) {
        const double kappa=std::isfinite(prev_yaw)?std::remainder(yaw-prev_yaw,2*std::numbers::pi)/ds:0;
        prev_yaw=yaw;
        if(cfg_.trailer) hitch+=(kappa-(std::sin(hitch)-hitch_m_*kappa*std::cos(hitch))/trailer_axle_m_)*ds;
        if(k>0 && k%per==0) for(const auto& b:ego_boxes_at(x,y,yaw,hitch)) path_cache_.push_back(b);
    };
    if(const auto* L=planner_ && planner_->drive.lane?&*planner_->drive.lane:nullptr;L && L->points.size()>=2) {
        for(int k=0;k*ds<=tp.ego_path_m+1e-9;++k) {
            const auto l=L->local(lane_s_+k*ds);
            put(k,l.x,l.y,l.heading);
        }
    } else if(c1_lane_>=0 && !c1_plan_.empty()) {
        double base=-c1_s_,x=NAN,y=NAN,yaw=NAN;size_t idx=0;
        for(int k=0;k*ds<=tp.ego_path_m+1e-9;++k) {
            const double d=k*ds-ego_front;   // c1_s_ is the front's
            while(idx<c1_plan_.size() && base+graph_.lanes[size_t(c1_plan_[idx])].length<d) {base+=graph_.lanes[size_t(c1_plan_[idx])].length;++idx;}
            if(idx<c1_plan_.size()) {const auto p=graph_.at(c1_plan_[idx],d-base);x=p.x;y=p.y;yaw=p.yaw;}
            else if(std::isfinite(yaw)) {x+=ds*std::cos(yaw);y+=ds*std::sin(yaw);}
            if(std::isfinite(x)) put(k,x,y,yaw);
        }
    }
    m.path=path_cache_;
    // ETS2_CITY_PATH_AT=<t>: the path's boxes printed once at that time (a debugging aid).
    static const double print_at=[] {
        double at=-1;
#ifdef _WIN32
        char* value=nullptr;size_t size=0;
        if(_dupenv_s(&value,&size,"ETS2_CITY_PATH_AT")==0 && value) {at=std::atof(value);free(value);}
#else
        if(const char* value=std::getenv("ETS2_CITY_PATH_AT")) at=std::atof(value);
#endif
        return at;
    }();
    if(print_at>=0 && t_>=print_at-.05 && t_<print_at+.05) {
        std::printf("path at %.2f:",t_);
        for(const auto& b:path_cache_) std::printf(" [%.2f,%.2f,%.3f,%.1f,%.2f]",b[0],b[1],b[2],b[3],b[4]);
        std::printf("\n");
    }
}

// The ego is a mover whatever lanes it is on: off the strip's lanes its boxes and their sweep still
// count (de-city's ego left the C1 lanes inside a prefab and the bus behind ran into its trailer).
std::vector<Mover> CitySim::ego_movers() const {
    std::vector<Mover> out;
    Mover m;m.id=0;m.ego=true;m.v=std::max(0.0,v_);m.a=a_;m.length=ego_length;m.width=cfg_.trailer?ego_trailer_width:ego_width;m.back=c1_back_;m.z=z_;
    if(c1_lane_>=0) {m.plan=c1_plan_;m.s=c1_s_;}
    else if(exit_lane_>=0) {m.plan={exit_lane_};m.s=graph_.lanes[size_t(exit_lane_)].length;}
    else m.back.clear();
    m.waiting=v_<.5;
    for(const auto& b:ego_boxes_at(x_,y_,yaw_,hitch_)) m.boxes.push_back(b);
    predict_sweep(m);
    predict_path(m);
    out.push_back(std::move(m));
    return out;
}

RecordedTraffic::Truck CitySim::recorded_truck() const {
    RecordedTraffic::Truck truck{{},v_,z_};
    for(const auto& p:ego_boxes_at(x_,y_,yaw_,hitch_)) truck.boxes.push_back({p[0],p[1],p[2],p[3],p[4]});
    return truck;
}

void CitySim::refresh_objects() {
    objects_.clear();
    const double radius=std::max(300.,cfg_.sample_radius_m+60);
    traffic_.objects(x_,y_,radius,objects_);
    for(const auto& o:recorded_.objects()) if(std::hypot(o.x-x_,o.y-y_)<=radius) objects_.push_back(o);
}

// The truck's boxes against the AI's, not across levels (drive2-exit: an AI on the motorway under the
// local road the truck was on), and the collision's record kept.
bool CitySim::collides() {
    const auto eb=ego_boxes_at(x_,y_,yaw_,hitch_);
    const auto touched=[&](const Box& o,double z) {
        if(std::hypot(o.x-x_,o.y-y_)>40 || std::abs(z-z_)>cfg_.traffic_params.level_dz_m) return -1;
        for(size_t k=0;k<eb.count;++k) if(overlap({eb.parts[k][0],eb.parts[k][1],eb.parts[k][2],eb.parts[k][3],eb.parts[k][4]},o)) return int(k);
        return -1;
    };
    const auto record=[&](int part,const Box& o,double z,uint64_t id,double speed) {
        metrics_.collision={{"t",round_to(t_,.01)},{"ai",id},{"ai_speed",round_to(speed,.01)},{"part",part==0?"tractor":"trailer"},
                            {"relative_heading_deg",round_to(std::remainder(o.yaw-eb.parts[size_t(part)][2],2*std::numbers::pi)*180/std::numbers::pi,.1)},
                            {"dz",round_to(z-z_,.01)},{"ego_lane",c1_lane_>=0?graph_.lanes[size_t(c1_lane_)].id:std::string()},
                            {"ego_speed",round_to(v_,.01)},{"hitch_deg",round_to(hitch_*180/std::numbers::pi,.1)}};
    };
    for(const auto& v:traffic_.vehicles) {
        const auto b=traffic_.box(v);
        const Box o{b.x,b.y,b.yaw,v.length,v.width};
        const int part=touched(o,b.z);
        if(part<0) continue;
        const auto& lane=graph_.lanes[size_t(v.plan[0])];
        record(part,o,b.z,v.id,v.v);
        metrics_.collision.update({{"ai_kind",v.kind},{"ai_lane",lane.id},{"ai_junction",lane.junction},{"ai_why",v.why},{"ai_waiting",v.waiting},{"ai_shift",round_to(v.shift,.01)}});
        return true;
    }
    for(const auto& r:recorded_.objects()) {
        const Box o{r.x,r.y,r.yaw,r.length,r.width};
        const int part=touched(o,r.z);
        if(part<0) continue;
        record(part,o,r.z,r.id,r.speed);
        metrics_.collision["ai_kind"]="recorded";
        return true;
    }
    return static_world_ && touches_static(eb);
}

double CitySim::base_z() const {return z_-std::tan(grade_)*ego_front;}

std::optional<std::array<int,2>> CitySim::static_contact(const BodyBoxes& boxes,double x,double y,double yaw,double z,double grade,bool moving) const {
    // 바퀴가 넘는 연석은 세지 않고, 근거리 격자가 장애물로 세는 높이부터 지붕까지 본다.
    const double low=perception::Params{}.min_height,high=4,slope=std::tan(grade);
    for(size_t k=0;k<boxes.count;++k) {
        const auto& p=boxes.parts[k];
        const double ground=z+slope*((p[0]-x)*std::cos(yaw)+(p[1]-y)*std::sin(yaw)-ego_front);
        if(const int i=static_world_->touches({p[0],p[1],p[2],p[3],p[4]},ground,slope,low,high,moving);i>=0) return std::array{int(k),i};
    }
    return std::nullopt;
}

bool CitySim::touches_static(const BodyBoxes& boxes) {
    if(const auto hit=static_contact(boxes,x_,y_,yaw_,z_,grade_,true)) {
        const auto& o=static_world_->objects()[size_t((*hit)[1])];
        metrics_.knocked.try_emplace(o.uid,o.name);
    }
    const auto hit=static_contact(boxes,x_,y_,yaw_,z_,grade_);
    if(!hit) return false;
    const auto& o=static_world_->objects()[size_t((*hit)[1])];
    metrics_.collision={{"t",round_to(t_,.01)},{"ai_kind","static"},{"source",o.source},{"uid",o.uid},{"name",o.name},
                        {"part",(*hit)[0]==0?"tractor":"trailer"},{"x",round_to(x_,.01)},{"y",round_to(y_,.01)},
                        {"ego_lane",c1_lane_>=0?graph_.lanes[size_t(c1_lane_)].id:std::string()},
                        {"ego_speed",round_to(v_,.01)},{"hitch_deg",round_to(hitch_*180/std::numbers::pi,.1)}};
    return true;
}

void CitySim::sense_near() {
    const auto t0=std::chrono::steady_clock::now();
    auto rig=control::rig_model_for_tag_axle(cfg_.tag_down);
    rig.front_m=ego_front;
    std::vector<std::array<double,2>> path;
    if(const auto& lane=planner_->drive.lane) {
        const double s0=lane->ego_projection(x_,y_,lane->progress,20,yaw_).s;
        for(double s=s0;s<=std::min(s0+120,lane->points.back().s);s+=1) {const auto q=lane->at(s);path.push_back({q.x,q.y});}
    } else for(double s=0;s<=120;s+=1) path.push_back({x_+s*std::cos(yaw_),y_+s*std::sin(yaw_)});
    // 녹화한 라이다 점에서 잰 닫힌 팔: 차단기 자리에서 0.35 m 뒤, 왼쪽 2.25 m부터 오른쪽 0.45 m까지, 높이 0.92~1.16 m.
    std::vector<NearSensor::Bar> arms;
    for(const auto& gate:gates_) {
        const auto& b=graph_.signals[gate.index];
        if(signals_.at(gate.index,t_).state!=Signals::BarrierOpen)
            arms.push_back({{b.x+.35*std::cos(b.yaw)-.9*std::sin(b.yaw),b.y+.35*std::sin(b.yaw)+.9*std::cos(b.yaw),b.yaw,.1,2.7},.92,1.16});
    }
    near_.update(t_,*static_world_,{x_,y_,base_z(),yaw_,grade_,cfg_.trailer?yaw_-hitch_:NAN,rig},objects_,arms,path);
    if(zone_) zone_->on_grid(near_.frame(),t_);
    near_travelled_=travelled_;
    metrics_.near_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
}

// An AI vehicle's plan as the game's intent would give it (world.hpp's AiIntent, core 0.69.0's rules):
// segment 0 is the road (the road lanes between two prefabs, joined) or the prefab part (a prefab's
// junction lanes in a row) the vehicle's front is on, from its start; then its plan in such segments,
// at most 8. A part's map uid is its prefab's, a road's the smallest of its lanes' items (both 0 without
// intent_uid); its map nodes are its first lane's entry and its last lane's exit node (the dump's
// map_index, -1 inside); its curves are its lanes' curve numbers. Slots: the dump's intersection records
// on its junction lanes in path order, at most 8, without the ones it has passed: on lanes behind it, and
// on its current lane those whose span (the radius before the record's point) its front has
// entered: the earliest the game may drop a slot (when it does is not measured), so the planner's exception
// near the zone is what keeps it safe. Progress along segment 0 unknown (NaN), as core 0.69.0.
planning::AiIntent CitySim::ai_intent(const Vehicle& v) const {
    planning::AiIntent a;a.id=v.id;
    const auto& lanes=graph_.lanes;
    if(v.plan.empty()) return a;
    const auto& now=lanes[size_t(v.plan[0])];
    const auto same=[&lanes](const Lane& l,int next) {
        const auto& n=lanes[size_t(next)];
        return l.junction?n.junction && n.item==l.item:!n.junction;
    };
    std::vector<int> chain;
    for(const int b:v.back) {if(!same(now,b)) break;chain.insert(chain.begin(),b);}
    const size_t current=chain.size();
    chain.insert(chain.end(),v.plan.begin(),v.plan.end());
    for(size_t i=0;i<chain.size() && a.segments.size()<planning::AiIntent::max_segments;) {
        const auto& first=lanes[size_t(chain[i])];
        size_t j=i;
        while(j+1<chain.size() && same(first,chain[j+1])) ++j;
        planning::AiIntent::Segment s;
        s.kind=first.junction?planning::AiIntent::prefab_part:planning::AiIntent::road_lane;
        s.length=0;
        uint64_t uid=first.item;
        for(size_t k=i;k<=j;++k) {s.length+=lanes[size_t(chain[k])].length;uid=std::min(uid,lanes[size_t(chain[k])].item);}
        if(first.junction) {
            const auto& last=lanes[size_t(chain[j])];
            s.item_uid=first.item;s.node_in=first.node_in;s.node_out=last.node_out;s.curve_first=first.rank;s.curve_last=last.rank;
            for(size_t k=i;k<=j;++k) {
                if(k<current) continue;                                   // lanes passed
                const auto& lane=lanes[size_t(chain[k])];
                for(const auto& r:lane.records) {
                    if(k==current && r.s-r.radius<=v.s) continue;          // its front is in the slot's span
                    if(a.slots.size()<planning::AiIntent::max_slots) a.slots.push_back({int(a.segments.size()),lane.rank});
                }
            }
        } else s.item_uid=uid;
        if(!cfg_.intent_uid) s.item_uid=0;
        a.segments.push_back(s);
        i=j+1;
    }
    return a;
}

// One planner tick (planner_node.cpp's timer body without ROS).
void CitySim::plan_tick() {
    auto& P=*planner_;auto& c=P.c;auto& w=c.w;
    const auto t0=std::chrono::steady_clock::now();
    auto& input=P.obs;
    auto& ego=input.ego;
    input.t=t_;input.stamp_ns=std::llround(t_*1e9);
    input.policy_drives=has_policy() && cfg_.direct_control && !stack_turn_;
    observe_ego();
    if(static_world_ && cfg_.near_grid) {
        if(near_.age_s(t_)>NearSensor::period_s-control_dt/2) sense_near();
        input.near_map=&near_.map();input.near_age_s=near_.age_s(t_);
        input.blocked_m=near_.blocked_m()-(travelled_-near_travelled_);
    }
    input.objects=objects_;
    input.parked.clear();
    for(const auto& o:objects_) if(o.parked) input.parked.push_back(o.id);
    // The AI's intent, as the core publishes it: the nearest intent_vehicles vehicles.
    input.intents.clear();input.intents_known=false;
    if(c.yield_settings.intent!=planning::YieldSettings::Intent::Off) {
        std::vector<std::pair<double,size_t>> order;
        for(size_t i=0;i<traffic_.vehicles.size();++i) {
            const auto b=traffic_.box(traffic_.vehicles[i]);
            order.push_back({std::hypot(b.x-x_,b.y-y_),i});
        }
        const size_t n=std::min(order.size(),cfg_.intent_vehicles);
        std::partial_sort(order.begin(),order.begin()+ptrdiff_t(n),order.end());
        for(size_t k=0;k<n;++k) input.intents.push_back(ai_intent(traffic_.vehicles[order[k].second]));
        input.intents_known=true;
    }
    auto& local=input.local_lanes;
    auto& in_use=local.in_use;
    in_use.reset();
    if(P.drive.lane) in_use=planning::LaneInUse{P.drive.lane->path_id,P.drive.lane_side,drive_?P.out.goal.offset:P.drive.lane->offset(x_,y_,lane_s_)};
    if(P.core.lanes_due(t_,in_use)) {
        if(live_) local.files=live_->lanes();
        else {
            const auto path=lanes_->path_file();
            std::string stamp;
            for(const auto& f:{path,side_file(path,"left"),side_file(path,"right")}) {
                std::error_code e;
                const auto size=std::filesystem::file_size(f,e);
                const auto time=std::filesystem::last_write_time(f,e);
                stamp+=std::to_string(e?0:size)+":"+std::to_string(e?0:time.time_since_epoch().count())+";";
            }
            if(stamp!=P.lane_stamp) {
                P.lane_stamp=stamp;
                local.files=std::make_shared<planning::LaneFiles>(planning::read_lane_files(path));
                ++metrics_.planner_lane_loads;
            }
        }
        if(cfg_.direct_control) {
            local.extra.clear();
            const auto& lane=planning::lane_file(*local.files,planning::lane_in_use_file(*local.files,in_use,ego.x,ego.y)).lane;
            if(live_) {
                if(const auto map=live_->scene();map.json)
                    local.extra=planning::scene::scene_file_lanes(*map.json,lane?lane->width:3.5);
            } else local.extra=planning::scene::scene_file_lanes(planning::read_map_json(side_file(lanes_->path_file(),"scene")),lane?lane->width:3.5);
        }
    }
    // The game's limit now: the last speed_limit event the front bumper passed on drive_speed's lane,
    // else the file's limit at its first point.
    double limit=P.drive.start_limit;
    if(P.drive.lane) {
        const double front_s=drive_?P.drive.junction_turns.provider_s(*P.drive.lane,P.drive.lane->progress+ego_front):P.drive.lane->start_s+P.drive.lane->progress+ego_front;
        // A recording may start past the sign, on a strip with only the
        // default road class. Keep the actual SDK limit until a new sign.
        if(P.initial_limit && (P.limit_path!=P.drive.lane->path_id || !std::isfinite(P.limit_origin))) {
            P.limit_path=P.drive.lane->path_id;P.limit_origin=front_s;
        }
        for(const auto& e:P.drive.limits) if(e.s<=front_s) {
            limit=e.limit_mps;
            if(P.initial_limit && e.s>P.limit_origin) P.initial_limit.reset();
        }
    }
    ego.speed_limit=recorded_.speed_limit_mps().value_or(P.initial_limit.value_or(std::isfinite(limit)?limit:NAN));
    if(!frame_ && P.initial_limit && input.pilot_rule) {
        const auto& p=input.speed_settings;
        ego.set_speed=autopilot::target_speed(*P.initial_limit,NAN,
            {p.speed_offset_percent,p.speed_offset_kmh,p.max_speed_kmh,p.no_limit_speed_kmh}).mps;
    }
    input.semaphores=signals_.entries(t_,x_,y_,700);
    input.request_scene=cfg_.direct_control && scene_due();
    input.junction_wait={};
    if(P.drive.lane && !P.out.junction.creep) input.junction_wait={P.drive.lane->path_id,P.out.junction.wait_line_s};
    auto plan=plan_drive(P.core,input,P.drive,P.wanted);
    P.scene=std::move(plan.scene);
    if(cfg_.junction_c9) {
        const auto& y=c.yield_stop;
        if(y.junction) {
            ++metrics_.c9_junction_ticks;
            metrics_.c9_slow_ticks+=y.plan==prediction::Plan::Slow;metrics_.c9_creep_ticks+=y.plan==prediction::Plan::Creep;
            metrics_.c9_defend_ticks+=y.change=="defend";metrics_.c9_approach_ticks+=y.approach;
            metrics_.c9_deadlock_ticks+=y.change=="deadlock";
            if(y.change=="deadlock" && P.last_c9_change!="deadlock") ++metrics_.c9_deadlocks;
        }
        P.last_c9_change=y.junction?y.change:std::string();
    }
    // The AI's planned junction curves for the intent predictor (the nearest intent_vehicles, as the core).
    if(cfg_.turn_predictor=="intent") {
        std::vector<std::pair<double,size_t>> order;
        for(size_t i=0;i<traffic_.vehicles.size();++i) {const auto b=traffic_.box(traffic_.vehicles[i]);order.push_back({std::hypot(b.x-x_,b.y-y_),i});}
        const size_t n=std::min(order.size(),cfg_.intent_vehicles);
        std::partial_sort(order.begin(),order.begin()+ptrdiff_t(n),order.end());
        std::vector<planning::AiIntent> plans;
        for(size_t k=0;k<n;++k) plans.push_back(ai_intent(traffic_.vehicles[order[k].second]));
        P.planned=std::make_shared<const prediction::PlannedPaths>(prediction::planned_paths(plans));
    }
    if(c.yield_settings.intent!=planning::YieldSettings::Intent::Off && (c.yield_stop.junction || c.yield_other.junction)) {
        ++metrics_.intent_junction_ticks;
        if(c.yield_stop.stop!=c.yield_other.stop) ++metrics_.intent_differs_ticks;
    }
    check_intents();
    if(!drive_) P.lever=(plan.lever.command>0)-(plan.lever.command<0);
    ++metrics_.planner_ticks;
    // Red lights the front bumper crossed since the last tick.
    if(w.lane) {
        const double front=w.path_s+ego_front;
        if(std::isfinite(last_front_s_) && last_front_path_==w.lane->path_id)
            for(const auto& l:w.lights)
                if(l.known && l.state==2 && last_front_s_<l.s && front>=l.s) {
                    ++metrics_.red_violations;
                    if(log_) log_->decisions<<nlohmann::json{{"t",round_to(t_,.01)},{"event","red light crossed"},{"prefab",uid_hex(l.prefab_uid)},{"semaphore",l.number}}.dump()<<"\n";
                }
        last_front_s_=front;last_front_path_=w.lane->path_id;
    }
    if(log_ && c.decision!=P.last_decision) {
        const auto stop=c.stop_in_force();
        log_->decisions<<nlohmann::json{{"t",round_to(t_,.01)},{"decision",c.decision},{"stop",stop_name(stop.reason)},
                                        {"stop_distance_m",std::isfinite(stop.distance_m)?round_to(stop.distance_m,.1):-1.0},{"speed_kmh",round_to(v_*3.6,.1)}}.dump()<<"\n";
    }
    P.last_decision=c.decision;
    // The planner's debug record (planner_debug.hpp) on ticks with a junction watched, a lead below
    // acc_leads::lead_moving_mps or a lane change under way (planner_debug option).
    const bool debug_tick=c.yield_stop.junction || c.yield_other.junction || (w.lead && w.lead_speed<acc_leads::lead_moving_mps)
                          || c.fsm.state()!=planning::LaneChangeFsm::Idle;
    if(log_ && log_->planner_debug.is_open() && debug_tick) {
        auto record=planning::debug::planner_debug(c);
        record["sim_t"]=round_to(t_,.01);
        log_->planner_debug<<record.dump()<<"\n";
    }
    metrics_.planner_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
}

// 50 Hz. 관측 조립과 측정, 액추에이터 뒤의 차량 운동만 시뮬레이터에 둔다.
// Development booths use an independent world-space line, even when the
// controller retains a different path through the same prefab.
void CitySim::update_tolls(bool pressed,bool emergency) {
    const auto& decision=planner_->c.barrier_stop;
    auto& m=metrics_.toll;
    const auto bodies=ego_boxes_at(x_,y_,yaw_,hitch_);
    bool near=false;
    for(auto& gate:gates_) {
        const int k=gate.index;
        const auto& b=graph_.signals[k];
        const double c=std::cos(b.yaw),s=std::sin(b.yaw);
        const auto along=[&](double x,double y){return (x-b.x)*c+(y-b.y)*s;};
        const auto side=[&](double x,double y){return (y-b.y)*c-(x-b.x)*s;};
        const double fx=x_+ego_front*std::cos(yaw_),fy=y_+ego_front*std::sin(yaw_);
        const double front=along(fx,fy),offset=side(fx,fy);
        const bool aligned=std::cos(yaw_-b.yaw)>.7;
        const bool here=aligned && std::abs(offset)<=b.half_width;
        const bool manual=b.type=="BarrierManualTimed";
        const bool open=signals_.at(k,t_).state==Signals::BarrierOpen;
        if(aligned && front>=-40 && front<=ego_length && std::abs(offset)<10) near=true;
        // First stopped AI on the same approach owns this cycle. A queued
        // ego cannot consume its payment or keep the gate open for itself.
        double car=-INFINITY,rear=INFINITY;
        uint64_t first=0;
        for(const auto& v:traffic_.vehicles) {
            // Two approaches can share a curve id. Use the same body as
            // collision detection, including its entry path and lateral shift.
            const auto p=traffic_.box(v);
            const double heading=p.yaw-b.yaw,forward=std::cos(heading);
            const double centre=along(p.x,p.y),half=v.length*.5;
            if(v.id==gate.owner) rear=centre-half*forward;
            if(forward<.7 || std::abs(side(p.x,p.y)+half*std::sin(heading))>b.half_width) continue;
            const double d=centre+half*forward;
            if(d>=-10 && d<=0 && d>car && v.v<.3 && !v.standing) {first=v.id;car=d;}
        }
        if(open) {
            if(!gate.owner) rear=front-ego_length;
            if(rear>1) {
                signals_.force(k,Signals::BarrierClosed);
                gate.owner=0;gate.open_at=INFINITY;++m.reclosures;
            }
        } else if(std::isfinite(gate.open_at)) {
            if(t_>=gate.open_at) {
                signals_.force(k,Signals::BarrierOpen);
                if(gate.owner) ++m.ai_openings;
                else {++m.openings;m.open_s=t_;}
            }
        } else if(first && (!here || car>front)) {
            gate.owner=first;gate.open_at=t_+(manual?cfg_.manual_toll_delay_s:1.);
        } else if(here && front<=0 && b.usable && v_<.3 && decision.barrier && decision.stop &&
                  decision.usable && decision.state==Signals::BarrierClosed &&
                  decision.prefab_uid==b.prefab && decision.number==b.number &&
                  decision.distance_m<=planner_->c.toll_settings.within_m && (!manual || pressed)) {
            gate.open_at=t_+(manual?cfg_.manual_toll_delay_s:1.);
            m.request_s=t_;
        }
        if(here && front>=-ego_front && front<0 && !b.usable) m.wrong_booth=true;
        if(here && front>=0 && gate.previous<0) {
            m.number=int(b.number);m.manual=manual;m.passed_s=t_;
            m.wrong_booth|=!b.usable;
            m.unpaid_pass|=manual && (gate.owner!=0 || !std::isfinite(gate.open_at));
            m.booth_contact|=!open;
        }
        gate.previous=front;
        if(!aligned || std::abs(front)>ego_length+5) continue;
        // Approximate each island edge by a post at the mapped lane edge.
        for(const auto& p:bodies) {
            const Box rig{p[0],p[1],p[2],p[3],p[4]};
            for(double edge:{-b.half_width,b.half_width})
                if(overlap(rig,{b.x-s*edge,b.y+c*edge,b.yaw,.4,.4})) m.booth_contact=true;
        }
    }
    if(!near || v_>.3) m.still_s=0;
    else if((m.still_s+=control_dt)>=30) m.toll_deadlock=true;
    if(emergency && m.passed_s>=0 && t_-m.passed_s<=30) {
        ++m.post_emergency;
        const auto& lead=planner_->out.lead;
        if(!planner_->c.stop_in_force().reason && (!lead.valid || lead.gap_m>25)) ++m.post_unconstrained;
    }
}

void CitySim::control() {
    auto& P=*planner_;
    for(auto it=P.gear_due.begin();it!=P.gear_due.end();) {
        if(it->first>t_) {++it;continue;}
        P.gear=it->second<0?-1:std::min(1,P.gear+1);
        it=P.gear_due.erase(it);
    }
    control::DriveInput input(P.answers,objects_);
    input.now=control::DriveInput::Clock::time_point(std::chrono::nanoseconds(std::llround(t_*1e9)));
    input.signal_t=input.t=t_;input.dt=control_dt;
    input.direct=cfg_.direct_control && has_policy() && !stack_turn_;
    input.pilot_mode=cfg_.direct_control;
    input.settings=P.obs.speed_settings;
    input.map=P.map;input.planned=P.planned.get();
    input.cap_on=cfg_.junction_cap;input.paths_on=cfg_.junction_paths;input.conflicts_on=cfg_.turn_conflicts;
    input.turn_predictor=cfg_.turn_predictor;input.preview_on=cfg_.limit_preview;
    input.make_room_on=drive_ && cfg_.make_room;
    input.virtual_lead_range_m=cfg_.virtual_lead_range_m;
    input.speed_limit=P.c.w.speed_limit_mps;
    input.trailer=cfg_.trailer;input.rig=control::rig_model_for_tag_axle(cfg_.tag_down);input.hitch=hitch_;
    input.axles={front_axle,front_axle-control_wheelbase};
    // TruckPlant의 원점은 유효 뒤축, ROS 관측은 구동축이다.
    input.ego_x=x_-input.axles.rear_x*std::cos(yaw_);input.ego_y=y_-input.axles.rear_x*std::sin(yaw_);
    input.ego_z=z_;input.ego_yaw=yaw_;input.speed=v_;input.acceleration=P.gear<0?a_:powertrain_.acceleration.value();
    input.steering_applied=plant_.applied;
    input.mass_prior_kg=powertrain_.mass;input.engine_rpm=powertrain_.rpm;
    input.gear_known=input.actuation_valid=true;input.gear=powertrain_.gear;input.displayed_gear=P.gear;
    input.throttle_applied=powertrain_.applied.throttle;input.brake_applied=powertrain_.applied.brake;
    input.retarder_applied=powertrain_.applied.retarder;input.parking_brake=false;
    if(drive_) {input.lever=P.game_lever;input.wanted_signal=P.wanted;}
    else {P.drive.lane->progress=lane_s_;P.drive.lane->tracked=true;}

    const auto last_mode=P.out.acc.mode;
    control::DriveTiming timing;
    input.timing=&timing;
    PlantCommand applied;
    const auto presses=activate_presses();
    if(cfg_.closed_tolls) input.activate_requests=P.c.toll.presses;
    const auto previous_gate=P.out.why;
    const bool wide=!P.out.junction.wide.empty();
    input.zone_t=t_;
    if(zone_) input.zone=[this](const control::RigModel& rig,const planning::ZoneRunnerInput& in) {
        zone_->set_model(rig);
        auto out=zone_->step(in);
        zone_->wait_for_pending();               // 같은 시드가 같은 결과를 내도록 작업은 다음 주기 전에 끝난다.
        return out;
    };
    P.out=drive_tick(P.drive,input,applied);
    if(P.out.zone_ended) zone_->detour_ended(*P.out.zone_ended);
    if(log_ && zone_) {
        std::istringstream lines(P.out.log);
        for(std::string line;std::getline(lines,line);) if(line.starts_with("Zone detour"))
            log_->decisions<<nlohmann::json{{"t",round_to(t_,.01)},{"event","zone detour"},{"log",line}}.dump()<<"\n";
    }
    // Count entries, not the duration at 50 Hz. Use the same diagnostic as
    // drive.log for file swaps, including the case where the old path is kept.
    if(P.out.log.find("Lane file belongs to another path")!=std::string::npos) ++P.events["lane_file_other_path"];
    if(cfg_.direct_control && P.out.why!=previous_gate) ++P.events[neural::why_name(P.out.why)];
    if(!wide && !P.out.junction.wide.empty()) ++P.events["wide_turn"];
    const bool mismatch=P.drive.lane && !P.drive.lane->route_needs.empty();
    if(!P.mismatch && mismatch) ++P.events["route_lane_mismatch"];
    P.mismatch=mismatch;
    const bool barrier=P.c.stop_in_force().reason==stop_reason::barrier;
    if(!P.barrier_stop && barrier) ++P.events["barrier"];
    P.barrier_stop=barrier;
    if(cfg_.closed_tolls) update_tolls(activate_presses()>presses,
        P.out.acc.mode==AccMpc::Emergency && last_mode!=AccMpc::Emergency);
    metrics_.lateral.lateral_ms+=timing.lateral_ms;metrics_.lateral.mpc_ms+=timing.lcc_ms;
    metrics_.lateral.junction_ms+=timing.junction_ms;metrics_.acc_ms+=timing.acc_ms;
    if(!P.out.release.empty()) {
        if(P.out.release=="acc_fault") throw std::runtime_error(P.out.detail);
        done_=true;metrics_.end_reason=P.out.release=="destination_arrived"?"arrived":P.out.release;
        return;
    }
    const auto& out=P.out.acc;
    if(out.mode==AccMpc::Emergency && last_mode!=AccMpc::Emergency) ++metrics_.acc_emergencies;
    metrics_.max_acc_request=std::max(metrics_.max_acc_request,out.a_des_mps2);
    const auto& release=P.out.hold_release;
    if(release.released) {
        ++metrics_.stack_resumes;
        if(log_) log_->decisions<<nlohmann::json{{"t",round_to(t_,.01)},{"event","acc resume"},{"why",release.why},{"gap_stop_m",round_to(release.gap_stop,.1)}}.dump()<<"\n";
    }
    if(P.out.resume && P.out.dropped_far && last_mode==AccMpc::Hold && !P.out.lead.valid && t_>=launch_block_until_) {
        ++metrics_.launch_blocks;launch_block_until_=t_+1;
    }
    if(drive_) {
        auto& q=metrics_.quality;
        const auto& w=P.c.w;
        const bool corner=std::any_of(w.junctions.begin(),w.junctions.end(),[&](const auto& j) {
            return std::abs(j.turn_deg)>=15 && w.path_s+ego_front>=j.s && w.path_s-ego_length<=j.s_end;
        });
        // A distant destination is present even on a free motorway. Exclude
        // stops inside the reaction + braking envelope, at least 25 metres.
        const auto stop=P.c.stop_in_force();
        const double reach=std::max(25.,v_+v_*v_/(2*input.settings.stopping_deceleration_mps2));
        const bool clear=(!stop.reason || stop.distance_m>reach) &&
                         (!P.out.lead.valid || P.out.lead.gap_m>25);
        q.sample(control_dt,v_,P.out.cruise_target,clear,corner);
        q.launch(t_,v_,powertrain_.applied.throttle);
        const auto& change=P.out.change;
        const auto& lc=P.drive.lane_change;
        const int request=change.start?lc.changing:lc.request;
        if(q.pending && q.pending!=request) {
            const auto& why=change.withdrawn_waiting;
            ++q.withdrawn[request?"direction_changed":why.empty()?"cancelled":why];
            // The wait reason describes why the change had not started.
            // Separately record what replaced the request at the planner.
            const char* cause=std::abs(P.wanted)==2?"junction":
                P.wanted==-q.pending?"opposite":
                barrier_plaza(w,P.c.zone_settings)?"plaza":
                P.c.planner_lever==0?"policy_keep":
                !P.c.planner_lever?"tree_or_unavailable":"lever";
            const char* phase=!cfg_.closed_tolls?"road":metrics_.toll.passed_s<0?"approach":"departure";
            ++P.events[std::string("withdraw_")+phase+"_"+cause];
        }
        if(request && q.pending!=request) ++q.requests;
        q.pending=change.start?0:request;
        if(log_ && change.wait_changed)
            log_->decisions<<nlohmann::json{{"t",round_to(t_,.01)},{"event","lane change waits"},{"side",P.drive.lane_change.request},{"why",P.drive.lane_change.waiting}}.dump()<<"\n";
        if(log_ && change.withdrawn) log_->decisions<<nlohmann::json{{"t",round_to(t_,.01)},{"event","lane change request withdrawn"},{"why",change.withdrawn_waiting}}.dump()<<"\n";
        if(change.start) {
            P.change_start_t=t_;
            ++metrics_.lateral.changes_started;
            if(log_) {
                nlohmann::json e{{"t",round_to(t_,.01)},{"event","lane change start"},{"side",P.drive.lane_change.changing},{"length_m",round_to(P.out.change_length,.1)},
                                 {"offset_m",round_to(P.out.change_offset,.01)},{"speed_kmh",round_to(v_*3.6,.1)},{"junction_signal",P.c.junction_side}};
                // The planner's junction the truck (path_s to its front bumper) is in, if any.
                const auto& pw=P.c.w;
                for(const auto& j:pw.junctions)
                    if(pw.lane && j.s<pw.path_s+ego_front && pw.path_s<j.s_end) {e["junction"]=uid_hex(j.prefab_uid);e["junction_turn_deg"]=round_to(j.turn_deg,1);break;}
                log_->decisions<<e.dump()<<"\n";
            }
        }
        if(P.out.lane_found) ++metrics_.lateral.lane_finds;
        if(P.out.takeover) ++metrics_.lateral.lane_takeovers;
        if(P.out.kept) ++(P.drive.lane_change.changing?metrics_.lateral.changes_kept:metrics_.lateral.lanes_kept);
        if(log_ && (P.out.kept || P.out.refound))
            log_->decisions<<nlohmann::json{{"t",round_to(t_,.01)},{"event",P.out.kept?"lane kept":"lane re-found"},
                {"path_id",P.drive.lane->path_id},{"changing",P.drive.lane_change.changing}}.dump()<<"\n";
        if(P.drive.lane) {
            if(log_) for(const auto& line:P.out.junction.log) log_->decisions<<nlohmann::json{{"t",round_to(t_,.01)},{"event","junction turn"},{"log",line}}.dump()<<"\n";
            // C9's own time: the deciding span's record (cost_ms) each time it is made anew.
            if(cfg_.turn_conflicts && P.out.junction.prediction.is_object()) {
                auto seen=P.out.junction.prediction.dump();
                if(seen!=P.prediction_seen) {
                    const double cost=P.out.junction.prediction.value("cost_ms",0.0);
                    metrics_.prediction_ms+=cost;metrics_.prediction_call_ms.push_back(float(cost));
                    P.prediction_seen=std::move(seen);
                }
            }
            // Every span's C9 time per update (Frame::cost_ms) and the deciding span inside someone else's space.
            if(cfg_.turn_conflicts) {
                const double cost=P.out.junction.cost_ms;
                if(std::isfinite(cost)) {
                    metrics_.span_cost_known=true;
                    if(cost>0) {metrics_.span_cost_ms+=cost;metrics_.span_cost_call_ms.push_back(float(cost));}
                }
                if(P.out.junction.inside) ++metrics_.inside_frames;
            }
        }
        if(const auto ended=P.out.change_ended;ended.side) {
            ++(ended.interrupted?metrics_.lateral.changes_interrupted:metrics_.lateral.changes_done);
            if(log_) log_->decisions<<nlohmann::json{{"t",round_to(t_,.01)},{"event",ended.interrupted?"lane change interrupted":"lane change done"},{"side",ended.side}}.dump()<<"\n";
        }
        if(log_ && P.out.lcc!=P.out.previous_lcc)
            log_->decisions<<nlohmann::json{{"t",round_to(t_,.01)},{"event","lcc"},{"state",P.out.lcc==Lcc::Active?"steering":P.out.lcc==Lcc::Search?"searching":"off"},
                                             {"offset_m",round_to(P.out.goal.offset,.01)},{"heading_error",round_to(P.out.goal.heading_error,.001)}}.dump()<<"\n";
        if(P.out.steering && P.drive.lane) ++metrics_.lateral.mpc_status[std::clamp(P.out.debug.mpc_status,0,4)];
        if(cfg_.direct_control) {
            ++P.gates[P.out.why];
            if(P.out.why==neural::Why::Drives) ++P.age_ms[int(std::lround(1000*P.out.age_s))];
        }
        if(P.drive.lane) lane_s_=P.drive.lane->progress;
        // Nobody steering while moving: the episode ends (lane_departure).
        if(!P.out.steering && P.out.why!=neural::Why::Drives && v_>1) {if(lcc_off_since_<0) lcc_off_since_=t_;} else lcc_off_since_=-1;
        if(P.out.lcc==Lcc::Search && v_>1) metrics_.lateral.lcc_search_s+=control_dt;
        if(!done_ && lcc_off_since_>=0 && t_-lcc_off_since_>cfg_.lane_departure_s) {
            done_=true;metrics_.end_reason="lane_departure";
            if(log_) log_->decisions<<nlohmann::json{{"t",round_to(t_,.01)},{"event","lane departure"},{"offset_m",round_to(P.out.goal.offset,.01)},
                                                     {"merge_offset_m",round_to(P.out.reference.offset,.01)},{"lane_width_m",P.drive.lane?P.drive.lane->width:0.0}}.dump()<<"\n";
        }
        if(done_) return;
        if(P.out.room_call==control::MakeRoomCall::Stuck) ++metrics_.make_room_stuck;
        if(P.out.reverse_failed) ++metrics_.make_room_failed;
        else if(P.out.room_call==control::MakeRoomCall::Reverse) {++metrics_.make_room_reverses;metrics_.make_room_m+=P.out.reverse_m;}
        if(P.out.reversing) {reverse_step();return;}
    }
    auto* lane=P.drive.lane.get();
    powertrain_.advance(v_,a_,applied.pedals,grade_,control_dt);
    metrics_.min_accel_mps2=std::min(metrics_.min_accel_mps2,a_);
    const double ds=v_*control_dt;
    travelled_+=ds;metrics_.distance_m+=ds;
    if(drive_) {
        // The measured plant: the steering input into the applied steering, the truck and trailer.
        plant_step(applied.steering);
        x_=plant_.x;y_=plant_.y;yaw_=plant_.yaw;hitch_=plant_.hitch;yaw_rate_=plant_.yaw_rate;
        // The planner's lever command as lever presses (TurnSignalControl after the frame's control, as
        // drive_speed's command); the game toggles that side's lamp (a press on the side that is on turns it off).
        if(P.out.command.left_signal_presses!=P.presses_left) {P.presses_left=P.out.command.left_signal_presses;P.game_lever=P.game_lever==-1?0:-1;}
        if(P.out.command.right_signal_presses!=P.presses_right) {P.presses_right=P.out.command.right_signal_presses;P.game_lever=P.game_lever==1?0:1;}
        P.lever=P.game_lever;
    } else {
        // Kinematic: the drive axle on the smoothed lane; the trailer's hitch angle.
        lane_s_+=ds;
        const auto l=lane->local(lane_s_);
        const double yaw_rate=std::remainder(l.heading-yaw_,2*std::numbers::pi)/control_dt;
        if(cfg_.trailer) hitch_+=(yaw_rate-(v_*std::sin(hitch_)-hitch_m_*yaw_rate*std::cos(hitch_))/trailer_axle_m_)*control_dt;
        x_=l.x;y_=l.y;yaw_=yaw_+yaw_rate*control_dt;yaw_rate_=yaw_rate;
        lane->progress=lane_s_;
    }
    lateral_measures();
    metrics_.max_speed_mps=std::max(metrics_.max_speed_mps,v_);
    // The lane end held: the drive ends (drive_speed releases control there).
    if(out.mode==AccMpc::Hold && P.out.lead.valid && P.out.lead.id==lane_end_lead_id && lane && lane->remaining()<10) {
        done_=true;metrics_.end_reason="lane_end";
    }
}

void CitySim::measure_stops() {
    auto& c=planner_->c;
    if(moving_since_<0 && v_>1.5) moving_since_=t_;
    if(!stopped_ && v_<.3 && moving_since_>=0) {
        stopped_=true;
        stop_now_={};stop_now_.t=t_;stop_now_.x=x_;stop_now_.y=y_;
        const auto stop=c.stop_in_force();
        const auto& lead=planner_->out.lead;
        const bool real_lead=lead.valid && lead.id!=stop_point_lead_id && lead.id!=lane_end_lead_id && lead.gap_m<15;
        // At a turn conflict's wait (Wait, Blocked) or a creep's end (turn_conflicts).
        double turn_ahead=NAN;std::string turn_detail;
        if(const auto& J=planner_->out.junction;cfg_.turn_conflicts && planner_->drive.lane && std::isfinite(J.wait_line_s) && (J.plan=="wait" || J.plan=="blocked" || J.plan=="creep")) {
            turn_ahead=planner_->drive.junction_turns.lane_s(*planner_->drive.lane,J.wait_line_s)-lane_s_-ego_front;
            turn_detail="turn "+J.turn+": "+J.plan+" for "+std::to_string(J.deciding)+" ("+J.phase+")";
        }
        if(std::isfinite(turn_ahead) && turn_ahead<12 && !real_lead) {
            stop_now_.cause="turn conflict";stop_now_.distance_m=turn_ahead;stop_now_.detail=turn_detail;
        } else if(stop.reason && std::isfinite(stop.distance_m) && stop.distance_m<12 && !real_lead) {
            stop_now_.cause=stop_name(stop.reason);stop_now_.distance_m=stop.distance_m;
            stop_now_.detail=c.decision;
        } else if(real_lead) {
            stop_now_.cause="vehicle ahead";stop_now_.distance_m=lead.gap_m;
            std::string why;
            for(const auto& v:traffic_.vehicles) if(v.id==lead.id) why=v.why;
            stop_now_.detail="lead "+std::to_string(lead.id)+(why.empty()?"":" ("+why+")")+(stop.reason?std::string("; planner stop: ")+stop_name(stop.reason):"");
        } else if(planner_->drive.lane && planner_->drive.lane->points.back().s-lane_s_<12) stop_now_.cause="lane end";
        else {stop_now_.cause="other";stop_now_.detail=c.decision;}
    }
    if(stopped_ && v_>1.0) {
        stopped_=false;stop_now_.duration=t_-stop_now_.t;metrics_.stops.push_back(stop_now_);
        if(log_) log_->decisions<<nlohmann::json{{"t",round_to(t_,.01)},{"event","stop ended"},{"cause",stop_now_.cause},{"duration_s",round_to(stop_now_.duration,.1)}}.dump()<<"\n";
    }
}

bool CitySim::step() {
    if(done_) return false;
    auto& P=*planner_;
    // The accumulated seconds drift across the modulo boundary on long drives.
    if(frame_>0 && frame_%provider_every==0) provider_update();
    const auto c0=std::chrono::steady_clock::now();
    const auto slope=road_grade_.update(x_,y_,z_);
    grade_=std::isfinite(slope)?slope:0;
    control();
    const auto c1=std::chrono::steady_clock::now();
    match_c1();
    const auto t0=std::chrono::steady_clock::now();
    metrics_.control_ms+=std::chrono::duration<double,std::milli>(c1-c0).count();
    metrics_.match_ms+=std::chrono::duration<double,std::milli>(t0-c1).count();
    inject_due();
    traffic_.step(control_dt,t_,ego_movers());
    recorded_.step(t_,control_dt,recorded_truck());
    refresh_objects();
    metrics_.traffic_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
    // The AI held by the ego, the deadlocks and the turns' measures (read only: the episode is the same).
    watch_ai_for_ego();
    if(int(std::lround(t_*100))%10==0) watch_turns();
    t_+=control_dt;++frame_;++metrics_.control_steps;metrics_.sim_s=t_;
    if(collides()) {++metrics_.collisions;done_=true;metrics_.end_reason="collision";}
    if(has_policy()) advance_policy();
    if(frame_%planner_every==0) plan_tick();
    measure_stops();
    if(!log_ && cfg_.in_process) record_observation();
    if(log_) {
        const auto l0=std::chrono::steady_clock::now();
        write_log();
        metrics_.log_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-l0).count();
    }
    if(P.c.destination_stop.arrived && v_<.1) {done_=true;metrics_.end_reason="arrived";}
    // Past the destination's line (it could not stop there), or off the strip (the provider's path left
    // the lanes the traffic lives on) for 5 s: the episode is over.
    if(!done_ && P.c.destination_stop.stop && std::isfinite(P.c.destination_stop.distance_m) && P.c.destination_stop.distance_m<-20) {done_=true;metrics_.end_reason="passed_destination";}
    if(c1_lane_>=0) off_strip_since_=-1;
    else if(off_strip_since_<0) off_strip_since_=t_;
    if(!done_ && off_strip_since_>=0 && t_-off_strip_since_>5) {done_=true;metrics_.end_reason="left_strip";}
    // Standing still this long (an AI queue jammed in a junction ahead, README "찾은 것"): over, so a
    // batch does not fill with standing samples. 0: off (the default).
    if(std::abs(v_)>=.1) standing_since_=-1;
    else if(standing_since_<0) standing_since_=t_;
    if(!done_ && cfg_.max_standing_s>0 && standing_since_>=0 && t_-standing_since_>cfg_.max_standing_s) {done_=true;metrics_.end_reason="standing";}
    if(t_>=cfg_.episode_s-1e-9 && !done_) {done_=true;metrics_.end_reason="timeout";}
    return !done_;
}

// The injections whose time has come (CityConfig::injections): triggered at their time or by the
// front bumper within near_m of their point, put on delay_s later; tried every frame until there is room
// (wait_s at most), the outcome kept for metrics.json.
void CitySim::inject_due() {
    if(injecting_.empty()) return;
    const double fx=x_+ego_front*std::cos(yaw_),fy=y_+ego_front*std::sin(yaw_);
    std::optional<std::vector<Mover>> movers;
    for(auto& in:injecting_) {
        if(in.done) continue;
        const auto& s=in.spec;
        if(!std::isfinite(in.due)) {
            const bool now=s.after_toll?metrics_.toll.passed_s>=0:std::isfinite(s.at_s)?t_>=s.at_s:std::hypot(fx-s.near_x,fy-s.near_y)<=s.near_m;
            if(!now) continue;
            in.trigger_t=t_;in.due=t_+s.delay_s;
        }
        if(t_<in.due) continue;
        if(!movers) movers=ego_movers();
        std::string error;
        const bool put=traffic_.inject(s,in.id,*movers,&error);
        if(!put && t_-in.due<s.wait_s && error.rfind("no lane",0)!=0) {in.last_error=error;continue;}
        in.done=true;
        nlohmann::json r{{"name",s.name},{"id",in.id},{"trigger_t",round_to(in.trigger_t,.01)},{"t",put?nlohmann::json(round_to(t_,.01)):nlohmann::json()}};
        if(put) {
            const auto& v=traffic_.vehicles.back();
            const auto b=traffic_.box(v);
            r.update({{"lane",graph_.lanes[size_t(v.plan[0])].id},{"s",round_to(v.s,.1)},{"x",round_to(b.x,.01)},{"y",round_to(b.y,.01)},{"speed_kmh",round_to(v.v*3.6,.1)},
                      {"standing",v.standing},{"ego_front_m",round_to(std::hypot(b.x-fx,b.y-fy),.1)}});
        } else r["error"]=error;
        if(log_) log_->decisions<<nlohmann::json{{"t",round_to(t_,.01)},{"event","inject"},{"what",r}}.dump()<<"\n";
        metrics_.injections.push_back(std::move(r));
    }
}

// The AI vehicles the ego holds (Vehicle::for_ego 2-5 while slowing or standing) as events, and the
// deadlocks: the truck standing over 10 s for such a vehicle (its ACC lead, the planner's junction yield's
// vehicle or the turn conflict's) while that vehicle stands over 10 s held by the truck. Every frame.
void CitySim::watch_ai_for_ego() {
    for(const auto& v:traffic_.vehicles) {
        const bool held=v.for_ego>=2 && (v.a<-.1 || v.v<.3);
        auto it=held_.find(v.id);
        if(!held) {
            if(it!=held_.end()) it->second.stand_since=-1;
            continue;
        }
        auto& h=held_[v.id];
        if(h.event==0 || t_-h.last>1.0) {
            CityMetrics::ForEgo e;e.id=v.id;e.source=v.for_ego;e.t0=e.t1=t_;e.injected=v.injected;
            metrics_.for_ego.push_back(e);h.event=metrics_.for_ego.size();
        }
        auto& e=metrics_.for_ego[h.event-1];
        e.t1=t_;e.max_decel=std::max(e.max_decel,-v.a);e.stopped|=v.v<.3;h.last=t_;
        if(v.v<.3) {if(h.stand_since<0) h.stand_since=t_;}
        else h.stand_since=-1;
    }
    if(v_<.3) {if(ego_stand_since_<0) ego_stand_since_=t_;}
    else ego_stand_since_=-1;
    // The vehicles the truck is waiting for.
    std::vector<uint64_t> waits_for;
    if(planner_) {
        const auto& P=*planner_;
        if(P.out.lead.valid) waits_for.push_back(P.out.lead.id);
        if(P.c.yield_stop.stop && P.c.yield_stop.vehicle) waits_for.push_back(P.c.yield_stop.vehicle);
        if(P.out.junction.deciding) waits_for.push_back(P.out.junction.deciding);
    }
    const auto waited=[&](uint64_t id) {return std::find(waits_for.begin(),waits_for.end(),id)!=waits_for.end();};
    // Open deadlocks end when the truck moves, waits no more for that vehicle, or it is no longer standing held by it.
    // How (CityMetrics::Deadlock::end): the vehicle's side first (its forced go, its release, gone), then the
    // truck's (creeping under C9, going), then the vehicle going for another reason.
    for(auto it=deadlock_open_.begin();it!=deadlock_open_.end();) {
        const auto h=held_.find(it->first);
        const bool ai_stands=h!=held_.end() && h->second.stand_since>=0 && h->second.last>=t_-1e-9;
        const bool still=ego_stand_since_>=0 && waited(it->first) && ai_stands;
        if(still) {metrics_.deadlocks[it->second].t1=t_;++it;continue;}
        const Vehicle* w=nullptr;
        for(const auto& v:traffic_.vehicles) if(v.id==it->first) {w=&v;break;}
        std::string end;
        if(!w) end="ai gone";
        else if(w->forced || w->why=="forced") end="forced";
        else if(w->why=="released") end="released";
        else if(ego_stand_since_<0) {
            end="truck went";
            if(planner_ && planner_->out.junction.plan=="creep") end="creep";
        } else if(!ai_stands) end="ai went";
        else end="other";
        metrics_.deadlocks[it->second].end=end;
        if(log_) log_->decisions<<nlohmann::json{{"t",round_to(t_,.01)},{"event","deadlock ended"},{"ai",it->first},{"end",end},
                                                 {"duration_s",round_to(t_-metrics_.deadlocks[it->second].t0,.1)}}.dump()<<"\n";
        it=deadlock_open_.erase(it);
    }
    if(ego_stand_since_<0 || t_-ego_stand_since_<=10) return;
    for(const auto& [id,h]:held_) {
        if(h.stand_since<0 || h.last<t_-1e-9 || t_-h.stand_since<=10 || deadlock_open_.count(id) || !waited(id)) continue;
        deadlock_open_[id]=metrics_.deadlocks.size();
        metrics_.deadlocks.push_back({t_,t_,id});
        if(log_) log_->decisions<<nlohmann::json{{"t",round_to(t_,.01)},{"event","deadlock"},{"ai",id},{"ego_standing_s",round_to(t_-ego_stand_since_,.1)},
                                                 {"ai_standing_s",round_to(t_-h.stand_since,.1)}}.dump()<<"\n";
    }
}

namespace {
// The distance between two boxes (x, y, yaw, length, width); 0 when they overlap.
double box_distance(const Box& a,const Box& b) {
    if(overlap(a,b)) return 0;
    const auto corners=[](const Box& q) {
        const double c=std::cos(q.yaw),s=std::sin(q.yaw),l=q.length/2,w=q.width/2;
        return std::array<std::array<double,2>,4>{{{q.x+l*c-w*s,q.y+l*s+w*c},{q.x+l*c+w*s,q.y+l*s-w*c},{q.x-l*c+w*s,q.y-l*s-w*c},{q.x-l*c-w*s,q.y-l*s+w*c}}};
    };
    const auto ca=corners(a),cb=corners(b);
    const auto seg=[](const std::array<double,2>& p,const std::array<double,2>& u,const std::array<double,2>& v) {
        const double dx=v[0]-u[0],dy=v[1]-u[1],l2=dx*dx+dy*dy;
        const double f=l2>0?std::clamp(((p[0]-u[0])*dx+(p[1]-u[1])*dy)/l2,0.0,1.0):0;
        return std::hypot(p[0]-u[0]-f*dx,p[1]-u[1]-f*dy);
    };
    double best=INFINITY;
    for(int i=0;i<4;++i) for(int j=0;j<4;++j) {
        best=std::min(best,seg(ca[size_t(i)],cb[size_t(j)],cb[size_t((j+1)%4)]));
        best=std::min(best,seg(cb[size_t(i)],ca[size_t(j)],ca[size_t((j+1)%4)]));
    }
    return best;
}
bool in_box(double x,double y,double bx,double by,double yaw,double half_l,double half_w) {
    const double dx=x-bx,dy=y-by,c=std::cos(yaw),s=std::sin(yaw);
    return std::abs(dx*c+dy*s)<=half_l && std::abs(-dx*s+dy*c)<=half_w;
}
} // namespace

// The turns' measures every 0.1 s (CityMetrics::Turn). A junction span of the followed lane is
// watched from the front bumper 40 m before it until the trailer's rear is past it; its record closes 8 s
// later (the AI after the truck). Each outline point counts for the watched span nearest it along the lane
// (within 25 m of it).
void CitySim::watch_turns() {
    auto& P=*planner_;
    if(!drive_ || !P.drive.lane) return;
    const auto& lane=*P.drive.lane;
    const double ref=P.drive.junction_turns.provider_s(lane,lane_s_);
    const double front=ref+ego_front,rear=front-ego_length;
    auto& turns=metrics_.turns;
    std::vector<size_t> reach;
    for(const auto& sp:P.drive.spans) {
        if(front<sp.s-40 || rear>sp.s_end+2) continue;
        size_t k=turns.size();
        for(size_t i=0;i<turns.size();++i) if(turns[i].open && turns[i].prefab==sp.prefab) {k=i;break;}
        if(k==turns.size()) {CityMetrics::Turn u;u.prefab=sp.prefab;u.t_first=t_;turns.push_back(std::move(u));}
        auto& u=turns[k];
        u.s=sp.s;u.s_end=sp.s_end;u.t_last=t_;u.closing_t=NAN;
        // The followed lane's smallest radius in the span (the wide turn's when it is spliced in), from the
        // front's entry into it.
        if(front>=sp.s && !std::isfinite(u.radius_m)) u.radius_m=junction_radius(lane,P.drive.junction_turns.lane_s(lane,sp.s),P.drive.junction_turns.lane_s(lane,sp.s_end));
        // The own lanes start with the graph lanes along the followed path from the C1 tracker's lane at the
        // record's open (the approach, 40 m before the span) to 30 m past the span: at each branch the successor
        // whose points stay nearest the followed path (the largest distance over its points and, looking one lane
        // further, its best successor's; within 3.5 m: a wide turn's path runs 1.5 m beside the curve). The
        // tracker alone misses curve pieces: on a curve split in branches it may take the other branch, and the
        // trailer then counted 5.4 m out on a 10 m turn where it was 1.0 m out of the route's curve.
        if(!u.own_seeds && c1_lane_>=0) {
            u.own_seeds=1;
            const double a=std::max(0.0,P.drive.junction_turns.lane_s(lane,sp.s)-30),b=std::min(lane.points.back().s,P.drive.junction_turns.lane_s(lane,sp.s_end)+30);
            const auto far=[&](int l) {
                double most=-1;
                for(const auto& q:graph_.lanes[size_t(l)].points) {
                    const auto pr=lane.project(q.x,q.y,std::max(0.0,a-40),b+5);
                    if(pr.s<a-40 || pr.s>b+1) continue;
                    most=std::max(most,pr.d);
                }
                return most<0?INFINITY:most;
            };
            const auto fit=[&](int l) {
                double next=graph_.lanes[size_t(l)].next.empty()?0.0:INFINITY;
                for(const int n:graph_.lanes[size_t(l)].next) next=std::min(next,far(n));
                return std::max(far(l),std::isfinite(next)?next:0.0);
            };
            int cur=c1_lane_;
            for(int step=0;cur>=0 && step<16;++step) {
                if(std::find(u.own.begin(),u.own.end(),cur)==u.own.end()) u.own.push_back(cur);
                const auto& L=graph_.lanes[size_t(cur)];
                const auto& end=L.points.back();
                if(lane.project(end.x,end.y,std::max(0.0,a-40),b+5).s>=b-1) break;
                int best=-1;double best_d=3.5;
                for(const int n:L.next) {const double d=fit(n);if(d<best_d) {best_d=d;best=n;}}
                cur=best;
            }
        }
        if(std::find(reach.begin(),reach.end(),k)==reach.end()) reach.push_back(k);
    }
    // Close the records out of reach 8 s on.
    for(auto& u:turns) {
        if(!u.open || u.t_last>=t_-1e-9) continue;
        if(!std::isfinite(u.closing_t)) u.closing_t=t_;
        if(t_-u.closing_t>=8) close_turn(u);
    }
    // The AI boxes near the truck for every open record (PET at the close).
    bool any_open=false;for(const auto& u:turns) any_open|=u.open;
    if(!any_open) return;
    std::vector<CityMetrics::Turn::AiBox> ai;
    for(const auto& v:traffic_.vehicles) {
        const auto b=traffic_.box(v);
        if(std::hypot(b.x-x_,b.y-y_)>60 || std::abs(b.z-z_)>cfg_.traffic_params.level_dz_m) continue;
        ai.push_back({float(t_),float(b.x),float(b.y),float(b.yaw),float(v.length),float(v.width),v.id});
    }
    for(const auto& o:recorded_.objects()) if(std::hypot(o.x-x_,o.y-y_)<=60 && std::abs(o.z-z_)<=cfg_.traffic_params.level_dz_m)
        ai.push_back({float(t_),float(o.x),float(o.y),float(o.yaw),float(o.length),float(o.width),o.id});
    for(auto& u:turns) if(u.open) u.ai.insert(u.ai.end(),ai.begin(),ai.end());
    if(reach.empty()) return;
    // C9's view of the turns in reach: the EgoSweep's out (planned), the decisions (plan, phase, the vehicle, the wait).
    if(cfg_.turn_conflicts) for(const size_t k:reach) {
        auto& u=turns[k];
        if(const auto* w=P.drive.junction_turns.sweep(u.prefab)) {
            float most=-INFINITY;for(const auto& st:w->stations) most=std::max(most,st.out_m);
            if(std::isfinite(most)) u.planned_out_m=std::max(std::isfinite(u.planned_out_m)?u.planned_out_m:0.0,std::max(0.0,double(most)));
            if(std::isfinite(w->max_out_m)) u.planned_others_m=std::max(std::isfinite(u.planned_others_m)?u.planned_others_m:0.0,std::max(0.0,double(w->max_out_m)));
            if(std::isfinite(w->leave_s)) u.c9["leave_space"]=prediction::space_name(w->leave_space);
        }
        const auto& J=P.out.junction;
        if(J.turn!=u.prefab || J.plan.empty()) continue;
        if(!u.c9.contains("plans")) u.c9["plans"]=nlohmann::json::array();
        auto& plans=u.c9["plans"];
        const nlohmann::json now{J.plan,J.phase,J.deciding};
        if(plans.empty() || plans.back()[1]!=now[0] || plans.back()[2]!=now[1] || plans.back()[3]!=now[2])
            plans.push_back({round_to(t_,.1),J.plan,J.phase,J.deciding});
        u.c9["max_waited_s"]=std::max(u.c9.value("max_waited_s",0.0),round_to(J.waited_s,.1));
        // The time the deciding span's body was in someone else's space (Frame::inside).
        if(J.inside) u.c9["inside_s"]=round_to(u.c9.value("inside_s",0.0)+.1,.1);
        if(J.prediction.is_object()) {
            u.c9["last"]=J.prediction;
            const int creeps=J.prediction.contains("interaction")?J.prediction["interaction"].value("creeps",0):0;
            u.c9["creeps"]=std::max(u.c9.value("creeps",0),creeps);
        }
    }
    if(c1_lane_<0) return;
    // The followed lane's values of this tick (lateral_measures) for the spans in reach.
    if(lat_tick_.t==t_) for(const size_t k:reach) {
        auto& u=turns[k];
        u.lane_tractor_out_m=std::max(u.lane_tractor_out_m,lat_tick_.tractor);u.lane_trailer_out_m=std::max(u.lane_trailer_out_m,lat_tick_.trailer);
        u.error_max_m=std::max(u.error_max_m,lat_tick_.error);
    }
    // The own lanes of each record: every lane the C1 tracker was on, had behind it or planned (6) since the record
    // opened. Kept, not taken anew each tick: a tracker that finds the lane again after a wide turn keeps one lane
    // behind it, and the trailer is then still on the approach.
    for(const size_t k:reach) {
        auto& own=turns[k].own;
        const auto add=[&](int l) {if(l>=0 && std::find(own.begin(),own.end(),l)==own.end()) own.push_back(l);};
        add(c1_lane_);
        for(const int l:c1_back_) add(l);
        for(size_t i=0;i<c1_plan_.size() && i<6;++i) add(c1_plan_[i]);
    }
    const double c=std::cos(yaw_),n=std::sin(yaw_);
    const double ty=yaw_-hitch_,tc=std::cos(ty),tn=std::sin(ty);
    const double kx=x_-hitch_m_*c,ky=y_-hitch_m_*n;
    struct Pt {double x,y;bool tractor;};
    std::vector<Pt> pts;
    const double mid=(ego_front-ego_rear_overhang)/2;
    for(const double along:{ego_front,mid,-ego_rear_overhang})
        for(const double side:{ego_width/2,-ego_width/2}) pts.push_back({x_+along*c-side*n,y_+along*n+side*c,true});
    if(cfg_.trailer) for(int i=0;i<=6;++i) {
        const double along=ego_trailer_front-ego_trailer_length*i/6;   // 2.3 m apart, front to rear
        for(const double side:{ego_trailer_width/2,-ego_trailer_width/2}) pts.push_back({kx+along*tc-side*tn,ky+along*tn+side*tc,false});
    }
    std::vector<char> others_now(turns.size(),0);
    const double from=std::max(0.0,lane_s_-30),to=std::min(lane.points.back().s,lane_s_+20);
    for(const auto& p:pts) {
        // The span this point counts for.
        const double ps=P.drive.junction_turns.provider_s(lane,lane.project(p.x,p.y,from,to).s);
        size_t k=turns.size();double kd=25;
        for(const size_t r:reach) {
            const auto& u=turns[r];
            const double d=ps<u.s?u.s-ps:ps>u.s_end?ps-u.s_end:0;
            if(d<=kd) {kd=d;k=r;}
        }
        if(k==turns.size()) continue;
        auto& u=turns[k];
        const auto& own=u.own;
        double out=INFINITY,heading=NAN;Graph::Hit nearest;
        for(const int l:own) {
            const auto h=graph_.project(l,p.x,p.y);
            const double o=h.d-graph_.lanes[size_t(l)].width/2;
            if(o<out) {out=o;heading=h.heading;nearest=h;}
        }
        if(!(out>0)) continue;
        // Past the strip's ends (a lane without next or prev, the point beyond it): not measured.
        if(nearest.lane>=0) {
            const auto& L=graph_.lanes[size_t(nearest.lane)];
            if((L.next.empty() && nearest.s>=L.length-.01) || (L.prev.empty() && nearest.s<=.01)) continue;
        }
        u.out_m=std::max(u.out_m,out);
        (p.tractor?u.tractor_out_m:u.trailer_out_m)=std::max(p.tractor?u.tractor_out_m:u.trailer_out_m,out);
        bool others=false,oncoming=false;
        for(const auto& h:graph_.near(p.x,p.y,6)) {
            if(std::find(own.begin(),own.end(),h.lane)!=own.end() || h.d>=graph_.lanes[size_t(h.lane)].width/2) continue;
            if(std::abs(graph_.at(h.lane,h.s).z-z_)>cfg_.traffic_params.level_dz_m) continue;
            others=true;
            if(std::isfinite(heading) && std::abs(std::remainder(h.heading-heading,2*std::numbers::pi))>2*std::numbers::pi/3) oncoming=true;
        }
        if(!others) continue;
        u.others_m=std::max(u.others_m,out);
        if(oncoming) u.oncoming_m=std::max(u.oncoming_m,out);
        if(!std::isfinite(u.t_in)) u.t_in=t_;
        u.t_out=t_;
        others_now[k]=1;
        u.points.push_back({float(t_),float(p.x),float(p.y)});
    }
    // While in the others' space: the closest AI box to the truck's boxes.
    const auto eb=ego_boxes_at(x_,y_,yaw_,hitch_);
    for(size_t k=0;k<turns.size();++k) {
        if(!others_now[k]) continue;
        auto& u=turns[k];
        u.others_s+=.1;
        for(const auto& a:ai) {
            const Box o{a.x,a.y,a.yaw,a.length,a.width};
            for(const auto& e:eb) {
                const double d=box_distance({e[0],e[1],e[2],e[3],e[4]},o);
                if(d<u.min_distance_m) {u.min_distance_m=d;u.distance_ai=a.id;}
            }
        }
    }
}

// The record's time gaps from its points in the others' space and the AI boxes kept (within 15 s of each
// other), then its kept samples go.
void CitySim::close_turn(CityMetrics::Turn& u) {
    u.open=false;
    std::set<float> margin_times;
    for(const auto& a:u.ai) {
        const double hl=a.length/2,hw=a.width/2;
        for(const auto& p:u.points) {
            const double dt=std::abs(double(p.t)-a.t);
            if(dt>15 || std::hypot(p.x-a.x,p.y-a.y)>hl+hw+3) continue;
            if(in_box(p.x,p.y,a.x,a.y,a.yaw,hl,hw) && dt<u.time_gap_s) {u.time_gap_s=dt;u.gap_ai=a.id;}
            if(in_box(p.x,p.y,a.x,a.y,a.yaw,hl+2,hw+.5)) {
                u.time_gap_grown_s=std::min(u.time_gap_grown_s,dt);
                if(dt<=1.0+1e-6) margin_times.insert(p.t);
            }
        }
    }
    u.inside_margin=int(margin_times.size());
    for(const int l:u.own) u.own_ids.push_back(graph_.lanes[size_t(l)].id);
    u.points.clear();u.points.shrink_to_fit();u.ai.clear();u.ai.shrink_to_fit();u.own.clear();u.own.shrink_to_fit();
}

bool CitySim::scene_due() const {
    return (cfg_.samples || has_policy()) && frame_%std::max(1LL,std::llround(cfg_.sample_every_s/control_dt))==0;
}

void CitySim::record_observation() {
    if(cfg_.samples && log_) log_->trace.push_back({t_,x_,y_,yaw_,v_,hitch_,!has_policy() || stack_turn_});
    if(scene_due()) {
        const auto s0=std::chrono::steady_clock::now();
        sample_scene();
        metrics_.scene_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-s0).count();
    }
}

void CitySim::write_log() {
    auto& L=*log_;auto& P=*planner_;
    record_observation();
    if(t_+1e-9<L.next) return;
    L.next+=cfg_.log_dt;
    nlohmann::json r;
    r["t"]=round_to(t_,.01);
    const auto stop=P.c.stop_in_force();
    r["ego"]={round_to(x_,.01),round_to(y_,.01),round_to(yaw_,.0001),round_to(v_,.01),round_to(a_,.01),round_to(hitch_,.0001)};
    r["stop"]={stop.reason,std::isfinite(stop.distance_m)?round_to(stop.distance_m,.1):-1.0};
    r["lead"]=P.out.lead.valid?nlohmann::json{P.out.lead.id==stop_point_lead_id?-1:P.out.lead.id==lane_end_lead_id?-2:(long long)P.out.lead.id,round_to(P.out.lead.gap_m,.1),round_to(P.out.lead.speed_mps,.1)}:nlohmann::json();
    r["lever"]=P.lever;
    // lateral "drive": the applied steering, the offset from the lane in use and the merge's there, LCC
    // (0 off, 1 steering, 3 searching), the lane's file (0 followed, -1/1 beside), the lane change under way.
    if(drive_) r["lat"]={round_to(plant_.applied,.0001),round_to(P.out.goal.offset,.01),round_to(P.out.reference.offset,.01),int(P.out.lcc),P.drive.lane_side,P.drive.lane_change.changing,int(P.out.debug.mpc_status)};
    r["powertrain"]={powertrain_.gear,powertrain_.rpm,powertrain_.applied.throttle,powertrain_.applied.brake,
                     powertrain_.applied.retarder,powertrain_.applied.engine_brake,grade_};
    r["acc"]={P.out.acc.mode,round_to(P.out.acc.throttle,.001),round_to(P.out.acc.brake,.001),round_to(P.out.acc.a_des_mps2,.01)};
    if(cfg_.direct_control) r["direct"]={{"age_s",P.out.age_s},{"gate",neural::why_name(P.out.why)},{"request",P.out.request},{"steer",P.out.command.steering},
                                        {"target",P.out.direct_target},{"held",P.out.held}};
    // turn_conflicts only: the turn decision in use (plan, the wait line from the reference point in provider s,
    // the conflict cap, creep, the vehicle, the interaction's phase, the wait line given to the ACC from the front).
    if(cfg_.turn_conflicts && !P.out.junction.plan.empty() && P.drive.lane) {
        const auto& J=P.out.junction;
        const double here=P.drive.junction_turns.provider_s(*P.drive.lane,lane_s_);
        r["c9"]={J.turn,J.plan,std::isfinite(J.wait_line_s)?nlohmann::json(round_to(J.wait_line_s-here,.01)):nlohmann::json(),
                 std::isfinite(J.conflict_cap)?nlohmann::json(round_to(J.conflict_cap,.01)):nlohmann::json(),J.creep,J.deciding,J.phase,
                 std::isfinite((P.out.debug.turn_line_m-P.out.front_offset))?nlohmann::json(round_to((P.out.debug.turn_line_m-P.out.front_offset),.01)):nlohmann::json()};
    }
    auto ai=nlohmann::json::array();
    for(const auto& v:traffic_.vehicles) {
        const auto b=traffic_.box(v);
        if(std::hypot(b.x-x_,b.y-y_)>cfg_.log_radius_m) continue;
        ai.push_back({v.id,round_to(b.x,.01),round_to(b.y,.01),round_to(b.yaw,.001),round_to(v.length,.01),round_to(v.width,.01),round_to(v.v,.01),v.waiting?(v.why.rfind("yield",0)==0?2:1):0,
                      graph_.lanes[size_t(v.plan[0])].id,round_to(v.s,.01),v.why});
    }
    for(const auto& o:recorded_.objects()) if(std::hypot(o.x-x_,o.y-y_)<=cfg_.log_radius_m)
        ai.push_back({o.id,round_to(o.x,.01),round_to(o.y,.01),round_to(o.yaw,.001),round_to(o.length,.01),round_to(o.width,.01),round_to(o.speed,.01),0,"",0.,"recorded"});
    r["ai"]=std::move(ai);
    auto lights=nlohmann::json::array();
    for(size_t i=0;i<graph_.signals.size();++i) {
        const auto& k=graph_.signals[i];
        if(std::hypot(k.x-x_,k.y-y_)>200) continue;
        lights.push_back({round_to(k.x,.01),round_to(k.y,.01),signals_.at(int(i),t_).state});
    }
    r["lights"]=std::move(lights);
    L.episode<<r.dump()<<"\n";
}

// 구동축 관측을 계획 코어에 공급한다. 실제 조향각 환산과 경로 투영은 코어에서 수행한다.
void CitySim::observe_ego() {
    auto& p=*planner_;
    auto& e=p.obs.ego;
    e.axles=KinematicAxles{front_axle,front_axle-control_wheelbase};
    e.x=x_-e.axles->rear_x*std::cos(yaw_);e.y=y_-e.axles->rear_x*std::sin(yaw_);
    e.yaw=yaw_;e.z=z_;e.speed=v_;e.accel=p.gear<0?a_:powertrain_.acceleration.value();e.yaw_rate=yaw_rate_;
    e.front_m=front_axle+drive_defaults.front_overhang_m;e.rear_m=ego_rear_overhang-e.axles->rear_x;
    e.trailer=cfg_.trailer;e.tag_down=cfg_.tag_down;e.hitch=hitch_;
    e.hook_x=e.axles->rear_x-hitch_m_;e.trailer_l2_m=trailer_axle_m_;e.trailer_length_m=ego_trailer_length;
    e.steering_applied=drive_?plant_.applied:v_>.5?std::atan(control_wheelbase*yaw_rate_/v_)/lcc_mpc_angle_per_unit_rad:0;
    e.armed=e.acc=true;
    e.lcc=drive_ && frame_?p.out.lcc:Lcc::Active;
    e.set_speed=cfg_.direct_control && frame_?p.out.pilot.mps:cfg_.set_speed_kmh/3.6;
    e.mass_kg=frame_?p.out.acc.mass_kg:cfg_.rig_mass_kg;e.grade=frame_?p.out.grade:grade_;
    e.curve_lateral_mps2=p.out.style_lateral;
    const auto& lead=p.out.lead;
    e.lead_id=lead.valid && lead.id!=lane_end_lead_id && lead.id!=stop_point_lead_id &&
              std::isfinite(p.out.lead_ahead) && p.out.lead_ahead<=150?lead.id:0;
    e.lead_gap=lead.gap_m;e.lead_speed=lead.speed_mps;
    e.signal=drive_?p.game_lever:p.lever;
    e.signal_by=drive_?p.drive.turn_signals.by:p.lever?2:0;
    e.signal_cancelled=drive_ && p.drive.turn_signals.cancelled;
    e.change_requested=p.drive.lane_change.request;e.change_active=p.drive.lane_change.changing;
    e.change_interrupted=p.drive.lane_change.interrupted;
}

void CitySim::sample_scene() {
    auto& P=*planner_;
    namespace S=planning::scene;
    auto& obs=P.obs;
    if(obs.t!=t_) {obs.t=t_;observe_ego();}
    if(obs.graph_samples) {
        auto& lanes=obs.local_lanes.extra;
        lanes.clear();
        std::map<int,int> rel;
        std::vector<int> chain=c1_back_;chain.insert(chain.end(),c1_plan_.begin(),c1_plan_.end());
        for(const int l:chain) rel[l]=0;
        for(const int l:chain) {
            const auto& lane=graph_.lanes[size_t(l)];
            if(lane.left>=0 && !rel.count(lane.left)) rel[lane.left]=-1;
            if(lane.right>=0 && !rel.count(lane.right)) rel[lane.right]=1;
        }
        for(const auto& h:graph_.near(x_,y_,cfg_.sample_lane_radius_m)) {
            const auto& lane=graph_.lanes[size_t(h.lane)];
            S::Lane out;
            const auto r=rel.find(h.lane);
            out.id=lane.id;out.rel=r==rel.end()?std::nullopt:std::optional<int>(r->second);out.on_route=lane.on_route;out.junction=lane.junction;out.width_m=lane.width;
            for(double s=0;;s=std::min(s+2,lane.length)) {
                const auto p=graph_.at(h.lane,s);
                out.pts.push_back({p.x,p.y});
                if(s>=lane.length) break;
            }
            lanes.push_back(std::move(out));
        }
    }
    std::string wait;
    auto scene=obs.request_scene && frame_%planner_every==0?std::move(P.scene):P.core.make_scene(obs,wait);
    if(scene.is_null()) return;
    if(has_policy()) {
        auto input=cfg_.samples?scene:std::move(scene);
        policy_clock_.offer({std::llround(t_*1e9),std::move(input)});
        advance_policy();
        if(log_ && !log_->trace.empty()) log_->trace.back().stack=stack_turn_;
    }
    if(cfg_.samples) log_->scenes.push_back({t_,std::move(scene)});
}

namespace {
struct BranchFrame {
    double x,y,yaw,v,a,hitch,z;
    BodyBoxes boxes{};
    int lane=-1;
    double s=0;
};

// Match the front bumper without advancing the provider, LCC or the rule stack.
void match_branch(const Graph& graph,const BranchFrame& prev,BranchFrame& f,double ego_front) {
    const double x=f.x+ego_front*std::cos(f.yaw),y=f.y+ego_front*std::sin(f.yaw);
    const auto accept=[&](const Graph::Hit& h) {
        return std::abs(std::remainder(h.heading-f.yaw,2*std::numbers::pi))<=.6 &&
               std::abs(graph.at(h.lane,h.s).z-prev.z)<=3.;
    };
    Graph::Hit best;
    if(prev.lane>=0) {
        const auto h=graph.project(prev.lane,x,y,prev.s-5,prev.s+40);
        if(h.d<2.5 && h.s<graph.lanes[size_t(prev.lane)].length-.05 && accept(h)) best=h;
    }
    if(best.lane<0) {
        double score=3.;
        for(const auto& h:graph.near(x,y,4.)) {
            if(!accept(h)) continue;
            const auto& before=graph.lanes[size_t(h.lane)].prev;
            const bool next=std::find(before.begin(),before.end(),prev.lane)!=before.end();
            const double cost=h.d+.5*std::abs(std::remainder(h.heading-f.yaw,2*std::numbers::pi))-(next?.25:0.);
            if(cost<score) {score=cost;best=h;}
        }
    }
    f.lane=best.lane;f.s=best.s;
    f.z=f.lane<0?prev.z:graph.at(f.lane,f.s).z;
}

void branch_mover(Mover& m,const std::vector<BranchFrame>& path,size_t i,const Graph& graph,
                  const std::vector<int>& initial_plan,double path_m) {
    const auto& f=path[i];
    const int prev=path[i-1].lane;
    if(f.lane!=prev) {
        if(f.lane<0) m.back.clear();
        else {
            const auto& before=graph.lanes[size_t(f.lane)].prev;
            if(std::find(before.begin(),before.end(),prev)!=before.end()) {
                m.back.insert(m.back.begin(),prev);
                if(m.back.size()>8) m.back.pop_back();
            } else {
                m.back.clear();
                if(!before.empty()) m.back.push_back(before.front());
            }
        }
    }
    m.s=f.s;m.v=f.v;m.a=f.a;m.z=f.z;m.waiting=f.v<.5;
    m.boxes.assign(f.boxes.begin(),f.boxes.end());
    m.plan.clear();m.swept.clear();m.path.clear();
    if(f.lane>=0) m.plan.push_back(f.lane);
    // Follow connected successors actually traversed by this candidate, never a lateral jump.
    double distance=0,next_box=0;
    bool connected=f.lane>=0;
    for(size_t j=i;j<path.size();++j) {
        const auto& q=path[j];
        if(j>i) distance+=std::hypot(q.x-path[j-1].x,q.y-path[j-1].y);
        if(connected && q.lane!=m.plan.back()) {
            const auto& next=graph.lanes[size_t(m.plan.back())].next;
            connected=std::find(next.begin(),next.end(),q.lane)!=next.end();
            if(connected) m.plan.push_back(q.lane);
        }
        if(distance>=next_box && distance<=path_m) {
            m.path.insert(m.path.end(),q.boxes.begin(),q.boxes.end());
            next_box+=2.;
        }
        if(j>i && j-i<=150 && (j-i)%25==0)
            for(const auto& b:q.boxes) m.swept.push_back({b[0],b[1],b[2],b[3],b[4],double(j-i)*control_dt});
    }
    if(connected) {
        const auto last=std::find(initial_plan.begin(),initial_plan.end(),m.plan.back());
        if(last!=initial_plan.end()) m.plan.insert(m.plan.end(),last+1,initial_plan.end());
    }
}
} // namespace

nlohmann::json CitySim::run_branches(const nlohmann::json& branches,double duration_s) const {
    using Json=nlohmann::json;
    if(!branches.is_array() || !std::isfinite(duration_s) || duration_s<=0 || duration_s>8.)
        throw std::invalid_argument("Expected branch paths and a duration in (0, 8]");
    if(recorded_) throw std::logic_error("녹화 교통에서는 분기 예측을 지원하지 않습니다.");
    const int steps=int(std::lround(duration_s/control_dt));
    if(std::abs(steps*control_dt-duration_s)>1e-6)
        throw std::invalid_argument("Branch duration must align with the 50 Hz control clock");
    const CityTraffic snap=traffic_;
    const auto origin=ego();
    const auto plan=c1_plan_,back=c1_back_;
    const int lane=c1_lane_;
    const double station=c1_s_,stamp=t_,c=std::cos(origin.yaw),s=std::sin(origin.yaw);
    const auto wrap=[](double angle) {return std::remainder(angle,2*std::numbers::pi);};
    const auto interpolate=[&](const Json& rows) {
        if(!rows.is_array() || rows.empty()) throw std::invalid_argument("Empty branch path");
        const size_t cols=rows.front().size();
        if(cols!=5 && cols!=6) throw std::invalid_argument("Expected five or six branch columns");
        std::vector<BranchFrame> path;
        path.reserve(size_t(steps)+1);
        path.push_back({origin.x,origin.y,origin.yaw,origin.v,origin.a,origin.hitch,origin.z,
                        ego_boxes_at(origin.x,origin.y,origin.yaw,origin.hitch),lane,station});
        double prev_t=0;
        BranchFrame start=path.front();
        for(const auto& row:rows) {
            if(!row.is_array() || row.size()!=cols) throw std::invalid_argument("Inconsistent branch points");
            for(const auto& v:row) if(!v.is_number() || !std::isfinite(v.get<double>()))
                throw std::invalid_argument("Nonfinite branch point");
            const double t=row[0].get<double>(),x=row[1].get<double>(),y=row[2].get<double>();
            if(t==0 && &row==&rows.front()) continue; // The snapshot owns the initial state.
            if(t<=prev_t) throw std::invalid_argument("Branch times must increase");
            const BranchFrame end{origin.x+c*x-s*y,origin.y+s*x+c*y,origin.yaw+row[3].get<double>(),
                                  row[4].get<double>(),0,cols==6?row[5].get<double>():0,origin.z};
            while(path.size()<=size_t(steps) && double(path.size())*control_dt<=t+1e-7) {
                const auto& prev=path.back();
                const double u=std::min(1.,(double(path.size())*control_dt-prev_t)/(t-prev_t));
                BranchFrame f{std::lerp(start.x,end.x,u),std::lerp(start.y,end.y,u),
                              start.yaw+u*wrap(end.yaw-start.yaw),std::lerp(start.v,end.v,u),0,0,prev.z};
                f.a=(f.v-prev.v)/control_dt;
                const double dyaw=wrap(f.yaw-prev.yaw);
                f.hitch=!cfg_.trailer?0:cols==6?start.hitch+u*wrap(end.hitch-start.hitch):
                    prev.hitch+dyaw-(f.v*control_dt*std::sin(prev.hitch)-hitch_m_*dyaw*std::cos(prev.hitch))/trailer_axle_m_;
                f.boxes=ego_boxes_at(f.x,f.y,f.yaw,f.hitch);
                match_branch(graph_,prev,f,ego_front);
                path.push_back(f);
            }
            start=end;prev_t=t;
        }
        if(path.size()!=size_t(steps)+1) throw std::invalid_argument("Branch does not cover duration");
        return path;
    };

    // Missing IDs after a despawn are not a zero-acceleration observation.
    std::map<uint64_t,std::vector<double>> baseline;
    std::map<uint64_t,double> initial_v;
    for(const auto& v:snap.vehicles) {
        const auto b=snap.box(v);
        const double d=std::hypot(b.x-origin.x,b.y-origin.y);
        if(d<=200.) {
            initial_v[v.id]=v.v;
            baseline[v.id].assign(d<=120.?size_t(steps/25):0,NAN);
        }
    }
    const auto simulate=[&](const std::vector<BranchFrame>& path) {
        CityTraffic branch=snap;
        auto prev_v=initial_v;
        const bool present=!path.empty();
        std::vector<Mover> movers;
        if(present) {
            auto& m=movers.emplace_back();
            m.ego=true;m.length=ego_length;m.width=cfg_.trailer?ego_trailer_width:ego_width;m.back=back;
        }
        Json frames=Json::array();
        double induced=0,min_sep=INFINITY,first_col=-1;
        auto road=road_grade_;
        for(int step=1;step<=steps;++step) {
            const size_t i=size_t(step);
            if(present) branch_mover(movers.front(),path,i,graph_,plan,cfg_.traffic_params.ego_path_m);
            branch.step(control_dt,stamp+(step-1)*control_dt,movers);
            if(present && static_world_ && first_col<0) {
                const auto& f=path[i];
                const auto grade=road.update(f.x,f.y,f.z);
                if(static_contact(f.boxes,f.x,f.y,f.yaw,f.z,std::isfinite(grade)?grade:0)) first_col=step*control_dt;
            }
            const bool sample=step%25==0;
            if(!sample && (!present || first_col>=0)) continue;
            std::map<uint64_t,double> sampled_v;
            if(sample) frames.push_back(Json::array());
            for(const auto& v:branch.vehicles) {
                const auto b=branch.box(v);
                if(sample && initial_v.contains(v.id)) {
                    // Use realised motion over the same half-second interval as the World model.
                    sampled_v[v.id]=v.v;
                    const auto prev=prev_v.find(v.id);
                    const double a_real=prev==prev_v.end()?NAN:(v.v-prev->second)/.5;
                    auto& reference=baseline.at(v.id);
                    if(!reference.empty()) {
                        double& a_null=reference[i/25-1];
                        if(!present) a_null=a_real;
                        else if(std::isfinite(a_null) && std::isfinite(a_real))
                            induced=std::max(induced,a_null-a_real);
                    }
                    const double dx=b.x-origin.x,dy=b.y-origin.y;
                    frames.back().push_back(Json::array({v.id,c*dx+s*dy,c*dy-s*dx,wrap(b.yaw-origin.yaw),v.v,a_real,v.for_ego}));
                }
                if(!present || first_col>=0 || std::abs(b.z-path[i].z)>cfg_.traffic_params.level_dz_m) continue;
                const Box other{b.x,b.y,b.yaw,v.length,v.width};
                for(const auto& q:path[i].boxes) {
                    if(std::hypot(b.x-q[0],b.y-q[1])>min_sep+.5*(std::hypot(q[3],q[4])+std::hypot(v.length,v.width))) continue;
                    const Box body{q[0],q[1],q[2],q[3],q[4]};
                    min_sep=std::min(min_sep,box_distance(body,other));
                    if(first_col<0 && overlap(body,other)) first_col=step*control_dt;
                }
            }
            if(sample) prev_v.swap(sampled_v);
        }
        Json out={{"frames",std::move(frames)}};
        if(present) {
            out["collision"]=first_col>=0;
            out["first_col_s"]=first_col;
            out["min_sep_m"]=std::isfinite(min_sep)?min_sep:-1.;
            out["induced_decel"]=induced;
            out["courtesy"]=std::clamp((3.-induced)/2.,0.,1.);
        }
        return out;
    };
    Json result={{"t",round_to(stamp,.01)},{"pose",{origin.x,origin.y,origin.yaw}},
                 {"duration_s",duration_s},{"null",simulate({})},{"candidates",Json::array()}};
    for(const auto& rows:branches) result["candidates"].push_back(simulate(interpolate(rows)));
    return result;
}

void CitySim::advance_policy() {
    const auto now=std::llround(t_*1e9);
    const auto deliver=[this](auto answer){receive_policy(std::move(answer));};
    if(cfg_.in_process) policy_clock_.deliver_ready(now,deliver);
    else policy_clock_.advance(now,[this](const auto& scene){return ask_policy(scene);},deliver);
}

void CitySim::submit(nlohmann::json reply) {
    if(!cfg_.in_process || !requested()) throw std::logic_error("응답을 기다리는 정책 요청이 없습니다.");
    ++metrics_.policy_calls;
    policy_clock_.submit(std::move(reply));
    advance_policy();
}

nlohmann::json CitySim::ask_policy(const nlohmann::json& scene) {
    const auto t0=std::chrono::steady_clock::now();
    auto a=nlohmann::json::parse(policy_->ask(scene.dump()),nullptr,false);
    if(!a.is_object()) a=nlohmann::json::object();
    if(a.contains("policy_error")) throw std::runtime_error(a.at("policy_error").get<std::string>());
    const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
    if(metrics_.policy_calls==0) metrics_.policy_first_ms=ms;
    ++metrics_.policy_calls;metrics_.policy_ms+=ms;metrics_.policy_max_ms=std::max(metrics_.policy_max_ms,ms);
    if(a.contains("branches")) {
        if(!log_) throw std::runtime_error("Policy returned branches without --out");
        auto& stream=log_->branches;
        if(!stream.is_open()) {
            stream.exceptions(std::ios::failbit|std::ios::badbit);
            stream.open(std::filesystem::path(cfg_.out_dir)/"branches.jsonl",std::ios::binary);
        }
        const auto start=std::chrono::steady_clock::now();
        auto snapshot=run_branches(a.at("branches"),a.value("duration_s",8.));
        snapshot["branch_ms"]=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
        stream<<snapshot.dump()<<'\n';
    }
    return a;
}

void CitySim::receive_policy(PolicyClock::Answer answer) {
    auto& a=answer.reply;
    stack_turn_=a.value("stack",false);
    auto& state=planner_->answers;
    if(stack_turn_) {state={};planner_->core.receive_policy(nullptr);return;}
    neural::receive_policy(state,a,answer.pose,answer.stamp);
    planner_->core.receive_policy(state.invalid?nlohmann::json(nullptr):a);
}

void CitySim::run() {
    while(step()) {}
    finish();
}

void CitySim::finish() {
    // The resident worker closes this episode's logs before we publish metrics.json.
    if(policy_ && cfg_.traj_policy.starts_with("pipe:") && policy_->ask("")!="done")
        throw std::runtime_error("The resident policy did not finish the episode");
    if(stopped_) {stop_now_.duration=t_-stop_now_.t;metrics_.stops.push_back(stop_now_);stopped_=false;}
    for(auto& u:metrics_.turns) if(u.open) close_turn(u);
    metrics_.wall_s=std::chrono::duration<double>(std::chrono::steady_clock::now()-wall_start_).count();
    if(!log_) return;
    auto& L=*log_;auto& P=*planner_;
    // Samples with their whole future (C7 v2: every sample_step_s to sample_future_s, hitch included).
    const auto samples_start=std::chrono::steady_clock::now();
    if(cfg_.samples && !L.scenes.empty()) {
        std::ofstream out((std::filesystem::path(cfg_.out_dir)/"samples.jsonl").string(),std::ios::binary);
        const bool standing_after_arrival=metrics_.end_reason=="arrived";
        const auto at=[&](double t)->std::optional<Log::Trace> {
            if(L.trace.empty()) return std::nullopt;
            if(t>L.trace.back().t+1e-6) {
                if(!standing_after_arrival) return std::nullopt;
                auto p=L.trace.back();
                p.t=t;p.v=0;
                return p;
            }
            const auto it=std::lower_bound(L.trace.begin(),L.trace.end(),t,[](const Log::Trace& a,double v){return a.t<v-1e-6;});
            if(it==L.trace.end()) return std::nullopt;
            return *it;
        };
        const auto trace_index=[&](double t) {
            return size_t(std::lower_bound(L.trace.begin(),L.trace.end(),t,[](const Log::Trace& a,double v){return a.t<v-1e-6;})-L.trace.begin());
        };
        for(auto& [t,scene]:L.scenes) {
            const auto now=at(t);
            if(!now || !at(t+cfg_.sample_future_s)) continue;
            if(has_policy()) {
                const size_t i0=trace_index(t),i1=trace_index(t+cfg_.sample_future_s);
                bool all_stack=true;
                for(size_t i=i0;i<i1 && all_stack;++i) all_stack=L.trace[i].stack;
                if(!all_stack) continue;
                size_t i=i0;
                while(i>0 && L.trace[i-1].stack) --i;
                scene["stack_s"]=round_to(t-L.trace[i].t,.01);
            }
            const double c=std::cos(now->yaw),s=std::sin(now->yaw);
            auto future=nlohmann::json::array();
            const int n=int(std::lround(cfg_.sample_future_s/cfg_.sample_step_s));
            for(int k=1;k<=n;++k) {
                const double d=k*cfg_.sample_step_s;
                const auto p=at(t+d);
                if(!p) break;
                future.push_back({round_to(d,.01),round_to((p->x-now->x)*c+(p->y-now->y)*s,.01),round_to(-(p->x-now->x)*s+(p->y-now->y)*c,.01),
                                  round_to(std::remainder(p->yaw-now->yaw,2*std::numbers::pi),.0001),round_to(p->v,.01),round_to(p->hitch,.0001)});
            }
            scene["future"]=std::move(future);
            out<<scene.dump()<<"\n";++metrics_.samples_written;
        }
        write_samples_meta();
    }
    metrics_.samples_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-samples_start).count();
    nlohmann::json m;
    m["end_reason"]=metrics_.end_reason;
    m["drive_events"]=planner_->events;
    if(cfg_.closed_tolls) {
        const auto& b=metrics_.toll;
        m["toll"]={{"booth",b.number},{"manual",b.manual},{"wrong_booth",b.wrong_booth},
                   {"manual_delay_s",cfg_.manual_toll_delay_s},
                   {"press_mismatch",b.number>=0 && activate_presses()!=uint32_t(b.manual)},
                   {"unpaid_pass",b.unpaid_pass},{"booth_contact",b.booth_contact},{"toll_deadlock",b.toll_deadlock},
                   {"activate_presses",activate_presses()},{"post_toll_emergency",b.post_emergency},{"post_unconstrained",b.post_unconstrained},
                   {"request_s",b.request_s},{"open_s",b.open_s},{"passed_s",b.passed_s},
                   {"openings",b.openings},{"ai_openings",b.ai_openings},{"reclosures",b.reclosures}};
    }
    if(drive_) {
        const auto& q=metrics_.quality;
        const auto& lc=metrics_.lateral;
        m["driving_quality"]={{"open_s",q.open_s},{"slow_s",q.slow_s},{"open_m",q.open_m},{"target_m",q.target_m},
            {"launch_s",q.launch_s},{"launch_times_s",q.launch_times},
            {"launch_throttle",q.launch_frames?q.launch_throttle/q.launch_frames:0.},
            {"corner_open_s",q.corner_open_s},{"corner_hesitation",q.hesitations},
            {"lane_change_stats",{{"requested",q.requests},{"started",lc.changes_started},{"completed",lc.changes_done},
                {"interrupted",lc.changes_interrupted},{"withdrawn",q.withdrawn},{"pending",q.pending!=0}}}};
    }
    if(!metrics_.collision.is_null()) m["collision"]=metrics_.collision;
    if(static_world_) m["static_world"]={{"file",cfg_.static_world},{"objects",static_world_->objects().size()},{"near_grid",cfg_.near_grid},{"knocked",metrics_.knocked}};
    m["rig"]={{"trailer",cfg_.trailer},{"tag_down",cfg_.tag_down},{"mass_kg",cfg_.rig_mass_kg},{"start_gear",cfg_.start_gear},{"front_m",ego_front}};
    m["sim_s"]=round_to(metrics_.sim_s,.01);m["wall_s"]=round_to(metrics_.wall_s,.01);m["realtime_factor"]=round_to(metrics_.realtime_factor(),.01);
    m["distance_m"]=round_to(metrics_.distance_m,.1);m["mean_speed_kmh"]=round_to(metrics_.sim_s>0?metrics_.distance_m/metrics_.sim_s*3.6:0,.1);
    m["max_speed_kmh"]=round_to(metrics_.max_speed_mps*3.6,.1);m["min_accel_mps2"]=round_to(metrics_.min_accel_mps2,.01);
    m["collisions"]=metrics_.collisions;m["red_violations"]=metrics_.red_violations;
    m["max_acc_request_mps2"]=metrics_.max_acc_request;
    m["launch_blocks"]=metrics_.launch_blocks;m["acc_emergencies"]=metrics_.acc_emergencies;m["virtual_lead_range_m"]=cfg_.virtual_lead_range_m;
    m["stack_resumes"]=metrics_.stack_resumes;
    std::map<std::string,int> by_cause;double stopped_s=0;
    auto stops=nlohmann::json::array();
    for(const auto& s:metrics_.stops) {
        ++by_cause[s.cause];stopped_s+=s.duration;
        stops.push_back({{"t",round_to(s.t,.1)},{"x",round_to(s.x,.1)},{"y",round_to(s.y,.1)},{"duration_s",round_to(s.duration,.1)},{"cause",s.cause},
                         {"distance_m",round_to(s.distance_m,.1)},{"detail",s.detail}});
    }
    m["stops"]=metrics_.stops.size();m["stops_by_cause"]=by_cause;m["stopped_s"]=round_to(stopped_s,.1);m["stop_list"]=stops;
    m["ai"]={{"spawned",traffic_.spawned},{"despawned",traffic_.despawned},{"alive_end",traffic_.vehicles.size()},{"forced_goes",traffic_.forced_goes},
             {"red_passes",traffic_.red_passes},{"contacts",traffic_.ai_contacts}};
    if(recorded_) m["recorded_traffic"]={{"vehicles",recorded_.vehicles},{"delayed",recorded_.delayed.size()},{"max_delay_s",round_to(recorded_.max_delay_s,.01)},{"dropped",recorded_.dropped}};
    auto contacts=nlohmann::json::array();
    for(const auto& c:traffic_.contact_list)
        contacts.push_back({{"t",round_to(c.t,.1)},{"ids",{c.a,c.b}},{"x",round_to(c.x,.1)},{"y",round_to(c.y,.1)},{"lanes",{c.lane_a,c.lane_b}},{"why",{c.why_a,c.why_b}}});
    m["ai_contact_list"]=contacts;
    m["graph"]={{"lanes",graph_.lanes.size()},{"conflicts",graph_.conflicts.size()},{"dump_prefabs",graph_.dump_prefabs},{"geometric_conflicts",graph_.geometric_conflicts},{"completed_curves",graph_.completed_curves},
                {"signals",graph_.signals.size()},{"recorded_signal_plans",signals_.recorded()}};
    m["cost_ms"]={{"provider",round_to(metrics_.provider_ms,.1)},{"lateral",round_to(metrics_.lateral.lateral_ms,.1)},{"lcc_mpc",round_to(metrics_.lateral.mpc_ms,.1)},{"junction_turns",round_to(metrics_.lateral.junction_ms,.1)},{"planner",round_to(metrics_.planner_ms,.1)},{"traffic",round_to(metrics_.traffic_ms,.1)},{"acc_mpc",round_to(metrics_.acc_ms,.1)},
                    {"control_with_acc",round_to(metrics_.control_ms,.1)},{"ego_on_graph",round_to(metrics_.match_ms,.1)},{"logs",round_to(metrics_.log_ms,.1)}};
    m["counts"]={{"control_steps",metrics_.control_steps},{"planner_ticks",metrics_.planner_ticks},{"provider_calls",metrics_.provider_calls},{"lane_reloads",metrics_.lane_reloads},
                 {"planner_lane_loads",metrics_.planner_lane_loads}};
    m["provider_start_ms"]=round_to(metrics_.provider_start_ms,1);
    m["phase_ms"]={{"graph_load",round_to(graph_load_ms_,.1)},{"near",round_to(metrics_.near_ms,.1)},{"reset",round_to(metrics_.reset_ms,.1)},{"scene",round_to(metrics_.scene_ms,.1)},
                   {"policy_first",round_to(metrics_.policy_first_ms,.1)},{"samples",round_to(metrics_.samples_ms,.1)}};
    m["yield_intent"]={{"mode",cfg_.yield_intent},{"match",cfg_.intent_match},{"uid",cfg_.intent_uid},{"vehicles",cfg_.intent_vehicles},
                       {"junction_ticks",metrics_.intent_junction_ticks},{"differs_ticks",metrics_.intent_differs_ticks},
                       {"leaves_checked",metrics_.intent_leaves_checked},{"leaves_passed",metrics_.intent_leaves_passed},
                       {"passes_checked",metrics_.intent_passes_checked},{"passes_left",metrics_.intent_passes_left},
                       {"unresolved",intent_checks_.size()},{"wrong",metrics_.intent_wrong}};
    // The junction entry on C9 (junction_c9) and the turn predictor.
    m["make_room"]={{"on",cfg_.make_room},{"reverses",metrics_.make_room_reverses},{"planned_m",round_to(metrics_.make_room_m,.1)},
                    {"driven_m",round_to(metrics_.make_room_driven_m,.1)},{"stuck",metrics_.make_room_stuck},
                    {"cancelled",metrics_.make_room_cancelled},{"failed",metrics_.make_room_failed}};
    m["junction_c9"]={{"on",cfg_.junction_c9},{"turn_predictor",cfg_.turn_predictor},{"junction_ticks",metrics_.c9_junction_ticks},
                      {"slow_ticks",metrics_.c9_slow_ticks},{"creep_ticks",metrics_.c9_creep_ticks},{"defend_ticks",metrics_.c9_defend_ticks},
                      {"approach_ticks",metrics_.c9_approach_ticks},{"deadlock_ticks",metrics_.c9_deadlock_ticks},{"deadlocks",metrics_.c9_deadlocks}};
    {
        // The lateral measures (CityMetrics::Lateral).
        const auto& l=metrics_.lateral;
        auto e=l.error_m;std::sort(e.begin(),e.end());
        double sq=0;for(const float v:e) sq+=double(v)*v;
        const auto pct=[&](double q) {return e.empty()?0.0:double(e[std::min(e.size()-1,size_t(q*double(e.size())))]);};
        auto rates=l.steer_rate;std::sort(rates.begin(),rates.end());
        const auto rate_pct=[&](double q) {return rates.empty()?0.0:double(rates[std::min(rates.size()-1,size_t(q*double(rates.size())))]);};
        m["lateral"]={{"model",cfg_.lateral},{"junction_paths",cfg_.junction_paths},{"overtake_policy",P.c.overtake_policy},
                      {"error_rms_m",round_to(e.empty()?0:std::sqrt(sq/double(e.size())),.001)},{"error_p95_m",round_to(pct(.95),.001)},{"error_max_m",round_to(e.empty()?0:double(e.back()),.001)},
                      {"offset_max_m",round_to(l.offset_max_m,.001)},{"tractor_out_max_m",round_to(l.tractor_out_max_m,.01)},{"tractor_out_s",round_to(l.tractor_out_s,.1)},
                      {"trailer_lane_junction_max_m",round_to(l.trailer_lane_junction_max_m,.01)},{"trailer_lane_road_max_m",round_to(l.trailer_lane_road_max_m,.01)},
                      {"trailer_lane_s",round_to(l.trailer_lane_s,.1)},{"trailer_lane_junction_max_t",round_to(l.trailer_lane_junction_max_t,.1)},{"trailer_lane_road_max_t",round_to(l.trailer_lane_road_max_t,.1)},{"trailer_graph_max_t",round_to(l.trailer_graph_max_t,.1)},{"trailer_graph_max_m",round_to(l.trailer_graph_max_m,.01)},{"trailer_graph_s",round_to(l.trailer_graph_s,.1)},
                      {"lcc_search_s",round_to(l.lcc_search_s,.01)},{"saturated_s",round_to(l.saturated_s,.1)},{"max_hitch_deg",round_to(l.max_hitch_rad*180/std::numbers::pi,.1)},
                      {"max_wheel_deg",round_to(l.max_wheel_rad*180/std::numbers::pi,.1)},
                      {"steer_rate_p99",round_to(rate_pct(.99),.001)},{"steer_rate_max",round_to(rates.empty()?0:double(rates.back()),.001)},
                      {"mpc_frames",{{"off",l.mpc_status[0]},{"mpc",l.mpc_status[1]},{"qp_fallback",l.mpc_status[2]},{"low_speed",l.mpc_status[3]},{"bad_input",l.mpc_status[4]}}},
                      {"lane_changes",{{"started",l.changes_started},{"done",l.changes_done},{"interrupted",l.changes_interrupted}}},
                      {"lane_finds",l.lane_finds},{"lane_takeovers",l.lane_takeovers},{"samples",e.size()}};
        if(has_policy()) {m["lateral"]["lane_changes"]["kept_on_target"]=l.changes_kept;m["lateral"]["lanes_kept"]=l.lanes_kept;}
    }
    {
        // The turns (CityMetrics::Turn) with the truck's stops and the AI held by it in each one's time,
        // the AI held by the ego, the deadlocks, the injections. Distances in m, times in s; null: none.
        const auto num=[](double v,double step)->nlohmann::json {return std::isfinite(v)?nlohmann::json(round_to(v,step)):nlohmann::json();};
        auto turns=nlohmann::json::array();
        for(const auto& u:metrics_.turns) {
            auto waits=nlohmann::json::array();double wait_s=0,conflict_wait_s=0;
            for(const auto& s:metrics_.stops) {
                if(s.t<u.t_first-1e-6 || s.t>u.t_last+1e-6) continue;
                waits.push_back({{"t",round_to(s.t,.1)},{"duration_s",round_to(s.duration,.1)},{"cause",s.cause},{"detail",s.detail}});wait_s+=s.duration;
                if(s.cause=="turn conflict") conflict_wait_s+=s.duration;
            }
            int events=0,ai_stops=0,over2=0;double decel=0;
            for(const auto& e:metrics_.for_ego) {
                if(e.t0<u.t_first-1e-6 || e.t0>u.t_last+8+1e-6) continue;
                ++events;ai_stops+=e.stopped;over2+=e.max_decel>2;decel=std::max(decel,e.max_decel);
            }
            int locks=0;for(const auto& d:metrics_.deadlocks) locks+=d.t0>=u.t_first-1e-6 && d.t0<=u.t_last+8+1e-6;
            nlohmann::json enc{{"out_m",round_to(u.out_m,.01)},{"tractor_out_m",round_to(u.tractor_out_m,.01)},{"trailer_out_m",round_to(u.trailer_out_m,.01)},
                               {"others_m",round_to(u.others_m,.01)},{"oncoming_m",round_to(u.oncoming_m,.01)},{"others_s",round_to(u.others_s,.1)},{"t_in",num(u.t_in,.1)},{"t_out",num(u.t_out,.1)},
                               {"planned_out_m",num(u.planned_out_m,.01)},{"out_over_planned_m",num(u.out_m-u.planned_out_m,.01)},
                               {"planned_others_m",num(u.planned_others_m,.01)},{"others_over_planned_m",num(u.others_m-u.planned_others_m,.01)},
                               {"lane_tractor_out_m",round_to(u.lane_tractor_out_m,.01)},{"lane_trailer_out_m",round_to(u.lane_trailer_out_m,.01)},{"error_max_m",round_to(u.error_max_m,.001)},
                               {"min_distance_m",num(u.min_distance_m,.01)},{"distance_ai",u.distance_ai?nlohmann::json(u.distance_ai):nlohmann::json()},
                               {"time_gap_s",num(u.time_gap_s,.1)},{"gap_ai",u.gap_ai?nlohmann::json(u.gap_ai):nlohmann::json()},{"time_gap_grown_s",num(u.time_gap_grown_s,.1)},
                               {"inside_margin",u.inside_margin}};
            nlohmann::json r{{"prefab",u.prefab},{"s",round_to(u.s,.1)},{"s_end",round_to(u.s_end,.1)},{"t",{round_to(u.t_first,.1),round_to(u.t_last,.1)}},{"radius_m",num(u.radius_m,.01)},
                             {"encroach",enc},{"ai_for_ego",{{"events",events},{"stops",ai_stops},{"max_decel_mps2",round_to(decel,.01)},{"over_2",over2}}},
                             {"ego_waits",waits},{"wait_s",round_to(wait_s,.1)},{"conflict_wait_s",round_to(conflict_wait_s,.1)},{"deadlocks",locks}};
            if(!u.c9.is_null()) r["c9"]=u.c9;
            if(!u.own_ids.empty()) r["own_lanes"]=u.own_ids;
            turns.push_back(std::move(r));
        }
        m["turns"]=std::move(turns);
        int ai_stops=0,over2=0,injected=0;double decel=0;auto list=nlohmann::json::array();
        for(const auto& e:metrics_.for_ego) {
            ai_stops+=e.stopped;over2+=e.max_decel>2;injected+=e.injected;decel=std::max(decel,e.max_decel);
            list.push_back({{"id",e.id},{"source",e.source==2?"box":e.source==3?"sweep":e.source==4?"stop line":"yield"},{"t",{round_to(e.t0,.1),round_to(e.t1,.1)}},
                            {"max_decel_mps2",round_to(e.max_decel,.01)},{"stopped",e.stopped},{"injected",e.injected}});
        }
        m["ai_for_ego"]={{"events",metrics_.for_ego.size()},{"stops",ai_stops},{"slows",int(metrics_.for_ego.size())-ai_stops},{"max_decel_mps2",round_to(decel,.01)},{"over_2",over2},
                         {"over_3",metrics_.hard_brakes()},{"injected",injected},{"list",list}};
        auto locks=nlohmann::json::array();
        // Resolved (how, CityMetrics::Deadlock::end) and never resolved (still open at the end).
        std::map<std::string,int> resolved;int never=0;
        for(const auto& d:metrics_.deadlocks) {
            locks.push_back({{"t",{round_to(d.t0,.1),round_to(d.t1,.1)}},{"ai",d.ai},{"end",d.end.empty()?nlohmann::json():nlohmann::json(d.end)}});
            if(d.end.empty()) ++never;
            else ++resolved[d.end];
        }
        m["deadlocks"]={{"count",metrics_.deadlocks.size()},{"resolved",resolved},{"never_resolved",never},{"list",locks}};
        m["injections"]=metrics_.injections;
        m["ai"]["injected"]=traffic_.injected;m["ai"]["injected_gone"]=traffic_.injected_gone;
        // The AI's holds for the ego released and moved short of its path, and those rules' settings.
        m["ai"]["ego_releases"]=traffic_.ego_releases;m["ai"]["short_stops"]=traffic_.short_stops;
        const auto& tp=cfg_.traffic_params;
        m["ai_rules"]={{"road_speed",tp.road_speed},{"speed_basis_kmh",tp.speed_limit_kmh},
                       {"entry_radius_m",tp.entry_radius_m},{"exit_radius_m",tp.exit_radius_m},{"merge_headway_s",tp.merge_headway_s},
                       {"ego_game_timing",tp.ego_game_timing},{"ego_still_mps",tp.ego_still_mps},{"ego_far_m",tp.ego_far_m},{"ego_braking_mps2",tp.ego_braking_mps2},
                       {"ego_accel_mps2",tp.ego_accel_mps2},{"ego_vmax_mps",tp.ego_vmax_mps},{"ego_yield_margin_s",tp.ego_yield_margin_s},{"yield_margin_s",tp.yield_margin_s},
                       {"ego_shift",tp.ego_shift},{"stop_short",tp.stop_short},{"short_parallel_deg",tp.short_parallel_deg},{"short_pass_m",tp.short_pass_m},{"ego_path_m",tp.ego_path_m},{"short_decel_mps2",tp.short_decel_mps2},{"short_clear_m",tp.short_clear_m},{"wait_force_s",tp.wait_force_s},{"ego_force",tp.ego_force}};
        auto c=metrics_.prediction_call_ms;std::sort(c.begin(),c.end());
        m["cost_ms"]["prediction"]=round_to(metrics_.prediction_ms,.1);
        m["prediction_cost"]={{"turn_conflicts",cfg_.turn_conflicts},{"calls",c.size()},{"p99_ms",c.empty()?0.0:round_to(c[std::min(c.size()-1,size_t(.99*double(c.size())))],.001)},
                              {"max_ms",c.empty()?0.0:round_to(c.back(),.001)}};
        // Every span's C9 time per update (Frame::cost_ms; null: this L3 has no such field), the predictor asked
        // for ("": L3's default) and the time the deciding span was inside someone else's space.
        if(cfg_.turn_conflicts) {
            auto e=metrics_.span_cost_call_ms;std::sort(e.begin(),e.end());
            m["prediction_cost"]["predictor"]=cfg_.turn_predictor;
            m["prediction_cost"]["every_span"]=metrics_.span_cost_known?nlohmann::json{{"updates",e.size()},{"total_ms",round_to(metrics_.span_cost_ms,.1)},
                {"p99_ms",e.empty()?0.0:round_to(e[std::min(e.size()-1,size_t(.99*double(e.size())))],.001)},{"max_ms",e.empty()?0.0:round_to(e.back(),.001)}}:nlohmann::json();
            m["prediction_cost"]["inside_s"]=round_to(double(metrics_.inside_frames)*control_dt,.01);
        }
    }
    m["stubbed_nodes"]=planner_->stubbed;
    m["seed"]=cfg_.seed;
    m["execution"]={{"control",cfg_.control_mode()},{"ets2_parity",cfg_.ets2_parity},
                    {"policy_latency_ms",cfg_.policy_latency_ms},{"actuation_delay_ms",cfg_.actuation_delay_ms},
                    {"sample_every_s",cfg_.sample_every_s},{"driver_taps",false},{"rig",m["rig"]}};
    if(cfg_.policy_service_ns) {
        m["execution"]["policy_latency_ms"]=nullptr;
        m["execution"]["policy_service_samples"]=cfg_.policy_service_ns->size();
        m["execution"]["policy_service_used"]=policy_clock_.consumed;
    }
    if(cfg_.start_applied)
        m["execution"]["start_base"]={{"x",cfg_.start_x},{"y",cfg_.start_y},{"yaw_deg",cfg_.start_heading_deg},
            {"steering_applied",*cfg_.start_applied},{"speed_kmh",cfg_.start_speed_kmh}};
    if(cfg_.start_applied && cfg_.trailer) m["execution"]["start_base"]["hitch_deg"]=cfg_.start_hitch_deg;
    if(cfg_.speed_offset_percent) m["execution"]["speed_offset_percent"]=*cfg_.speed_offset_percent;
    if(cfg_.start_limit_kmh) m["execution"]["start_limit_kmh"]=*cfg_.start_limit_kmh;
    if(const auto& route=planner_->obs.nav_route) {
        const auto& goal=route->goal;
        m["goal_xy"]=goal;
        m["final_goal_distance_m"]=round_to(std::hypot(goal[0]-x_,goal[1]-y_),.1);
    }
    m["samples_written"]=metrics_.samples_written;
    if(has_policy()) {
        const auto& cmd=cfg_.traj_policy;
        m["policy"]={{"control","direct"},{"command",cmd.starts_with("pipe:")?cmd.substr(cmd.find(' ')+1):cmd},{"calls",metrics_.policy_calls},
                     {"ms",round_to(metrics_.policy_ms,.1)},{"max_ms",round_to(metrics_.policy_max_ms,.1)}};
    }
    m["actuation_delay_ms"]=cfg_.actuation_delay_ms;
    if(has_policy()) {
        m["policy"]["latency_ms"]=m["execution"]["policy_latency_ms"];
        m["policy"]["dropped"]=policy_clock_.dropped;
        for(const auto& [age,count]:planner_->age_ms) m["policy"]["age_ms"][std::to_string(age)]=count;
    }
    for(const auto& [why,count]:planner_->gates) m["policy"]["gate_frames"][neural::why_name(why)]=count;
    std::ofstream((std::filesystem::path(cfg_.out_dir)/"metrics.json").string(),std::ios::binary)<<m.dump(2)<<"\n";
    if(L.branches.is_open()) L.branches.close();
    L.episode.close();L.decisions.close();
}


// samples.meta.json next to samples.jsonl (C7 v2): the map, the seed, the commit, the spacings,
// the teacher (the behavior tree's SHA-256 and the planner's switches) and the lateral model. commit_dirty
// (not in the contract): the working tree had changes to tracked files when the samples were written.
void CitySim::write_samples_meta() const {
    const auto run=[](const std::string& command) {
        std::string out;
#ifdef _WIN32
        FILE* pipe=_popen(command.c_str(),"r");
#else
        FILE* pipe=popen(command.c_str(),"r");
#endif
        if(!pipe) return out;
        char buffer[256];
        while(std::fgets(buffer,sizeof buffer,pipe)) out+=buffer;
#ifdef _WIN32
        _pclose(pipe);
#else
        pclose(pipe);
#endif
        while(!out.empty() && (out.back()=='\n' || out.back()=='\r')) out.pop_back();
        return out;
    };
    std::string commit=cfg_.commit;bool dirty=!commit.empty() && cfg_.commit_dirty;
    const std::string repo=ETS2_REPO;
    if(commit.empty() && !repo.empty()) {
        commit=run("git -C \""+repo+"\" rev-parse HEAD 2>"+std::string(
#ifdef _WIN32
            "NUL"
#else
            "/dev/null"
#endif
            ));
        dirty=!run("git -C \""+repo+"\" status --porcelain --untracked-files=no 2>"+std::string(
#ifdef _WIN32
            "NUL"
#else
            "/dev/null"
#endif
            )).empty();
    }
    const auto tree_file=cfg_.behavior_tree.empty()?std::string(ETS2_BEHAVIOR_TREE):cfg_.behavior_tree;
    std::string tree_sha;
    try {tree_sha=sha256_hex(read_file(tree_file));} catch(const std::exception&) {}
    const auto& c=planner_->c;
    std::string lateral;
    if(drive_) {
        lateral="drive: drive_speed's lateral chain in gt_drive_node.cpp's order (the lane in use from the provider's three files every 0.25 s, "
                "the turn signal lane change with LaneMerge 0.9 m/s^2 and 4 s, junction turns with the speed cap"+std::string(cfg_.junction_paths?" and the wide turns":", no wide turns")+
                ", LCC MPC, VirtualEps, TruckPlant; overtake "+c.overtake_policy;
    } else lateral="snap: 차로 중심선을 따라 이동";
    nlohmann::json m;
    m["rig"]={{"trailer",cfg_.trailer},{"tag_down",cfg_.tag_down},{"mass_kg",cfg_.rig_mass_kg},
              {"front_m",ego_front},{"wheelbase_m",control_wheelbase},{"hitch_m",hitch_m_},{"l2_m",trailer_axle_m_}};
    m["actuation_delay_ms"]=cfg_.actuation_delay_ms;
    if(cfg_.policy_service_ns) {
        m["policy_latency_ms"]=nullptr;
        m["policy_service_samples"]=cfg_.policy_service_ns->size();
    } else m["policy_latency_ms"]=cfg_.policy_latency_ms;
    m["format"]="ets2-scene-samples";m["version"]=2;
    m["map"]=cfg_.map_name.empty()?std::filesystem::path(cfg_.graph_file).stem().string():cfg_.map_name;
    m["seed"]=cfg_.seed;m["commit"]=commit;m["commit_dirty"]=dirty;
    m["sample_every_s"]=cfg_.sample_every_s;m["future_step_s"]=cfg_.sample_step_s;m["future_s"]=cfg_.sample_future_s;
    m["past_step_s"]=cfg_.sample_past_step_s;m["past_s"]=cfg_.sample_past_s;
    m["teacher"]={{"behavior_xml_sha256",tree_sha},
                  {"options",{{"signals",cfg_.signals},{"barriers",cfg_.barriers},{"closed_tolls",cfg_.closed_tolls},{"destination",cfg_.destination},{"yields",cfg_.yields},{"stop_signs",cfg_.stop_signs},
                              {"turn_blinkers",cfg_.turn_blinkers},{"junction_speed_cap",cfg_.junction_cap},{"limit_preview",cfg_.limit_preview},{"junction_paths",cfg_.junction_paths},
                              {"overtake_policy",c.overtake_policy},{"yield_intent",cfg_.yield_intent},{"intent_match",cfg_.intent_match},{"set_speed_kmh",cfg_.set_speed_kmh},
                              {"driver_taps",false},{"traffic",cfg_.traffic}}}};
    m["lateral"]=lateral;
    std::ofstream((std::filesystem::path(cfg_.out_dir)/"samples.meta.json").string(),std::ios::binary)<<m.dump(2)<<"\n";
}

// FIPS 180-4 SHA-256.
std::string sha256_hex(const std::string& data) {
    static constexpr uint32_t k[64]{
        0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,
        0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
        0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,
        0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
        0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,
        0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2};
    uint32_t h[8]{0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19};
    std::string msg=data;
    const uint64_t bits=uint64_t(data.size())*8;
    msg.push_back(static_cast<char>(static_cast<unsigned char>(0x80u)));
    while(msg.size()%64!=56) msg.push_back(0);
    for(int i=7;i>=0;--i) msg.push_back(char((bits>>(i*8))&0xff));
    const auto rotr=[](uint32_t x,int n) {return (x>>n)|(x<<(32-n));};
    for(size_t off=0;off<msg.size();off+=64) {
        uint32_t w[64];
        for(int i=0;i<16;++i)
            w[i]=uint32_t(uint8_t(msg[off+size_t(4*i)]))<<24|uint32_t(uint8_t(msg[off+size_t(4*i+1)]))<<16|uint32_t(uint8_t(msg[off+size_t(4*i+2)]))<<8|uint32_t(uint8_t(msg[off+size_t(4*i+3)]));
        for(int i=16;i<64;++i) {
            const uint32_t s0=rotr(w[i-15],7)^rotr(w[i-15],18)^(w[i-15]>>3),s1=rotr(w[i-2],17)^rotr(w[i-2],19)^(w[i-2]>>10);
            w[i]=w[i-16]+s0+w[i-7]+s1;
        }
        uint32_t a=h[0],b=h[1],c=h[2],d=h[3],e=h[4],f=h[5],g=h[6],hh=h[7];
        for(int i=0;i<64;++i) {
            const uint32_t t1=hh+(rotr(e,6)^rotr(e,11)^rotr(e,25))+((e&f)^(~e&g))+k[i]+w[i];
            const uint32_t t2=(rotr(a,2)^rotr(a,13)^rotr(a,22))+((a&b)^(a&c)^(b&c));
            hh=g;g=f;f=e;e=d+t1;d=c;c=b;b=a;a=t1+t2;
        }
        h[0]+=a;h[1]+=b;h[2]+=c;h[3]+=d;h[4]+=e;h[5]+=f;h[6]+=g;h[7]+=hh;
    }
    char out[65];
    for(int i=0;i<8;++i) std::snprintf(out+i*8,9,"%08x",h[i]);
    return std::string(out,64);
}

} // namespace city
