#include "city/city_sim.hpp"
#include "control/acc_leads.hpp"
#include "control/acc_mpc.hpp"
#include "control/curve_speed.hpp"
#include "control/junction_turn.hpp"
#include "control/lead_selection.hpp"
#include "control/lead_tracker.hpp"
#include "control/speed_limit_preview.hpp"
#include "control/stop_point.hpp"
#include "planning/behavior.hpp"
#include "planning/planner_debug.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <numbers>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>

#ifndef ETS2_BEHAVIOR_TREE
#define ETS2_BEHAVIOR_TREE ""
#endif

namespace city {

namespace {
constexpr double control_dt=.02;
constexpr int planner_every=5;              // 10 Hz
constexpr double provider_period=.5;        // the live provider's --period-s
constexpr double planner_lane_period=1.0;   // planner_node reads the lane files once a second
// The ego (sim.hpp's EgoGeometry): drive axle reference point, front bumper 5.2 m ahead, a 13.6 m
// semitrailer behind the hitch.
constexpr double ego_front=5.2,ego_rear_overhang=1.0,ego_width=2.5;
constexpr double ego_hitch=.478,ego_trailer_axle=7.851,ego_trailer_front=1.2,ego_trailer_length=13.6,ego_trailer_width=2.55;
constexpr double ego_length=ego_front+ego_hitch+ego_trailer_length-ego_trailer_front;   // front bumper to trailer rear
// drive_speed's settings (control/parameters.hpp defaults).
constexpr double lateral_acceleration=2,curve_deceleration=.45,time_gap=1.3,stop_margin=2,limit_tolerance=.09,limit_margin=.3;

std::string read_file(const std::string& path) {
    std::ifstream in(path,std::ios::binary);
    if(!in) throw std::runtime_error("Cannot open "+path);
    std::stringstream s;s<<in.rdbuf();return s.str();
}
std::string side_file(const std::string& path,const char* side) {
    const auto dot=path.rfind('.');
    return path.substr(0,dot)+"."+side+(dot==std::string::npos?"":path.substr(dot));
}
std::optional<LanePath> read_lane(const std::string& file) {
    try {return LanePath(file);} catch(const std::exception&) {return std::nullopt;}
}
struct Box {double x,y,yaw,length,width;};
bool overlap(const Box& a,const Box& b) {
    const double ax[2][2]{{std::cos(a.yaw),std::sin(a.yaw)},{-std::sin(a.yaw),std::cos(a.yaw)}};
    const double bx[2][2]{{std::cos(b.yaw),std::sin(b.yaw)},{-std::sin(b.yaw),std::cos(b.yaw)}};
    const double dx=b.x-a.x,dy=b.y-a.y;
    const double* axes[4]{ax[0],ax[1],bx[0],bx[1]};
    for(const double* n:axes) {
        const double ra=a.length/2*std::abs(ax[0][0]*n[0]+ax[0][1]*n[1])+a.width/2*std::abs(ax[1][0]*n[0]+ax[1][1]*n[1]);
        const double rb=b.length/2*std::abs(bx[0][0]*n[0]+bx[0][1]*n[1])+b.width/2*std::abs(bx[1][0]*n[0]+bx[1][1]*n[1]);
        if(std::abs(dx*n[0]+dy*n[1])>ra+rb) return false;
    }
    return true;
}
const char* stop_name(int reason) {
    switch(reason) {
    case 1: return "traffic light";case 2: return "barrier";case 3: return "destination";case 4: return "junction yield";case 5: return "stop sign";
    default: return "none";
    }
}
double round_to(double v,double step) {return std::round(v/step)*step;}
} // namespace

// The planner and drive_speed's state.
struct CitySim::Planner {
    planning::Context c;
    BT::BehaviorTreeFactory factory;BT::Tree tree;
    std::vector<std::string> stubbed;
    double next_lanes=0;
    // drive_speed: the followed lane, its file's events, the junction cap, the stop point, the lead, the ACC.
    std::optional<LanePath> lane;
    std::vector<SpeedLimitEvent> limits;double start_limit=NAN;
    std::vector<junction_turn::Span> spans;
    std::unique_ptr<junction_turn::Turns> turns;
    StopPointState stops;
    LeadTracker tracker;LeadTracker::Lead lead;
    // Which lead the ACC gets and its resume out of HOLD (control/acc_leads.hpp, as drive_speed).
    acc_leads::LeadChoice choice;acc_leads::HoldRelease release;
    AccMpc acc;uint8_t acc_mode=0;
    std::optional<uint64_t> lead_id;
    int lever=0;                       // the turn signal lever the planner commands
    std::string lane_problem;
    std::string last_decision;
    std::string lane_stamp;            // sizes and times of the lane files last parsed
    std::string ego_stamp;             // drive_speed's lane file, the same
};

struct CitySim::Log {
    std::ofstream episode,decisions,planner_debug;
    double next=0,next_sample=0;
    struct Trace {double t,x,y,yaw,v;};
    std::vector<Trace> trace;          // every 0.1 s
    std::vector<std::pair<double,nlohmann::json>> scenes;
};

CitySim::CitySim(CityConfig config):cfg_(std::move(config)) {
    graph_=Graph::load(cfg_.graph_file,cfg_.junction_dump,cfg_.complete_prefabs);
}

CitySim::~CitySim()=default;

int CitySim::stop_reason() const {return planner_?planner_->c.stop_in_force().reason:0;}
const planning::YieldDecision& CitySim::yield_decision() const {return planner_->c.yield_stop;}
const planning::YieldDecision& CitySim::yield_other() const {return planner_->c.yield_other;}
std::string CitySim::decision() const {return planner_?planner_->c.decision:"";}

void CitySim::reset() {
    signals_.reset(graph_,cfg_.seed,cfg_.signal_plans);
    planner_=std::make_unique<Planner>();
    auto& P=*planner_;
    auto& c=P.c;
    c.overtake_policy="confirm";   // no lane change executor in this first version
    c.signals=cfg_.signals;c.barriers=cfg_.barriers;c.destination_stops=cfg_.destination;c.yields=cfg_.yields;c.stop_signs=cfg_.stop_signs;
    c.turn_blinkers=cfg_.turn_blinkers;c.commands_signal=true;
    c.yield_settings.junction_speed_cap=cfg_.junction_cap;
    {
        const auto use=planning::intent_use_from(cfg_.yield_intent);
        const auto match=planning::intent_match_from(cfg_.intent_match);
        if(!use) throw std::runtime_error("yield intent must be off, shadow or on");
        if(!match) throw std::runtime_error("intent match must be auto, uid or position");
        c.yield_settings.intent=*use;c.yield_settings.intent_match=*match;
    }
    planning::register_nodes(P.factory,c);
    const auto tree_file=cfg_.behavior_tree.empty()?std::string(ETS2_BEHAVIOR_TREE):cfg_.behavior_tree;
    const auto xml=read_file(tree_file);
    // Nodes this build does not know become conditions that fail (as sim.cpp does).
    static const std::set<std::string> structural{"root","BehaviorTree","TreeNodesModel","include","SubTree"};
    const std::regex tag(R"(<\s*([A-Za-z_][A-Za-z0-9_]*)([^>]*)>)"),attribute(R"(([A-Za-z_][A-Za-z0-9_]*)\s*=)");
    for(auto it=std::sregex_iterator(xml.begin(),xml.end(),tag);it!=std::sregex_iterator();++it) {
        const std::string name=(*it)[1],attributes=(*it)[2];
        if(structural.count(name) || P.factory.manifests().count(name)) continue;
        BT::PortsList ports;
        for(auto a=std::sregex_iterator(attributes.begin(),attributes.end(),attribute);a!=std::sregex_iterator();++a) {
            const std::string port=(*a)[1];
            if(port!="name" && port!="ID" && port[0]!='_') ports.insert(BT::InputPort<BT::AnyTypeAllowed>(port));
        }
        P.factory.registerSimpleCondition(name,[](BT::TreeNode&) {return BT::NodeStatus::FAILURE;},ports);
        P.stubbed.push_back(name);
    }
    P.tree=P.factory.createTreeFromText(xml);
    t_=0;frame_=0;done_=false;metrics_={};stopped_=false;hold_since_=-1;free_since_=-1;tap_until_=-1;launch_block_until_=-1;travelled_=0;moving_since_=-1;off_strip_since_=-1;failed_taps_=0;tap_x_=tap_y_=NAN;
    c1_lane_=-1;c1_plan_.clear();c1_back_.clear();last_front_s_=NAN;
    start_pose();
    // Lane files.
    if(!cfg_.static_lane_file.empty()) lanes_=std::make_unique<StaticLaneSource>(cfg_.static_lane_file);
    else {
        ProviderLaneSource::Options o;
        o.dotnet=cfg_.dotnet;o.dll=cfg_.provider_dll;o.game=cfg_.game_dir;o.route_file=cfg_.route_file;
        o.out_file=(std::filesystem::path(cfg_.work_dir)/"lane"/"follow-lane.json").string();
        o.log_file=(std::filesystem::path(cfg_.work_dir)/"provider.log").string();
        lanes_=std::make_unique<ProviderLaneSource>(o);
    }
    {
        const auto t0=std::chrono::steady_clock::now();
        provider_update();
        metrics_.provider_start_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
        metrics_.provider_ms=0;metrics_.provider_calls=0;
    }
    if(!P.lane) throw std::runtime_error("No lane file at the start ("+P.lane_problem+")");
    lane_s_=P.lane->project(x_,y_).s;
    match_c1();
    // Destination: the planner's route end (world.hpp RouteGoal) along the strip's route lanes.
    if(cfg_.route_goal) {
        planning::RouteGoal goal;
        // The route polyline: the ego's C1 plan walked to the strip's end.
        std::vector<int> chain=c1_plan_;
        for(int guard=0;guard<4000 && !chain.empty();++guard) {
            const auto& last=graph_.lanes[size_t(chain.back())];
            int best=-1;
            for(const int n:last.next)
                if(graph_.lanes[size_t(n)].route_item && !graph_.lanes[size_t(n)].player_blocked() &&
                   (best<0 || std::abs(graph_.lanes[size_t(n)].turn_deg)<std::abs(graph_.lanes[size_t(best)].turn_deg))) best=n;
            if(best<0 || std::find(chain.begin(),chain.end(),best)!=chain.end()) break;
            chain.push_back(best);
        }
        for(const int l:chain) for(const auto& p:graph_.lanes[size_t(l)].points) goal.polyline.push_back({p.x,p.y});
        if(std::isfinite(cfg_.goal_x) && std::isfinite(cfg_.goal_y)) goal.goal={cfg_.goal_x,cfg_.goal_y};
        else {
            // goal_back_m before the polyline's end.
            double left=cfg_.goal_back_m;size_t i=goal.polyline.size()-1;
            while(i>0 && left>0) {left-=std::hypot(goal.polyline[i][0]-goal.polyline[i-1][0],goal.polyline[i][1]-goal.polyline[i-1][1]);--i;}
            goal.goal=goal.polyline[i];
            goal.polyline.resize(i+1);
        }
        if(goal.polyline.size()>=2) c.w.route_goal=goal;
    }
    traffic_.reset(&graph_,&signals_,cfg_.traffic_params,cfg_.seed);
    if(cfg_.traffic) traffic_.populate(ego_movers());
    else {auto p=cfg_.traffic_params;p.spawn=false;traffic_.reset(&graph_,&signals_,p,cfg_.seed);}
    objects_.clear();traffic_.objects(x_,y_,300,objects_);
    // Logs.
    log_.reset();
    if(!cfg_.out_dir.empty()) {
        std::filesystem::create_directories(cfg_.out_dir);
        log_=std::make_unique<Log>();
        log_->episode.open((std::filesystem::path(cfg_.out_dir)/"episode.jsonl").string(),std::ios::binary);
        log_->decisions.open((std::filesystem::path(cfg_.out_dir)/"decisions.jsonl").string(),std::ios::binary);
        if(cfg_.planner_debug) log_->planner_debug.open((std::filesystem::path(cfg_.out_dir)/"planner_debug.jsonl").string(),std::ios::binary);
    }
    // The trace also for the intent's self-check (check_intents).
    c.trace=cfg_.planner_debug || c.yield_settings.intent!=planning::YieldSettings::Intent::Off;
    intent_checks_.clear();intent_keys_.clear();
    plan_tick();
    wall_start_=std::chrono::steady_clock::now();
}

// The yield's intent verdicts against what the AI then does (P1-17), each planner tick: every vehicle the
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
    const auto p=graph_.at(best.lane,best.s);
    x_=p.x;y_=p.y;z_=p.z;yaw_=graph_.heading(best.lane,best.s);
    v_=cfg_.start_speed_kmh/3.6;a_=0;hitch_=0;
}

void CitySim::provider_update() {
    auto& P=*planner_;
    const auto t0=std::chrono::steady_clock::now();
    try {
        lanes_->update(x_,y_,z_,yaw_);
    } catch(const std::exception& e) {P.lane_problem=e.what();throw;}
    metrics_.provider_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
    ++metrics_.provider_calls;
    reload_ego_lane();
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
        if(P.lane && stamp==P.ego_stamp) return;
        P.ego_stamp=stamp;
    }
    nlohmann::json data;
    try {std::ifstream in(file);if(!in) {P.lane_problem="no lane file";return;}in>>data;}
    catch(const std::exception& e) {P.lane_problem=e.what();return;}
    const long long path=data.value("path_id",0LL),revision=data.value("revision",0LL);
    bool replaced=false;
    if(P.lane && P.lane->path_id==path) {
        if(revision>P.lane->revision) {
            try {P.lane->extend(file);} catch(const std::exception&) {P.lane.reset();}
        }
    }
    if(!P.lane || P.lane->path_id!=path) {
        auto lane=read_lane(file);
        if(!lane) {P.lane_problem="lane file unreadable";return;}
        P.lane=std::move(lane);replaced=true;++metrics_.lane_reloads;
        P.turns=std::make_unique<junction_turn::Turns>();
        lane_s_=P.lane->project(x_,y_).s;
        P.start_limit=data.contains("speed_limit_mps") && data.at("speed_limit_mps").is_number()?data.at("speed_limit_mps").get<double>():NAN;
    }
    P.lane->progress=lane_s_;P.lane->tracked=true;
    // The events of the file for drive_speed (speed limits, junction spans), this path only.
    const auto events=data.value("events",nlohmann::json::array());
    P.limits=speed_limit_events(events);
    P.spans=junction_turn::span_events(events);
    (void)replaced;
    P.lane_problem.clear();
}

// The planner's lane files, as planner_node.cpp reads them (once a second).
static void load_planner_lanes(planning::Context& c,const std::string& path_file) {
    auto& w=c.w;
    w.lane=read_lane(path_file);w.left=read_lane(side_file(path_file,"left"));w.right=read_lane(side_file(path_file,"right"));
    w.route.clear();w.lights.clear();w.left_lights.clear();w.right_lights.clear();
    w.barriers.clear();w.left_barriers.clear();w.right_barriers.clear();w.lane_end_reason.clear();
    w.junctions.clear();w.left_junctions.clear();w.right_junctions.clear();w.conflicts.clear();w.speed_limits.clear();
    try {
        std::ifstream input(path_file);
        const auto data=nlohmann::json::parse(input);
        if(data.contains("end_reason") && data.at("end_reason").is_string()) w.lane_end_reason=data.at("end_reason").get<std::string>();
        for(const auto& e:data.value("events",nlohmann::json::array())) {
            if(e.value("type","")=="route_lane_mismatch")
                w.route.push_back({e.value("s",0.0),e.value("lanes_ok",std::vector<int>{}),e.value("lane",0)});
            else if(auto light=planning::traffic_light_event(e)) w.lights.push_back(std::move(*light));
            else if(auto barrier=planning::barrier_event(e)) w.barriers.push_back(std::move(*barrier));
            else if(auto junction=planning::junction_event(e)) w.junctions.push_back(std::move(*junction));
            else if(auto conflict=planning::conflict_event(e)) w.conflicts.push_back(std::move(*conflict));
            else if(auto limit=speed_limit_event(e)) w.speed_limits.push_back(*limit);
        }
        std::stable_sort(w.speed_limits.begin(),w.speed_limits.end(),[](const SpeedLimitEvent& a,const SpeedLimitEvent& b) {return a.s<b.s;});
    } catch(const std::exception&) {}
    if(w.lane) planning::junction_conflict_stops(w.junctions,w.conflicts,*w.lane,c.junction_stop_settings);
    for(const char* side:{"left","right"}) {
        auto& lights=side[0]=='l'?w.left_lights:w.right_lights;
        auto& barriers=side[0]=='l'?w.left_barriers:w.right_barriers;
        auto& junctions=side[0]=='l'?w.left_junctions:w.right_junctions;
        const auto& lane=side[0]=='l'?w.left:w.right;
        if(!lane) continue;
        try {
            std::ifstream input(side_file(path_file,side));
            const auto data=nlohmann::json::parse(input);
            if(data.value("path_id",0LL)!=lane->path_id) continue;
            std::vector<planning::Conflict> conflicts;
            for(const auto& e:data.value("events",nlohmann::json::array())) {
                if(auto light=planning::traffic_light_event(e)) lights.push_back(std::move(*light));
                else if(auto barrier=planning::barrier_event(e)) barriers.push_back(std::move(*barrier));
                else if(auto junction=planning::junction_event(e)) junctions.push_back(std::move(*junction));
                else if(auto conflict=planning::conflict_event(e)) conflicts.push_back(std::move(*conflict));
            }
            planning::junction_conflict_stops(junctions,conflicts,*lane,c.junction_stop_settings);
        } catch(const std::exception&) {}
    }
}

// The C1 lanes under the ego's front bumper and its plan ahead: the lanes whose centre lines follow
// the ego's lane file (the provider's path is made of the same lanes).
void CitySim::match_c1() {
    const auto& lane=planner_->lane;
    if(!lane) return;
    const double fx=x_+ego_front*std::cos(yaw_),fy=y_+ego_front*std::sin(yaw_);
    const double from=lane->progress;
    // How well a C1 lane follows the ego's path: the largest distance of two of its points (2 and 6 m
    // in, or its end) from the path ahead.
    const auto score=[&](int c,double s0) {
        double worst=0;
        const auto& L=graph_.lanes[size_t(c)];
        for(const double d:{2.0,6.0}) {
            const auto p=graph_.at(c,std::min(L.length,s0+d));
            worst=std::max(worst,lane->project(p.x,p.y,std::max(0.0,from-5),from+80).d);
        }
        return worst;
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
    if(c1_lane_>=0) {
        for(int k=0;k<6;++k) {
            const auto& L=graph_.lanes[size_t(c1_lane_)];
            const auto h=graph_.project(c1_lane_,fx,fy,c1_s_-5,c1_s_+40);
            if(h.d<2.5 && h.s<L.length-.05) {c1_s_=h.s;found=true;break;}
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
        int best=-1;double best_sc=1e9,best_s=0;
        for(const auto& h:graph_.near(fx,fy,4)) {
            if(std::abs(std::remainder(h.heading-yaw_,2*std::numbers::pi))>.6) continue;
            const double sc=score(h.lane,h.s)+h.d;
            if(sc<best_sc) {best_sc=sc;best=h.lane;best_s=h.s;}
        }
        if(best>=0 && best_sc<3) {
            if(best!=c1_lane_) {c1_back_.clear();for(const int p:graph_.lanes[size_t(best)].prev) {c1_back_.push_back(p);break;}}
            c1_lane_=best;c1_s_=best_s;found=true;
        } else {c1_lane_=-1;c1_plan_.clear();return;}
    }
    // z for the provider's placement.
    z_=graph_.at(c1_lane_,c1_s_).z;
    // The plan ahead (150 m).
    c1_plan_={c1_lane_};
    double ahead=graph_.lanes[size_t(c1_lane_)].length-c1_s_;
    while(ahead<150 && c1_plan_.size()<64) {
        double sc;const int n=best_next(c1_plan_.back(),sc);
        if(n<0 || sc>2.5 || std::find(c1_plan_.begin(),c1_plan_.end(),n)!=c1_plan_.end()) break;
        c1_plan_.push_back(n);ahead+=graph_.lanes[size_t(n)].length;
    }
}

std::vector<Mover> CitySim::ego_movers() const {
    std::vector<Mover> out;
    if(c1_lane_<0) return out;
    Mover m;m.id=0;m.ego=true;m.plan=c1_plan_;m.s=c1_s_;m.v=v_;m.length=ego_length;m.width=ego_trailer_width;m.back=c1_back_;
    m.waiting=v_<.5;
    {
        const double c=std::cos(yaw_),n=std::sin(yaw_),ty=yaw_-hitch_;
        const double mid=(ego_front-ego_rear_overhang)/2;
        m.boxes.push_back({x_+mid*c,y_+mid*n,yaw_,ego_front+ego_rear_overhang,ego_width});
        const double kx=x_-ego_hitch*c,ky=y_-ego_hitch*n,back=ego_trailer_length/2-ego_trailer_front;
        m.boxes.push_back({kx-back*std::cos(ty),ky-back*std::sin(ty),ty,ego_trailer_length,ego_trailer_width});
    }
    out.push_back(std::move(m));
    return out;
}

bool CitySim::collides() const {
    const double c=std::cos(yaw_),n=std::sin(yaw_),ty=yaw_-hitch_;
    const double mid=(ego_front-ego_rear_overhang)/2;
    const Box tractor{x_+mid*c,y_+mid*n,yaw_,ego_front+ego_rear_overhang,ego_width};
    const double kx=x_-ego_hitch*c,ky=y_-ego_hitch*n,back=ego_trailer_length/2-ego_trailer_front;
    const Box trailer{kx-back*std::cos(ty),ky-back*std::sin(ty),ty,ego_trailer_length,ego_trailer_width};
    for(const auto& o:objects_) {
        if(std::hypot(o.x-x_,o.y-y_)>40) continue;
        const Box b{o.x,o.y,o.yaw,o.length,o.width};
        if(overlap(tractor,b) || overlap(trailer,b)) return true;
    }
    return false;
}

// An AI vehicle's plan as the game's intent would give it (world.hpp's AiIntent, core 0.69.0's rules):
// segment 0 is the road (the road lanes between two prefabs, joined) or the prefab part (a prefab's
// junction lanes in a row) the vehicle's front is on, from its start; then its plan in such segments,
// at most 8. A part's map uid is its prefab's, a road's the smallest of its lanes' items (both 0 without
// intent_uid); its map nodes are its first lane's entry and its last lane's exit node (the dump's
// map_index, -1 inside); its curves are its lanes' curve numbers. Slots: the dump's intersection records
// on its junction lanes in path order, at most 8, without the ones it has passed: on lanes behind it, and
// on its current lane those whose span (the radius before the record's point, docs/34) its front has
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
    w.t=t_;
    w.acc=w.lcc=true;w.set_speed=cfg_.set_speed_kmh/3.6;w.grade=0;
    w.x=x_;w.y=y_;w.z=z_;w.yaw=yaw_;w.speed=v_;
    const bool real_lead=P.lead.valid && P.lead.id!=stop_point_lead_id && P.lead.id!=lane_end_lead_id;
    w.lead=real_lead;w.lead_gap=real_lead?P.lead.gap_m:0;w.lead_speed=real_lead?P.lead.speed_mps:0;w.lead_id=real_lead?P.lead.id:0;
    w.change_interrupted=0;w.change_request=0;w.change_active=0;
    w.signal=P.lever;w.signal_by=P.lever?2:0;w.signal_cancelled=false;
    w.gap_front_m=ego_front;w.gap_rear_m=15;
    w.objects=objects_;w.parked.clear();w.traffic_age_s=0;w.blocked_m=NAN;
    // The AI's intent (P1-17), as the core publishes it: the nearest intent_vehicles vehicles.
    w.intents.clear();w.intents_known=false;
    if(c.yield_settings.intent!=planning::YieldSettings::Intent::Off) {
        std::vector<std::pair<double,size_t>> order;
        for(size_t i=0;i<traffic_.vehicles.size();++i) {
            const auto b=traffic_.box(traffic_.vehicles[i]);
            order.push_back({std::hypot(b.x-x_,b.y-y_),i});
        }
        const size_t n=std::min(order.size(),cfg_.intent_vehicles);
        std::partial_sort(order.begin(),order.begin()+ptrdiff_t(n),order.end());
        for(size_t k=0;k<n;++k) w.intents.push_back(ai_intent(traffic_.vehicles[order[k].second]));
        w.intents_known=true;
    }
    // The lane files once a second, as planner_node; parsed again only when one of them changed (the
    // same World as reading them anew).
    if(t_>=P.next_lanes) {
        P.next_lanes=t_+planner_lane_period;
        const auto path=lanes_->path_file();
        std::string stamp;
        for(const auto& f:{path,side_file(path,"left"),side_file(path,"right")}) {
            std::error_code e;
            const auto size=std::filesystem::file_size(f,e);
            const auto time=std::filesystem::last_write_time(f,e);
            stamp+=std::to_string(e?0:size)+":"+std::to_string(e?0:time.time_since_epoch().count())+";";
        }
        if(stamp!=P.lane_stamp) {P.lane_stamp=stamp;load_planner_lanes(c,path);++metrics_.planner_lane_loads;}
    }
    if(w.lane) w.path_s=w.lane->start_s+w.lane->project(x_,y_).s;
    // The game's limit now: the last speed_limit event the front bumper passed on drive_speed's lane,
    // else the file's limit at its first point.
    double limit=P.start_limit;
    if(P.lane) {
        const double front_s=P.lane->start_s+P.lane->progress+ego_front;
        for(const auto& e:P.limits) if(e.s<=front_s) limit=e.limit_mps;
    }
    w.speed_limit_mps=std::isfinite(limit)?limit:NAN;
    const auto entries=signals_.entries(t_,x_,y_,700);
    w.semaphores_age_s=0;w.semaphores_reach_m=INFINITY;
    planning::join_semaphores(w.lights,entries);
    planning::join_barriers(w.barriers,entries,w.lane,c.barrier_settings.match_m);
    planning::join_conflict_signals(w.conflicts,entries);
    c.begin();
    P.tree.tickOnce();
    c.end();
    if(c.yield_settings.intent!=planning::YieldSettings::Intent::Off && (c.yield_stop.junction || c.yield_other.junction)) {
        ++metrics_.intent_junction_ticks;
        if(c.yield_stop.stop!=c.yield_other.stop) ++metrics_.intent_differs_ticks;
    }
    check_intents();
    // The stop point drive_speed gets.
    if(auto stop=planning::stop_output(c)) {
        StopPointState::Stop m;
        m.path_id=stop->path_id;m.s=stop->s;m.reason=stop->reason;m.prefab_uid=stop->prefab_uid;m.number=stop->number;
        m.other_path_id=stop->other_path_id;m.other_s=stop->other_s;
        P.stops.receive(m,t_);
    }
    // The lever: the planner's command (-2/2 for a junction's turn press the lever too).
    const int command=planning::turn_signal_command(c);
    P.lever=(command>0)-(command<0);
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
    // The planner's debug record (planner_debug.hpp) on ticks with a junction watched (planner_debug option).
    if(log_ && log_->planner_debug.is_open() && (c.yield_stop.junction || c.yield_other.junction)) {
        auto record=planning::debug::planner_debug(c);
        record["sim_t"]=round_to(t_,.01);
        log_->planner_debug<<record.dump()<<"\n";
    }
    metrics_.planner_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
}

// drive_speed's longitudinal chain and the kinematic truck, one 50 Hz frame.
void CitySim::control() {
    auto& P=*planner_;
    if(!P.lane) return;
    auto& lane=*P.lane;
    lane.progress=lane_s_;lane.tracked=true;
    double speed_target=cfg_.set_speed_kmh/3.6;
    const double limit=planner_->c.w.speed_limit_mps;
    if(std::isfinite(limit) && limit>0) speed_target=std::min(speed_target,limit*(1+limit_tolerance)-limit_margin);
    double lead_gap=INFINITY,lead_ahead=INFINITY,lead_speed=0;std::optional<uint64_t> lead_id;
    const double front_offset=ego_front;
    // Junction speed cap (cap only, no wide turns).
    junction_turn::Frame junction;
    if(cfg_.junction_cap && P.turns) {
        junction_turn::Inputs in;
        in.t=t_;in.front_m=ego_front;in.speed=v_;in.deceleration=curve_deceleration;in.cap=true;in.paths=false;
        in.actors=&objects_;in.stop_s=NAN;
        junction=P.turns->update(lane,P.spans,in);
    }
    speed_target=std::min(speed_target,curve_speed(lane,lane_s_,lateral_acceleration,curve_deceleration));
    if(cfg_.junction_cap && junction.cap<speed_target) speed_target=junction.cap;
    double cruise_target=speed_target;
    const double remaining=lane.points.back().s-lane_s_;
    // The lane end and the planner's stop point are stopped virtual leads (the nearer of the two), given
    // to the ACC by drive_speed's rules (control/acc_leads.hpp: within the ACC's follow range, within the
    // creep limit while launching out of HOLD). virtual_lead_range_m > 0 (the P3-3a workaround before
    // those rules) drops them beyond that distance too; starts out of HOLD that one of them would have
    // blocked then are counted (launch_blocks).
    const double far=cfg_.virtual_lead_range_m;
    bool dropped_far=false;
    const bool lane_end_far=far>0 && remaining>far;
    dropped_far|=lane_end_far;
    if(!lane_end_far) {const auto end=lane_end_lead(remaining);lead_gap=end.gap;lead_id=lane_end_lead_id;lead_speed=0;lead_ahead=end.ahead;}
    if(cfg_.limit_preview) {
        LimitPreviewSettings s;s.tolerance=limit_tolerance;s.margin_mps=limit_margin;
        const auto preview=limit_preview(P.limits,lane.start_s+lane_s_+front_offset,lane.start_s+lane_s_,s);
        speed_target=std::min(speed_target,preview.cap);cruise_target=std::min(cruise_target,preview.cap);
    }
    const double path_s=lane.start_s+lane_s_;
    const auto stop_frame=P.stops.update(t_,std::optional<long long>(lane.path_id),path_s,travelled_);
    if(stop_frame.ahead || stop_frame.s) {
        const double line_s=stop_frame.ahead?path_s+*stop_frame.ahead:*stop_frame.s;
        const auto line=stop_line_lead(line_s-path_s,front_offset,stop_margin);
        if(far>0 && line_s-path_s>far) dropped_far=true;
        else if(line.gap<lead_gap) {lead_gap=line.gap;lead_id=stop_point_lead_id;lead_speed=0;lead_ahead=line.ahead;}
    }
    if(lead_id && !acc_leads::lead_given(lead_gap,0,v_,P.acc_mode,time_gap)) {lead_id.reset();lead_gap=lead_ahead=INFINITY;}
    // The nearest vehicle (a stopped one by the same rules), then that or the virtual lead, whichever
    // asks for the lower speed.
    const LeadFollowing follow{true,front_offset,v_,3.7,5,time_gap,.5};
    auto found=select_lead(objects_,{&lane,true,lane.offset(x_,y_,lane_s_),x_,y_,yaw_,0,NAN},follow,{speed_target,std::nullopt,INFINITY,INFINITY,0});
    if(found.id && !acc_leads::lead_given(found.gap,found.speed,v_,P.acc_mode,time_gap)) {found.id.reset();found.gap=found.ahead=INFINITY;found.combination=0;}
    const double vehicle_accel=found.id && P.lead.valid && P.lead.id==*found.id?P.lead.accel_mps2:0;
    if(P.choice.update(found.id?found.gap:INFINITY,found.speed,vehicle_accel,lead_id?lead_gap:INFINITY,time_gap)) {
        found.id=lead_id;found.gap=lead_gap;found.ahead=lead_ahead;found.speed=0;found.combination=0;
    }
    P.lead=P.tracker.update(found.id,found.gap,found.speed,t_,{},found.combination);
    P.lead_id=found.id;
    // drive_speed's resume out of HOLD once what the truck stopped for has gone.
    const auto release=P.release.update({t_,P.acc_mode,P.lead.valid,P.lead.valid?P.lead.gap_m:INFINITY,P.lead.speed_mps,
                                         P.stops.active() && !(stop_frame.ahead || stop_frame.s)});
    if(release.released) {
        ++metrics_.stack_resumes;
        if(log_) log_->decisions<<nlohmann::json{{"t",round_to(t_,.01)},{"event","acc resume"},{"why",release.why},{"gap_stop_m",round_to(release.gap_stop,.1)}}.dump()<<"\n";
    }
    // The simulated driver's tap out of HOLD: in HOLD for over a second with no stop point holding the
    // truck and the lead (if any) moving away or far, for the driver's reaction time (1 s, P1-12: before
    // it the tap came in the same frame as drive_speed's own resume), and drive_speed has not resumed.
    bool tap=false;
    if(cfg_.driver_taps && P.acc_mode==AccMpc::Hold) {
        if(hold_since_<0) hold_since_=t_;
        // A stop point that holds the truck (its line just ahead); a farther one (the stop in force
        // switched to the next, the destination) holds nothing.
        const bool stop_hold=found.id && *found.id==stop_point_lead_id && found.gap<15;
        const bool lane_end=found.id && *found.id==lane_end_lead_id && remaining<15;
        const bool lead_gone=!P.lead.valid || P.lead.speed_mps>1.0 || P.lead.gap_m>12;
        const bool free=t_-hold_since_>1.0 && !stop_hold && !lane_end && lead_gone && !release.resume && !stop_frame.resume;
        if(!free) free_since_=-1; else if(free_since_<0) free_since_=t_;
        if(free && t_-free_since_>=1.0 && tap_until_<t_) {
            tap_until_=t_+.3;++metrics_.driver_taps;
            if(log_) log_->decisions<<nlohmann::json{{"t",round_to(t_,.01)},{"event","driver tap"},{"hold_s",round_to(t_-hold_since_,.1)},
                                                     {"lead",P.lead.valid?nlohmann::json{P.lead.id==stop_point_lead_id?-1:P.lead.id==lane_end_lead_id?-2:(long long)P.lead.id,round_to(P.lead.gap_m,.1),round_to(P.lead.speed_mps,.1)}:nlohmann::json()},
                                                     {"release_held",P.release.held()}}.dump()<<"\n";
            // Taps that do not get the truck going (the ACC drops back from GO to STOP with a stopped
            // lead ahead, at any distance): after five in a row the episode is over (stuck).
            if(std::hypot(x_-tap_x_,y_-tap_y_)<.5) ++failed_taps_; else failed_taps_=0;
            tap_x_=x_;tap_y_=y_;
            if(failed_taps_>=5) {done_=true;metrics_.end_reason="stuck";}
        }
    } else hold_since_=free_since_=-1;
    tap=t_<tap_until_;
    AccMpc::Input in;
    in.enable=true;in.set_speed_mps=cruise_target;in.time_gap_s=time_gap;in.ego_speed_mps=v_;in.ego_accel_mps2=a_;
    in.lead_valid=P.lead.valid;in.lead_gap_m=P.lead.gap_m;in.lead_speed_mps=P.lead.speed_mps;in.lead_accel_mps2=P.lead.accel_mps2;
    // A 12-speed gearbox's gear and engine speed by road speed (the allocator inverts the throttle
    // map with them): about 2.2 m/s per gear, 700-1600 rpm.
    const int gear=std::clamp(1+int(v_/2.2),1,12);
    in.resume=stop_frame.resume || release.resume || tap;
    // Counted when the ACC has no lead at all now: drive_speed's far virtual lead would be its lead.
    if(in.resume && dropped_far && P.acc_mode==AccMpc::Hold && !found.id && t_>=launch_block_until_) {
        ++metrics_.launch_blocks;launch_block_until_=t_+1;
    }in.gear=gear;in.engine_rpm=std::clamp(700+(v_-(gear-1)*2.2)/2.2*900,700.0,1800.0);in.mass_prior_kg=0;
    const auto a0=std::chrono::steady_clock::now();
    const auto& out=P.acc.update(in,t_);
    metrics_.acc_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-a0).count();
    if(out.mode==AccMpc::Emergency && P.acc_mode!=AccMpc::Emergency) ++metrics_.acc_emergencies;
    P.acc_mode=out.mode;
    P.stops.holding(out.mode==AccMpc::Hold && found.id && *found.id==stop_point_lead_id);
    // The plant (longitudinal_test.cpp's): the acceleration follows the request with a 0.4 s lag;
    // below 2 m/s and while holding, from the pedals as that test's low speed plant (the
    // gearbox's idle creep 14 kN on 20.3 t while rolling without throttle, 8.1 m/s^2 per unit of
    // brake, 1.2 per unit of throttle): the controller holds the truck with the brake, not with a_des.
    double target=out.a_des_mps2;
    if(v_<2 || out.mode==AccMpc::Hold) {
        const double creep=v_>.05 && out.throttle==0?14000/20300.0:0;
        target=out.throttle*1.2-out.brake*8.1+creep;
    }
    a_+=(target-a_)*control_dt/.4;
    v_=std::max(0.0,v_+a_*control_dt);
    if(v_==0) a_=std::max(0.0,a_);
    metrics_.min_accel_mps2=std::min(metrics_.min_accel_mps2,a_);
    // Kinematic: the drive axle on the smoothed lane; the trailer's hitch angle.
    const double ds=v_*control_dt;
    lane_s_+=ds;travelled_+=ds;metrics_.distance_m+=ds;
    const auto l=lane.local(lane_s_);
    const double yaw_rate=std::remainder(l.heading-yaw_,2*std::numbers::pi)/control_dt;
    hitch_+=(yaw_rate-(v_*std::sin(hitch_)-ego_hitch*yaw_rate*std::cos(hitch_))/ego_trailer_axle)*control_dt;
    x_=l.x;y_=l.y;yaw_=yaw_+yaw_rate*control_dt;
    lane.progress=lane_s_;
    metrics_.max_speed_mps=std::max(metrics_.max_speed_mps,v_);
    // The lane end held: the drive ends (drive_speed releases control there).
    if(out.mode==AccMpc::Hold && found.id && *found.id==lane_end_lead_id && remaining<10) {done_=true;metrics_.end_reason="lane_end";}
}

void CitySim::measure_stops() {
    auto& c=planner_->c;
    if(moving_since_<0 && v_>1.5) moving_since_=t_;
    if(!stopped_ && v_<.3 && moving_since_>=0) {
        stopped_=true;
        stop_now_={};stop_now_.t=t_;stop_now_.x=x_;stop_now_.y=y_;
        const auto stop=c.stop_in_force();
        const auto& lead=planner_->lead;
        const bool real_lead=lead.valid && lead.id!=stop_point_lead_id && lead.id!=lane_end_lead_id && lead.gap_m<15;
        if(stop.reason && std::isfinite(stop.distance_m) && stop.distance_m<12 && !real_lead) {
            stop_now_.cause=stop_name(stop.reason);stop_now_.distance_m=stop.distance_m;
            stop_now_.detail=c.decision;
        } else if(real_lead) {
            stop_now_.cause="vehicle ahead";stop_now_.distance_m=lead.gap_m;
            std::string why;
            for(const auto& v:traffic_.vehicles) if(v.id==lead.id) why=v.why;
            stop_now_.detail="lead "+std::to_string(lead.id)+(why.empty()?"":" ("+why+")")+(stop.reason?std::string("; planner stop: ")+stop_name(stop.reason):"");
        } else if(planner_->lane && planner_->lane->points.back().s-lane_s_<12) stop_now_.cause="lane end";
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
    if(frame_>0 && std::fmod(t_+1e-9,provider_period)<control_dt-1e-9) {
        try {provider_update();} catch(const std::exception&) {done_=true;metrics_.end_reason="provider_error: "+P.lane_problem;return false;}
    }
    const auto c0=std::chrono::steady_clock::now();
    control();
    const auto c1=std::chrono::steady_clock::now();
    match_c1();
    const auto t0=std::chrono::steady_clock::now();
    metrics_.control_ms+=std::chrono::duration<double,std::milli>(c1-c0).count();
    metrics_.match_ms+=std::chrono::duration<double,std::milli>(t0-c1).count();
    traffic_.step(control_dt,t_,ego_movers());
    objects_.clear();traffic_.objects(x_,y_,300,objects_);
    metrics_.traffic_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
    t_+=control_dt;++frame_;++metrics_.control_steps;metrics_.sim_s=t_;
    if(collides()) {++metrics_.collisions;done_=true;metrics_.end_reason="collision";}
    if(frame_%planner_every==0) plan_tick();
    measure_stops();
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
    if(t_>=cfg_.episode_s-1e-9 && !done_) {done_=true;metrics_.end_reason="timeout";}
    return !done_;
}

void CitySim::write_log() {
    auto& L=*log_;auto& P=*planner_;
    if(int(std::lround(t_*100))%10==0) L.trace.push_back({t_,x_,y_,yaw_,v_});
    if(cfg_.samples && t_+1e-9>=L.next_sample) {L.next_sample+=cfg_.sample_every_s;sample_scene();}
    if(t_+1e-9<L.next) return;
    L.next+=cfg_.log_dt;
    nlohmann::json r;
    r["t"]=round_to(t_,.01);
    const auto stop=P.c.stop_in_force();
    r["ego"]={round_to(x_,.01),round_to(y_,.01),round_to(yaw_,.0001),round_to(v_,.01),round_to(a_,.01),round_to(hitch_,.0001)};
    r["stop"]={stop.reason,std::isfinite(stop.distance_m)?round_to(stop.distance_m,.1):-1.0};
    r["lead"]=P.lead.valid?nlohmann::json{P.lead.id==stop_point_lead_id?-1:P.lead.id==lane_end_lead_id?-2:(long long)P.lead.id,round_to(P.lead.gap_m,.1),round_to(P.lead.speed_mps,.1)}:nlohmann::json();
    r["lever"]=P.lever;
    r["acc"]={P.acc_mode,round_to(P.acc.output().throttle,.001),round_to(P.acc.output().brake,.001),round_to(P.acc.output().a_des_mps2,.01)};
    auto ai=nlohmann::json::array();
    for(const auto& v:traffic_.vehicles) {
        const auto b=traffic_.box(v);
        if(std::hypot(b.x-x_,b.y-y_)>cfg_.log_radius_m) continue;
        ai.push_back({v.id,round_to(b.x,.01),round_to(b.y,.01),round_to(b.yaw,.001),round_to(v.length,.01),round_to(v.width,.01),round_to(v.v,.01),v.waiting?(v.why.rfind("yield",0)==0?2:1):0,
                      graph_.lanes[size_t(v.plan[0])].id,round_to(v.s,.01),v.why});
    }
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

// A training scene now (the ego frame: x forward from the drive axle, y left), its future added at
// the end (finish).
void CitySim::sample_scene() {
    auto& P=*planner_;
    if(!P.lane) return;
    const double c=std::cos(yaw_),s=std::sin(yaw_);
    const auto local=[&](double x,double y) {return std::array<double,2>{round_to((x-x_)*c+(y-y_)*s,.01),round_to(-(x-x_)*s+(y-y_)*c,.01)};};
    nlohmann::json scene;
    scene["t"]=round_to(t_,.01);
    scene["ego"]={{"v",round_to(v_,.01)},{"a",round_to(a_,.01)},{"hitch",round_to(hitch_,.0001)},{"set_speed",cfg_.set_speed_kmh/3.6},
                  {"speed_limit",std::isfinite(P.c.w.speed_limit_mps)?P.c.w.speed_limit_mps:-1.0},{"lever",P.lever}};
    auto path=nlohmann::json::array();
    for(double d=-20;d<=120;d+=2) {
        if(lane_s_+d<0 || lane_s_+d>P.lane->points.back().s) continue;
        const auto p=P.lane->at(lane_s_+d);
        path.push_back(local(p.x,p.y));
    }
    scene["route"]=std::move(path);
    auto objects=nlohmann::json::array();
    for(const auto& o:objects_) {
        if(std::hypot(o.x-x_,o.y-y_)>cfg_.sample_radius_m) continue;
        const auto p=local(o.x,o.y);
        objects.push_back({p[0],p[1],round_to(std::remainder(o.yaw-yaw_,2*std::numbers::pi),.001),round_to(o.speed,.01),round_to(o.length,.01),round_to(o.width,.01)});
    }
    scene["objects"]=std::move(objects);
    const auto stop=P.c.stop_in_force();
    scene["stop"]={{"reason",stop.reason},{"distance_m",std::isfinite(stop.distance_m)?round_to(stop.distance_m,.1):-1.0}};
    auto lights=nlohmann::json::array();
    for(const auto& l:P.c.w.lights) {
        const double d=l.s-(P.c.w.path_s+ego_front);
        if(d<-5 || d>250) continue;
        lights.push_back({round_to(d,.1),l.known?int(l.state):-1,std::isfinite(l.time_remaining_s)?round_to(l.time_remaining_s,.1):-1.0});
    }
    scene["lights"]=std::move(lights);
    scene["decision"]=P.c.decision;
    log_->scenes.push_back({t_,std::move(scene)});
}

void CitySim::run() {
    while(step()) {}
    finish();
}

void CitySim::finish() {
    if(stopped_) {stop_now_.duration=t_-stop_now_.t;metrics_.stops.push_back(stop_now_);stopped_=false;}
    metrics_.wall_s=std::chrono::duration<double>(std::chrono::steady_clock::now()-wall_start_).count();
    if(!log_) return;
    auto& L=*log_;
    // Samples with their whole future.
    if(cfg_.samples && !L.scenes.empty()) {
        std::ofstream out((std::filesystem::path(cfg_.out_dir)/"samples.jsonl").string(),std::ios::binary);
        const auto at=[&](double t)->std::optional<Log::Trace> {
            if(L.trace.empty() || t>L.trace.back().t+1e-6) return std::nullopt;
            const auto it=std::lower_bound(L.trace.begin(),L.trace.end(),t,[](const Log::Trace& a,double v){return a.t<v-1e-9;});
            if(it==L.trace.end()) return std::nullopt;
            return *it;
        };
        long long written=0;
        for(auto& [t,scene]:L.scenes) {
            const auto now=at(t);
            if(!now || !at(t+cfg_.sample_future_s)) continue;
            const double c=std::cos(now->yaw),s=std::sin(now->yaw);
            auto future=nlohmann::json::array();
            for(double d=cfg_.sample_step_s;d<=cfg_.sample_future_s+1e-9;d+=cfg_.sample_step_s) {
                const auto p=at(t+d);
                future.push_back({round_to(d,.01),round_to((p->x-now->x)*c+(p->y-now->y)*s,.01),round_to(-(p->x-now->x)*s+(p->y-now->y)*c,.01),
                                  round_to(std::remainder(p->yaw-now->yaw,2*std::numbers::pi),.0001),round_to(p->v,.01)});
            }
            scene["future"]=std::move(future);
            out<<scene.dump()<<"\n";++written;
        }
    }
    nlohmann::json m;
    m["end_reason"]=metrics_.end_reason;
    m["sim_s"]=round_to(metrics_.sim_s,.01);m["wall_s"]=round_to(metrics_.wall_s,.01);m["realtime_factor"]=round_to(metrics_.realtime_factor(),.01);
    m["distance_m"]=round_to(metrics_.distance_m,.1);m["mean_speed_kmh"]=round_to(metrics_.sim_s>0?metrics_.distance_m/metrics_.sim_s*3.6:0,.1);
    m["max_speed_kmh"]=round_to(metrics_.max_speed_mps*3.6,.1);m["min_accel_mps2"]=round_to(metrics_.min_accel_mps2,.01);
    m["collisions"]=metrics_.collisions;m["red_violations"]=metrics_.red_violations;m["driver_taps"]=metrics_.driver_taps;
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
    auto contacts=nlohmann::json::array();
    for(const auto& c:traffic_.contact_list)
        contacts.push_back({{"t",round_to(c.t,.1)},{"ids",{c.a,c.b}},{"x",round_to(c.x,.1)},{"y",round_to(c.y,.1)},{"lanes",{c.lane_a,c.lane_b}},{"why",{c.why_a,c.why_b}}});
    m["ai_contact_list"]=contacts;
    m["graph"]={{"lanes",graph_.lanes.size()},{"conflicts",graph_.conflicts.size()},{"dump_prefabs",graph_.dump_prefabs},{"geometric_conflicts",graph_.geometric_conflicts},{"completed_curves",graph_.completed_curves},
                {"signals",graph_.signals.size()},{"recorded_signal_plans",signals_.recorded()}};
    m["cost_ms"]={{"provider",round_to(metrics_.provider_ms,.1)},{"planner",round_to(metrics_.planner_ms,.1)},{"traffic",round_to(metrics_.traffic_ms,.1)},{"acc_mpc",round_to(metrics_.acc_ms,.1)},
                    {"control_with_acc",round_to(metrics_.control_ms,.1)},{"ego_on_graph",round_to(metrics_.match_ms,.1)},{"logs",round_to(metrics_.log_ms,.1)}};
    m["counts"]={{"control_steps",metrics_.control_steps},{"planner_ticks",metrics_.planner_ticks},{"provider_calls",metrics_.provider_calls},{"lane_reloads",metrics_.lane_reloads},
                 {"planner_lane_loads",metrics_.planner_lane_loads}};
    m["provider_start_ms"]=round_to(metrics_.provider_start_ms,1);
    m["yield_intent"]={{"mode",cfg_.yield_intent},{"match",cfg_.intent_match},{"uid",cfg_.intent_uid},{"vehicles",cfg_.intent_vehicles},
                       {"junction_ticks",metrics_.intent_junction_ticks},{"differs_ticks",metrics_.intent_differs_ticks},
                       {"leaves_checked",metrics_.intent_leaves_checked},{"leaves_passed",metrics_.intent_leaves_passed},
                       {"passes_checked",metrics_.intent_passes_checked},{"passes_left",metrics_.intent_passes_left},
                       {"unresolved",intent_checks_.size()},{"wrong",metrics_.intent_wrong}};
    m["stubbed_nodes"]=planner_->stubbed;
    m["seed"]=cfg_.seed;
    std::ofstream((std::filesystem::path(cfg_.out_dir)/"metrics.json").string(),std::ios::binary)<<m.dump(2)<<"\n";
    L.episode.close();L.decisions.close();
}

} // namespace city
