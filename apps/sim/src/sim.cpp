#include "sim.hpp"
#include "control/lane_gap.hpp"
#include "control/lateral_controller.hpp"
#include "control/lead_selection.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <random>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>

#ifndef ETS2_BEHAVIOR_TREE
#define ETS2_BEHAVIOR_TREE ""
#endif

namespace sim {

namespace {
constexpr double control_dt=.02;
constexpr int planner_every=5;   // 10 Hz

LaneChangeRequest::Clock::time_point time_point(double t) {
    using Clock=LaneChangeRequest::Clock;
    return Clock::time_point(std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(t)));
}

std::string read_file(const std::string& path) {
    std::ifstream in(path,std::ios::binary);
    if(!in) throw std::runtime_error("Cannot open behavior tree "+path);
    std::stringstream text;text<<in.rdbuf();
    return text.str();
}

// Oriented boxes overlap (separating axis test).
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
} // namespace

const char* action_name(int action) {
    static const char* names[ActionCount]{"keep","change_left","change_right","speed_up","speed_down","gap_shorter","gap_longer"};
    return action>=0 && action<ActionCount?names[action]:"invalid";
}

Scenario preset(int id,uint64_t seed) {
    Scenario s;
    switch(id) {
    case 0: break;
    case 1: s.lanes=2;break;
    case 2: s.lanes=4;s.traffic_params.density_per_km_lane=16;break;
    case 3: s.traffic=false;break;
    case 4: {
        std::mt19937_64 rng(seed^0xA5A5A5A55A5A5A5Aull);
        s.lanes=std::uniform_int_distribution<int>(2,4)(rng);
        s.curves=std::bernoulli_distribution(.7)(rng);
        s.traffic_params.density_per_km_lane=std::uniform_real_distribution<double>(4,18)(rng);
        s.traffic_params.truck_share=std::uniform_real_distribution<double>(.15,.5)(rng);
        s.ego_lane=std::uniform_int_distribution<int>(0,std::min(1,s.lanes-1))(rng);
        s.set_speed_kmh=5*std::uniform_int_distribution<int>(14,18)(rng);
        s.ego_speed_kmh=s.set_speed_kmh-std::uniform_real_distribution<double>(0,15)(rng);
        break;
    }
    default: throw std::runtime_error("Unknown scenario "+std::to_string(id));
    }
    return s;
}

struct Sim::Tree {BT::BehaviorTreeFactory factory;BT::Tree tree;};

Sim::Sim(Config config):config_(std::move(config)) {
    ctx_.overtake_policy=config_.overtake_policy;
    if(config_.policy!=Policy::BehaviorTree) return;
    if(config_.behavior_tree.empty()) config_.behavior_tree=ETS2_BEHAVIOR_TREE;
    tree_=std::make_unique<Tree>();
    planning::register_nodes(tree_->factory,ctx_);
    const auto xml=read_file(config_.behavior_tree);
    // A node this build does not know (the tree file is edited without a rebuild, and the drive
    // stack grows) becomes a condition that fails: its branch never holds. Listed in stubbed_.
    static const std::set<std::string> structural{"root","BehaviorTree","TreeNodesModel","include","SubTree"};
    const std::regex tag(R"(<\s*([A-Za-z_][A-Za-z0-9_]*)([^>]*)>)"),attribute(R"(([A-Za-z_][A-Za-z0-9_]*)\s*=)");
    for(auto it=std::sregex_iterator(xml.begin(),xml.end(),tag);it!=std::sregex_iterator();++it) {
        const std::string name=(*it)[1],attributes=(*it)[2];
        if(structural.count(name) || tree_->factory.manifests().count(name)) continue;
        BT::PortsList ports;
        for(auto a=std::sregex_iterator(attributes.begin(),attributes.end(),attribute);a!=std::sregex_iterator();++a) {
            const std::string port=(*a)[1];
            if(port!="name" && port!="ID" && port[0]!='_') ports.insert(BT::InputPort<BT::AnyTypeAllowed>(port));
        }
        tree_->factory.registerSimpleCondition(name,[](BT::TreeNode&) {return BT::NodeStatus::FAILURE;},ports);
        stubbed_.push_back(name);
    }
    tree_->tree=tree_->factory.createTreeFromText(xml);
}

Sim::~Sim()=default;

void Sim::reset(uint64_t seed,const Scenario& scenario) {
    scenario_=scenario;
    if(scenario_.lanes<1 || scenario_.lanes>4) throw std::runtime_error("lanes must be 1 to 4");
    road_=std::make_unique<Road>(RoadSpec{scenario_.lanes,scenario_.road_length_m,scenario_.curves,seed});
    auto params=scenario_.traffic_params;params.spawn=params.spawn && scenario_.traffic;
    traffic_.reset(road_.get(),params,seed);
    acc_=std::make_unique<AccMpc>();
    tracker_.reset();lead_={};lane_change_=LaneChangeRequest{};merge_.reset();
    ctx_=planning::Context{};ctx_.overtake_policy=config_.overtake_policy;
    if(tree_) tree_->tree.haltTree();
    lane_=std::clamp(scenario_.ego_lane,0,scenario_.lanes-1);
    s_=scenario_.ego_start_s;d_=Road::center(lane_);v_=scenario_.ego_speed_kmh/3.6;a_=0;hitch_=0;
    yaw_=road_->ref(s_).heading;
    const auto p=road_->point(s_,d_);x_=p[0];y_=p[1];
    set_speed_=scenario_.set_speed_kmh/3.6;time_gap_=scenario_.time_gap_s;
    signal_=0;intent_=0;intent_since_=0;t_=0;frame_=0;done_=false;metrics_={};
    rebuild_windows(s_-200);
    const auto q=ctx_.w.lane->track(x_,y_);lane_s_=q.s;lane_offset_=q.offset;on_lane_=true;
    update_ego_agent();
    if(scenario_.traffic) traffic_.fill(ego_agent_);
    refresh();
}

void Sim::refresh() {
    objects_.clear();
    traffic_.objects(s_-scenario_.objects_back_m,s_+scenario_.objects_front_m,objects_);
    build_world();
    obs_.resize(obs_size);
    observe(ctx_.w,ctx_,{lane_,scenario_.lanes,time_gap_},obs_.data());
    compute_mask();
}

void Sim::rebuild_windows(double from) {
    window_from_=std::max(0.0,from);
    const double to=window_from_+1200;
    const int n=scenario_.lanes;
    ctx_.w.lane=road_->window(lane_,window_from_,to);
    ctx_.w.left.reset();ctx_.w.right.reset();
    if(lane_+1<n) ctx_.w.left=road_->window(lane_+1,window_from_,to);
    if(lane_-1>=0) ctx_.w.right=road_->window(lane_-1,window_from_,to);
}

Sim::Ego Sim::ego() const {
    return {s_,d_,x_,y_,yaw_,v_,a_,hitch_,ego_agent_.s,ego_agent_.s-ego_agent_.length,ego_agent_.d_rear};
}

void Sim::update_ego_agent() {
    const double c=std::cos(yaw_),n=std::sin(yaw_),ty=yaw_-hitch_;
    const auto front=road_->frenet(x_+geometry_.front*c,y_+geometry_.front*n,s_+geometry_.front);
    const double kx=x_-geometry_.hitch*c,ky=y_-geometry_.hitch*n,back=geometry_.trailer_length-geometry_.trailer_front;
    const auto rear=road_->frenet(kx-back*std::cos(ty),ky-back*std::sin(ty),s_-geometry_.hitch-back);
    auto& e=ego_agent_;
    e.ego=true;e.id=0;e.s=front[0];e.d=front[1];e.d_rear=rear[1];e.length=front[0]-rear[0];e.width=geometry_.trailer_width;
    e.v=v_;e.a=a_;e.lane=lane_;e.target=-1;
    e.idm={std::max(1.0,set_speed_),time_gap_,5,.5,1.5};
}

void Sim::apply(int action) {
    const double kmh=1/3.6;
    switch(action) {
    case Keep: break;
    case ChangeLeft: case ChangeRight: {
        const int side=action==ChangeLeft?-1:1;
        if(intent_!=side) {intent_=side;intent_since_=t_;}
        break;
    }
    case SpeedUp: set_speed_=std::min(scenario_.set_speed_max_kmh*kmh,set_speed_+scenario_.set_speed_step_kmh*kmh);break;
    case SpeedDown: set_speed_=std::max(scenario_.set_speed_min_kmh*kmh,set_speed_-scenario_.set_speed_step_kmh*kmh);break;
    case GapShorter: time_gap_=std::max(scenario_.time_gap_min_s,time_gap_-scenario_.time_gap_step_s);break;
    case GapLonger: time_gap_=std::min(scenario_.time_gap_max_s,time_gap_+scenario_.time_gap_step_s);break;
    default: throw std::runtime_error("Unknown action "+std::to_string(action));
    }
}

void Sim::control_step() {
    const double dt=control_dt;
    const auto now=time_point(t_);
    // The provider's rolling lane files: a new window once well into this one (not mid-merge,
    // whose s is the followed window's).
    if(!merge_ && s_>window_from_+400) {
        rebuild_windows(s_-200);
        const auto q=ctx_.w.lane->track(x_,y_);lane_s_=q.s;
    }
    // ---- The turn signal lane change, as gt_drive_node.cpp: the lever (the planner's command,
    // the assistance's own signal), checked while LCC steers on the followed lane with the truck on
    // it; the side lane and the truck's place on it (the reference point), then the gap.
    std::optional<LanePath> target;LateralController::Output to{};
    const auto change=lane_change_.update(signal_,now,true,!merge_ && on_lane_,signal_!=0,
        [&](int side) {
            const auto& lane=ctx_.w.side(side);
            if(!lane) return LaneChangeRequest::Target{};
            target=*lane;
            to=LateralController::update(*target,x_,y_,yaw_,v_,geometry_.wheelbase,{});
            return LaneChangeRequest::Target{true,to.offset,target->width};
        },
        [&] {return lane_gap(objects_,*target,to.s,geometry_.front,geometry_.gap_rear,std::max(0.0,v_),0,NAN);});
    if(change.start) {
        merge_=LaneMerge::start(to.s,to.offset,to.heading_error,v_,.9,4);   // parameters.hpp lane_change_*
        lane_-=lane_change_.changing;      // left (-1) is the next lane index up
        ctx_.w.lane=std::move(*target);
        const int n=scenario_.lanes;const double from=window_from_,end=window_from_+1200;
        ctx_.w.left.reset();ctx_.w.right.reset();
        if(lane_+1<n) ctx_.w.left=road_->window(lane_+1,from,end);
        if(lane_-1>=0) ctx_.w.right=road_->window(lane_-1,from,end);
        ++metrics_.lane_changes_started;++started_;
    }
    // ---- LCC on the followed lane: the errors, the merge, the change's end.
    auto& lane=*ctx_.w.lane;
    const auto p=lane.track(x_,y_);
    lane_s_=p.s;lane_offset_=p.offset;
    if(merge_ && merge_->done(p.s)) merge_.reset();
    if(const auto ended=lane_change_.finish(merge_.has_value(),true);ended.side) {
        if(ended.interrupted) ++metrics_.lane_changes_interrupted; else ++metrics_.lane_changes_done;
    }
    on_lane_=std::abs(lane_offset_-(merge_?merge_->at(p.s).offset:0))<=lane.width/2;
    // ---- The lead (lead_selection.hpp along the lane from the reference point) and the ACC MPC.
    const LeadView view{&lane,on_lane_,lane_offset_,x_,y_,yaw_,0,NAN};
    LeadFollowing follow;follow.mpc=true;follow.front_offset=geometry_.front;follow.speed=v_;
    LeadSelection from;from.speed_target=set_speed_;
    const auto found=select_lead(objects_,view,follow,from);
    lead_=tracker_.update(found.id,found.gap,found.speed,t_,{},found.combination);
    AccMpc::Input in;
    in.enable=true;in.set_speed_mps=set_speed_;in.time_gap_s=time_gap_;in.ego_speed_mps=v_;in.ego_accel_mps2=a_;
    in.lead_valid=lead_.valid;in.lead_gap_m=lead_.gap_m;in.lead_speed_mps=lead_.speed_mps;in.lead_accel_mps2=lead_.accel_mps2;
    in.engine_rpm=1200;in.gear=12;
    const auto& out=acc_->update(in,t_);
    // longitudinal_test's plant: the acceleration follows the request with a 0.4 s lag.
    a_+=(out.a_des_mps2-a_)*dt/.4;
    v_=std::max(0.0,v_+a_*dt);
    if(v_==0) a_=std::max(0.0,a_);
    // ---- Lateral: the tractor on the merge reference of the followed lane; the trailer's hitch.
    const double ds=v_*dt;
    const auto r=merge_?merge_->at(lane_s_+ds):LaneMerge::Reference{0,0,0};
    const double before=s_;
    s_+=ds*std::cos(r.heading)/std::max(.5,1-road_->ref(s_).curvature*d_);
    d_=Road::center(lane_)+r.offset;
    const double yaw=road_->ref(s_).heading+r.heading,yaw_rate=(yaw-yaw_)/dt;
    hitch_+=(yaw_rate-(v_*std::sin(hitch_)-geometry_.hitch*yaw_rate*std::cos(hitch_))/geometry_.trailer_axle)*dt;
    yaw_=yaw;
    const auto xy=road_->point(s_,d_);x_=xy[0];y_=xy[1];
    progress_+=s_-before;metrics_.distance_m+=s_-before;
    // ---- Traffic, then this frame's ground truth.
    update_ego_agent();
    traffic_.step(dt,&ego_agent_);
    objects_.clear();
    traffic_.objects(s_-scenario_.objects_back_m,s_+scenario_.objects_front_m,objects_);
    // ---- Outcome.
    if(collides()) {collided_=true;++metrics_.collisions;}
    const double half=geometry_.trailer_width/2,margin=.5;
    for(const double d:{ego_agent_.d,ego_agent_.d_rear})
        if(d-half<road_->right_edge()-margin || d+half>road_->left_edge()+margin) {offroad_=true;++metrics_.offroad;break;}
    if(lead_.valid) {
        const double closing=v_-lead_.speed_mps,ttc=closing>.1?lead_.gap_m/closing:INFINITY;
        metrics_.min_ttc_s=std::min(metrics_.min_ttc_s,ttc);
        if(ttc<scenario_.ttc_limit_s) ttc_cost_+=(scenario_.ttc_limit_s-ttc)/scenario_.ttc_limit_s*dt;
    }
    t_+=dt;++frame_;++metrics_.control_steps;metrics_.time_s=t_;
    if(frame_%planner_every==0) plan_tick();
}

void Sim::build_world() {
    auto& w=ctx_.w;
    w.t=t_;w.x=x_;w.y=y_;w.z=0;w.yaw=yaw_;w.speed=v_;w.grade=0;
    w.gap_front_m=geometry_.front;w.gap_rear_m=geometry_.gap_rear;
    w.acc=w.lcc=true;w.set_speed=set_speed_;
    w.lead=lead_.valid;w.lead_gap=lead_.valid?lead_.gap_m:0;w.lead_speed=lead_.valid?lead_.speed_mps:0;w.lead_id=lead_.valid?lead_.id:0;
    w.signal=signal_;w.signal_by=signal_?2:0;w.signal_cancelled=false;
    w.change_request=lane_change_.request;w.change_active=lane_change_.changing;w.change_interrupted=lane_change_.interrupted;
    w.objects=objects_;
    w.path_s=w.lane?w.lane->start_s+lane_s_:0;
    w.route.clear();
    w.blocked_m=INFINITY;   // no LiDAR obstacle the traffic does not explain
}

void Sim::plan_tick() {
    build_world();
    ctx_.begin();
    if(tree_) tree_->tree.tickOnce();
    else {
        if(intent_) {ctx_.want_side=intent_;ctx_.want_reason="policy";}
        else ctx_.decision="keep lane";
    }
    ctx_.end();
    if(!tree_ && intent_) {
        const auto s=ctx_.fsm.state();
        if(ctx_.fsm.side()==intent_ && (s==planning::LaneChangeFsm::Done || s==planning::LaneChangeFsm::Abort)) intent_=0;
        else if(s!=planning::LaneChangeFsm::Execute && t_-intent_since_>scenario_.lane_change_wait_s) intent_=0;
    }
    signal_=planning::turn_signal(ctx_);
    ++metrics_.planner_ticks;
}

void Sim::compute_mask() {
    const auto& w=ctx_.w;
    mask_.fill(1);
    const bool ready=!merge_ && on_lane_ && !lane_change_.changing && !intent_ && ctx_.fsm.state()==planning::LaneChangeFsm::Idle;
    mask_[ChangeLeft]=ready && w.left && planning::gap_problem(w,*w.left).empty();
    mask_[ChangeRight]=ready && w.right && planning::gap_problem(w,*w.right).empty();
    const double eps=1e-6,kmh=1/3.6;
    mask_[SpeedUp]=set_speed_<scenario_.set_speed_max_kmh*kmh-eps;
    mask_[SpeedDown]=set_speed_>scenario_.set_speed_min_kmh*kmh+eps;
    mask_[GapShorter]=time_gap_>scenario_.time_gap_min_s+eps;
    mask_[GapLonger]=time_gap_<scenario_.time_gap_max_s-eps;
}

bool Sim::collides() const {
    const double c=std::cos(yaw_),n=std::sin(yaw_),ty=yaw_-hitch_;
    const double mid=(geometry_.front-geometry_.rear_overhang)/2;
    const Box tractor{x_+mid*c,y_+mid*n,yaw_,geometry_.front+geometry_.rear_overhang,geometry_.width};
    const double kx=x_-geometry_.hitch*c,ky=y_-geometry_.hitch*n,back=geometry_.trailer_length/2-geometry_.trailer_front;
    const Box trailer{kx-back*std::cos(ty),ky-back*std::sin(ty),ty,geometry_.trailer_length,geometry_.trailer_width};
    for(const auto& o:objects_) {
        if(std::hypot(o.x-x_,o.y-y_)>40) continue;
        const Box b{o.x,o.y,o.yaw,o.length,o.width};
        if(overlap(tractor,b) || overlap(trailer,b)) return true;
    }
    return false;
}

StepResult Sim::step(int action) {
    StepResult result;
    if(done_) {result.terminated=true;return result;}
    if(!tree_) apply(action);
    progress_=0;ttc_cost_=0;started_=0;collided_=offroad_=false;
    const int frames=std::max(1,int(std::lround(scenario_.decision_dt_s/control_dt)));
    for(int i=0;i<frames && !collided_ && !offroad_;++i) control_step();
    const double decision=frames*control_dt;
    result.reward=scenario_.progress_weight*progress_/(25*decision)-scenario_.lane_change_cost*started_-scenario_.ttc_weight*ttc_cost_;
    result.terminated=collided_ || offroad_;
    if(result.terminated) result.reward-=scenario_.terminal_penalty;
    result.truncated=!result.terminated && (t_>=scenario_.episode_s-1e-9 || s_>road_->length()-scenario_.traffic_params.bubble_front_m-100);
    done_=result.terminated || result.truncated;
    ++metrics_.decisions;metrics_.reward+=result.reward;
    refresh();
    return result;
}

} // namespace sim
