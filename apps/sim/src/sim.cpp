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
// 고속도로 비교 실험은 외부 가속도 상한과 기존 응답 모델을 유지한다.
inline void gearbox(AccMpc::Input& in) {
    const double v=in.ego_speed_mps;
    in.gear=std::clamp(1+int(v/2.2),1,12);
    in.engine_rpm=std::clamp(700+(v-(in.gear-1)*2.2)/2.2*900,700.,1800.);
}

// At low speed, during HOLD and in emergency the generated controller
// acts through the pedals. a_des alone can stay zero during a launch.
inline double pedal_accel(double v,double throttle,double brake) {
    const double idle=v>.05 && throttle==0?14000/20300.0:0;
    return throttle*1.2-brake*8.1+idle;
}
inline double acc_target(double v,const AccMpc::Output& out) {
    if(v<2 || out.mode==AccMpc::Hold || out.mode==AccMpc::Emergency)
        return pedal_accel(v,out.throttle,out.brake);
    return out.a_des_mps2;
}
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
    return action>=0 && action<ActionCount?planning::policy::action_names[size_t(action)]:"invalid";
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
        // The truck limit: mostly 80 km/h, sometimes 90 (the set speed is capped at reset).
        s.speed_limit_kmh=std::bernoulli_distribution(.3)(rng)?90:80;
        break;
    }
    default: throw std::runtime_error("Unknown scenario "+std::to_string(id));
    }
    return s;
}

Scenario randomized(const Scenario& in,uint64_t seed) {
    if(!in.randomization.enabled) return in;
    Scenario s=in;
    const auto& r=in.randomization;
    auto& t=s.traffic_params;
    // Its own generator: the road and the traffic keep their streams from the seed.
    std::mt19937_64 rng(seed*0x9E3779B97F4A7C15ull^0x2545F4914F6CDD1Dull);
    const auto between=[&](double lo,double hi) {return hi>lo?std::uniform_real_distribution<double>(lo,hi)(rng):lo;};
    const auto draw=[&](const double* range) {return between(range[0],range[1]);};
    t.density_per_km_lane=draw(r.density_per_km_lane);
    t.truck_share=draw(r.truck_share);
    t.car_v0_kmh[0]=draw(r.car_v0_low_kmh);t.car_v0_kmh[1]=t.car_v0_kmh[0]+draw(r.car_v0_width_kmh);
    t.truck_v0_kmh[0]=draw(r.truck_v0_low_kmh);t.truck_v0_kmh[1]=t.truck_v0_kmh[0]+draw(r.truck_v0_width_kmh);
    t.van_share=draw(r.van_share);
    const double k=draw(r.length_scale);
    for(double* range:{t.car_length,t.tractor_length,t.trailer_length}) {range[0]*=k;range[1]*=k;}
    s.ego_mass_kg=draw(r.ego_mass_kg);
    s.ego_mass_prior_kg=s.ego_mass_kg*(1+between(-r.mass_prior_error,r.mass_prior_error));
    const double gap=draw(r.time_gap_s),step=std::max(1e-3,s.time_gap_step_s);
    s.time_gap_s=std::clamp(s.time_gap_min_s+std::round((gap-s.time_gap_min_s)/step)*step,s.time_gap_min_s,s.time_gap_max_s);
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
    scenario_=randomized(scenario,seed);
    teacher_=Keep;keep_right_=0;
    if(scenario_.lanes<1 || scenario_.lanes>4) throw std::runtime_error("lanes must be 1 to 4");
    road_=std::make_unique<Road>(RoadSpec{scenario_.lanes,scenario_.road_length_m,scenario_.curves,seed});
    auto params=scenario_.traffic_params;params.spawn=params.spawn && scenario_.traffic;
    // Desired speeds are given for an 80 km/h truck limit.
    if(scenario_.speed_limit_kmh>0)
        for(double* range:{params.car_v0_kmh,params.truck_v0_kmh}) {range[0]*=scenario_.speed_limit_kmh/80;range[1]*=scenario_.speed_limit_kmh/80;}
    traffic_.reset(road_.get(),params,seed);
    acc_=std::make_unique<AccMpc>();
    release_=acc_leads::HoldRelease{};
    release_.start();
    tracker_.reset();lead_={};lane_change_=LaneChangeRequest{};merge_.reset();
    ctx_=planning::Context{};ctx_.overtake_policy=config_.overtake_policy;
    if(tree_) tree_->tree.haltTree();
    lane_=std::clamp(scenario_.ego_lane,0,scenario_.lanes-1);
    s_=scenario_.ego_start_s;d_=Road::center(lane_);v_=scenario_.ego_speed_kmh/3.6;a_=0;hitch_=0;
    yaw_=road_->ref(s_).heading;
    const auto p=road_->point(s_,d_);x_=p[0];y_=p[1];
    set_speed_=std::clamp(scenario_.set_speed_kmh/3.6,scenario_.set_speed_min_kmh/3.6,set_speed_ceiling());time_gap_=scenario_.time_gap_s;
    signal_=0;intent_=0;t_=0;frame_=0;done_=false;metrics_={};
    rebuild_windows(s_-200);
    const auto q=ctx_.w.lane->track(x_,y_);lane_s_=q.s;lane_offset_=q.offset;on_lane_=true;
    update_ego_agent();
    if(scenario_.traffic) traffic_.fill(ego_agent_);
    if(scenario_.lead_gap_m>=0) {
        // Only replace random traffic between the measured bumpers in the
        // indicated lane. An adjacent leader need not be the ACC target.
        const int lead_lane=lane_-scenario_.lead_side;
        if(lead_lane<0 || lead_lane>=scenario_.lanes) throw std::runtime_error("observed leader needs an available lane");
        const bool semi=scenario_.lead_trailer;
        const double v=scenario_.lead_speed_mps,len=scenario_.lead_length_m;
        auto& lead=traffic_.add(lead_lane,0,v,v,semi,semi?0:len,semi?len:0);
        if(!scenario_.lead_trace_mps.empty()) traffic_.replay_lead(lead,scenario_.lead_trace_mps);
        lead.s=ego_agent_.s+scenario_.lead_gap_m+lead.length;
        const double front=lead.s;
        const auto id=lead.id;
        std::erase_if(traffic_.agents,[&](const Agent& a) {
            return a.lane==lead_lane && a.id!=id && a.s>ego_agent_.s && a.s-a.length<front;
        });
    }
    if(scenario_.follower.gap_m>=0) traffic_.place_follower(ego_agent_,scenario_.follower);
    for(auto& a:traffic_.agents) a.at_reset=true;
    refresh();
}

void Sim::refresh() {
    objects_.clear();
    traffic_.objects(s_-scenario_.objects_back_m,s_+scenario_.objects_front_m,objects_);
    build_world();
    obs_.resize(obs_size);
    observe(ctx_.w,ctx_,observation_extras(),obs_.data());
    compute_mask();
}

ObservationExtras Sim::observation_extras() const {
    ObservationExtras extras;
    extras.lane_index=lane_;extras.lane_count=scenario_.lanes;extras.time_gap_s=time_gap_;
    extras.speed_limit_mps=speed_limit();extras.set_speed_ceiling_mps=set_speed_ceiling();
    extras.lane_end_m=road_->length()-s_;   // the synthetic road's lanes end with the road
    return extras;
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
    // target: the lane the truck signals for or moves to (traffic does not change into it beside
    // the truck, Traffic::step's MOBIL).
    e.v=v_;e.a=a_;e.lane=lane_;e.target=-1;
    if(lane_change_.changing) e.target=lane_;
    else if(signal_!=0 && lane_-signal_>=0 && lane_-signal_<scenario_.lanes) e.target=lane_-signal_;
    e.idm={std::max(1.0,set_speed_),time_gap_,5,.5,1.5};
}

double Sim::set_speed_ceiling() const {
    return planning::policy::set_speed_ceiling(speed_limit(),scenario_.set_speed_max_kmh/3.6,scenario_.speed_limit_tolerance,
                                               scenario_.speed_limit_margin_mps,scenario_.set_speed_min_kmh/3.6);
}

void Sim::apply(int action) {
    const double kmh=1/3.6;
    if(action<0 || action>=ActionCount) throw std::runtime_error("Unknown action "+std::to_string(action));
    // The wished side holds until the next decision; any other action is no wish.
    intent_=action==ChangeLeft?-1:action==ChangeRight?1:0;
    if(action>=SpeedUp) ++metrics_.setting_actions;
    switch(action) {
    case Keep: case ChangeLeft: case ChangeRight: break;
    case SpeedUp: set_speed_=std::min(set_speed_ceiling(),set_speed_+scenario_.set_speed_step_kmh*kmh);break;
    case SpeedDown: set_speed_=std::max(scenario_.set_speed_min_kmh*kmh,set_speed_-scenario_.set_speed_step_kmh*kmh);break;
    case GapShorter: time_gap_=std::max(scenario_.time_gap_min_s,time_gap_-scenario_.time_gap_step_s);break;
    case GapLonger: time_gap_=std::min(scenario_.time_gap_max_s,time_gap_+scenario_.time_gap_step_s);break;
    default: throw std::runtime_error("Unknown action "+std::to_string(action));
    }
}

void Sim::control_step(double cruise_cap_mps,double accel_cap_mps2) {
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
        merge_=LaneMerge::start(to.s,to.offset,to.heading_error,v_,DrivingParameters{}.lane_change_lateral_acceleration_mps2,
                                 DrivingParameters{}.lane_change_min_s);
        lane_-=lane_change_.changing;      // left (-1) is the next lane index up
        ctx_.w.lane=std::move(*target);
        const int n=scenario_.lanes;const double from=window_from_,end=window_from_+1200;
        ctx_.w.left.reset();ctx_.w.right.reset();
        if(lane_+1<n) ctx_.w.left=road_->window(lane_+1,from,end);
        if(lane_-1>=0) ctx_.w.right=road_->window(lane_-1,from,end);
        ++metrics_.lane_changes_started;++started_;
        metrics_.last_start_s=t_;metrics_.last_start_m=metrics_.distance_m;
    }
    // ---- LCC on the followed lane: the errors, the merge, the change's end.
    auto& lane=*ctx_.w.lane;
    const auto p=lane.track(x_,y_);
    lane_s_=p.s;lane_offset_=p.offset;
    if(merge_ && merge_->done(p.s)) merge_.reset();
    if(const auto ended=lane_change_.finish(merge_.has_value(),true);ended.side) {
        if(ended.interrupted) ++metrics_.lane_changes_interrupted;
        else {
            ++metrics_.lane_changes_done;
            metrics_.last_done_s=t_;metrics_.last_done_m=metrics_.distance_m;
        }
    }
    on_lane_=std::abs(lane_offset_-(merge_?merge_->at(p.s).offset:0))<=lane.width/2;
    // ---- The lead (lead_selection.hpp along the lane from the reference point) and the ACC MPC.
    const LeadView view{&lane,on_lane_,lane_offset_,x_,y_,yaw_,0,NAN};
    LeadFollowing follow;follow.mpc=true;follow.front_offset=geometry_.front;follow.speed=v_;
    // A temporary approach speed expires as soon as the gap is accepted,
    // including when the executor starts part way through a decision.
    LeadSelection from;from.speed_target=merge_?set_speed_:std::min(set_speed_,cruise_cap_mps);
    const auto found=select_lead(objects_,view,follow,from);
    lead_=tracker_.update(found.id,found.gap,found.speed,t_,{},found.combination);
    AccMpc::Input in;
    in.enable=true;in.set_speed_mps=from.speed_target;in.time_gap_s=time_gap_;in.ego_speed_mps=v_;in.ego_accel_mps2=a_;
    in.lead_valid=lead_.valid;in.lead_gap_m=lead_.gap_m;in.lead_speed_mps=lead_.speed_mps;in.lead_accel_mps2=lead_.accel_mps2;
    in.resume=release_.update({t_,acc_->output().mode,lead_.valid,lead_.gap_m,lead_.speed_mps}).resume;
    gearbox(in);
    in.mass_prior_kg=scenario_.ego_mass_prior_kg>0?scenario_.ego_mass_prior_kg:0;
    const auto& out=acc_->update(in,t_);
    // longitudinal_test's plant: the acceleration follows the request with a 0.4 s lag; with a
    // mass, no more than the power allows.
    double a_request=acc_target(v_,out);
    // Direct profile trials use the acceleration request before the same
    // plant lag. The lead or an emergency may require stronger braking.
    if(!merge_) a_request=std::min(a_request,accel_cap_mps2);
    if(scenario_.ego_mass_kg>0) a_request=std::min(a_request,scenario_.ego_power_w/(scenario_.ego_mass_kg*std::max(5.0,v_)));
    const double prev_accel=a_;
    a_+=(a_request-a_)*dt/.4;
    v_=std::max(0.0,v_+a_*dt);
    if(v_==0) a_=std::max(0.0,a_);
    metrics_.accel_variation_mps2+=std::abs(a_-prev_accel);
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
    (void)before;
    // Progress along the followed lane's centre (the merge reference): not the reference line's
    // arc length, which counts more on a lane inside a curve.
    progress_+=ds;metrics_.distance_m+=ds;
    // ---- Traffic, then this frame's ground truth.
    update_ego_agent();
    const auto effects=traffic_.step(dt,&ego_agent_);
    metrics_.follower_braking_mps+=effects.speed_loss_mps;
    metrics_.peak_follower_braking_mps2=std::max(metrics_.peak_follower_braking_mps2,effects.peak_mps2);
    metrics_.traffic_delay_s+=effects.delay_s;metrics_.traffic_vehicle_s+=effects.vehicle_s;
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
    if(lane_>0) metrics_.out_of_right_s+=dt;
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
    const double tick=planner_every*control_dt;
    if(keep_right_due()) {keep_right_+=tick;metrics_.keep_right_s+=tick;}
    ctx_.begin();
    if(tree_) {
        // The state the tree sees in this tick (ctx_.end() below moves the state machine on).
        const auto state=ctx_.fsm.state();
        tree_->tree.tickOnce();
        // The teacher signal: the side the tree wants at the step's first tick that wants one, not
        // counting ticks in Execute: moving over finishes under keep too, and a wish
        // held into the step where it ends would start another change to the same side (Done ->
        // Signal). Signal, WaitGap, and Idle, Done or Abort ticks that want a side count.
        if(!teacher_set_ && ctx_.want_side!=0 && state!=planning::LaneChangeFsm::Execute) {
            teacher_=ctx_.want_side<0?ChangeLeft:ChangeRight;teacher_set_=true;
        }
    }
    else {
        if(intent_) {ctx_.want_side=intent_;ctx_.want_reason="policy";}
        else ctx_.decision="keep lane";
    }
    ctx_.end();
    signal_=planning::turn_signal(ctx_);
    // The signal on and nothing moving over yet (Signal, WaitGap).
    if(signal_!=0 && !lane_change_.changing) {signal_idle_+=tick;metrics_.signal_idle_s+=tick;}
    ++metrics_.planner_ticks;
}

// The mask: policy_io.hpp's (the planner's), with the scenario's setting limits.
void Sim::compute_mask() {
    planning::policy::SettingLimits limits;
    limits.set_speed_step_mps=scenario_.set_speed_step_kmh/3.6;limits.set_speed_min_mps=scenario_.set_speed_min_kmh/3.6;
    limits.time_gap_step_s=scenario_.time_gap_step_s;limits.time_gap_min_s=scenario_.time_gap_min_s;limits.time_gap_max_s=scenario_.time_gap_max_s;
    float mask[ActionCount];
    planning::policy::action_mask(ctx_,observation_extras(),scenario_.lane_only?planning::policy::ActionSet::Lane:planning::policy::ActionSet::All,mask,limits);
    for(int a=0;a<ActionCount;++a) mask_[size_t(a)]=mask[a]>.5f;
    if(scenario_.check_lane_entries)
        for(int a:{ChangeLeft,ChangeRight})
            if(mask_[a] && planning::policy::predicted_entry(ctx_,planning::policy::action_side(a))) mask_[a]=false;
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

bool Sim::keep_right_due() const {
    const auto& w=ctx_.w;
    if(lane_==0 || merge_ || lane_change_.changing || !on_lane_ || !w.right) return false;
    const auto& right=*w.right;
    if(!planning::gap_problem(w,right).empty()) return false;
    const double here=right.project(w.x,w.y).s,clear=scenario_.keep_right_clear_m;
    for(const auto& o:w.objects) {
        if(o.speed>=w.speed) continue;
        const auto p=right.project(o.x,o.y,std::max(0.0,here-50),here+clear+50);
        const double ahead=p.s-here;
        if(p.d<=(right.width+o.width)/2 && ahead>0 && ahead<=clear) return false;
    }
    return true;
}

int Sim::idm_mobil_action() const {
    // A change the state machine signals or waits for for the policy: wished on (the sustained
    // meaning), a wait for the gap given up after idm_mobil_wait_s. Once it moves over (Execute) the
    // wish is withdrawn: the change finishes without it, and a wish still held when it ends would
    // start another change to the same side (lane_change_fsm.hpp, Done -> Signal); the decision
    // after it evaluates MOBIL again from the new lane.
    {
        using F=planning::LaneChangeFsm;
        const auto state=ctx_.fsm.state();
        if(ctx_.active_reason=="policy" && (state==F::Signal || state==F::WaitGap)) {
            if(state==F::WaitGap && planning::policy::wait_gap_s(ctx_)>idm_mobil_wait_s) return Keep;
            const int request=ctx_.fsm.side()<0?ChangeLeft:ChangeRight;
            return scenario_.check_lane_entries && !mask_[request]?Keep:request;
        }
        // A new change starts from Idle, Done or Abort.
        if(state==F::Signal || state==F::WaitGap || state==F::Execute) return Keep;
        if(merge_ || lane_change_.changing) return Keep;
    }
    const auto& w=ctx_.w;
    const bool left=mask_[ChangeLeft],right=mask_[ChangeRight];
    const double front_m=geometry_.front,back=geometry_.hitch+geometry_.trailer_length-geometry_.trailer_front;
    if((!left && !right) || !w.lane) return Keep;
    // Leader and follower of the truck on a lane: box ends along the lane against the truck's
    // front (reference + front) and its trailer's rear; a box between the two is beside it.
    const double ego_length=front_m+back;
    struct Near {double lead_gap=INFINITY,lead_v=0,follow_gap=INFINITY,follow_v=0;bool beside=false;};
    const auto scan=[&](const LanePath& lane) {
        Near n;
        const double here=lane.project(w.x,w.y).s,front=here+front_m,rear=here-back;
        for(const auto& o:w.objects) {
            const auto p=lane.project(o.x,o.y,std::max(0.0,here-200),here+300);
            if(p.d>(lane.width+o.width)/2) continue;
            const double o_front=p.s+o.length/2,o_rear=p.s-o.length/2;
            if(o_rear>=front) {if(o_rear-front<n.lead_gap) {n.lead_gap=o_rear-front;n.lead_v=o.speed;}}
            else if(o_front<=rear) {if(rear-o_front<n.follow_gap) {n.follow_gap=rear-o_front;n.follow_v=o.speed;}}
            else n.beside=true;
        }
        return n;
    };
    // The truck's IDM as the traffic sees it (update_ego_agent); others: a generic car.
    const IdmParams ego{std::max(1.0,w.set_speed),time_gap_,5,.5,1.5};
    const auto other=[](double v) {return IdmParams{std::max(30.0,v),1.2,2,1.5,2};};
    constexpr double politeness=.3,threshold=.2,bias_right=.3,b_safe=2;
    const Near now=scan(*w.lane);
    const double a_now=idm_accel(ego,w.speed,now.lead_gap,now.lead_v);
    int best=Keep;double best_margin=0;
    for(const int side:{-1,1}) {
        const int action=side<0?ChangeLeft:ChangeRight;
        if(!(side<0?left:right) || !w.side(side)) continue;
        const Near n=scan(*w.side(side));
        if(n.beside) continue;
        double a_new=idm_accel(ego,w.speed,n.lead_gap,n.lead_v);
        // No passing on the right: moving right, the vehicle ahead in this lane still bounds it.
        if(side>0) a_new=std::min(a_new,a_now);
        double others=0;
        if(std::isfinite(n.follow_gap)) {
            const double af=idm_accel(other(n.follow_v),n.follow_v,n.follow_gap,w.speed);
            if(af<-b_safe) continue;
            if(side<0) others+=af-idm_accel(other(n.follow_v),n.follow_v,INFINITY,0);
        }
        if(side>0 && std::isfinite(now.follow_gap)) {
            const auto p=other(now.follow_v);
            const double behind_now=idm_accel(p,now.follow_v,now.follow_gap,w.speed);
            const double behind_after=idm_accel(p,now.follow_v,now.follow_gap+ego_length+now.lead_gap,now.lead_v);
            others+=behind_after-behind_now;
        }
        const double margin=a_new-a_now+politeness*others-threshold-(side<0?bias_right:-bias_right);
        if(margin>best_margin) {best_margin=margin;best=action;}
    }
    return best;
}

StepResult Sim::step(int action,double cruise_cap_mps,double accel_cap_mps2) {
    StepResult result;
    if(done_) {result.terminated=true;return result;}
    if(config_.policy==Policy::IdmMobil) action=idm_mobil_action();
    if(!tree_) apply(action);
    teacher_=tree_?int(Keep):action;teacher_set_=false;
    progress_=0;ttc_cost_=0;keep_right_=0;signal_idle_=0;started_=0;collided_=offroad_=false;
    const int frames=std::max(1,int(std::lround(scenario_.decision_dt_s/control_dt)));
    for(int i=0;i<frames && !collided_ && !offroad_;++i) control_step(cruise_cap_mps,accel_cap_mps2);
    const double decision=frames*control_dt;
    const double reference=speed_limit()>0?speed_limit():set_speed_ceiling();
    const bool setting=!tree_ && action>=SpeedUp && action<ActionCount;
    result.reward=scenario_.progress_weight*std::min(1.0,progress_/(std::max(1.0,reference)*decision))-scenario_.lane_change_cost*started_
                  -scenario_.ttc_weight*ttc_cost_-scenario_.keep_right_cost*keep_right_-scenario_.signal_cost*signal_idle_
                  -(setting?scenario_.setting_cost:0.0);
    result.terminated=collided_ || offroad_;
    if(result.terminated) result.reward-=scenario_.terminal_penalty;
    result.truncated=!result.terminated && (t_>=scenario_.episode_s-1e-9 || s_>road_->length()-scenario_.traffic_params.bubble_front_m-100);
    done_=result.terminated || result.truncated;
    ++metrics_.decisions;metrics_.reward+=result.reward;
    refresh();
    return result;
}

} // namespace sim
