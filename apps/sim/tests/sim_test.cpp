// The simulator's checks, one ctest case each (sim_test <case>): determinism, IDM and MOBIL
// traffic, the ACC following through the real MPC (a car, and a semitrailer measured to its
// trailer's rear), the lane change through the real request and gap code, and the behavior tree
// baseline over 10 simulated minutes.
#include "sim.hpp"
#include "control/lane_gap.hpp"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <random>
#include <string>
#include <vector>

namespace {
int failures=0;
#define CHECK(cond) do {if(!(cond)) {std::printf("FAILED %s:%d: %s\n",__FILE__,__LINE__,#cond);++failures;}} while(0)
#define CHECK_NEAR(a,b,tol) do {const double va_=(a),vb_=(b);if(!(std::abs(va_-vb_)<=(tol))) {std::printf("FAILED %s:%d: %s = %.4f, %s = %.4f (tolerance %.4f)\n",__FILE__,__LINE__,#a,va_,#b,vb_,double(tol));++failures;}} while(0)

sim::Scenario empty_road(int lanes=3,int ego_lane=0,double kmh=80) {
    auto s=sim::preset(3,0);
    s.lanes=lanes;s.curves=false;s.ego_lane=ego_lane;s.ego_speed_kmh=s.set_speed_kmh=kmh;
    return s;
}
void run_seconds(sim::Sim& env,double seconds,int action=sim::Keep) {
    for(int i=0;i<int(seconds);++i) {env.step(action);action=sim::Keep;}
}

// Same seed, same trajectory (random masked actions from a seeded generator); another seed differs.
void Determinism() {
    const auto run=[](uint64_t seed) {
        sim::Sim env;env.reset(seed,sim::preset(0,seed));
        std::mt19937_64 rng(99);std::vector<double> trace;
        for(int k=0;k<120 && !env.done();++k) {
            std::vector<int> allowed;
            for(int a=0;a<sim::ActionCount;++a) if(env.mask()[size_t(a)]) allowed.push_back(a);
            env.step(allowed[std::uniform_int_distribution<size_t>(0,allowed.size()-1)(rng)]);
            const auto e=env.ego();
            trace.insert(trace.end(),{e.s,e.d,e.v,double(env.traffic().agents.size())});
            for(const auto& a:env.traffic().agents) trace.push_back(a.s+a.d);
            trace.insert(trace.end(),env.observation().begin(),env.observation().end());
        }
        return trace;
    };
    const auto a=run(7),b=run(7),c=run(8);
    CHECK(a==b);
    CHECK(a!=c);
    std::printf("trace length %zu, same seed identical %d, other seed differs %d\n",a.size(),int(a==b),int(a!=c));
}

// Traffic alone on a straight one-lane road: a car behind a slower truck settles at IDM's
// equilibrium gap, (s0 + v T) / sqrt(1 - (v/v0)^4).
void IdmFollowsAtItsTimeGap() {
    sim::Road road({1,8000,false,0});
    sim::Traffic traffic;sim::Traffic::Params p;p.spawn=false;
    traffic.reset(&road,p,1);
    traffic.add(0,1000,20,20,true);       // semi at 72 km/h (its desired speed)
    traffic.add(0,800,30,33,false);       // car wanting 119 km/h
    for(int k=0;k<120*50;++k) traffic.step(.02,nullptr);
    const auto& truck=traffic.agents[0];const auto& car=traffic.agents[1];
    const double gap=truck.s-truck.length-car.s;
    const double equilibrium=(car.idm.s0+car.v*car.idm.T)/std::sqrt(1-std::pow(car.v/car.idm.v0,4));
    std::printf("car %.2f m/s behind the truck at %.2f m/s: gap %.2f m (equilibrium %.2f m), time gap %.2f s (T %.2f s)\n",
                car.v,truck.v,gap,equilibrium,gap/car.v,car.idm.T);
    CHECK_NEAR(car.v,truck.v,.05);
    CHECK_NEAR(gap,equilibrium,.5);
    CHECK(gap/car.v>=car.idm.T);
}

// Two lanes: the car changes left (MOBIL), passes the truck and later keeps right again.
void MobilPassesASlowTruck() {
    sim::Road road({2,8000,false,0});
    sim::Traffic traffic;sim::Traffic::Params p;p.spawn=false;
    traffic.reset(&road,p,1);
    traffic.add(0,1000,20,20,true);
    traffic.add(0,900,30,33,false);
    bool went_left=false;double min_gap=1e9;
    for(int k=0;k<90*50;++k) {
        traffic.step(.02,nullptr);
        const auto& truck=traffic.agents[0];const auto& car=traffic.agents[1];
        went_left|=car.lane==1;
        if(car.lane==0 && car.target<0 && car.s<truck.s) min_gap=std::min(min_gap,truck.s-truck.length-car.s);
    }
    const auto& truck=traffic.agents[0];const auto& car=traffic.agents[1];
    std::printf("lane changes %lld, car went left %d, car %.0f m ahead of the truck, now in lane %d; closest following gap %.1f m\n",
                traffic.lane_changes,int(went_left),car.s-car.length-truck.s,car.lane,min_gap);
    CHECK(went_left);
    CHECK(car.s-car.length>truck.s);
    CHECK(traffic.lane_changes==2);   // out and back in; the truck stays (asymmetric MOBIL)
    CHECK(car.lane==0 && truck.lane==0);
    CHECK(min_gap>20);       // it changed lanes before closing in to its following gap
}

// Following a slower car through the real ACC MPC: the gap bumper to bumper settles at 5 m + the
// commanded time gap x the lead's speed, at 1.3 s and after three "gap longer" actions (2.2 s).
void AccFollowsAtTheTimeGap() {
    sim::Sim env;env.reset(1,empty_road(3,0,85));
    const double vl=60/3.6;
    auto& car=env.traffic().add(0,env.ego().front_s+120,vl,vl,false,4.5);
    const uint64_t id=car.id;
    env.refresh();
    run_seconds(env,90);
    const auto check=[&](double time_gap) {
        const auto& lead=env.lead();
        const auto& c=env.traffic().agents[0];
        const double measured=c.s-c.length-env.ego().front_s;
        std::printf("time gap %.1f s: lead %llu gap %.2f m (road %.2f m), target %.2f m, speed %.2f / lead %.2f m/s\n",time_gap,
                    (unsigned long long)lead.id,lead.gap_m,measured,5+time_gap*vl,env.ego().v,vl);
        CHECK(lead.valid && lead.id==id);
        CHECK_NEAR(lead.gap_m,measured,.3);
        CHECK_NEAR(lead.gap_m,5+time_gap*vl,1.5);
        CHECK_NEAR(env.ego().v,vl,.3);
    };
    check(1.3);
    for(int i=0;i<3;++i) env.step(sim::GapLonger);
    CHECK_NEAR(env.time_gap(),2.2,1e-9);
    run_seconds(env,90);
    check(2.2);
}

// The lead a semitrailer: the lead is the trailer's box, the gap to the trailer's rear.
void AccFollowsASemiToItsTrailer() {
    sim::Sim env;env.reset(2,empty_road(3,0,85));
    const double vl=62/3.6;
    auto& semi=env.traffic().add(0,env.ego().front_s+150,vl,vl,true,6.5,13.6);
    const uint64_t tractor=semi.id,trailer=semi.trailer_id;
    env.refresh();
    run_seconds(env,100);
    const auto& lead=env.lead();
    const auto& a=env.traffic().agents[0];
    const double to_trailer=a.s-a.length-env.ego().front_s,to_tractor=a.s-a.tractor_length-env.ego().front_s;
    std::printf("lead %llu (tractor %llu, trailer %llu): gap %.2f m, trailer rear %.2f m, tractor rear %.2f m, target %.2f m\n",
                (unsigned long long)lead.id,(unsigned long long)tractor,(unsigned long long)trailer,lead.gap_m,to_trailer,to_tractor,5+1.3*vl);
    CHECK(lead.valid && lead.id==trailer);
    CHECK(lead.combination==tractor);
    CHECK_NEAR(lead.gap_m,to_trailer,.3);
    CHECK_NEAR(lead.gap_m,5+1.3*vl,1.5);
    const auto& w=env.world();
    CHECK(w.lead && w.lead_id==trailer);
}

// A change left on an empty road: the request starts (lane_change_request.hpp, after the 3 s of
// the assistance's own signal), merges and ends in the left lane.
void ChangeLeftExecutes() {
    sim::Sim env;env.reset(3,empty_road(3,0,80));
    CHECK(env.mask()[sim::ChangeLeft]);
    CHECK(!env.mask()[sim::ChangeRight]);           // no lane to the right of lane 0
    env.step(sim::ChangeLeft);
    double started=-1,done=-1;
    for(int k=0;k<20;++k) {
        for(int f=0;f<50;++f) {
            env.control_step();
            if(started<0 && env.lane_change().changing) started=env.time();
            if(started>=0 && done<0 && !env.lane_change().changing) done=env.time();
        }
    }
    env.refresh();
    const auto& m=env.metrics();
    std::printf("started at %.2f s, merged at %.2f s (%.2f s), lane %d, offset %.3f m, state %s, mask left %d right %d\n",started,done,done-started,
                env.lane_index(),env.ego().d-4.5,planning::LaneChangeFsm::names[env.context().fsm.state()],env.mask()[sim::ChangeLeft],env.mask()[sim::ChangeRight]);
    CHECK(started>=3 && started<3.5);
    CHECK(done>started+4);
    CHECK(env.lane_index()==1);
    CHECK_NEAR(env.ego().d,4.5,.01);
    CHECK(m.lane_changes_started==1 && m.lane_changes_done==1 && m.lane_changes_interrupted==0);
    CHECK(env.context().fsm.state()==planning::LaneChangeFsm::Idle);
    CHECK(env.mask()[sim::ChangeLeft] && env.mask()[sim::ChangeRight]);
}

// A car beside the truck in the left lane at the same speed: masked, and if asked anyway the
// executor waits ("vehicle beside") and never moves over.
void ChangeLeftRefusedBesideAVehicle() {
    sim::Sim env;env.reset(4,empty_road(3,0,80));
    const double v=80/3.6;
    auto& car=env.traffic().add(1,env.ego().s+2,v,v,false,4.5);
    const uint64_t id=car.id;
    env.refresh();
    CHECK(!env.mask()[sim::ChangeLeft]);
    CHECK(planning::gap_problem(env.world(),*env.world().left)=="vehicle beside");
    env.step(sim::ChangeLeft);
    run_seconds(env,7);
    std::printf("request %d, waiting \"%s\", blocker %llu (car %llu), lane %d, started %d\n",env.lane_change().request,env.lane_change().waiting.c_str(),
                (unsigned long long)env.lane_change().blocker,(unsigned long long)id,env.lane_index(),env.metrics().lane_changes_started);
    CHECK(env.lane_change().request==-1);
    CHECK(env.lane_change().waiting=="vehicle beside");
    CHECK(env.lane_change().blocker==id);
    CHECK(env.lane_index()==0 && env.metrics().lane_changes_started==0);
}

// A semitrailer in the left lane whose tractor is far enough ahead for the gap rule but whose
// trailer is not: only the trailer blocks.
void ChangeLeftRefusedForATrailerAlone() {
    sim::Sim env;env.reset(5,empty_road(3,0,80));
    const double v=80/3.6;
    auto& semi=env.traffic().add(1,0,v,v,true,6.5,13.6);
    // The tractor's rear 20 m ahead of the truck's front (the rule wants 5 + 0.5 v = 16.1 m).
    semi.s=env.ego().front_s+20+semi.tractor_length;
    const uint64_t trailer=semi.trailer_id;
    const double trailer_ahead=semi.s-semi.length-env.ego().front_s;
    env.refresh();
    const auto& w=env.world();
    std::vector<TrafficObject> tractor_only;
    for(const auto& o:w.objects) if(!o.towed_by) tractor_only.push_back(o);
    const auto tractor_gap=lane_gap(tractor_only,*w.left,w.left->project(w.x,w.y).s,w.gap_front_m,w.gap_rear_m,w.speed,w.z,w.grade);
    const auto both=lane_gap(w.objects,*w.left,w.left->project(w.x,w.y).s,w.gap_front_m,w.gap_rear_m,w.speed,w.z,w.grade);
    std::printf("trailer rear %.1f m ahead of the front; tractor alone: \"%s\"; with the trailer: \"%s\" (id %llu, trailer %llu)\n",trailer_ahead,
                lane_gap_text(tractor_gap).c_str(),lane_gap_text(both).c_str(),(unsigned long long)both.id,(unsigned long long)trailer);
    CHECK(tractor_gap.free());
    CHECK(both.kind==LaneGap::Ahead && both.id==trailer);
    CHECK(!env.mask()[sim::ChangeLeft]);
    env.step(sim::ChangeLeft);
    run_seconds(env,7);
    std::printf("request %d, waiting \"%s\", blocker %llu, lane %d\n",env.lane_change().request,env.lane_change().waiting.c_str(),
                (unsigned long long)env.lane_change().blocker,env.lane_index());
    CHECK(env.lane_change().request==-1);
    CHECK(env.lane_change().blocker==trailer);
    CHECK(env.lane_index()==0 && env.metrics().lane_changes_started==0);
}

// The outcome checks work: a stopped car 10 m ahead at 80 km/h is a collision (box overlap) that
// ends the episode with the penalty; TTC under 2 s is seen before it.
void CollisionTerminates() {
    sim::Sim env;env.reset(6,empty_road(3,0,80));
    env.traffic().add(0,env.ego().front_s+10+4.5,0,1,false,4.5);
    env.refresh();
    sim::StepResult r;int steps=0;
    while(!env.done() && steps<10) {r=env.step(sim::Keep);++steps;}
    std::printf("after %d decision(s): terminated %d, reward %.2f, collisions %d, min TTC %.2f s\n",steps,int(r.terminated),r.reward,
                env.metrics().collisions,env.metrics().min_ttc_s);
    CHECK(r.terminated && !r.truncated);
    CHECK(env.metrics().collisions==1);
    CHECK(r.reward<-9);
    CHECK(env.metrics().min_ttc_s<1);
}

// The real behavior tree drives 10 simulated minutes in the default scenario at three seeds.
void BaselineTenMinutes() {
    sim::Sim::Config config;config.policy=sim::Sim::Policy::BehaviorTree;
    sim::Sim env(config);
    for(const auto& n:env.stubbed_nodes()) std::printf("note: tree node %s unknown to this build\n",n.c_str());
    std::printf("| seed | distance km | mean km/h | lane changes (done) | min TTC s | collisions | off-road | reward | decisions/s | control steps/s |\n");
    for(const uint64_t seed:{1,2,3}) {
        env.reset(seed,sim::preset(0,seed));
        const auto start=std::chrono::steady_clock::now();
        while(!env.done()) env.step(sim::Keep);
        const double wall=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
        const auto& m=env.metrics();
        std::printf("| %llu | %.2f | %.1f | %d (%d) | %.2f | %d | %d | %.1f | %.0f | %.0f |\n",(unsigned long long)seed,m.distance_m/1000,m.mean_speed()*3.6,
                    m.lane_changes_started,m.lane_changes_done,m.min_ttc_s,m.collisions,m.offroad,m.reward,m.decisions/wall,m.control_steps/wall);
        CHECK_NEAR(m.time_s,600,.05);
        CHECK(m.collisions==0 && m.offroad==0);
    }
}
// The teacher signal: the tree overtakes a slow truck; the step in which it first asks for the
// change reports change_left (once, before the change starts, with the mask allowing it), every
// other step keep.
void TeacherActionFromTree() {
    sim::Sim::Config config;config.policy=sim::Sim::Policy::BehaviorTree;
    sim::Sim env(config);
    env.reset(7,empty_road(3,0,85));
    env.traffic().add(0,env.ego().front_s+120,60/3.6,60/3.6,true,6.5,13.6);
    env.refresh();
    int asked=-1,started=-1,back=-1,lefts=0,others=0;bool allowed=false;
    for(int k=0;k<60 && !env.done();++k) {
        const bool mask_left=env.mask()[sim::ChangeLeft];
        env.step(sim::Keep);
        const int t=env.teacher_action();
        if(t==sim::ChangeLeft) {++lefts;if(asked<0) {asked=k;allowed=mask_left;}}
        else if(t==sim::ChangeRight) {if(back<0) back=k;}
        else if(t!=sim::Keep) ++others;
        if(started<0 && env.metrics().lane_changes_started>0) started=k;
    }
    std::printf("teacher change_left at step %d (mask allowed %d), %d left label(s), first right label at step %d, %d other label(s); change started in step %d\n",
                asked,int(allowed),lefts,back,others,started);
    CHECK(asked>=0 && started>=asked);
    CHECK(lefts==1 && others==0);
    // A tree with a keep-right branch asks to go back right, only after the pass started.
    CHECK(back<0 || back>started);
    CHECK(allowed);
    // External: the caller's action; IdmMobil: its own (checked in IdmMobilKeepsRightAndPasses).
    sim::Sim ext;ext.reset(1,empty_road());
    ext.step(sim::SpeedDown);
    CHECK(ext.teacher_action()==sim::SpeedDown);
}

// Keep right: out of the rightmost lane on an empty road costs keep_right_cost per second; not
// with a slower vehicle ahead on the right within keep_right_clear_m, nor in the rightmost lane.
void KeepRightReward() {
    const auto run=[](int ego_lane,double cost,bool slower_right) {
        auto s=empty_road(3,ego_lane,80);s.keep_right_cost=cost;
        sim::Sim env;env.reset(2,s);
        if(slower_right) {env.traffic().add(0,env.ego().front_s+100,70/3.6,70/3.6,false,4.5);env.refresh();}
        double reward=0;
        for(int k=0;k<10;++k) reward+=env.step(sim::Keep).reward;
        return std::array<double,3>{reward,env.metrics().keep_right_s,env.metrics().out_of_right_s};
    };
    const auto left=run(1,.05,false),free=run(1,0,false),right=run(0,.05,false),slower=run(1,.05,true);
    std::printf("lane 1: reward %.4f (no cost %.4f), charged %.1f s of %.1f s out of right; lane 0: charged %.1f s; slower car on the right: charged %.1f s\n",
                left[0],free[0],left[1],left[2],right[1],slower[1]);
    CHECK_NEAR(left[1],10,.11);
    CHECK_NEAR(left[2],10,1e-6);
    CHECK_NEAR(free[0]-left[0],.05*left[1],1e-6);
    CHECK(right[1]==0 && right[2]==0);
    CHECK(slower[1]==0 && slower[2]>9.9);
}

// IDM+MOBIL through the action interface: from the middle lane of an empty road it moves right;
// behind a slow truck it passes on the left and comes back right; five minutes of the default
// scenario without a collision.
void IdmMobilKeepsRightAndPasses() {
    sim::Sim::Config config;config.policy=sim::Sim::Policy::IdmMobil;
    {
        sim::Sim env(config);env.reset(3,empty_road(3,1,80));
        run_seconds(env,20);
        std::printf("empty road from lane 1: lane %d after 20 s, lane changes %d, teacher %s\n",env.lane_index(),env.metrics().lane_changes_started,
                    sim::action_name(env.teacher_action()));
        CHECK(env.lane_index()==0 && env.metrics().lane_changes_done==1);
    }
    {
        sim::Sim env(config);env.reset(4,empty_road(3,0,85));
        env.traffic().add(0,env.ego().front_s+150,60/3.6,60/3.6,true,6.5,13.6);
        env.refresh();
        int max_lane=0;bool asked_left=false;
        for(int k=0;k<120 && !env.done();++k) {env.step(sim::Keep);max_lane=std::max(max_lane,env.lane_index());asked_left|=env.teacher_action()==sim::ChangeLeft;}
        const auto& truck=env.traffic().agents[0];
        std::printf("slow truck: went to lane %d, now lane %d, %.0f m ahead of the truck, lane changes %d (done %d), min TTC %.1f s\n",max_lane,
                    env.lane_index(),env.ego().rear_s-truck.s,env.metrics().lane_changes_started,env.metrics().lane_changes_done,env.metrics().min_ttc_s);
        CHECK(asked_left && max_lane==1);
        CHECK(env.lane_index()==0 && env.ego().rear_s>truck.s);
        CHECK(env.metrics().collisions==0);
    }
    {
        sim::Sim env(config);
        auto s=sim::preset(0,1);s.episode_s=300;env.reset(1,s);
        while(!env.done()) env.step(sim::Keep);
        const auto& m=env.metrics();
        std::printf("default scenario 5 min: %.2f km, %.1f km/h, lane changes %d (done %d), out of right %.0f s, min TTC %.2f s, collisions %d\n",
                    m.distance_m/1000,m.mean_speed()*3.6,m.lane_changes_started,m.lane_changes_done,m.out_of_right_s,m.min_ttc_s,m.collisions);
        CHECK(m.collisions==0 && m.offroad==0);
        CHECK_NEAR(m.time_s,300,.05);
    }
}

// Domain randomization: off changes nothing; on draws within the ranges, differs by seed, is
// the same for the same seed; the mass limits the acceleration.
void DomainRandomization() {
    auto base=sim::preset(0,1);
    const auto off=sim::randomized(base,5);
    CHECK(off.traffic_params.density_per_km_lane==base.traffic_params.density_per_km_lane && off.ego_mass_kg==0 && off.time_gap_s==base.time_gap_s);
    base.randomization.enabled=true;
    const auto a=sim::randomized(base,5),b=sim::randomized(base,5),c=sim::randomized(base,6);
    const auto& r=base.randomization;const auto& t=a.traffic_params;
    std::printf("seed 5: density %.1f, trucks %.2f, cars %.0f-%.0f km/h, trucks %.0f-%.0f km/h, car length %.2f-%.2f m, mass %.0f kg (prior %.0f), time gap %.1f s\n",
                t.density_per_km_lane,t.truck_share,t.car_v0_kmh[0],t.car_v0_kmh[1],t.truck_v0_kmh[0],t.truck_v0_kmh[1],t.car_length[0],t.car_length[1],
                a.ego_mass_kg,a.ego_mass_prior_kg,a.time_gap_s);
    CHECK(t.density_per_km_lane>=r.density_per_km_lane[0] && t.density_per_km_lane<=r.density_per_km_lane[1]);
    CHECK(t.car_v0_kmh[1]>t.car_v0_kmh[0] && t.truck_v0_kmh[1]>t.truck_v0_kmh[0]);
    CHECK(a.ego_mass_kg>=r.ego_mass_kg[0] && a.ego_mass_kg<=r.ego_mass_kg[1] && std::abs(a.ego_mass_prior_kg/a.ego_mass_kg-1)<=r.mass_prior_error+1e-9);
    CHECK(a.time_gap_s>=1.0-1e-9 && a.time_gap_s<=2.2+1e-9);
    CHECK(a.traffic_params.density_per_km_lane==b.traffic_params.density_per_km_lane && a.ego_mass_kg==b.ego_mass_kg);
    CHECK(a.traffic_params.density_per_km_lane!=c.traffic_params.density_per_km_lane);
    sim::Sim env;env.reset(5,base);
    for(int k=0;k<30 && !env.done();++k) env.step(sim::Keep);
    CHECK(env.metrics().collisions==0);
    // From 60 to 85 km/h on an empty road: 40 t is slower than no mass limit.
    const auto accelerate=[](double mass) {
        auto s=empty_road(3,0,60);s.set_speed_kmh=85;s.ego_mass_kg=mass;
        sim::Sim e;e.reset(1,s);
        run_seconds(e,15);
        return e.ego().v*3.6;
    };
    const double light=accelerate(0),heavy=accelerate(40000);
    std::printf("after 15 s from 60 km/h: no mass limit %.1f km/h, 40 t %.1f km/h\n",light,heavy);
    CHECK(heavy<light-3);
}
} // namespace

int main(int argc,char** argv) {
    const std::map<std::string,std::function<void()>> cases{
        {"Determinism",Determinism},{"IdmFollowsAtItsTimeGap",IdmFollowsAtItsTimeGap},{"MobilPassesASlowTruck",MobilPassesASlowTruck},
        {"AccFollowsAtTheTimeGap",AccFollowsAtTheTimeGap},{"AccFollowsASemiToItsTrailer",AccFollowsASemiToItsTrailer},
        {"ChangeLeftExecutes",ChangeLeftExecutes},{"ChangeLeftRefusedBesideAVehicle",ChangeLeftRefusedBesideAVehicle},
        {"ChangeLeftRefusedForATrailerAlone",ChangeLeftRefusedForATrailerAlone},{"CollisionTerminates",CollisionTerminates},
        {"BaselineTenMinutes",BaselineTenMinutes},{"TeacherActionFromTree",TeacherActionFromTree},{"KeepRightReward",KeepRightReward},
        {"IdmMobilKeepsRightAndPasses",IdmMobilKeepsRightAndPasses},{"DomainRandomization",DomainRandomization}};
    if(argc<2) {for(const auto& [name,f]:cases) {std::printf("== %s\n",name.c_str());f();}}
    else {
        const auto it=cases.find(argv[1]);
        if(it==cases.end()) {std::printf("unknown case %s\n",argv[1]);return 2;}
        it->second();
    }
    std::printf(failures?"%d check(s) failed\n":"passed\n",failures);
    return failures?1:0;
}
