/// 검증 수준: 통합 시험
// The simulator's checks, one ctest case each (sim_test <case>): determinism, IDM and MOBIL
// traffic, the ACC following through the real MPC (a car, and a semitrailer measured to its
// trailer's rear), the lane change through the real request and gap code, the behavior tree
// baseline over 10 simulated minutes, and contract C2 (docs/38): the 118-value observation index
// by index, the sustained lane change action, the mask rule and the "lane" action set.
#include "sim.hpp"
#include "control/lane_gap.hpp"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <random>
#include <set>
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

// A leader measured to the back of a trailer, and the incremental speed loss
// of a car behind the ego. A queue already forcing it to brake is not our loss.
void FollowingEffects() {
    sim::Sim env;
    auto s=empty_road(1);
    s.lead_gap_m=37;s.lead_speed_mps=15;s.lead_trailer=true;s.lead_length_m=13;
    env.reset(2,s);
    const auto& leader=env.traffic().agents.front();
    CHECK_NEAR(leader.s-leader.length-env.ego().front_s,37,1e-8);
    CHECK_NEAR(leader.v,15,1e-8);
    // At an explicit start the lead leaves the stopped truck. HOLD must
    // release, then the low-speed pedals must carry it into cruise.
    s.ego_speed_kmh=.036;
    env.reset(2,s);
    run_seconds(env,12);
    CHECK(env.ego().v>2.);
    // Initial traffic behind a slow truck must be able to follow it.
    // Conditioning the speed should not change the paired traffic draw.
    sim::Traffic raw,fit;
    sim::Road road({1,8000,false,0});
    sim::Traffic::Params params;params.truck_share=0;params.density_per_km_lane=20;
    sim::Agent slow;slow.s=1000;slow.d=slow.d_rear=sim::Road::center(0);slow.v=1;
    raw.reset(&road,params,1);raw.fill(slow);
    params.fit_followers=true;
    fit.reset(&road,params,1);fit.fill(slow);
    CHECK(raw.agents.size()==fit.agents.size());
    bool limited=false;
    const auto* ahead=&slow;
    for(size_t i=0;i<fit.agents.size() && i<raw.agents.size();++i) {
        const auto& a=fit.agents[i];
        CHECK(a.s==raw.agents[i].s);
        if(a.s>slow.s) continue;
        const double gap=ahead->s-ahead->length-a.s;
        CHECK(sim::idm_accel(a.idm,a.v,gap,ahead->v)>=-a.idm.a-1e-9);
        limited|=a.v<raw.agents[i].v;
        ahead=&a;
    }
    CHECK(limited);
    const auto step=[](bool queue) {
        sim::Road road({1,8000,false,0});
        sim::Traffic traffic;sim::Traffic::Params p;p.spawn=false;
        traffic.reset(&road,p,3);
        traffic.add(0,800,20,25,false).at_reset=true;
        sim::Agent ego;ego.ego=true;ego.s=820;ego.length=15;ego.v=10;
        ego.d=ego.d_rear=sim::Road::center(0);
        if(queue) traffic.add(0,825,0,1,false,4.5);
        const auto cost=traffic.step(.02,&ego);
        // Only the original car counts. The second car changes the first
        // car's speed but its own delay does not belong to the paired group.
        CHECK_NEAR(cost.vehicle_s,.02,1e-10);
        CHECK_NEAR(cost.delay_s,.02*(1-traffic.agents.front().v/25.),1e-10);
        return cost;
    };
    const auto free=step(false),queued=step(true);
    CHECK(free.peak_mps2>0);
    CHECK_NEAR(free.speed_loss_mps,free.peak_mps2*.02,1e-10);
    CHECK(queued.speed_loss_mps==0);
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
// the assistance's own signal), merges and ends in the left lane. The wish is held until the truck
// moves over, then keep: one lane. Held on past the change (P1-1, 4abed52: a reason other than the
// driver's signal that still wants the same side once the truck follows the new lane and the lever
// is off), the state machine signals again with a full signal time and the truck crosses a second
// lane; on the leftmost lane the held wish has no lane left (Abort) until keep.
void ChangeLeftExecutes() {
    using F=planning::LaneChangeFsm;
    // The executor's changes, by the control frame: start and end times.
    struct Changes {std::vector<double> started,done;bool was=false;};
    const auto frames=[](sim::Sim& env,int action,int seconds,Changes& c) {
        for(int k=0;k<seconds;++k) {
            env.apply(action);                      // the wish, repeated at each decision (docs/38)
            for(int f=0;f<50;++f) {
                env.control_step();
                const bool now=env.lane_change().changing!=0;
                if(now && !c.was) c.started.push_back(env.time());
                if(!now && c.was) c.done.push_back(env.time());
                c.was=now;
            }
        }
    };
    {
        sim::Sim env;env.reset(3,empty_road(3,0,80));
        CHECK(env.mask()[sim::ChangeLeft]);
        CHECK(!env.mask()[sim::ChangeRight]);       // no lane to the right of lane 0
        Changes c;int held=0;
        while(c.started.empty() && held<10) {frames(env,sim::ChangeLeft,1,c);++held;}
        frames(env,sim::Keep,15,c);                 // moving over: keep, the change finishes
        env.step(sim::Keep);
        const auto& m=env.metrics();
        const double started=c.started.empty()?-1:c.started[0],done=c.done.empty()?-1:c.done[0];
        std::printf("one lane: held %d s, started at %.2f s, merged at %.2f s (%.2f s), lane %d, offset %.3f m, state %s, mask left %d right %d\n",held,started,done,
                    done-started,env.lane_index(),env.ego().d-4.5,F::names[env.context().fsm.state()],env.mask()[sim::ChangeLeft],env.mask()[sim::ChangeRight]);
        CHECK(started>=3 && started<3.5);
        CHECK(done>started+4);
        CHECK(env.lane_index()==1);
        CHECK_NEAR(env.ego().d,4.5,.01);
        CHECK(m.lane_changes_started==1 && m.lane_changes_done==1 && m.lane_changes_interrupted==0);
        CHECK(env.context().fsm.state()==F::Idle);
        CHECK(env.mask()[sim::ChangeLeft] && env.mask()[sim::ChangeRight]);
    }
    {
        sim::Sim env;env.reset(3,empty_road(3,0,80));
        Changes c;
        frames(env,sim::ChangeLeft,25,c);           // held all along
        const auto held=env.context().fsm.state();
        const std::string note=env.context().fsm.note();
        env.step(sim::Keep);
        const auto& m=env.metrics();
        const auto at=[](const std::vector<double>& v,size_t i) {return i<v.size()?v[i]:-1.0;};
        std::printf("held 25 s: changes at %.2f-%.2f s and %.2f-%.2f s, lane %d, offset %.3f m, state %s (%s); after keep %s\n",at(c.started,0),at(c.done,0),
                    at(c.started,1),at(c.done,1),env.lane_index(),env.ego().d-9,F::names[held],note.c_str(),F::names[env.context().fsm.state()]);
        CHECK(c.started.size()==2 && c.done.size()==2);
        CHECK(at(c.started,0)>=3 && at(c.started,0)<3.5);
        CHECK(at(c.started,1)>=at(c.done,0)+3);     // another full signal time in the new lane
        CHECK(at(c.started,1)<at(c.done,0)+3.5);
        CHECK(env.lane_index()==2);
        CHECK_NEAR(env.ego().d,9,.01);
        CHECK(m.lane_changes_started==2 && m.lane_changes_done==2 && m.lane_changes_interrupted==0);
        CHECK(held==F::Abort && note=="no lane on that side");
        CHECK(env.context().fsm.state()==F::Idle);
    }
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
    for(int k=0;k<8;++k) env.step(sim::ChangeLeft);   // the wish held (the mask lets it continue once signalling)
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
    for(int k=0;k<8;++k) env.step(sim::ChangeLeft);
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
// The teacher signal: the tree overtakes a slow truck. With the sustained meaning (docs/38) the
// label is change_left at every step in which the tree wants the left lane in Signal or WaitGap:
// several steps in a row, each allowed by the mask (at most the first one blocked, when the gap
// opened within its second), and a right label only after the pass started. Ticks in Execute do
// not count (docs/38, 2026-12-01): a step spent moving over from start to end is keep.
void TeacherActionFromTree() {
    using F=planning::LaneChangeFsm;
    sim::Sim::Config config;config.policy=sim::Sim::Policy::BehaviorTree;
    sim::Sim env(config);
    env.reset(7,empty_road(3,0,85));
    env.traffic().add(0,env.ego().front_s+120,60/3.6,60/3.6,true,6.5,13.6);
    env.refresh();
    int asked=-1,started=-1,back=-1,lefts=0,others=0,masked=0,run=0,longest=0,executing=0,executing_wishes=0;
    for(int k=0;k<60 && !env.done();++k) {
        const bool mask_left=env.mask()[sim::ChangeLeft];
        const bool before=env.context().fsm.state()==F::Execute;
        env.step(sim::Keep);
        const int t=env.teacher_action();
        // Execute at both ends of the step: every tick of it was in Execute (it only leaves to Done or Abort).
        if(before && env.context().fsm.state()==F::Execute) {++executing;executing_wishes+=t!=sim::Keep;}
        if(t==sim::ChangeLeft) {++lefts;++run;longest=std::max(longest,run);masked+=!mask_left;if(asked<0) asked=k;}
        else {run=0;if(t==sim::ChangeRight) {if(back<0) back=k;} else if(t!=sim::Keep) ++others;}
        if(started<0 && env.metrics().lane_changes_started>0) started=k;
    }
    std::printf("teacher change_left first at step %d, %d left label(s) (longest run %d, %d masked), first right label at step %d, %d other label(s); change started in step %d; "
                "%d step(s) wholly in Execute, %d with a wish\n",asked,lefts,longest,masked,back,others,started,executing,executing_wishes);
    CHECK(asked>=0 && started>=asked);
    CHECK(longest>=3 && others==0);      // at least the 3 s of signal
    CHECK(masked<=1);
    CHECK(back<0 || back>started);
    CHECK(executing>0 && executing_wishes==0);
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
// behind a slow truck it passes on the left (one lane) and comes back right; five minutes of the
// default scenario without a collision. It withdraws its wish once the truck moves over (keep in
// Execute), so the state machine never starts another change to the same side from a held wish
// (lane_change_fsm.hpp's "another lane ... is needed"); a further change is MOBIL's new decision.
void IdmMobilKeepsRightAndPasses() {
    sim::Sim::Config config;config.policy=sim::Sim::Policy::IdmMobil;
    using F=planning::LaneChangeFsm;
    const auto again=[](const sim::Sim& env) {return env.context().fsm.note().rfind("another lane",0)==0;};
    {
        sim::Sim env(config);env.reset(3,empty_road(3,1,80));
        run_seconds(env,20);
        std::printf("empty road from lane 1: lane %d after 20 s, lane changes %d, teacher %s\n",env.lane_index(),env.metrics().lane_changes_started,
                    sim::action_name(env.teacher_action()));
        CHECK(env.lane_index()==0 && env.metrics().lane_changes_started==1 && env.metrics().lane_changes_done==1);
    }
    {
        sim::Sim env(config);env.reset(4,empty_road(3,0,85));
        env.traffic().add(0,env.ego().front_s+150,60/3.6,60/3.6,true,6.5,13.6);
        env.refresh();
        int max_lane=0,executing_wishes=0;bool asked_left=false,signalled_again=false;
        for(int k=0;k<120 && !env.done();++k) {
            const bool executing=env.context().fsm.state()==F::Execute;
            env.step(sim::Keep);
            max_lane=std::max(max_lane,env.lane_index());asked_left|=env.teacher_action()==sim::ChangeLeft;
            executing_wishes+=executing && env.teacher_action()!=sim::Keep;
            signalled_again|=again(env);
        }
        const auto& truck=env.traffic().agents[0];
        std::printf("slow truck: went to lane %d, now lane %d, %.0f m ahead of the truck, lane changes %d (done %d), min TTC %.1f s, wishes in Execute %d, signalled again %d\n",
                    max_lane,env.lane_index(),env.ego().rear_s-truck.s,env.metrics().lane_changes_started,env.metrics().lane_changes_done,env.metrics().min_ttc_s,
                    executing_wishes,int(signalled_again));
        CHECK(asked_left && max_lane==1);
        CHECK(env.lane_index()==0 && env.ego().rear_s>truck.s);
        CHECK(env.metrics().lane_changes_started==2 && env.metrics().lane_changes_done==2);   // out and back
        CHECK(executing_wishes==0 && !signalled_again);
        CHECK(env.metrics().collisions==0);
    }
    {
        sim::Sim env(config);
        auto s=sim::preset(0,1);s.episode_s=300;env.reset(1,s);
        bool signalled_again=false;
        while(!env.done()) {env.step(sim::Keep);signalled_again|=again(env);}
        const auto& m=env.metrics();
        std::printf("default scenario 5 min: %.2f km, %.1f km/h, lane changes %d (done %d), out of right %.0f s, min TTC %.2f s, collisions %d, signalled again %d\n",
                    m.distance_m/1000,m.mean_speed()*3.6,m.lane_changes_started,m.lane_changes_done,m.out_of_right_s,m.min_ttc_s,m.collisions,int(signalled_again));
        CHECK(m.collisions==0 && m.offroad==0);
        CHECK_NEAR(m.time_s,300,.05);
        CHECK(!signalled_again);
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
    // Compare the 40 t truck's kinetic energy gain to the work available
    // from the engine. The uncapped run must demand more than this budget.
    auto road=empty_road(3,0,60);road.set_speed_kmh=85;
    constexpr double mass=40000,seconds=15;
    const auto accelerate=[&](double kg) {
        auto s=road;s.ego_mass_kg=kg;
        sim::Sim e;e.reset(1,s);
        run_seconds(e,seconds);
        return e.ego().v;
    };
    const double light=accelerate(0),heavy=accelerate(mass),start=road.ego_speed_kmh/3.6;
    const double available=seconds*road.ego_power_w;
    std::printf("after 15 s from 60 km/h: no mass limit %.2f km/h, 40 t %.2f km/h\n",light*3.6,heavy*3.6);
    CHECK(heavy>start && .5*mass*(heavy*heavy-start*start)<=available);
    CHECK(.5*mass*(light*light-start*start)>available);
}

// Contract C2's observation, index by index, for a hand-built scene on a straight 3-lane road:
// the truck in the middle lane at 80 km/h, a car ahead in its lane (the lead), a semitrailer ahead
// in the left lane (two boxes, the trailer nearer), a car behind in the right lane.
void ObservationLayout() {
    auto s=empty_road(3,1,80);s.speed_limit_kmh=80;
    sim::Sim env;env.reset(8,s);
    const double v=80/3.6;
    env.traffic().add(1,env.ego().front_s+60+4.5,70/3.6,70/3.6,false,4.5);
    env.traffic().add(2,env.ego().front_s+90,v,v,true,6.2,13.6);
    env.traffic().add(0,env.ego().s-40,85/3.6,85/3.6,false,4.4);
    for(int f=0;f<50 && !env.lead().valid;++f) env.control_step();   // the lead (the control step selects it)
    env.refresh();
    const auto& o=env.observation();
    const auto e=env.ego();
    CHECK(o.size()==118 && sim::obs_size==118 && sim::obs_lead_at==24 && sim::obs_vehicles_at==28);
    const double tol=1e-4;
    CHECK_NEAR(o[0],e.v/25,tol);
    CHECK_NEAR(o[1],env.set_speed()/25,tol);
    CHECK_NEAR(o[2],1.3/3,tol);
    CHECK_NEAR(o[3],1/3.0,tol);
    CHECK_NEAR(o[4],3/4.0,tol);
    CHECK(o[5]==1 && o[6]==1 && o[7]==0 && o[8]==0);
    CHECK(o[9]==1 && o[10]==0 && o[11]==0 && o[12]==0 && o[13]==0 && o[14]==0 && o[15]==0);
    CHECK_NEAR(o[16],0,1e-3);
    CHECK_NEAR(o[17],v/25,tol);
    CHECK_NEAR(o[18],(v*1.09-.3)/25,tol);
    CHECK_NEAR(env.set_speed_ceiling(),v*1.09-.3,1e-9);
    CHECK(o[19]==0 && o[20]==1 && o[21]==1 && o[22]==0 && o[23]==1);
    // Lead: valid, gap /100, relative speed /10, 1/TTC.
    const auto& lead=env.lead();
    CHECK(lead.valid);
    const auto& car=env.traffic().agents[0];
    CHECK_NEAR(o[24],1,0);
    CHECK_NEAR(o[25],lead.gap_m/100,tol);
    CHECK_NEAR(lead.gap_m,car.s-car.length-e.front_s,.5);
    CHECK_NEAR(o[26],(lead.speed_mps-e.v)/10,tol);
    CHECK_NEAR(o[27],(e.v-lead.speed_mps)/lead.gap_m,tol);
    // Slots: [lane][ahead 0-2, behind 3-5] x 5; lanes followed 0, left 1, right 2.
    const auto slot=[&](int lane,int k) {return o.data()+28+(lane*6+k)*5;};
    const float* a=slot(0,0);
    CHECK(a[0]==1);
    CHECK_NEAR(a[1],(car.s-car.length/2-e.s)/100,1e-3);
    CHECK_NEAR(a[2],(car.v-e.v)/10,tol);
    CHECK_NEAR(a[3],4.5/20,tol);
    CHECK(a[4]==0);
    CHECK(slot(0,1)[0]==0 && slot(0,3)[0]==0);
    const auto& semi=env.traffic().agents[1];
    const float* trailer=slot(1,0);const float* tractor=slot(1,1);
    CHECK(trailer[0]==1 && trailer[4]==1 && tractor[0]==1 && tractor[4]==0);
    CHECK_NEAR(trailer[1],(semi.s-semi.trailer_front-semi.trailer_length/2-e.s)/100,1e-3);
    CHECK_NEAR(trailer[3],13.6/20,tol);
    CHECK_NEAR(tractor[1],(semi.s-semi.tractor_length/2-e.s)/100,1e-3);
    CHECK_NEAR(tractor[3],6.2/20,tol);
    CHECK(slot(1,2)[0]==0 && slot(1,3)[0]==0);
    const auto& behind=env.traffic().agents[2];
    const float* b=slot(2,3);
    CHECK(slot(2,0)[0]==0 && b[0]==1);
    CHECK_NEAR(b[1],(behind.s-behind.length/2-e.s)/100,1e-3);
    CHECK(b[1]<0);
    CHECK_NEAR(b[2],(behind.v-e.v)/10,tol);
    CHECK_NEAR(b[3],4.4/20,tol);
    int valid=0;for(int k=0;k<18;++k) valid+=o[size_t(28+k*5)]==1;
    CHECK(valid==4);
    // No speed limit: the ceiling is the cruise maximum; on the rightmost lane, no right lane.
    auto t=empty_road(2,0,80);t.speed_limit_kmh=0;
    sim::Sim free;free.reset(1,t);
    CHECK_NEAR(free.observation()[17],0,0);
    CHECK_NEAR(free.observation()[18],100/3.6/25,tol);
    CHECK(free.observation()[5]==1 && free.observation()[6]==0 && free.observation()[4]==.5f);
    std::printf("observation: %zu values; lead gap %.2f m, slots valid %d; ceiling %.2f m/s\n",o.size(),lead.gap_m,valid,env.set_speed_ceiling());
}

// The sustained meaning (docs/38): one change_left then keep cancels in Signal; held for 2 s then
// a speed action (no wish) cancels too; waiting for the gap, keep withdraws the executor's
// request; held until the executor moves over, then keep, finishes the change.
void SustainedLaneChange() {
    using F=planning::LaneChangeFsm;
    {
        sim::Sim env;env.reset(3,empty_road(3,0,80));
        env.step(sim::ChangeLeft);
        CHECK(env.context().fsm.state()==F::Signal);
        env.step(sim::Keep);
        run_seconds(env,10);
        std::printf("one wish: state %s, lane %d, started %d\n",F::names[env.context().fsm.state()],env.lane_index(),env.metrics().lane_changes_started);
        CHECK(env.metrics().lane_changes_started==0 && env.lane_index()==0);
        CHECK(env.context().fsm.state()==F::Idle);
    }
    {
        sim::Sim env;env.reset(3,empty_road(3,0,80));
        env.step(sim::ChangeLeft);env.step(sim::ChangeLeft);
        env.step(sim::SpeedUp);          // 3-6 count as no wish
        run_seconds(env,10);
        CHECK(env.metrics().lane_changes_started==0 && env.lane_index()==0);
    }
    {
        // Waiting for the gap (a car beside), then keep: the executor's request is withdrawn.
        sim::Sim env;env.reset(4,empty_road(3,0,80));
        const double v=80/3.6;
        env.traffic().add(1,env.ego().s+2,v,v,false,4.5);
        env.refresh();
        for(int k=0;k<6;++k) env.step(sim::ChangeLeft);
        const int waiting=env.lane_change().request;
        const auto state=env.context().fsm.state();
        env.step(sim::Keep);
        std::printf("waiting for the gap: request %d, state %s; after keep: request %d, state %s\n",waiting,F::names[state],
                    env.lane_change().request,F::names[env.context().fsm.state()]);
        CHECK(waiting==-1 && state==F::WaitGap);
        CHECK(env.lane_change().request==0 && env.metrics().lane_changes_started==0);
    }
    {
        sim::Sim env;env.reset(3,empty_road(3,0,80));
        int k=0;
        while(env.context().fsm.state()!=F::Execute && k<10) {env.step(sim::ChangeLeft);++k;}
        CHECK(env.context().fsm.state()==F::Execute);
        CHECK(env.mask()[sim::ChangeLeft] && !env.mask()[sim::ChangeRight]);   // continuing; not the other side
        run_seconds(env,10);             // keep: the change in Execute finishes
        std::printf("held %d s until Execute, then keep: lane %d, done %d, state %s\n",k,env.lane_index(),env.metrics().lane_changes_done,
                    F::names[env.context().fsm.state()]);
        CHECK(k>=3 && k<=5);
        CHECK(env.lane_index()==1 && env.metrics().lane_changes_done==1);
        CHECK(env.context().fsm.state()==F::Idle);
    }
}

// The mask rule: a change starts only with a free gap; once signalling or waiting for that side
// the wish may continue although the gap is blocked, for at most 10 s of waiting; the action set
// "lane" masks 3-6; speed_up stops at the ceiling (limit x 1.09 - 0.3 m/s).
void MaskRule() {
    sim::Sim env;env.reset(4,empty_road(3,0,80));
    const double v=80/3.6;
    env.traffic().add(1,env.ego().s+2,v,v,false,4.5);
    env.refresh();
    CHECK(!env.mask()[sim::ChangeLeft] && !env.mask()[sim::ChangeRight] && env.mask()[sim::Keep]);
    env.step(sim::ChangeLeft);           // passed on although masked: the state machine signals
    CHECK(env.context().fsm.state()==planning::LaneChangeFsm::Signal);
    CHECK(env.mask()[sim::ChangeLeft]);  // continuing
    CHECK(!env.mask()[sim::ChangeRight]);
    env.step(sim::Keep);
    CHECK(!env.mask()[sim::ChangeLeft]); // back to the start rule (blocked)
    // Lane only.
    auto s=empty_road(3,1,60);s.lane_only=true;
    sim::Sim lane;lane.reset(1,s);
    CHECK(lane.mask()[sim::Keep] && lane.mask()[sim::ChangeLeft] && lane.mask()[sim::ChangeRight]);
    for(int a=sim::SpeedUp;a<sim::ActionCount;++a) CHECK(!lane.mask()[size_t(a)]);
    // The ceiling.
    auto c=empty_road(3,0,80);c.speed_limit_kmh=80;
    sim::Sim up;up.reset(1,c);
    int steps=0;
    while(up.mask()[sim::SpeedUp] && steps<10) {up.step(sim::SpeedUp);++steps;}
    std::printf("speed_up %d time(s) from 80 km/h to %.2f km/h (ceiling %.2f km/h); setting actions %d\n",steps,up.set_speed()*3.6,up.set_speed_ceiling()*3.6,
                up.metrics().setting_actions);
    CHECK(steps==2);
    CHECK_NEAR(up.set_speed(),up.set_speed_ceiling(),1e-9);
    // The wait limit (docs/38): with a car beside at the truck's speed the gap stays blocked; the
    // wish held, the state machine signals 3 s and waits in WaitGap, and after more than 10 s
    // there the side is masked. Keep then gives the change up.
    sim::Sim wait;wait.reset(4,empty_road(3,0,80));
    wait.traffic().add(1,wait.ego().s+2,v,v,false,4.5);
    wait.refresh();
    int held=0;
    while(held<30 && (held==0 || wait.mask()[sim::ChangeLeft])) {wait.step(sim::ChangeLeft);++held;}
    const double waited=planning::policy::wait_gap_s(wait.context());
    const auto state=wait.context().fsm.state();
    wait.step(sim::Keep);
    std::printf("wait limit: left masked after %d decisions, %.1f s in WaitGap (state %s); after keep: state %s, request %d\n",held,waited,
                planning::LaneChangeFsm::names[state],planning::LaneChangeFsm::names[wait.context().fsm.state()],wait.lane_change().request);
    CHECK(state==planning::LaneChangeFsm::WaitGap);
    CHECK(waited>10 && waited<=11);
    CHECK(held==14);
    CHECK(wait.context().fsm.state()==planning::LaneChangeFsm::Idle && wait.lane_change().request==0);
    CHECK(wait.metrics().lane_changes_started==0);
}
} // namespace

int main(int argc,char** argv) {
    const std::map<std::string,std::function<void()>> cases{
        {"FollowingEffects",FollowingEffects},
        {"Determinism",Determinism},{"IdmFollowsAtItsTimeGap",IdmFollowsAtItsTimeGap},{"MobilPassesASlowTruck",MobilPassesASlowTruck},
        {"AccFollowsAtTheTimeGap",AccFollowsAtTheTimeGap},{"AccFollowsASemiToItsTrailer",AccFollowsASemiToItsTrailer},
        {"ChangeLeftExecutes",ChangeLeftExecutes},{"ChangeLeftRefusedBesideAVehicle",ChangeLeftRefusedBesideAVehicle},
        {"ChangeLeftRefusedForATrailerAlone",ChangeLeftRefusedForATrailerAlone},{"CollisionTerminates",CollisionTerminates},
        {"BaselineTenMinutes",BaselineTenMinutes},{"TeacherActionFromTree",TeacherActionFromTree},{"KeepRightReward",KeepRightReward},
        {"IdmMobilKeepsRightAndPasses",IdmMobilKeepsRightAndPasses},{"DomainRandomization",DomainRandomization},
        {"ObservationLayout",ObservationLayout},{"SustainedLaneChange",SustainedLaneChange},{"MaskRule",MaskRule}};
    // Slow cases (BaselineTenMinutes, about a minute) run only with ETS2_SLOW_TESTS=1; otherwise they
    // are skipped: exit code 77, ctest's SKIP_RETURN_CODE (CMakeLists.txt).
    const std::set<std::string> slow{"BaselineTenMinutes"};
    std::string slow_env;
#ifdef _WIN32
    {char* value=nullptr;size_t size=0;if(_dupenv_s(&value,&size,"ETS2_SLOW_TESTS")==0 && value) {slow_env=value;free(value);}}
#else
    if(const char* value=std::getenv("ETS2_SLOW_TESTS")) slow_env=value;
#endif
    const bool run_slow=slow_env=="1";
    if(argc<2) {
        for(const auto& [name,f]:cases) {
            if(slow.count(name) && !run_slow) {std::printf("== %s skipped (ETS2_SLOW_TESTS=1 runs it)\n",name.c_str());continue;}
            std::printf("== %s\n",name.c_str());f();
        }
    } else {
        const auto it=cases.find(argv[1]);
        if(it==cases.end()) {std::printf("unknown case %s\n",argv[1]);return 2;}
        if(slow.count(it->first) && !run_slow) {std::printf("%s skipped: a slow case, ETS2_SLOW_TESTS=1 runs it\n",argv[1]);return 77;}
        it->second();
    }
    std::printf(failures?"%d check(s) failed\n":"passed\n",failures);
    return failures?1:0;
}
