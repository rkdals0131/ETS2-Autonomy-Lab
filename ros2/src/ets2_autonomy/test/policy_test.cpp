/// 검증 수준: 구성요소 시험
// The learned policy in the planner without ROS (docs/38, P3-5): contract C2's observation and
// mask (planning/policy_io.hpp) on hand-built worlds, the ONNX model runner (planning/policy_model.hpp)
// on the small model files of test/data (make_test_policy.py), and the real behavior.xml ticked with
// a policy in command and in shadow (planning/policy_decision.hpp).
#include "planning/policy_model.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <iostream>
#include <numbers>
#include <vector>

namespace P=planning::policy;
using planning::LaneChangeFsm;

namespace {
// A straight lane along x at lateral offset y, from x = -300 (its s = x + 300).
LanePath straight(double y) {
    std::vector<std::array<double,2>> xy;
    for(double x=-300;x<=600;x+=5) xy.push_back({x,y});
    return LanePath(xy,3.5);
}
std::array<float,P::obs_size> observe(const planning::Context& c,const P::ObservationExtras& e) {
    std::array<float,P::obs_size> out{};
    out.fill(-7.f);                                                   // every value written
    P::observe(c.w,c,e,out.data());
    return out;
}
std::array<float,P::ActionCount> mask(const planning::Context& c,const P::ObservationExtras& e,P::ActionSet set=P::ActionSet::All) {
    std::array<float,P::ActionCount> out{};
    out.fill(-7.f);
    P::action_mask(c,e,set,out.data());
    return out;
}
void expect_slot(const std::array<float,P::obs_size>& o,int lane,int k,std::array<float,5> want) {
    for(int i=0;i<5;++i) EXPECT_NEAR(o[size_t(P::Obs::slot(lane,k)+i)],want[size_t(i)],1e-5) << "lane "<<lane<<" slot "<<k<<" value "<<i;
}
void expect_empty(const std::array<float,P::obs_size>& o,int lane,int k) {expect_slot(o,lane,k,{0,0,0,0,0});}
} // namespace

/// @brief 자차와 앞차 및 주변 차량 관측값을 모델 입력 순서와 대조
TEST(PolicyObservation,EgoLeadAndVehiclesIndexByIndex) {
    planning::Context c;
    auto& w=c.w;
    w.x=0;w.y=.3;w.z=0;w.speed=20;w.set_speed=25;w.acc=w.lcc=true;
    w.lane=straight(0);w.left=straight(3.5);w.right=straight(-3.5);
    w.change_request=-1;
    w.lead=true;w.lead_gap=40;w.lead_speed=15;                        // closing at 5 m/s: TTC 8 s
    w.route={{900,{0},1}};w.path_s=300;                               // 600 m ahead the route wants lane 0 (left of 1)
    w.route[0].s=900;
    w.objects={
        {1,50,0,0,22,4.5,1.8},                                        // followed lane, 50 m ahead
        {10,120,0,0,21,6,2.5},                                        // a semitrailer: the tractor ...
        {11,108,0,0,21,13.6,2.55,NAN,NAN,10},                         // ... and its trailer: two slots
        {2,180,0,0,20,4.5,1.8},                                       // fourth ahead: no slot left
        {3,-30,0,0,19,4.5,1.8},                                       // followed lane, behind
        {4,30,3.5,0,0,4.5,1.8},                                       // parked in the left lane
        {5,60,3.5,std::numbers::pi,25,4.5,1.8},                       // going the other way: not counted
        {6,70,3.5,0,25,4.5,1.8,10,3},                                 // on an overpass: not counted
        {7,-60,-3.5,0,25,12,2.5},                                     // right lane, behind
        {8,260,0,0,20,4.5,1.8},                                       // beyond 200 m
        {9,10,20,0,20,4.5,1.8},                                       // on no lane
        {12,-90,1.9,0,23,4.5,2},                                      // between two lanes: the nearer (left)
    };
    P::ObservationExtras e;
    e.lane_index=1;e.lane_count=3;e.time_gap_s=1.5;e.speed_limit_mps=25;e.set_speed_ceiling_mps=27;e.lane_end_m=500;
    const auto o=observe(c,e);
    const std::vector<std::pair<int,float>> ego{
        {0,20/25.f},{1,1.f},{2,.5f},{3,1/3.f},{4,.75f},{5,1.f},{6,1.f},{7,0.f},{8,-1.f},
        {9,1.f},{10,0.f},{11,0.f},{12,0.f},{13,0.f},{14,0.f},{15,0.f},{16,.3f/4.5f},{17,1.f},{18,27/25.f},
        {19,-1.f},{20,600/1500.f},{21,.5f},{22,0.f},{23,1.f},
        {24,1.f},{25,.4f},{26,-.5f},{27,.125f}};
    for(const auto& [i,v]:ego) EXPECT_NEAR(o[size_t(i)],v,1e-5) << "index "<<i;
    // Followed lane: ahead nearest first (the car, the trailer, the tractor), behind the car at -30 m.
    expect_slot(o,0,0,{1,.5f,.2f,4.5f/20,0});
    expect_slot(o,0,1,{1,1.08f,.1f,13.6f/20,1});
    expect_slot(o,0,2,{1,1.2f,.1f,.3f,0});
    expect_slot(o,0,3,{1,-.3f,-.1f,4.5f/20,0});
    expect_empty(o,0,4);expect_empty(o,0,5);
    // Left: the parked car ahead, the box between two lanes behind; the other way and the overpass not.
    expect_slot(o,1,0,{1,.3f,-2,4.5f/20,0});
    expect_empty(o,1,1);expect_empty(o,1,2);
    expect_slot(o,1,3,{1,-.9f,.3f,4.5f/20,0});
    expect_empty(o,1,4);
    // Right: one behind.
    expect_empty(o,2,0);
    expect_slot(o,2,3,{1,-.6f,.5f,.6f,0});
    expect_empty(o,2,4);
    // The state machine in Signal to the left; a stop in force 100 m ahead.
    c.fsm.update({0,true,-1,true,"",0,false,0});
    c.signals=true;c.signal_stop.stop=true;c.signal_stop.light=true;c.signal_stop.s=410;c.signal_stop.distance_m=100;
    w.lead=false;w.route.clear();
    e.lane_end_m=INFINITY;e.speed_limit_mps=NAN;
    const auto o2=observe(c,e);
    EXPECT_EQ(o2[9],0.f);EXPECT_EQ(o2[10],1.f);EXPECT_EQ(o2[15],-1.f);
    EXPECT_NEAR(o2[22],1,1e-6);EXPECT_NEAR(o2[23],.4f,1e-6);
    EXPECT_EQ(o2[17],0.f);                                            // unknown limit: 0
    EXPECT_EQ(o2[19],0.f);EXPECT_EQ(o2[20],1.f);EXPECT_EQ(o2[21],1.f); // none: 1
    for(int i=24;i<28;++i) EXPECT_EQ(o2[size_t(i)],0.f);
}

/// @brief 존재하지 않는 차로 입력을 0으로 채움
TEST(PolicyObservation,MissingLanesAreZeros) {
    planning::Context c;
    c.w.speed=20;c.w.lane=straight(0);
    c.w.objects={{1,40,3.5,0,20,4.5,1.8},{2,-40,-3.5,0,20,4.5,1.8},{3,40,0,0,20,4.5,1.8}};
    const auto o=observe(c,{});
    EXPECT_EQ(o[5],0.f);EXPECT_EQ(o[6],0.f);
    expect_slot(o,0,0,{1,.4f,0,4.5f/20,0});
    for(int lane=1;lane<3;++lane) for(int k=0;k<6;++k) expect_empty(o,lane,k);
    // No lane at all: no offset, no vehicles.
    c.w.lane.reset();
    const auto none=observe(c,{});
    EXPECT_EQ(none[16],0.f);
    for(int i=P::obs_vehicles_at;i<P::obs_size;++i) EXPECT_EQ(none[size_t(i)],0.f);
}

// The paused game (2026-12-01 11:08:27, 11:15:42, 11:21:02): VehicleState's speed is NaN. A value
// that is not finite is missing (0, distances 1): the observation is finite, and the model's logits
// are numbers again (before: "logits not a number" for every decision of the pause).
/// @brief 관측값이 NaN이면 기본값으로 대체하고 모델 출력이 NaN이면 거부
TEST(PolicyObservation,ANonFiniteValueIsMissing) {
    planning::Context c;
    auto& w=c.w;
    w.speed=NAN;w.set_speed=20;w.lane=straight(0);w.left=straight(3.5);
    w.lead=true;w.lead_gap=40;w.lead_speed=15;                         // relative speed NaN - 15
    w.objects={{1,50,0,0,22,4.5,1.8},{2,30,3.5,0,NAN,4.5,1.8}};          // a box without a speed
    w.route={{NAN,{0},1}};w.path_s=300;                                 // an event without s
    P::ObservationExtras e;e.time_gap_s=1.3;e.set_speed_ceiling_mps=27;e.lane_end_m=NAN;
    const auto o=observe(c,e);
    for(int i=0;i<P::obs_size;++i) EXPECT_TRUE(std::isfinite(o[size_t(i)]))<<"index "<<i;
    EXPECT_EQ(o[P::Obs::speed],0.f);
    EXPECT_EQ(o[P::Obs::lead_valid],1.f);EXPECT_EQ(o[P::Obs::lead_relative_speed],0.f);EXPECT_EQ(o[P::Obs::lead_inverse_ttc],0.f);
    EXPECT_EQ(o[P::Obs::lane_end_distance],1.f);EXPECT_EQ(o[P::Obs::route_distance],1.f);EXPECT_EQ(o[P::Obs::stop_distance],1.f);
    expect_slot(o,0,0,{1,.5f,0,4.5f/20,0});                              // its relative speed missing
    expect_slot(o,1,0,{1,.3f,0,4.5f/20,0});
    // Through the real runner with the test model: numbers, not "logits not a number".
    P::Model model;
    ASSERT_TRUE(model.load(std::string(ETS2_TEST_DATA)+"/test-policy.onnx"))<<model.error();
    const auto m=mask(c,e);
    const auto out=model.run(o.data(),m.data());
    EXPECT_TRUE(out.ok)<<out.error;
    // The same world before the fix: a NaN speed in the observation gives NaN logits.
    auto raw=o;raw[P::Obs::speed]=NAN;
    const auto bad=model.run(raw.data(),m.data());
    EXPECT_FALSE(bad.ok);EXPECT_EQ(bad.error,"logits not a number");
}

/// @brief 차로 파일 정보를 정책 입력과 속도 제한에 반영
TEST(PolicyObservation,LaneFileValues) {
    planning::World w;
    w.lane=straight(0);w.left=straight(3.5);w.path_s=1000;w.lane->start_s=900;     // file from s 900, ends at 1800
    // Without rank and count: index 1 if a right lane exists, else 0; count 1 + left + right.
    auto n=P::lane_numbers({},w);
    EXPECT_EQ(n.index,0);EXPECT_EQ(n.count,2);EXPECT_FALSE(n.from_file);
    w.right=straight(-3.5);
    n=P::lane_numbers({},w);
    EXPECT_EQ(n.index,1);EXPECT_EQ(n.count,3);
    // Top-level fields (rank from the left), then the last "lanes" event passed.
    auto facts=P::lane_file_facts(nlohmann::json::parse(R"({"lane_rank":0,"lane_count":2,"events":[
        {"type":"lanes","s":950,"rank":1,"count":3},{"type":"lanes","s":1200,"lane_rank":0,"lane_count":2},
        {"type":"lane_end","s":1500,"merge":"left"},{"type":"lane_end","s":800}]})"));
    n=P::lane_numbers(facts,w);
    EXPECT_EQ(n.index,1);EXPECT_EQ(n.count,3);EXPECT_TRUE(n.from_file);
    w.path_s=1300;
    n=P::lane_numbers(facts,w);
    EXPECT_EQ(n.index,1);EXPECT_EQ(n.count,2);
    // A rank outside the count is none.
    facts=P::lane_file_facts(nlohmann::json::parse(R"({"lane_rank":3,"lane_count":2})"));
    w.path_s=1000;
    EXPECT_FALSE(P::lane_numbers(facts,w).from_file);
    // Lane end: the lane_end event ahead; the file's end only when it is not the distance limit.
    facts=P::lane_file_facts(nlohmann::json::parse(R"({"events":[{"type":"lane_end","s":1500},{"type":"lane_end","s":800}]})"));
    EXPECT_NEAR(P::lane_end_distance(facts,w),500,1e-9);
    EXPECT_TRUE(std::isinf(P::lane_end_distance({},w)));              // no end_reason: unknown
    w.lane_end_reason="distance_limit";
    EXPECT_TRUE(std::isinf(P::lane_end_distance({},w)));
    w.lane_end_reason="lane_ends";
    EXPECT_NEAR(P::lane_end_distance({},w),800,1e-9);                 // 900 + 900 - 1000
    EXPECT_NEAR(P::lane_end_distance(facts,w),500,1e-9);
    // The ceiling: the limit with drive_speed's 9 % less 0.3 m/s, at most the cruise maximum.
    EXPECT_NEAR(P::set_speed_ceiling(80/3.6,100/3.6),80/3.6*1.09-.3,1e-9);
    EXPECT_NEAR(P::set_speed_ceiling(0,100/3.6),100/3.6,1e-9);
    EXPECT_NEAR(P::set_speed_ceiling(NAN,90/3.6),90/3.6,1e-9);
    EXPECT_NEAR(P::set_speed_ceiling(130/3.6,100/3.6),100/3.6,1e-9);
}

/// @brief 설정 속도가 허용 상한을 초과하지 않도록 제한
TEST(PolicyObservation,SetSpeedClippedToTheCeiling) {
    // Index 1: the driver's set speed, at most the ceiling of index 18 (docs/38).
    planning::Context c;
    c.w.speed=20;c.w.set_speed=30;c.w.lane=straight(0);
    P::ObservationExtras e;e.set_speed_ceiling_mps=80/3.6*1.09-.3;
    auto o=observe(c,e);
    EXPECT_NEAR(o[1],e.set_speed_ceiling_mps/25,1e-6);
    EXPECT_NEAR(o[18],e.set_speed_ceiling_mps/25,1e-6);
    c.w.set_speed=20;
    o=observe(c,e);
    EXPECT_NEAR(o[1],20/25.f,1e-6);                                   // under the ceiling: as set
    e.set_speed_ceiling_mps=0;c.w.set_speed=30;
    o=observe(c,e);
    EXPECT_NEAR(o[1],30/25.f,1e-6);                                   // no ceiling given: as set
}

/// @brief 차로 변경 간격 대기 시간 상한 적용
TEST(PolicyMask,WaitLimit) {
    // docs/38, the limit of waiting: more than wait_max_s (10 s) in WaitGap masks that side.
    planning::Context c;
    auto& w=c.w;
    w.speed=25;w.set_speed=25;w.lane=straight(0);w.left=straight(3.5);w.right=straight(-3.5);
    w.objects={{1,-5,3.5,0,25,4.5,1.8}};                              // beside, in the left lane
    P::ObservationExtras e;e.set_speed_ceiling_mps=27;
    const auto tick=[&](double t,int side) {w.t=t;c.begin();c.want_side=side;c.want_reason=side?"policy":"";c.end();};
    const auto left=[&](const P::SettingLimits& limits={}) {
        std::array<float,P::ActionCount> out{};
        P::action_mask(c,e,P::ActionSet::Lane,out.data(),limits);
        return out;
    };
    for(int k=0;k<=30;++k) tick(k/10.0,-1);                           // Signal from 0 s, WaitGap at 3.0 s
    ASSERT_EQ(c.fsm.state(),LaneChangeFsm::WaitGap);
    EXPECT_NEAR(c.wait_gap_since,3.0,1e-9);
    for(int k=31;k<=130;++k) tick(k/10.0,-1);
    EXPECT_NEAR(P::wait_gap_s(c),10.0,1e-9);
    EXPECT_EQ(left()[1],1.f);                                         // 10 s: not more than the limit
    tick(13.1,-1);
    EXPECT_NEAR(P::wait_gap_s(c),10.1,1e-9);
    auto m=left();
    EXPECT_EQ(m[1],0.f);                                              // more: masked
    EXPECT_EQ(m[2],1.f);                                              // the other side is its own (free)
    EXPECT_EQ(left({.wait_max_s=20})[1],1.f);                         // a longer limit
    // The wish withdrawn: the change is given up and the wait forgotten.
    tick(13.2,0);
    EXPECT_EQ(c.fsm.state(),LaneChangeFsm::Abort);
    EXPECT_TRUE(std::isnan(c.wait_gap_since));
    EXPECT_EQ(P::wait_gap_s(c),0.0);
    tick(13.3,0);
    EXPECT_EQ(c.fsm.state(),LaneChangeFsm::Idle);
    EXPECT_EQ(left()[1],0.f);                                         // still blocked: no new start
    w.objects.clear();
    EXPECT_EQ(left()[1],1.f);                                         // the gap free: a new change may start
    // A new change: its wait counts from its own WaitGap.
    for(int k=0;k<=30;++k) tick(14+k/10.0,-1);
    ASSERT_EQ(c.fsm.state(),LaneChangeFsm::WaitGap);
    EXPECT_NEAR(c.wait_gap_since,17.0,1e-9);                          // the new wait counts from its own start
}

/// @brief 차로 상태와 설정에 따라 가능한 행동만 허용
TEST(PolicyMask,LaneChangesAndSettings) {
    planning::Context c;
    auto& w=c.w;
    w.speed=25;w.set_speed=25;w.lane=straight(0);w.left=straight(3.5);
    P::ObservationExtras e;e.set_speed_ceiling_mps=27;e.time_gap_s=1.3;
    auto m=mask(c,e);
    EXPECT_EQ(m,(std::array<float,7>{1,1,0,1,1,1,1}));                // no right lane
    EXPECT_EQ(mask(c,e,P::ActionSet::Lane),(std::array<float,7>{1,1,0,0,0,0,0}));
    // Settings at their limits.
    w.set_speed=27;e.time_gap_s=3;
    EXPECT_EQ(mask(c,e),(std::array<float,7>{1,1,0,0,1,1,0}));
    w.set_speed=40/3.6;e.time_gap_s=1;
    EXPECT_EQ(mask(c,e),(std::array<float,7>{1,1,0,1,0,0,1}));
    w.set_speed=25;e.time_gap_s=1.3;
    // A vehicle beside in the left lane: a change cannot start ...
    w.objects={{1,-5,3.5,0,25,4.5,1.8}};
    EXPECT_EQ(mask(c,e)[1],0.f);
    // ... but goes on being wanted while the state machine signals or waits for that side.
    c.fsm.update({0,true,-1,true,"vehicle beside",0,false,0});
    ASSERT_EQ(c.fsm.state(),LaneChangeFsm::Signal);
    EXPECT_EQ(mask(c,e)[1],1.f);
    c.fsm.update({3,true,-1,true,"vehicle beside",0,false,0});
    ASSERT_EQ(c.fsm.state(),LaneChangeFsm::WaitGap);
    EXPECT_EQ(mask(c,e)[1],1.f);
    // Signalling to the right does not open the blocked left.
    c.fsm.reset();c.fsm.update({0,true,1,true,"",0,false,0});
    EXPECT_EQ(mask(c,e)[1],0.f);
    // Moving over to the right (state machine, or the executor alone): never left; right goes on
    // even where no right lane file exists.
    w.objects.clear();
    c.fsm.reset();c.fsm.update({0,false,0,true,"",1,false,0});
    ASSERT_EQ(c.fsm.state(),LaneChangeFsm::Execute);
    m=mask(c,e);
    EXPECT_EQ(m[1],0.f);EXPECT_EQ(m[2],1.f);
    c.fsm.reset();w.change_active=1;
    EXPECT_EQ(mask(c,e)[1],0.f);
    w.change_active=0;
    EXPECT_EQ(mask(c,e)[1],1.f);
    // A stop in force within 80 m: no change (also not one signalling); beyond it, or not acted on: free.
    c.signals=true;c.signal_stop.stop=true;c.signal_stop.light=true;c.signal_stop.s=400;c.signal_stop.distance_m=70;
    EXPECT_EQ(mask(c,e)[1],0.f);
    c.fsm.update({0,true,-1,true,"",0,false,0});
    EXPECT_EQ(mask(c,e)[1],0.f);
    c.fsm.reset();
    c.signal_stop.distance_m=90;
    EXPECT_EQ(mask(c,e)[1],1.f);
    c.signal_stop.distance_m=70;c.signals=false;
    EXPECT_EQ(mask(c,e)[1],1.f);
    // The action: argmax over the allowed ones.
    const std::array<float,7> logits{0,3,9,1,1,1,1},allowed{1,1,0,0,0,0,0};
    EXPECT_EQ(P::choose(logits.data(),allowed.data()),P::ChangeLeft);
    EXPECT_EQ(P::action_side(P::ChangeLeft),-1);EXPECT_EQ(P::action_side(P::ChangeRight),1);EXPECT_EQ(P::action_side(P::SpeedUp),0);
}

namespace {
// make_test_policy.py's linear function.
std::array<float,7> test_logits(const std::array<float,P::obs_size>& obs,const std::array<float,7>& m) {
    std::array<float,7> out{};
    for(int j=0;j<7;++j) {
        double v=j/100.0;
        for(int i=0;i<P::obs_size;++i) v+=obs[size_t(i)]*(((7*i+3*j)%11-5)/10.0);
        out[size_t(j)]=m[size_t(j)]>.5f?float(v):-1e9f;
    }
    return out;
}
} // namespace

/// @brief 모델의 입력과 출력 계약에 맞는 추론 확인
TEST(PolicyModel,RunsAContractModel) {
    P::Model model;
    ASSERT_TRUE(model.load(ETS2_TEST_DATA "/test-policy.onnx")) << model.error();
    EXPECT_TRUE(model.ready());
    EXPECT_EQ(model.action_set(),"all");
    EXPECT_EQ(model.metadata().at("decision_period_s"),"1.0");
    std::array<float,P::obs_size> obs{};
    for(int i=0;i<P::obs_size;++i) obs[size_t(i)]=float(std::sin(i*.7));
    for(const auto& allowed:{std::array<float,7>{1,1,1,1,1,1,1},std::array<float,7>{1,1,0,0,0,0,0},std::array<float,7>{1,0,1,0,1,0,1}}) {
        const auto out=model.run(obs.data(),allowed.data());
        ASSERT_TRUE(out.ok) << out.error;
        const auto want=test_logits(obs,allowed);
        for(int j=0;j<7;++j) EXPECT_NEAR(out.logits[size_t(j)],want[size_t(j)],std::abs(want[size_t(j)])*1e-5+1e-4) << "action "<<j;
        EXPECT_EQ(P::choose(out.logits.data(),allowed.data()),P::choose(want.data(),allowed.data()));
    }
    // A known argmax: obs[0] alone weighs action j by ((3j % 11) - 5) / 10, plus j / 100: -0.5,
    // -0.19, 0.12, 0.43, -0.36, -0.05, 0.26; speed_up the largest.
    obs.fill(0);obs[0]=1;
    const std::array<float,7> all{1,1,1,1,1,1,1},lane{1,1,1,0,0,0,0};
    EXPECT_EQ(P::choose(model.run(obs.data(),all.data()).logits.data(),all.data()),P::SpeedUp);
    // Among the lane actions: right.
    const auto out=model.run(obs.data(),lane.data());
    EXPECT_EQ(P::choose(out.logits.data(),lane.data()),P::ChangeRight);
    EXPECT_FLOAT_EQ(out.logits[3],-1e9f);
}

/// @brief 호환되지 않는 모델 파일을 원인과 함께 거부
TEST(PolicyModel,RefusesOtherFilesWithAReason) {
    P::Model model;
    EXPECT_FALSE(model.load(ETS2_TEST_DATA "/test-policy-wrong-version.onnx"));
    EXPECT_EQ(model.error(),"metadata contract_version is 2, wanted 1");
    EXPECT_FALSE(model.ready());
    const std::array<float,P::obs_size> obs{};const std::array<float,7> m{1,1,1,1,1,1,1};
    auto out=model.run(obs.data(),m.data());
    EXPECT_FALSE(out.ok);EXPECT_EQ(out.error,"metadata contract_version is 2, wanted 1");
    EXPECT_FALSE(model.load(ETS2_TEST_DATA "/no-such-model.onnx"));
    EXPECT_NE(model.error().find("model file not found"),std::string::npos);
    EXPECT_FALSE(model.load(""));
    // Not an ONNX file at all: refused, no exception.
    EXPECT_FALSE(model.load(ETS2_TEST_DATA "/make_test_policy.py"));
    EXPECT_NE(model.error().find("cannot load the model"),std::string::npos) << model.error();
    // A good file after a bad one.
    EXPECT_TRUE(model.load(ETS2_TEST_DATA "/test-policy.onnx"));
}

/// @brief 실사용 정책을 불러와 행동 점수 확인
TEST(PolicyModel,TheGameModelLoads) {
    // The model the launcher gives the planner (apps/learn/models/policy-lane.onnx, trained in the
    // simulator): its metadata accepted and a decision for an observation of the planner's own,
    // whatever the decision is. Skipped while the file does not exist.
    const std::string path=ETS2_TEST_DATA "/../../../../../apps/learn/models/policy-lane.onnx";
    if(!std::filesystem::exists(path)) GTEST_SKIP() << "no model file " << path;
    P::Model model;
    ASSERT_TRUE(model.load(path)) << model.error();
    EXPECT_EQ(model.action_set(),"lane");
    EXPECT_EQ(model.metadata().at("actions"),"keep,change_left,change_right,speed_up,speed_down,gap_shorter,gap_longer");
    planning::Context c;
    c.w.speed=22;c.w.set_speed=23;c.w.lane=straight(0);c.w.left=straight(3.5);
    c.w.lead=true;c.w.lead_gap=50;c.w.lead_speed=17;
    c.w.objects={{1,55,0,0,17,6.2,2.5},{2,40,0,0,17,13.6,2.55,NAN,NAN,1},{3,-60,3.5,0,25,4.5,1.8}};
    P::ObservationExtras e;e.lane_count=2;e.speed_limit_mps=80/3.6;e.set_speed_ceiling_mps=P::set_speed_ceiling(80/3.6,100/3.6);
    const auto o=observe(c,e);
    const auto m=mask(c,e,P::ActionSet::Lane);
    const auto out=model.run(o.data(),m.data());
    ASSERT_TRUE(out.ok) << out.error;
    const int action=P::choose(out.logits.data(),m.data());
    EXPECT_GT(m[size_t(action)],.5f);
    for(int a=P::SpeedUp;a<P::ActionCount;++a) EXPECT_FLOAT_EQ(out.logits[size_t(a)],-1e9f);
    std::cout<<"policy-lane.onnx: "<<P::action_names[size_t(action)]<<" (logits";
    for(const float l:out.logits) std::cout<<" "<<l;
    std::cout<<")"<<std::endl;
}

namespace {
// The real tree with a policy stand-in, ticked at 10 Hz from k = 0 (t = k / 10), the decision
// before each tick as the planner node makes it. The truck in the middle of three lanes.
struct PolicyPlanner {
    planning::Context c;
    BT::BehaviorTreeFactory factory;
    BT::Tree tree;
    P::Decisions decisions;
    int wanted=P::Keep;bool available=true;
    P::ModelFunction model=[this](const float*,const float*) {
        P::ModelOutput out;
        if(!available) {out.error="no model loaded";return out;}
        out.ok=true;out.logits.fill(0);out.logits[size_t(wanted)]=5;
        return out;
    };
    explicit PolicyPlanner(const char* policy) {
        c.policy=policy;
        planning::register_nodes(factory,c);
        tree=factory.createTreeFromFile(ETS2_BEHAVIOR_TREE);
        c.w.acc=c.w.lcc=true;c.w.speed=c.w.set_speed=25;
        c.w.lane=straight(0);c.w.left=straight(3.5);c.w.right=straight(-3.5);c.w.gap_front_m=6;c.w.gap_rear_m=15;
    }
    std::optional<P::DecisionRecord> last;
    std::string tick(int k) {
        c.w.t=k/10.0;
        if(c.policy!="off") decisions.before_tick(c,P::ObservationExtras{},model);
        c.begin();tree.tickOnce();c.end();
        if(auto r=decisions.after_tick(c)) last=r;
        return c.decision;
    }
    void run(int k0,int k1) {for(int k=k0;k<k1;++k) tick(k);}
};
} // namespace

/// @brief 정책의 차로 변경 요청을 상태 전이와 연결
TEST(PolicyTree,CommandTakesALaneChangeThroughTheStateMachine) {
    PolicyPlanner p("command");
    p.wanted=P::ChangeLeft;
    EXPECT_EQ(p.tick(0),"lane change left (policy): signalling");
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Signal);
    EXPECT_EQ(planning::turn_signal(p.c),-1);                         // automatic: the planner's signal
    p.run(1,30);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Signal);                 // 2.9 s of signal
    p.tick(30);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::WaitGap);
    EXPECT_EQ(p.c.decision,"lane change left (policy): gap free");
    p.c.w.change_active=-1;p.tick(31);                                // drive_speed moves over
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Execute);
    EXPECT_EQ(planning::turn_signal(p.c),-1);
    // keep while moving over (the decision at 4.0 s): the change goes on to the end.
    p.wanted=P::Keep;p.run(32,46);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Execute);
    p.c.w.change_active=0;p.tick(46);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Done);
    p.tick(47);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Idle);                   // nobody wants it any more
    EXPECT_EQ(p.c.decision,"keep lane");
    EXPECT_EQ(planning::turn_signal(p.c),0);
    // Decisions at 0-4 s: left four times (the tree's ChangeLane followed each), then keep.
    EXPECT_EQ(p.decisions.status("command"),"policy command: keep, agree 5/5, tree wanted a side 4/4, policy wanted a side 4");
}

/// @brief 실행 전 차로 유지 명령이 들어오면 변경 취소
TEST(PolicyTree,CommandKeepBeforeExecuteCancels) {
    PolicyPlanner p("command");
    p.wanted=P::ChangeRight;
    p.run(0,15);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Signal);
    EXPECT_EQ(p.c.fsm.side(),1);
    // The decision at 2.0 s says keep: the change is cancelled before the truck moves.
    p.wanted=P::Keep;p.run(15,20);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Signal);                 // held until the next decision
    p.tick(20);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Abort);
    p.tick(21);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Idle);
    EXPECT_EQ(planning::turn_signal(p.c),0);
    // Actions 3-6 want no side either.
    p.wanted=P::SpeedUp;p.run(22,60);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Idle);
}

/// @brief 정책 제어 시 자동 추월과 우측 복귀를 억제하고 오류 시 차로 유지
TEST(PolicyTree,CommandSkipsOvertakeAndKeepRightAndFallsBackToKeepLane) {
    // A slow lead with the left lane free and the auto policy: the rule tree would overtake.
    PolicyPlanner p("command");
    p.c.overtake_policy="auto";
    p.c.w.lead=true;p.c.w.lead_gap=60;p.c.w.lead_speed=20;
    p.run(0,200);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Idle);
    EXPECT_EQ(p.c.decision,"keep lane");
    // Without a model: the policy branch fails and keep lane takes over; the status says why.
    PolicyPlanner q("command");
    q.available=false;q.wanted=P::ChangeLeft;
    q.run(0,50);
    EXPECT_EQ(q.c.fsm.state(),LaneChangeFsm::Idle);
    EXPECT_EQ(q.c.decision,"keep lane");
    EXPECT_EQ(q.decisions.status("command"),"policy command: unavailable (no model loaded)");
    ASSERT_TRUE(q.last);
    EXPECT_FALSE(q.last->output.ok);
    // The rule branches above it stay: the driver's signal wins over the policy's other side.
    PolicyPlanner d("command");
    d.wanted=P::ChangeRight;d.c.w.signal=-1;d.c.signal_since=0;
    EXPECT_EQ(d.tick(0),"lane change left (driver): signalling");
    // A stop in force within 80 m: the mask leaves the policy only keep (from the decision after
    // the tree first decided the stop), and the branch's StopNotNear would hold it too.
    PolicyPlanner s("command");
    s.wanted=P::ChangeLeft;s.c.signals=true;
    s.c.signal_settings.red_decel_mps2=INFINITY;                       // every red a stop (54 m at speed: 3.2 m/s^2 passes it)
    s.c.w.lights={[] {planning::TrafficLight l;l.s=360;l.prefab_uid=1;l.known=true;l.state=2;return l;}()};s.c.w.semaphores_age_s=.05;
    s.c.w.path_s=300;
    EXPECT_EQ(s.tick(0),"policy lane change held: stopping at a traffic light; traffic light: stop (red)");
    s.run(1,30);
    EXPECT_EQ(s.c.fsm.state(),LaneChangeFsm::Idle);
    EXPECT_EQ(s.c.decision,"keep lane; traffic light: stop (red)");
    ASSERT_TRUE(s.last);
    EXPECT_EQ(s.last->mask[1],0.f);EXPECT_EQ(s.last->action,P::Keep);
}

/// @brief 관찰 모드에서 행동 트리 출력을 유지하며 정책 일치율 집계
TEST(PolicyTree,ShadowLeavesTheTreeAloneAndCountsAgreement) {
    // The same drive with the policy off and in shadow (a policy that always wants left): the
    // same decisions and states every tick.
    PolicyPlanner off("off"),shadow("shadow");
    shadow.wanted=P::ChangeLeft;
    // The truck in the rightmost of two lanes (no keep right).
    for(auto* p:{&off,&shadow}) {p->c.overtake_policy="auto";p->c.w.right.reset();}
    const auto both=[&](auto&& change,int k0,int k1) {
        change(off);change(shadow);
        for(int k=k0;k<k1;++k) {
            const auto a=off.tick(k),b=shadow.tick(k);
            const auto policy_text=shadow.decisions.status("shadow");
            ASSERT_EQ(a,b) << "tick "<<k;
            ASSERT_EQ(off.c.fsm.state(),shadow.c.fsm.state()) << "tick "<<k;
            ASSERT_EQ(planning::turn_signal(off.c),planning::turn_signal(shadow.c)) << "tick "<<k;
        }
    };
    both([](PolicyPlanner&) {},0,20);                                 // nothing to do: keep (the policy disagrees)
    both([](PolicyPlanner& p) {p.c.w.signal=-1;p.c.signal_since=2;},20,60);       // the driver's left signal: agree
    both([](PolicyPlanner& p) {p.c.w.signal=0;},60,80);
    both([](PolicyPlanner& p) {p.c.w.lead=true;p.c.w.lead_gap=60;p.c.w.lead_speed=20;},80,200); // overtake after 8 s
    EXPECT_EQ(shadow.c.fsm.side(),-1);
    EXPECT_EQ(shadow.c.active_reason,"overtake");
    const auto& d=shadow.decisions;
    EXPECT_EQ(d.decisions,20);
    EXPECT_EQ(d.policy_wanted,20);
    // The tree wanted the left at the decisions 2-5 s (the driver's signal, off at 6.0 s) and
    // 16-19 s (overtaking after 8 s of the slow lead from 8.0 s): 8 of 20.
    EXPECT_EQ(d.tree_wanted,8);EXPECT_EQ(d.tree_wanted_agreed,8);EXPECT_EQ(d.agreed,8);
    EXPECT_EQ(d.status("shadow"),"policy shadow: change_left, agree 8/20, tree wanted a side 8/8, policy wanted a side 20");
    ASSERT_TRUE(shadow.last);
    EXPECT_EQ(shadow.last->tree_side,-1);EXPECT_EQ(shadow.last->tree_reason,"overtake");EXPECT_TRUE(shadow.last->agree);
    // One record line as the planner publishes it.
    const auto j=P::record_json(*shadow.last,d);
    for(const char* key:{"t","mode","ok","mask","logits","action","action_name","policy_side","tree_side","tree_reason","agree","counts","obs"})
        EXPECT_TRUE(j.contains(key)) << key;
    EXPECT_EQ(j["obs"].size(),118u);EXPECT_EQ(j["mask"].size(),7u);
    EXPECT_EQ(j["mask"][3],0.f);                                      // the lane set by default
    std::cout<<"record: "<<j.dump()<<std::endl;
}
