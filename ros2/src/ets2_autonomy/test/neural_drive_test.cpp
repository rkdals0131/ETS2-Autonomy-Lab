/// 검증 수준: 통합 시험
// The neural policy in drive_speed (control/neural_drive.hpp, control/direct_control.hpp) and the planner's neural policy child
// (planner/neural_child.hpp): the answer message both sides share, the fallback rules and the controls'
// application, with values worked out by hand.
#include "control/lane_change_log.hpp"
#include "control/lcc_state.hpp"
#include "control/policy_drive.hpp"
#include "control/traj_reference.hpp"
#include "planner/neural_child.hpp"
#include <gtest/gtest.h>
#include <array>
#include <chrono>
#include <numbers>
#include <condition_variable>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <optional>
#include <vector>

namespace {
nlohmann::json answer(const std::string& mode="drive") {
    return nlohmann::json::parse(R"({"kind":"answer","mode":")"+mode+R"(","stamp_ns":1000000000,"t":5.0,"solve_ms":31.5,"branch":"lane/go","lever":0,
        "controls":{"dt":0.1,"steer":[0.0,0.2,0.4],"accel":[0.5,-1.0,-9.0]}})");
}
neural::Frame driving() {
    neural::Frame f;
    f.drive=f.answer=f.planner_drive=f.child_alive=true;f.answer_age_s=.1;
    f.acc_run=f.lcc=f.relative_steering=f.steering_feedback=true;
    return f;
}
} // namespace

/// @brief 명령 표본 사이의 보간과 마지막 시점 이후 처리
TEST(NeuralDrive,ControlsBetweenAndPastTheSteps) {
    std::string why;
    const auto a=neural::answer_from(answer(),why);
    ASSERT_TRUE(a) << why;
    EXPECT_EQ(a->branch,"lane/go");EXPECT_EQ(a->stamp_ns,1000000000);EXPECT_DOUBLE_EQ(a->solve_ms,31.5);
    // 0.05 s: halfway from 0 to 0.2, slope 0.2/0.1 = 2 units/s, the first request.
    auto u=a->controls.at(.05);
    EXPECT_NEAR(u.steer,.1,1e-12);EXPECT_NEAR(u.rate,2,1e-12);EXPECT_DOUBLE_EQ(u.accel,.5);
    // 0.15 s: 0.2 + 0.5 * 0.2, the second request.
    u=a->controls.at(.15);
    EXPECT_NEAR(u.steer,.3,1e-12);EXPECT_DOUBLE_EQ(u.accel,-1.0);
    // Past the last step: the last steering held (rate 0), the last request.
    u=a->controls.at(.35);
    EXPECT_DOUBLE_EQ(u.steer,.4);EXPECT_DOUBLE_EQ(u.rate,0);EXPECT_DOUBLE_EQ(u.accel,-9.0);
    // The request within the full brake (8.1) and the style's ceiling; the steering within [-1, 1].
    EXPECT_DOUBLE_EQ(direct_accel(u,direct_brake_max_mps2,1.2),-8.1);
    EXPECT_DOUBLE_EQ(direct_accel({0,0,2.0},direct_brake_max_mps2,1.2),1.2);
    EXPECT_DOUBLE_EQ(direct_steer({1.3,0,0}),1.0);EXPECT_DOUBLE_EQ(direct_steer({-1.3,0,0}),-1.0);
}

/// @brief 유효하지 않은 신경망 응답 거부
TEST(NeuralDrive,InvalidAnswers) {
    std::string why;
    auto m=answer();m["controls"]["steer"]=nlohmann::json::array({0.0});
    EXPECT_FALSE(neural::answer_from(m,why));EXPECT_EQ(why,"invalid controls");
    m=answer();m["controls"]["dt"]=0;
    EXPECT_FALSE(neural::answer_from(m,why));
    m=answer();m["controls"]["accel"]=nlohmann::json::array();
    EXPECT_FALSE(neural::answer_from(m,why));
    m=answer();m.erase("controls");
    EXPECT_FALSE(neural::answer_from(m,why));EXPECT_EQ(why,"no controls");
    m=answer();m.erase("stamp_ns");
    EXPECT_FALSE(neural::answer_from(m,why));
    EXPECT_FALSE(neural::answer_from(nlohmann::json::parse(R"({"kind":"child","state":"exited"})"),why));
}

/// @brief 제어 권한과 응답 유효성의 판단 순서 확인
TEST(NeuralDrive,GateOrder) {
    const neural::Settings s;   // 0.3 s
    using W=neural::Why;
    EXPECT_EQ(neural::gate(driving(),s),W::Drives);
    auto f=driving();f.answer_age_s=.3;EXPECT_EQ(neural::gate(f,s),W::Drives);
    f.answer_age_s=.31;EXPECT_EQ(neural::gate(f,s),W::Stale);
    f.answer_age_s=-1;EXPECT_EQ(neural::gate(f,s),W::Stale);
    f.answer_age_s=NAN;EXPECT_EQ(neural::gate(f,s),W::Stale);
    f=driving();f.drive=false;EXPECT_EQ(neural::gate(f,s),W::Off);
    // A fresh plan must not steer away from the assigned booth.
    f=driving();f.toll_plaza=true;EXPECT_EQ(neural::gate(f,s),W::TollPlaza);
    f.toll_plaza=false;EXPECT_EQ(neural::gate(f,s),W::Drives);
    f=driving();f.child_alive=false;f.answer=false;EXPECT_EQ(neural::gate(f,s),W::ChildExit);
    f=driving();f.invalid=true;EXPECT_EQ(neural::gate(f,s),W::Invalid);
    f=driving();f.answer=false;EXPECT_EQ(neural::gate(f,s),W::NoAnswer);
    f=driving();f.planner_drive=false;EXPECT_EQ(neural::gate(f,s),W::NotDriveMode);
    f=driving();f.acc_run=false;EXPECT_EQ(neural::gate(f,s),W::AccOff);
    f=driving();f.acc_emergency=true;EXPECT_EQ(neural::gate(f,s),W::AccEmergency);
    f=driving();f.lcc=false;EXPECT_EQ(neural::gate(f,s),W::LccOff);
    f=driving();f.driver_steering=true;EXPECT_EQ(neural::gate(f,s),W::DriverSteering);
    f=driving();f.relative_steering=false;EXPECT_EQ(neural::gate(f,s),W::AbsoluteSteering);
    f=driving();f.steering_feedback=false;EXPECT_EQ(neural::gate(f,s),W::NoSteeringFeedback);
    // A stale answer is reported before the driver's own takeover reasons.
    f=driving();f.answer_age_s=1;f.driver_steering=true;EXPECT_EQ(neural::gate(f,s),W::Stale);
}

/// @brief 수신 메시지에 맞춰 최신 제어 상태 갱신
TEST(NeuralDrive,StateFollowsTheMessages) {
    neural::State st;
    st.receive(answer());
    ASSERT_TRUE(st.answer);EXPECT_TRUE(st.child_alive);EXPECT_FALSE(st.invalid);
    // A child that exits drops the answer in use.
    st.receive(nlohmann::json::parse(R"({"kind":"child","state":"exited","error":"pipe closed"})"));
    EXPECT_FALSE(st.answer);EXPECT_FALSE(st.child_alive);EXPECT_EQ(st.child_error,"pipe closed");
    st.receive(nlohmann::json::parse(R"({"kind":"child","state":"started"})"));
    EXPECT_TRUE(st.child_alive);EXPECT_FALSE(st.answer);
    // An answer that does not parse holds the fallback until a good one.
    auto bad=answer();bad["controls"]["steer"]=nlohmann::json::array({0.0,NAN});
    st.receive(answer());st.receive(bad);
    EXPECT_TRUE(st.invalid);EXPECT_FALSE(st.answer);
    st.receive(answer());EXPECT_FALSE(st.invalid);
    // The reason is said when it changes only.
    EXPECT_TRUE(st.changed(neural::Why::Stale));EXPECT_FALSE(st.changed(neural::Why::Stale));EXPECT_TRUE(st.changed(neural::Why::Drives));
}

/// @brief 자식 프로세스의 응답을 제어 적용 판단까지 전달
TEST(NeuralDrive,ChildAnswerMessageReachesTheGate) {
    // The child's line (traj_policy.py) as the planner publishes it, read back by drive_speed.
    const std::string line=R"({"traj":[[0.0,0,0,0,8]],"lever":-1,"branch":"left/go","choice":4,"policy_log":"neural-20261218-000000.jsonl.gz","policy_step":27,"solve_ms":28.4,"controls":{"dt":0.1,"steer":[0.1,0.1],"accel":[0.3]}})";
    const auto m=NeuralChild::answer_message(line,2000000000,7.5,2020000000,2045000000,"drive");
    EXPECT_DOUBLE_EQ(m.at("solve_ms").get<double>(),25.0);EXPECT_DOUBLE_EQ(m.at("latency_ms").get<double>(),45.0);
    EXPECT_EQ(m.at("choice"),4);EXPECT_EQ(m.at("policy_step"),27);
    EXPECT_EQ(m.at("policy_log"),"neural-20261218-000000.jsonl.gz");
    EXPECT_DOUBLE_EQ(m.at("child_ms").get<double>(),28.4);EXPECT_EQ(m.at("lever"),-1);
    neural::State st;st.receive(m);
    ASSERT_TRUE(st.answer);EXPECT_EQ(st.answer->branch,"left/go");EXPECT_EQ(st.answer->mode,"drive");
    auto f=driving();f.answer_age_s=double(2100000000-st.answer->stamp_ns)/1e9;
    EXPECT_EQ(neural::gate(f,{}),neural::Why::Drives);
    // A line that is not JSON: an answer message with an error and no controls, which drive_speed rejects.
    const auto broken=NeuralChild::answer_message("Traceback",0,0,0,0,"drive");
    EXPECT_TRUE(broken.contains("error"));
    st.receive(broken);EXPECT_TRUE(st.invalid);
}

/// @brief 예측 궤적을 세계 좌표로 복원
TEST(NeuralDrive,AnswerPathInTheWorld) {
    // pose (100, 50) heading +y (pi/2): the row's x ahead is +y in the world, its y (left) is -x.
    auto m=answer();
    m["pose"]={100.0,50.0,std::numbers::pi/2};
    m["traj"]=nlohmann::json::parse("[[-0.1,-0.5,0,0,8],[0.0,0,0,0,8],[1.0,10,2,0,8],[1.0,20,0,0,8],[2.0,null,0,0,8]]");
    std::string why;
    const auto a=neural::answer_from(m,why);
    ASSERT_TRUE(a) << why;
    // The repeated time and the null row dropped.
    ASSERT_EQ(a->path.size(),3u);
    EXPECT_NEAR(a->path[0].x,100,1e-9);EXPECT_NEAR(a->path[0].y,49.5,1e-9);
    EXPECT_NEAR(a->path[2].t,1.0,1e-12);EXPECT_NEAR(a->path[2].x,98,1e-9);EXPECT_NEAR(a->path[2].y,60,1e-9);
    // Without a pose there is no path (the rows are in the pose's frame).
    m.erase("pose");
    EXPECT_TRUE(neural::answer_from(m,why)->path.empty());
}

/// @brief 신경망 차로 변경 중 차로 유지 제어가 계획 경로 추종
TEST(NeuralDrive,LaneKeptOnNeuralsPathDuringItsLaneChange) {
    // A straight lane along +x, 3.5 m wide; the neural policy's path moves 3.5 m left from x 40 to x 60 (0.175 m per m).
    std::vector<std::array<double,2>> xy;
    for(double x=-50;x<=300;x+=1) xy.push_back({x,0.0});
    LanePath lane(xy,3.5);
    const std::vector<neural::Answer::Point> path{{0,40,0},{1,50,1.75},{2,60,3.5},{3,80,3.5}};
    TrajReference ref;ref.project(lane,path);
    // At x 50: offset 1.75, heading atan(0.175); past x 60 the target lane's centre 3.5.
    const auto at=[&](double x) {return *ref.reference(lane.project(x,0,0,400).s);};
    EXPECT_NEAR(at(50).offset,1.75,1e-9);EXPECT_NEAR(at(50).heading,std::atan(.175),1e-9);
    EXPECT_NEAR(at(70).offset,3.5,1e-9);
    // The truck at x 52, 2.1 m left (the neural policy's path there: 2.1), heading 0.17: on the lane against the neural policy's path, off it
    // against no merge (2.1 > 1.75).
    EXPECT_NEAR(at(52).offset,2.1,1e-9);
    const auto on_path=lane_fit(2.1,.17,at(52).offset,3.5,20);
    const auto no_merge=lane_fit(2.1,.17,0,3.5,20);
    EXPECT_TRUE(on_path.on_lane);EXPECT_FALSE(no_merge.on_lane);
    LccState kept;kept.state=Lcc::Active;
    LccState lost=kept;
    kept.update(true,true,true,false,on_path,false);lost.update(true,true,true,false,no_merge,false);
    EXPECT_EQ(kept.state,Lcc::Active);EXPECT_EQ(lost.state,Lcc::Search);
    // LCC's own state is no gate reason: with the steering axis on, the neural policy drives in both (no lcc_off).
    EXPECT_EQ(neural::gate(driving(),{}),neural::Why::Drives);
    auto off=driving();off.lcc=false;
    EXPECT_EQ(neural::gate(off,{}),neural::Why::LccOff);
}

/// @brief 드문 점으로 온 경로도 점 사이를 땅 위에서 곧게 이음
TEST(NeuralDrive,ThePathIsStraightBetweenItsPointsWhereTheLaneBends) {
    // The lane goes along y 0, moves 3 m right between x 100 and 104 (5 m of lane) and goes on along y -3.
    std::vector<std::array<double,2>> xy;
    for(double x=0;x<=100;x+=1) xy.push_back({x,0.0});
    for(int i=1;i<=5;++i) xy.push_back({100+.8*i,-.6*i});
    for(double x=105;x<=300;x+=1) xy.push_back({x,-3.0});
    LanePath lane(xy,3.5);
    const std::vector<neural::Answer::Point> path{{0,60,0},{8,160,0}};
    TrajReference ref;ref.project(lane,path);
    EXPECT_NEAR(ref.reference(80)->offset,0,.01);
    EXPECT_NEAR(ref.reference(90)->offset,0,.01);
    EXPECT_NEAR(ref.reference(120)->offset,3,.01);
    EXPECT_NEAR(ref.reference(150)->offset,3,.01);
}

/// @brief 트럭 아래에서 끝나는 차로 구별
TEST(NeuralDrive,LaneEndsUnderTheTruck) {
    // A straight 200 m lane whose lane_end at s 100 merges into the lane on its left; the truck from s 90 to 110.
    LanePath lane(std::vector<std::array<double,2>>{{0,0},{200,0}},3.5);
    lane.lane_ends={{100,-1}};
    const auto same=[](double s) {return s;};
    EXPECT_TRUE(lane_ends_under(lane,90,110,-1,same));    // off it to the left, into the lane it merges into
    EXPECT_FALSE(lane_ends_under(lane,90,110,1,same));    // off it to the right: the lane goes on into the left one
    EXPECT_FALSE(lane_ends_under(lane,111,130,-1,same));  // the end behind the rear point
    lane.lane_ends={{100,0}};                             // ends without a lane to merge into
    EXPECT_TRUE(lane_ends_under(lane,90,110,1,same));
    // The points' real end at or behind the front bumper; the provider's distance limit is no end.
    lane.lane_ends.clear();lane.end_reason="road_end";
    EXPECT_TRUE(lane_ends_under(lane,190,200,1,same));
    EXPECT_FALSE(lane_ends_under(lane,150,170,1,same));
    lane.end_reason="distance_limit";
    EXPECT_FALSE(lane_ends_under(lane,190,205,1,same));
}

/// @brief 특수 조작 중 신경망 제어권 반환
TEST(NeuralDrive,ManeuversHandBack) {
    using W=neural::Why;
    auto f=driving();f.make_room=true;
    EXPECT_EQ(neural::gate(f,{}),W::MakeRoom);EXPECT_STREQ(neural::why_name(W::MakeRoom),"make_room");
    f=driving();f.obstacle_stop=true;
    EXPECT_EQ(neural::gate(f,{}),W::ObstacleStop);EXPECT_STREQ(neural::why_name(W::ObstacleStop),"obstacle_stop");
    // The stop is named before the answer's problems: the ACC stops whatever the neural policy's state.
    f.child_alive=false;f.answer=false;
    EXPECT_EQ(neural::gate(f,{}),W::ObstacleStop);
    f.drive=false;EXPECT_EQ(neural::gate(f,{}),W::Off);
}

// The steering loop at standstill (plant rate 0.65 /s, no centering), applied 0, rate limit 0.5 /s, dt 0.02 s: one
// step moves the target by 0.01. The input of a step toward -1 is (-0.5 + 6.5 * -0.01) / 0.65 = -0.565 / 0.65.
namespace {
constexpr double eps_rate_limit=.5,eps_dt=.02,one_step=eps_rate_limit*eps_dt,input_one_step=.565/.65;
VirtualEps::Settings eps_limit() {VirtualEps::Settings s;s.rate_limit=eps_rate_limit;return s;}
std::optional<double> cycle(VirtualEps& eps,std::optional<double> lcc,std::optional<double> direct,std::optional<double> maneuver) {
    SteerCycle c;
    if(lcc) c.want(SteerSource::Lcc,*lcc,0);
    if(direct) c.want(SteerSource::Direct,*direct,0);
    if(maneuver) c.want(SteerSource::Maneuver,*maneuver,0);
    return c.step(eps,0,0,eps_dt,eps_limit());
}
} // namespace

/// @brief 한 제어 주기에서 목표 조향 명령을 향해 한 번만 갱신
TEST(SteerCycle,NeuralDrivingStepsOnceTowardItsCommand) {
    VirtualEps eps;
    // LCC wishes +1, the neural policy -1: one step toward -1 (two calls would leave the target at 0).
    const auto u=cycle(eps,1.0,-1.0,std::nullopt);
    ASSERT_TRUE(u);
    EXPECT_NEAR(eps.target,-one_step,1e-12);
    EXPECT_NEAR(*u,-input_one_step,1e-12);
    // The next cycle: -0.02, not -0.04.
    (void)cycle(eps,1.0,-1.0,std::nullopt);
    EXPECT_NEAR(eps.target,-2*one_step,1e-12);
}

/// @brief 차로 유지 단독 제어와 조향 주체 부재 구분
TEST(SteerCycle,LccAloneAndNobody) {
    VirtualEps eps;
    const auto u=cycle(eps,1.0,std::nullopt,std::nullopt);
    ASSERT_TRUE(u);
    EXPECT_NEAR(eps.target,one_step,1e-12);EXPECT_NEAR(*u,input_one_step,1e-12);
    // No steering command: no step, the target kept.
    EXPECT_FALSE(cycle(eps,std::nullopt,std::nullopt,std::nullopt));
    EXPECT_NEAR(eps.target,one_step,1e-12);
}

/// @brief 제어권 반환과 특수 조작 중 조향 출력 확인
TEST(SteerCycle,HandBackAndManeuvers) {
    VirtualEps eps;
    // Two neural policy cycles toward -1 (-0.02), then LCC takes back toward +1 from the neural policy's target: -0.01.
    (void)cycle(eps,1.0,-1.0,std::nullopt);(void)cycle(eps,1.0,-1.0,std::nullopt);
    (void)cycle(eps,1.0,std::nullopt,std::nullopt);
    EXPECT_NEAR(eps.target,-one_step,1e-12);
    // A maneuver that starts in a neural policy cycle steps alone: toward +1, to 0.
    (void)cycle(eps,1.0,-1.0,1.0);
    EXPECT_NEAR(eps.target,0,1e-12);
    // The maneuver wins whatever order the commands come in; a second step in the cycle does nothing.
    SteerCycle c;
    c.want(SteerSource::Maneuver,1,0);c.want(SteerSource::Lcc,-1,0);c.want(SteerSource::Direct,-1,0);
    EXPECT_EQ(c.source(),SteerSource::Maneuver);
    EXPECT_TRUE(c.step(eps,0,0,eps_dt,eps_limit()));
    EXPECT_FALSE(c.step(eps,0,0,eps_dt,eps_limit()));
    EXPECT_NEAR(eps.target,one_step,1e-12);
}

/// @brief 조향 보간 중 변화율의 연속성 유지
TEST(DirectControl,SmoothSteeringHasAContinuousRate) {
    // Steps 0, 0.1, 0.1, 0 every 0.1 s: slopes per step at the steps 0.1 (first to second), 0.05, -0.05, 0 (the last).
    DirectControl c;
    ASSERT_TRUE(c.set(0,.1,{0,.1,.1,0},{.5}));
    // Halfway through the first: 0.125 * 0.1 + 0.5 * 0.1 - 0.125 * 0.05 = 0.05625, slope -0.25 * 0.1 + 1.5 * 0.1
    // - 0.25 * 0.05 = 0.1125 per step, 1.125 /s (at() gives 0.05 and 1.0).
    auto u=c.smooth_at(.05);
    EXPECT_NEAR(u.steer,.05625,1e-12);EXPECT_NEAR(u.rate,1.125,1e-12);EXPECT_DOUBLE_EQ(u.accel,.5);
    // At the second step from both sides: 0.1 at 0.05 per step (0.5 /s); at() jumps from 1.0 to 0 there.
    u=c.smooth_at(.1);
    EXPECT_NEAR(u.steer,.1,1e-12);EXPECT_NEAR(u.rate,.5,1e-12);
    u=c.smooth_at(.1-1e-9);
    EXPECT_NEAR(u.steer,.1,1e-9);EXPECT_NEAR(u.rate,.5,1e-6);
    // Halfway through the last: 0.5 * 0.1 - 0.125 * 0.05 = 0.04375, slope -1.5 * 0.1 + 0.25 * 0.05 = -0.1375 per step.
    u=c.smooth_at(.25);
    EXPECT_NEAR(u.steer,.04375,1e-12);EXPECT_NEAR(u.rate,-1.375,1e-12);
    // The end at slope 0, as past it.
    u=c.smooth_at(.3);
    EXPECT_NEAR(u.steer,0,1e-12);EXPECT_NEAR(u.rate,0,1e-9);
    u=c.smooth_at(.5);
    EXPECT_DOUBLE_EQ(u.steer,0);EXPECT_DOUBLE_EQ(u.rate,0);
}

// The 50 Hz chain of drive_speed's neural_drive: an answer's smooth steering, held at a standstill (below 0.1 m/s,
// the ACC's), joined where the command restarts, through VirtualEps (rate limit 0: its target is the command).
namespace {
constexpr double frame_dt=.02,standing=.1;
struct NeuralSteer {
    DirectHold hold;SteerJoin join;VirtualEps eps;int64_t stamp=-1;bool held_last=false;
    std::optional<double> frame(const DirectControl& c,int64_t answer,double age,double speed,double applied) {
        const auto now=c.smooth_at(age);
        const auto held=hold.update(speed,now.accel,applied,standing);
        const bool restart=answer!=stamp || held.has_value()!=held_last;
        stamp=answer;held_last=held.has_value();
        SteerCycle cycle;
        cycle.want(SteerSource::Lcc,-.3,0);
        cycle.want(SteerSource::Direct,held?*held:direct_steer(now),held?0:now.rate,restart);
        return cycle.step(eps,join,applied,speed,frame_dt,{});
    }
};
DirectControl controls(std::vector<double> steer,double accel) {
    DirectControl c;
    c.set(0,.1,std::move(steer),{accel});
    return c;
}
} // namespace

/// @brief 정지한 트럭의 조향각 보존
TEST(DirectHold,StandingSteeringStaysWhereItIs) {
    // Standing with the brake request -0.5, answers every 0.1 s at -0.02 and +0.02 in turn, applied 0.05: the target
    // stays at 0.05 and the input at (0 + 0 * 0.05 + 6.5 * 0) / 0.65 = 0 (no centering at a standstill).
    NeuralSteer m;
    for(int k=0;k<50;++k) {
        const double w=(k/5)%2?.02:-.02;
        const auto u=m.frame(controls({w,w},-.5),k/5,frame_dt*(k%5),0,.05);
        ASSERT_TRUE(u);
        EXPECT_DOUBLE_EQ(m.eps.target,.05) << k;EXPECT_DOUBLE_EQ(*u,0) << k;
    }
    // A request that starts the truck lets go: the target leaves 0.05 from where it was (0.05, rate 0).
    (void)m.frame(controls({.02,.02},.5),100,0,0,.05);
    EXPECT_DOUBLE_EQ(m.eps.target,.05);
    (void)m.frame(controls({.02,.02},.5),100,frame_dt,0,.05);
    EXPECT_LT(m.eps.target,.05);
    // Rolling (0.2 m/s) with the brake request: no hold.
    EXPECT_FALSE(m.hold.update(.2,-.5,.05,standing));
    // Standing again with applied 0.03: held there, not at the first 0.05.
    EXPECT_EQ(m.hold.update(0,-.5,.03,standing),.03);
    EXPECT_EQ(m.hold.update(0,-.5,.04,standing),.03);
}

/// @brief 표본 사이에 새 계획이 도착해도 제어 명령 연속성 유지
TEST(SteerJoin,NewAnswerBetweenStepsContinues) {
    // Answer A: 0, 0.05, 0.10, 0.15 (0.5 /s, a straight line); frames at 0.02 s. Answer B, scene at 0.13 s, holds 0.2.
    const auto a=controls({0,.05,.1,.15},0),b=controls({.2,.2,.2},0);
    SteerJoin join;SteerJoin::Out last;
    for(int k=0;k<=7;++k) last=join.update(SteerSource::Direct,a.smooth_at(frame_dt*k).steer,a.smooth_at(frame_dt*k).rate,k==0,frame_dt);
    EXPECT_NEAR(last.steer,.07,1e-12);EXPECT_NEAR(last.rate,.5,1e-12);
    // B at 0.16 s (0.03 s old): the command goes on from 0.07 + 0.5 * 0.02 = 0.08 at 0.5 /s instead of jumping to 0.2.
    auto out=join.update(SteerSource::Direct,b.smooth_at(.03).steer,b.smooth_at(.03).rate,true,frame_dt);
    EXPECT_NEAR(out.steer,.08,1e-12);EXPECT_NEAR(out.rate,.5,1e-12);
    // The gap -0.12 closes over max(0.2, 1.5 * 0.12 / 0.83) = 0.217 s, each frame's move within 0.83 /s.
    for(int n=1;n<=11;++n) {
        const auto next=join.update(SteerSource::Direct,b.smooth_at(.03+frame_dt*n).steer,b.smooth_at(.03+frame_dt*n).rate,false,frame_dt);
        EXPECT_LE(std::abs(next.steer-out.steer),applied_steer_rate_max*frame_dt) << n;
        out=next;
    }
    // 0.22 s after B: B's own command.
    EXPECT_DOUBLE_EQ(out.steer,.2);EXPECT_DOUBLE_EQ(out.rate,0);
    EXPECT_FALSE(join.joining());
}

/// @brief 신경망과 차로 유지 제어 사이에서 조향 인계
TEST(SteerJoin,HandoversBetweenNeuralAndLcc) {
    VirtualEps eps;SteerJoin join;
    const auto cycle=[&](std::optional<double> lcc,std::optional<double> direct,double rate,std::optional<double> maneuver) {
        SteerCycle c;
        if(lcc) c.want(SteerSource::Lcc,*lcc,0);
        if(direct) c.want(SteerSource::Direct,*direct,rate);
        if(maneuver) c.want(SteerSource::Maneuver,*maneuver,0);
        return c.step(eps,join,.3,0,frame_dt,{});
    };
    // The neural policy at 0.3 heading up at 0.2 /s, then LCC (0.1): the first LCC frame's target 0.3 + 0.2 * 0.02 = 0.304, the input
    // (0.2 + 6.5 * (0.304 - 0.3)) / 0.65 at the applied 0.3.
    (void)cycle(.1,.3,.2,std::nullopt);(void)cycle(.1,.3,.2,std::nullopt);
    auto u=cycle(.1,std::nullopt,0,std::nullopt);
    ASSERT_TRUE(u);
    EXPECT_NEAR(eps.target,.304,1e-12);EXPECT_NEAR(*u,(.2+6.5*.004)/.65,1e-12);
    // The gap 0.204 closes over max(0.2, 1.5 * 0.204 / 0.83) = 0.369 s: LCC's own after 19 frames.
    for(int n=1;n<=19;++n) (void)cycle(.1,std::nullopt,0,std::nullopt);
    EXPECT_DOUBLE_EQ(eps.target,.1);
    // The neural policy takes over at 0.3: it starts from LCC's 0.1.
    (void)cycle(.1,.3,0,std::nullopt);
    EXPECT_NEAR(eps.target,.1,1e-12);
    // A maneuver steps unchanged, and LCC after it too; a cycle without a command forgets the last.
    (void)cycle(.1,.3,0,-.5);
    EXPECT_DOUBLE_EQ(eps.target,-.5);
    (void)cycle(.1,std::nullopt,0,std::nullopt);
    EXPECT_DOUBLE_EQ(eps.target,.1);
    EXPECT_FALSE(cycle(std::nullopt,std::nullopt,0,std::nullopt));
    (void)cycle(std::nullopt,.3,0,std::nullopt);
    EXPECT_DOUBLE_EQ(eps.target,.3);
}

/// @brief 계획기 방향지시 명령의 유효 시간 확인
TEST(NeuralDrive,PlannersLeverWatch) {
    const neural::Settings s;   // 0.3 s
    neural::LeverWatch w;
    EXPECT_FALSE(w.at(0,s));
    auto a=answer();a["lever"]=-1;a["branch"]="left/go";
    w.receive(a);
    // Scene at 1.0 s: fresh up to 1.3 s.
    EXPECT_EQ(w.at(1200000000,s),-1);EXPECT_EQ(w.at(1300000000,s),-1);EXPECT_FALSE(w.at(1310000000,s));
    EXPECT_EQ(w.branch,"left/go");
    // An answer without a lever is 0; one with an error, and the child's exit, leave none.
    a.erase("lever");w.receive(a);EXPECT_EQ(w.at(1000000000,s),0);
    a["lever"]=1;a["error"]="answer does not parse";w.receive(a);EXPECT_FALSE(w.at(1000000000,s));
    a.erase("error");w.receive(a);EXPECT_EQ(w.at(1000000000,s),1);
    w.receive(nlohmann::json::parse(R"({"kind":"child","state":"exited"})"));EXPECT_FALSE(w.at(1000000000,s));
}

/// @brief 차로 변경 요청부터 완료까지 같은 사건으로 기록
TEST(LaneChangeLog,NeuralsChangeFromAskToEnd) {
    lane_change_log::Log log;
    lane_change_log::Frame f;
    f.t=10;f.planner=-1;f.planner_neural=true;
    auto lines=log.update(f);
    ASSERT_EQ(lines.size(),1u);EXPECT_EQ(lines[0],"Lane change asked: left by the neural policy");
    f.t=10.2;f.lever=-1;f.lever_by=2;
    lines=log.update(f);
    ASSERT_EQ(lines.size(),1u);EXPECT_EQ(lines[0],"Lane change left by the neural policy: turn signal on, 0.20 s after the request");
    EXPECT_EQ(log.json().at("by"),"neural");EXPECT_DOUBLE_EQ(log.json().at("lever_on").get<double>(),10.2);
    f.t=13.2;f.started=true;f.changing=-1;
    lines=log.update(f);
    ASSERT_EQ(lines.size(),1u);
    EXPECT_EQ(lines[0],"Lane change left by the neural policy: lane in use switched to the target lane (the change started), 3.00 s after the turn signal");
    // The neural policy's lever back to 0 and the signal off while the change is under way: not over yet.
    f.t=13.5;f.started=false;f.planner=0;f.planner_neural=false;f.lever=0;
    EXPECT_TRUE(log.update(f).empty());
    f.t=16;f.changing=0;f.ended=-1;
    lines=log.update(f);
    ASSERT_EQ(lines.size(),1u);
    EXPECT_EQ(lines[0],"Lane change left by the neural policy: done; asked at 10.00 s, turn signal +0.20 s, lane switched +3.20 s, ended +6.00 s");
    EXPECT_TRUE(log.json().is_null());
}

/// @brief 행동 트리와 운전자 및 차로 재인식에 따른 변경 구별
TEST(LaneChangeLog,TreeDriverAndReFound) {
    lane_change_log::Log log;
    lane_change_log::Frame f;
    // The tree asks right; the lever never comes; the request goes: not made.
    f.t=1;f.planner=1;
    EXPECT_EQ(log.update(f).at(0),"Lane change asked: right by the planner's tree");
    f.t=2;f.planner=0;
    EXPECT_EQ(log.update(f).at(0),"Lane change right by the planner's tree: not made; asked at 1.00 s, turn signal never, lane switched never, ended +1.00 s");
    // The driver's lever left, then off while it waits: withdrawn.
    f.t=5;f.lever=-1;f.lever_by=1;
    EXPECT_EQ(log.update(f).at(0),"Lane change asked: left by the driver's turn signal");
    f.t=6;f.lever=0;f.lever_by=0;f.withdrawn=true;
    EXPECT_EQ(log.update(f).at(0),"Lane change left by the driver: withdrawn; asked at 5.00 s, turn signal +0.00 s, lane switched never, ended +1.00 s");
    // The neural policy's truck re-found in the right lane before drive_speed's change started; over when lever and request are off.
    f.withdrawn=false;f.t=20;f.planner=1;f.planner_neural=true;f.lever=1;f.lever_by=2;
    const auto lines=log.update(f);
    ASSERT_EQ(lines.size(),2u);
    EXPECT_EQ(lines[1],"Lane change right by the neural policy: turn signal on, 0.00 s after the request");
    f.t=22.5;f.refound=1;
    EXPECT_EQ(log.update(f).at(0),"Lane change right by the neural policy: lane in use switched to the target lane (the truck re-found in it while the neural policy drives), 2.50 s after the turn signal");
    f.t=23;f.refound=0;f.planner=0;f.lever=0;
    EXPECT_EQ(log.update(f).at(0),"Lane change right by the neural policy: done; asked at 20.00 s, turn signal +0.00 s, lane switched +2.50 s, ended +3.00 s");
    // Both went off with the end: the next request opens a new change.
    f.t=24;f.planner=1;
    EXPECT_EQ(log.update(f).at(0),"Lane change asked: right by the neural policy");
}

/// @brief 방향지시가 계속 켜진 동안 새로운 변경 사건을 만들지 않음
TEST(LaneChangeLog,NoNewChangeWhileTheLeverStaysOn) {
    // The driver's change done with the lever still on: nothing opens until it goes off.
    lane_change_log::Log log;
    lane_change_log::Frame f;
    f.t=1;f.lever=1;f.lever_by=1;log.update(f);
    f.t=2;f.started=true;f.changing=1;log.update(f);
    f.t=5;f.started=false;f.changing=0;f.ended=1;
    EXPECT_EQ(log.update(f).at(0),"Lane change right by the driver: done; asked at 1.00 s, turn signal +0.00 s, lane switched +1.00 s, ended +4.00 s");
    f.t=6;f.ended=0;
    EXPECT_TRUE(log.update(f).empty());
    f.t=7;f.lever=0;f.lever_by=0;
    EXPECT_TRUE(log.update(f).empty());
    f.t=8;f.lever=1;f.lever_by=1;
    EXPECT_EQ(log.update(f).at(0),"Lane change asked: right by the driver's turn signal");
}

#ifdef _WIN32
// A real child process (the environment's python): one answer per scene, then its exit is reported.
/// @brief 자식 프로세스의 정상 응답 이후 종료 상태 전달
TEST(NeuralChildProcess,AnswersThenReportsItsExit) {
    const auto dir=std::filesystem::temp_directory_path()/"neural_child_test";
    std::filesystem::create_directories(dir);
    const auto script=dir/"one_answer.py";
    {
        std::ofstream out(script);
        out<<"import sys, json\nline = sys.stdin.readline()\nscene = json.loads(line)\n"
             "print(json.dumps({'branch': 'lane/go', 'controls': {'dt': 0.1, 'steer': [scene['t'], scene['t']], 'accel': [0.0]}}), flush=True)\n";
    }
    std::mutex m;std::condition_variable cv;std::vector<nlohmann::json> got;
    const auto steady=[] {return int64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());};
    {
        NeuralChild child({"python "+LineProcess::quote(script.string()),(dir/"child.log").string(),"shadow",60},
                        [&](const nlohmann::json& j) {std::lock_guard l(m);got.push_back(j);cv.notify_all();},steady);
        child.offer({{"t",0.25}},steady());
        std::unique_lock l(m);
        ASSERT_TRUE(cv.wait_for(l,std::chrono::seconds(30),[&] {return got.size()>=2;}));
        l.unlock();
        child.offer({{"t",0.5}},steady());
        l.lock();
        ASSERT_TRUE(cv.wait_for(l,std::chrono::seconds(30),[&] {return got.size()>=3;}));
    }
    EXPECT_EQ(got[0].at("state"),"started");
    EXPECT_EQ(got[1].at("kind"),"answer");EXPECT_EQ(got[1].at("mode"),"shadow");
    EXPECT_DOUBLE_EQ(got[1].at("controls").at("steer")[0].get<double>(),.25);
    EXPECT_EQ(got[2].at("kind"),"child");EXPECT_EQ(got[2].at("state"),"exited");
}
#endif

/// 카셀에서 움직이는 앞차와 간격이 줄 때 외부 가속을 차단하고, 앞차가 멀어지면 가속 요청을 다시 허용한다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-follow)
TEST(NeuralDrive,ClosingOnAMovingLeadInsideTheStandstillGap) {
    AccMpc::Input in;
    in.accel_max_mps2=1.2;in.ego_speed_mps=5.9;
    in.lead_valid=true;in.lead_gap_m=.4;in.lead_speed_mps=5.2;
    const auto apply=[&](double request) {
        neural::request(in,{0,0,request},AccMpc::Follow,in.lead_gap_m,in.lead_speed_mps,false,nullptr,0,3.);
        return in.accel_request_mps2;
    };
    EXPECT_LE(apply(1.2),-acc_leads::approach_mps2);
    EXPECT_DOUBLE_EQ(apply(-4.),-4.);
    in.lead_gap_m=4.;in.lead_speed_mps=8.;
    EXPECT_DOUBLE_EQ(apply(.6),.6);
    in.lead_gap_m=35.;in.lead_speed_mps=5.2;
    EXPECT_DOUBLE_EQ(apply(.6),.6);
    // Passing a 5 m/s lead. At 3.4 s it is still at the edge of the old
    // lane, but there is time to match speeds within the comfort limit.
    in.ego_speed_mps=9.08;in.lead_speed_mps=5.;in.lead_gap_m=11.5;
    EXPECT_DOUBLE_EQ(apply(1.17),1.17);
    in.lead_gap_m=10.;
    EXPECT_LT(apply(1.17),0.);
}

/// @brief 강한 제동은 즉시 전달하고 일반 제동과 가속 복귀는 정해진 변화율로 잇는다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-trajectory)
TEST(NeuralDrive,FirmBrakingPassesAtOnceAndTheRestIsEven) {
    neural::RequestJerk rise;
    EXPECT_DOUBLE_EQ(rise.update(.03,23.8,.02,false),.03);
    EXPECT_DOUBLE_EQ(rise.update(-4.,23.8,.02,false),-4.);
    // At 2.5 m/s^3 the 4.8 m/s^2 back to 0.8 takes 1.92 s.
    double a=0;int frames=0;
    while(a<.8-1e-9 && frames<200) {a=rise.update(.8,23.,.02,false);++frames;}
    EXPECT_NEAR(frames*.02,1.92,.021);
    // The bend at 22 s past 22:13: requests of 1.2 and -0.4 on alternate answers.
    double top=-9;
    for(int k=0;k<200;++k) {
        const double want=(k/5)%2?1.2:-.4;
        const double got=rise.update(want,19.9,.02,false);
        if(k>=100) top=std::max(top,got);
    }
    EXPECT_LT(top,0.);
    // From coasting, -2 m/s^2 is reached in half a second at 4 m/s^3.
    neural::RequestJerk brake;
    brake.update(0.,15.,.02,false);
    for(frames=0,a=0;a>-2+1e-9 && frames<200;++frames) a=brake.update(-2.,15.,.02,false);
    EXPECT_NEAR(frames*.02,.5,.021);
    // The same request at once when a stop line or a vehicle needs it.
    brake.reset();brake.update(0.,15.,.02,false);
    EXPECT_DOUBLE_EQ(brake.update(-2.,15.,.02,true),-2.);
    // A stopped truck leaves its brake hold with the first positive request.
    rise.update(-1.,0.,.02,false);
    EXPECT_GT(rise.update(1.,0.,.02,false),0.);
}

/// @brief 정지선이나 앞차에 필요한 감속을 반응 거리를 뺀 거리로 구한다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-follow)
TEST(NeuralDrive,TheLeadsNeedCountsTheReactionDistance) {
    AccMpc::Input in;
    EXPECT_DOUBLE_EQ(neural::lead_need(in),0.);
    // 10 m/s to a standstill: 6 m of reaction, then 25 m at 2 m/s^2.
    in.lead_valid=true;in.ego_speed_mps=10.;in.lead_gap_m=acc_standstill_gap_m+31.;
    EXPECT_NEAR(neural::lead_need(in),2.,1e-9);
    in.lead_speed_mps=10.;
    EXPECT_NEAR(neural::lead_need(in),0.,1e-9);
    in.lead_accel_mps2=-3.;
    EXPECT_NEAR(neural::lead_need(in),3.,1e-9);
}

/// 회전 양보 상한은 정책의 가속을 제한하고 더 강한 제동은 유지한다. 해제하면 다시 출발한다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-trajectory)
TEST(NeuralDrive,TurnWaitTakesPrecedenceOverAcceleration) {
    AccMpc::Input in;
    AccMpc acc;
    in.enable=true;in.set_speed_mps=12;in.accel_max_mps2=1.2;in.ego_speed_mps=3.32;
    double t=0;
    const auto apply=[&](double request,double cap) {
        in.accel_cap_mps2=cap;
        neural::request(in,{0,0,request},in.ego_speed_mps>0?AccMpc::Stop:AccMpc::Hold,11.,5.61,false,nullptr,0,3.);
        EXPECT_DOUBLE_EQ(in.accel_request_mps2,request);
        t+=.1;
        return acc.update(in,t).a_des_mps2;
    };
    EXPECT_NEAR(apply(1.08,-2.46),-2.46,.01);
    EXPECT_DOUBLE_EQ(apply(-4.,-2.46),-4.);
    in.ego_speed_mps=0.;
    EXPECT_DOUBLE_EQ(apply(1.08,0.),0.);
    EXPECT_FALSE(in.resume);
    in.lead_valid=false;
    EXPECT_DOUBLE_EQ(apply(1.08,INFINITY),1.08);
    EXPECT_TRUE(in.resume);
}

/// 양보 상한이 가상 앞차 없이 MPC의 요청만 줄이고 정지한 트럭의 제동을 유지한다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-trajectory)
TEST(NeuralDrive,YieldLimitAtTheAllocator) {
    AccMpc acc;
    AccMpc::Input in;
    in.enable=true;in.ego_speed_mps=6;in.set_speed_mps=12;in.accel_max_mps2=1;
    in.accel_cap_mps2=-1;
    EXPECT_DOUBLE_EQ(acc.update(in,0).a_des_mps2,-1);
    in.accel_request_mps2=-2;
    EXPECT_DOUBLE_EQ(acc.update(in,.1).a_des_mps2,-2);
    in.ego_speed_mps=0;in.accel_request_mps2=NAN;in.accel_cap_mps2=0;
    const auto stopped=acc.update(in,.2);
    EXPECT_EQ(stopped.throttle,0);
    EXPECT_GT(stopped.brake,0);
}

/// 두 어댑터가 같은 관측을 받으면 정지 조향 유지, 새 응답 연결, 제동과 제어권 복귀 결과가 같다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-trajectory)
TEST(NeuralDrive,GameAndCityDirectCommands) {
    neural::State game,city;
    neural::DirectDrive drive[2];
    VirtualEps eps[2];
    AccMpc acc[2];
    const nlohmann::json pose={10,0,0};
    // 도착 직후에는 ACC가 이미 HOLD에 들어가 있어야 한다.
    for(auto& controller:acc) {
        AccMpc::Input stopped;stopped.enable=true;
        for(int j=0;j<10;++j) controller.update(stopped,j*.05);
        ASSERT_EQ(controller.output().mode,AccMpc::Hold);
    }
    const curve_lead::Lead curve{10,2,10};
    for(int k=0;k<10;++k) {
        SCOPED_TRACE(k);
        const int64_t t=1000000000LL+k*100000000LL;
        const double speed=k<2?0.:k<5?5.:10.;
        const double steer=k==0?.2:-.4;
        const double accel=k==0 || k==4?-4.:.6;
        nlohmann::json reply={{"controls",{{"dt",.1},{"steer",{steer,steer+.04,steer}},{"accel",{accel,accel}}}},
                              {"traj",{{0.,0.,0.,0.,speed},{1.,speed,0.,0.,speed}}}};
        if(k==6) reply.erase("controls");
        game.receive(NeuralChild::answer_message(reply.dump(),t,0,t,t,"drive",pose));
        neural::receive_policy(city,reply,pose,t);
        const auto reason=k==6?neural::Why::Invalid:k==7?neural::Why::Stale:k==8?neural::Why::DriverSteering:neural::Why::Drives;
        AccMpc::Output pedals[2];
        std::optional<float> steering[2];
        double request[2]{};
        for(int i=0;i<2;++i) {
            const auto& state=i?city:game;
            auto f=driving();f.driver_steering=k==8;
            ASSERT_EQ(drive[i].select(f,state,t+(k==7?310000000:50000000),{}),reason);
            SteerCycle cycle;
            cycle.want(SteerSource::Lcc,0.,0.);
            const auto held=drive[i].steer(cycle,state,speed,.15,1.);
            EXPECT_EQ(bool(held),k==0);
            steering[i]=drive[i].step(cycle,eps[i],.15,speed,.1,{});
            AccMpc::Input in;in.enable=true;in.ego_speed_mps=speed;in.set_speed_mps=k==0?0:15;in.accel_max_mps2=1;
            in.gear=5;in.engine_rpm=1100;
            if(drive[i].now) {
                const auto adjusted=neural::request(in,*drive[i].now,acc[i].output().mode,k==2?2.:INFINITY,0.,
                                                   k==1,k==3?&curve:nullptr,0.,3.);
                EXPECT_EQ(adjusted.arrival_hold,k==1);
                EXPECT_EQ(adjusted.vehicle_brake,k==2);
                EXPECT_EQ(adjusted.curve_floor,k==3);
                request[i]=in.accel_request_mps2;
            }
            pedals[i]=neural::actuators(acc[i].update(in,1+k*.1),true,true);
        }
        EXPECT_EQ(steering[0],steering[1]);
        EXPECT_EQ(drive[0].join.target().steer,drive[1].join.target().steer);
        EXPECT_EQ(drive[0].join.target().rate,drive[1].join.target().rate);
        if(k==0 || k==1) EXPECT_NEAR(drive[0].join.target().steer,.15,1e-9);
        if(k==1) EXPECT_TRUE(drive[0].join.joining());
        EXPECT_EQ(request[0],request[1]);
        if(k==1) EXPECT_EQ(request[0],0.);
        if(k==2) EXPECT_LE(request[0],-1.25);
        if(k==3) EXPECT_LT(request[0],0.);
        if(k==4) {EXPECT_EQ(request[0],-4.);EXPECT_GT(pedals[0].brake,0);}
        EXPECT_EQ(pedals[0].mode,pedals[1].mode);
        EXPECT_EQ(pedals[0].throttle,pedals[1].throttle);
        EXPECT_EQ(pedals[0].brake,pedals[1].brake);
        EXPECT_EQ(pedals[0].retarder_step,pedals[1].retarder_step);
        EXPECT_EQ(pedals[0].engine_brake,pedals[1].engine_brake);
    }
}

/// 사용 차로를 벗어나도 차로가 계속되면 유지하고 운전자 조향 또는 차로 끝에서만 다시 찾는다.
/// [단위 시험](../../../../docs/requirements.md#req-ets-follow)
TEST(NeuralDrive,RetainedLaneUntilEndOrDriver) {
    LanePath lane(std::vector<std::array<double,2>>{{0.,-4.5},{100.,-4.5}},4.5);
    lane.path_id=7;lane.end_reason="road_end";
    const auto local=[](double s){return s;};
    EXPECT_TRUE(neural::lane_frame(true,LaneFit{},true));
    EXPECT_FALSE(neural::lane_frame(false,LaneFit{},true));
    EXPECT_FALSE(neural::refind(lane,20,5,-1,false,local));
    EXPECT_TRUE(neural::refind(lane,20,5,-1,true,local));
    EXPECT_TRUE(neural::refind(lane,96,5,-1,false,local));
    // 062241: an aligned adjacent lane and a recovery are not divergent turns.
    EXPECT_FALSE(neural::diverged(2.69,.06,4.5,false));
    EXPECT_FALSE(neural::diverged(-6.13,.71,4.5,false));
    EXPECT_FALSE(neural::diverged(-3.85,-.65,4.5,true));
    EXPECT_TRUE(neural::diverged(-3.85,-.65,4.5,false));
    neural::Frame f;
    f.drive=true;f.no_lane=true;
    EXPECT_EQ(neural::gate(f,{}),neural::Why::NoLane);
}
