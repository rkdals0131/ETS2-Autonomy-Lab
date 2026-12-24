/// 검증 수준: 통합 시험
// The planner without ROS: the lane change state machine's transitions, and the behavior tree
// (config/behavior.xml) ticked over hand-made worlds.
#include "control/turn_signal.hpp"
#include "planning/behavior.hpp"
#include "planning/lane_files.hpp"
#include "planning/policy_io.hpp"
#include "on_ramp_geometry.hpp"
#include "turn_lane_end_geometry.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <numbers>
#include <vector>

using planning::LaneChangeFsm;

namespace {
LaneChangeFsm::Input in(double t,bool wanted,int side,int active=0,std::string gap="") {
    return {t,wanted,side,true,std::move(gap),active,true,0};
}
// A straight lane along x at lateral offset y.
LanePath straight(double y) {
    std::vector<std::array<double,2>> xy;
    for(double x=-300;x<=600;x+=5) xy.push_back({x,y});
    return LanePath(xy,3.5);
}
} // namespace

/// @brief 운전자 방향지시를 차로 변경 실행까지 유지
TEST(LaneChangeFsm,DriverSignalThroughExecution) {
    LaneChangeFsm fsm;
    EXPECT_EQ(fsm.update(in(0,true,-1)),LaneChangeFsm::Signal);
    EXPECT_EQ(fsm.update(in(2,true,-1,0,"vehicle behind")),LaneChangeFsm::Signal);          // 3 s of signal first
    EXPECT_EQ(fsm.update(in(3,true,-1,0,"vehicle behind")),LaneChangeFsm::WaitGap);
    EXPECT_EQ(fsm.note(),"waiting: vehicle behind");
    EXPECT_EQ(fsm.update(in(4,true,-1,-1)),LaneChangeFsm::Execute);                         // drive_speed moves over
    EXPECT_EQ(fsm.update(in(8,true,-1,0)),LaneChangeFsm::Done);
    // Done holds while the signal stays on, then Idle; no second lane change from it.
    EXPECT_EQ(fsm.update(in(9,true,-1,0)),LaneChangeFsm::Done);
    EXPECT_EQ(fsm.update(in(10,false,0,0)),LaneChangeFsm::Idle);
}

/// @brief 변경 사유가 사라지거나 목표 차로가 없으면 취소
TEST(LaneChangeFsm,AbortsWhenTheReasonGoesOrTheLaneIsMissing) {
    LaneChangeFsm fsm;
    fsm.update(in(0,true,1));
    EXPECT_EQ(fsm.update(in(1,false,0)),LaneChangeFsm::Abort);
    EXPECT_EQ(fsm.update(in(2,false,0)),LaneChangeFsm::Idle);
    auto none=in(3,true,1);none.target_lane=false;
    fsm.update(none);
    EXPECT_EQ(fsm.update(none),LaneChangeFsm::Abort);
    EXPECT_EQ(fsm.note(),"no lane on that side");
    // A change of side restarts through Abort.
    fsm.reset();fsm.update(in(10,true,-1));
    EXPECT_EQ(fsm.update(in(11,true,1)),LaneChangeFsm::Abort);
}

/// @brief 실행 중단 후 변경 상태 해제
TEST(LaneChangeFsm,InterruptedExecutionAborts) {
    LaneChangeFsm fsm;
    EXPECT_EQ(fsm.update(in(0,true,-1,-1)),LaneChangeFsm::Execute);
    // drive_speed's change ends with LCC no longer steering (lane_change_interrupted -1).
    auto stopped=in(1,true,-1,0);stopped.interrupted=-1;
    EXPECT_EQ(fsm.update(stopped),LaneChangeFsm::Abort);
    EXPECT_EQ(fsm.note(),"interrupted before the new lane");
    // Abort holds while the reason stays, as Done does.
    EXPECT_EQ(fsm.update(in(2,true,-1,0)),LaneChangeFsm::Abort);
    EXPECT_EQ(fsm.update(in(3,false,0,0)),LaneChangeFsm::Idle);
}

/// @brief 계획과 다른 실행 방향도 실제 진행 상태에 반영
TEST(LaneChangeFsm,FollowsTheExecutorWhateverWasPlanned) {
    LaneChangeFsm fsm;
    EXPECT_EQ(fsm.update(in(0,false,0,1)),LaneChangeFsm::Execute);
    EXPECT_EQ(fsm.side(),1);
    EXPECT_EQ(fsm.update(in(1,false,0,0)),LaneChangeFsm::Done);
    EXPECT_EQ(fsm.update(in(2,false,0,0)),LaneChangeFsm::Idle);
}

/// @brief 진입 간격과 경로 방향 및 충돌 예상 시간 판정
TEST(World,GapRouteSideAndTtc) {
    planning::World w;
    w.x=0;w.y=0;w.speed=25;
    const auto left=straight(3.5);
    EXPECT_EQ(planning::gap_problem(w,left),"");
    w.objects.push_back({1,-12,3.5,0,30,12,2.5});                 // beside the trailer, faster
    EXPECT_EQ(planning::gap_problem(w,left),"vehicle beside");
    w.objects[0].x=-40;                                           // 19 m behind the trailer closing at 5 m/s (needs 20)
    EXPECT_EQ(planning::gap_problem(w,left),"vehicle behind");
    w.objects[0].z=8;w.objects[0].height=3;                       // on an overpass: not in the lane
    EXPECT_EQ(planning::gap_problem(w,left),"");
    w.route={{900,{1,2},0}};w.path_s=0;
    EXPECT_EQ(planning::route_side(w),1);
    w.path_s=-1000;EXPECT_EQ(planning::route_side(w),0);            // 1.9 km ahead: not yet
    w.lead=true;w.lead_gap=30;w.lead_speed=5;
    EXPECT_NEAR(planning::lead_ttc(w),1.5,1e-9);
}

/// @brief 주행 보조 대기 상태의 계획 판단과 제어 출력 분리
TEST(BehaviorTree,ShadowDecisions) {
    planning::Context c;
    BT::BehaviorTreeFactory factory;
    planning::register_nodes(factory,c);
    auto tree=factory.createTreeFromFile(ETS2_BEHAVIOR_TREE);
    const auto tick=[&](double t) {c.w.t=t;c.begin();tree.tickOnce();c.end();return c.decision;};
    // Assistance off.
    EXPECT_EQ(tick(0),"standby (assistance off)");
    // ACC on, nothing to do.
    c.w.acc=c.w.lcc=true;c.w.speed=c.w.set_speed=25;c.w.left=straight(3.5);
    EXPECT_EQ(tick(.1),"keep lane");
    // The driver signals left: a lane change, then the executor runs it.
    c.w.signal=-1;c.signal_since=.2;
    EXPECT_EQ(tick(.2),"lane change left (driver): signalling");
    EXPECT_EQ(c.fsm.state(),LaneChangeFsm::Signal);
    tick(3.3);
    EXPECT_EQ(c.fsm.state(),LaneChangeFsm::WaitGap);
    c.w.change_active=-1;tick(3.4);
    EXPECT_EQ(c.fsm.state(),LaneChangeFsm::Execute);
    c.w.change_active=0;tick(6);
    EXPECT_EQ(c.fsm.state(),LaneChangeFsm::Done);
    c.w.signal=0;tick(6.1);
    EXPECT_EQ(c.fsm.state(),LaneChangeFsm::Idle);
    EXPECT_EQ(c.decision,"keep lane");
    // A closing lead 1.5 s away pre-empts everything.
    c.w.lead=true;c.w.lead_gap=15;c.w.lead_speed=15;
    EXPECT_EQ(tick(7),"emergency: lead 1.5 s away");
    // A slow lead for 8 s with the left lane free: proposed (confirm, the default), or with
    // the auto policy an overtake (shadow: would start).
    c.w.lead_gap=60;c.w.lead_speed=20;
    for(double t=7.1;t<16.3;t+=.1) tick(t);
    EXPECT_EQ(c.decision,"overtake possible: signal left to confirm");
    EXPECT_EQ(c.fsm.state(),LaneChangeFsm::Idle);
    c.overtake_policy="auto";c.slow=planning::SlowLead{};
    for(double t=8;t<16.3;t+=.1) tick(t);
    EXPECT_EQ(c.fsm.side(),-1);
    for(double t=16.3;t<20;t+=.1) tick(t);
    EXPECT_EQ(c.fsm.state(),LaneChangeFsm::WaitGap);
    EXPECT_EQ(c.decision,"lane change left (overtake): gap free, would start");
    // Commanding, the planner wants its own lane change's signal; the driver's never.
    EXPECT_EQ(planning::turn_signal(c),-1);
    c.w.signal=-1;c.w.signal_by=2;tick(20);
    EXPECT_EQ(c.fsm.state(),LaneChangeFsm::WaitGap);              // its own signal is no driver intent
    c.w.signal_cancelled=true;c.w.signal=0;c.w.signal_by=0;tick(20.1);
    EXPECT_EQ(c.fsm.state(),LaneChangeFsm::Abort);                 // the driver said no
    EXPECT_EQ(planning::turn_signal(c),0);
}

/// @brief 필요한 방향지시만 작동하고 운전자 조작 보존
TEST(TurnSignal,PressesTowardTheWantedStateAndLeavesTheDriversAlone) {
    TurnSignalControl ts;
    ts.update(0,-1,0);EXPECT_EQ(ts.left,1u);                       // on: one press of the left lever
    ts.update(.5,-1,0);EXPECT_EQ(ts.left,1u);                      // not again within a second
    ts.update(.6,-1,-1);EXPECT_EQ(ts.by,2);                        // the lever follows: the assistance's
    ts.update(3,-1,-1);EXPECT_EQ(ts.left,1u);
    ts.update(4,0,-1);EXPECT_EQ(ts.left,2u);                       // off: the left lever again
    ts.update(4.2,0,0);EXPECT_EQ(ts.by,0);
    // The driver's signal: never cancelled or switched.
    ts.update(10,0,1);EXPECT_EQ(ts.by,1);
    ts.update(12,0,1);ts.update(13,-1,1);EXPECT_EQ(ts.left,2u);EXPECT_EQ(ts.right,0u);
    ts.update(14,0,0);
    // A lever that does not follow: three presses, then left alone.
    for(double t=20;t<30;t+=.5) ts.update(t,1,0);
    EXPECT_EQ(ts.right,3u);
    // The driver turning the assistance's signal off: no press until the wanted state changes.
    TurnSignalControl c2;
    c2.update(0,1,0);c2.update(.3,1,1);EXPECT_EQ(c2.by,2);
    c2.update(5,1,0);EXPECT_TRUE(c2.cancelled);
    c2.update(7,1,0);EXPECT_EQ(c2.right,1u);
    c2.update(8,0,0);EXPECT_FALSE(c2.cancelled);
    c2.update(9,1,0);EXPECT_EQ(c2.right,2u);
    // Hazards are not touched.
    TurnSignalControl h;h.update(0,0,2);h.update(2,1,2);EXPECT_EQ(h.left+h.right,0u);
}

// Dead-man: without a current request (the planner stopped) the assistance's own signal goes
// off, with the same retry and press limit; the driver's signal and hazards are left alone.
/// @brief 계획기 종료 시 직접 켠 지시등만 해제
TEST(TurnSignal,OwnSignalGoesOffWhenThePlannerStops) {
    TurnSignalControl ts;
    ts.update(0,-1,0);ts.update(.3,-1,-1);ASSERT_EQ(ts.by,2);ASSERT_EQ(ts.left,1u);
    ts.update(2,std::nullopt,-1);EXPECT_EQ(ts.left,2u);              // off: the left lever again
    ts.update(2.5,std::nullopt,-1);EXPECT_EQ(ts.left,2u);            // not again within a second
    for(double t=3;t<10;t+=.5) ts.update(t,std::nullopt,-1);         // a lever that does not follow
    EXPECT_EQ(ts.left,4u);EXPECT_EQ(ts.right,0u);                    // three presses, then left alone
    TurnSignalControl off;
    off.update(0,1,0);off.update(.3,1,1);off.update(2,std::nullopt,1);EXPECT_EQ(off.right,2u);
    off.update(2.2,std::nullopt,0);EXPECT_EQ(off.by,0);EXPECT_FALSE(off.cancelled);
    for(double t=3;t<6;t+=.5) off.update(t,std::nullopt,0);
    EXPECT_EQ(off.right,2u);                                          // off stays off
    // The driver's signal without a planner: untouched.
    TurnSignalControl driver;
    driver.update(0,std::nullopt,1);EXPECT_EQ(driver.by,1);
    for(double t=1;t<6;t+=.5) driver.update(t,std::nullopt,1);
    EXPECT_EQ(driver.left+driver.right,0u);
    // Hazards, also after the assistance's own signal: untouched.
    TurnSignalControl hazards;
    hazards.update(0,-1,0);hazards.update(.3,-1,-1);hazards.update(3,-1,2);
    for(double t=4;t<8;t+=.5) hazards.update(t,std::nullopt,2);
    EXPECT_EQ(hazards.left,1u);EXPECT_EQ(hazards.right,0u);
}

// One object across sessions: a signal the assistance left on at a session end is still its
// own at the next engagement (and goes off without a planner); a lever change between sessions
// (observe, nothing pressed) is the driver's.
/// @brief 재활성화 후에도 지시등을 켠 주체 구분
TEST(TurnSignal,AttributionSurvivesAReengagement) {
    TurnSignalControl ts;
    ts.update(0,1,0);ts.update(.3,1,1);ASSERT_EQ(ts.by,2);
    for(double t=1;t<20;t+=.5) ts.observe(t,1);                      // standby, the signal still on
    EXPECT_EQ(ts.by,2);
    ts.update(20,1,1);EXPECT_EQ(ts.right,1u);                        // the planner still wants it: nothing
    ts.update(25,std::nullopt,1);EXPECT_EQ(ts.right,2u);             // then it stops: off
    // The driver turns it off and on again between sessions: the driver's now.
    TurnSignalControl d;
    d.update(0,1,0);d.update(.3,1,1);ASSERT_EQ(d.by,2);
    d.observe(5,0);EXPECT_TRUE(d.cancelled);d.observe(6,1);EXPECT_EQ(d.by,1);
    for(double t=10;t<15;t+=.5) d.update(t,std::nullopt,1);
    EXPECT_EQ(d.right,1u);EXPECT_EQ(d.left,0u);
}

// The emergency words come from the obstacle stop (obstacle_stop_test.cpp), not from one tick's
// blocked distance.

/// 장애물 신호가 한 주기만 들어오는 경우
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-block)
TEST(BehaviorTree,OneBlockedTickIsNoEmergency) {
    planning::Context c;
    BT::BehaviorTreeFactory factory;
    planning::register_nodes(factory,c);
    auto tree=factory.createTreeFromFile(ETS2_BEHAVIOR_TREE);
    const auto tick=[&](double t) {c.w.t=t;c.begin();tree.tickOnce();c.end();return c.decision;};
    c.w.acc=c.w.lcc=true;c.w.speed=c.w.set_speed=25;c.w.lane=straight(0);c.w.path_s=300;
    EXPECT_EQ(tick(0),"keep lane");                                   // no LiDAR (NaN)
    c.w.blocked_m=60;EXPECT_EQ(tick(.1),"keep lane");                 // within 25 + 78 + 8 m, one tick
    c.w.blocked_m=INFINITY;EXPECT_EQ(tick(.2),"keep lane");
}

namespace {
// The real tree, the truck in the left of two lanes (the right one free) at its set speed after an
// overtake; ticks at 10 Hz from k = 0 (t = k / 10).
struct KeepRightPlanner {
    planning::Context c;
    BT::BehaviorTreeFactory factory;
    BT::Tree tree;
    explicit KeepRightPlanner(const char* policy) {
        c.overtake_policy=policy;
        planning::register_nodes(factory,c);
        tree=factory.createTreeFromFile(ETS2_BEHAVIOR_TREE);
        c.w.acc=c.w.lcc=true;c.w.speed=c.w.set_speed=25;
        c.w.lane=straight(0);c.w.right=straight(-3.5);c.w.gap_front_m=6;c.w.gap_rear_m=15;
    }
    std::string tick(int k) {c.w.t=k/10.0;c.begin();tree.tickOnce();c.end();return c.decision;}
    // Ticks k0..k1-1; the first k at which the state machine left Idle for the right, -1 if never.
    int run(int k0,int k1) {
        int started=-1;
        for(int k=k0;k<k1;++k) {tick(k);if(started<0 && c.fsm.state()!=LaneChangeFsm::Idle && c.fsm.side()==1) started=k;}
        return started;
    }
};
} // namespace

/// @brief 유지 시간이 지나고 우측이 비면 복귀
TEST(BehaviorTree,KeepRightReturnsAfterTheHoldWhenTheRightLaneIsFree) {
    KeepRightPlanner p("auto");
    EXPECT_EQ(p.run(0,59),-1);                                          // 5.8 s: not yet
    EXPECT_EQ(p.c.decision,"keep lane");
    EXPECT_EQ(p.run(59,61),60);                                         // 6 s
    EXPECT_EQ(p.c.decision,"lane change right (keep right): signalling");
    EXPECT_EQ(planning::turn_signal(p.c),1);
    // Through the state machine: the gap free after 3 s of signal, drive_speed moves over, done.
    p.run(61,92);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::WaitGap);
    EXPECT_EQ(p.c.decision,"lane change right (keep right): gap free, would start");
    p.c.w.change_request=1;p.tick(92);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::WaitGap);
    p.c.w.change_request=0;p.c.w.change_active=1;p.tick(93);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Execute);
    p.tick(94);EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Execute);
    EXPECT_EQ(p.c.decision,"lane change right (keep right): moving over");
    p.c.w.change_active=0;p.tick(95);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Done);
    // In the rightmost lane now (the provider's files around the new lane): nothing more.
    p.c.w.lane=straight(-3.5);p.c.w.right.reset();p.c.w.left=straight(0);
    EXPECT_EQ(p.run(96,200),-1);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Idle);
    EXPECT_EQ(p.c.decision,"keep lane");
}

/// 프랑스 요금소를 지난 뒤 목적지 정지 구간에 들어가기 전에 점등을 마칠 수 있을 때만 복귀를 요청한다.
/// [통합 시험](../../../../docs/requirements.md#req-ets-trajectory)
TEST(BehaviorTree,KeepRightReservesNoticeBeforeDestination) {
    for(auto [speed,room]:{std::pair{10.,true},std::pair{25.,false}}) {
        KeepRightPlanner p("auto");
        p.c.destination_stops=true;
        auto& w=p.c.w;
        w.path_s=300;w.speed=speed;
        w.route_goal.emplace();
        w.route_goal->goal={126,0};w.route_goal->polyline={{-300,0},{126,0}};
        // 120 m to the goal. At 25 m/s the 80 m exclusion starts during
        // the three-second notice, whereas at 10 m/s there is time.
        const auto started=p.run(0,61);
        ASSERT_TRUE(p.c.destination_stop.stop);
        ASSERT_NEAR(p.c.destination_stop.distance_m,120.,.1);
        EXPECT_EQ(started>=0,room);
        EXPECT_EQ(planning::turn_signal(p.c),room?1:0);
    }
}

/// @brief 오른쪽 느린 차량을 지나칠 때까지 복귀 보류
TEST(BehaviorTree,KeepRightWaitsForTheRightLaneToBeClearOfSlowerVehicles) {
    KeepRightPlanner p("auto");
    // A truck at 15 m/s (slower than 25 less the 2.8 margin) 98 m ahead of the front bumper in the
    // right lane: the gap is free, but the truck would have to overtake again at once.
    p.c.w.objects={{5,110,-3.5,0,15,12,2.5}};
    ASSERT_EQ(planning::gap_problem(p.c.w,*p.c.w.right),"");
    EXPECT_EQ(p.run(0,150),-1);
    // At 23 m/s it is not slower: the hold starts then.
    p.c.w.objects[0].speed=23;
    EXPECT_EQ(p.run(150,300),210);
    // Slower again but 170 m ahead (beyond 150 m): no hindrance either.
    KeepRightPlanner q("auto");
    q.c.w.objects={{5,182,-3.5,0,15,12,2.5}};
    EXPECT_EQ(q.run(0,100),60);
    // A slower vehicle in the truck's own lane or going the other way in the right lane counts not.
    KeepRightPlanner r("auto");
    r.c.w.objects={{5,110,0,0,25,12,2.5},{6,110,-3.5,std::numbers::pi,15,12,2.5}};
    EXPECT_EQ(r.run(0,100),60);
}

/// 진입로의 느린 차가 우측 차로로 들어오기 전에는 그 차로로 복귀하지 않는다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-cut-in)
TEST(BehaviorTree,KeepRightWaitsForAnEntryBesideTheRightLane) {
    // 54 km/h on a lane right of the right lane that ends 60 m ahead of it.
    const auto start=[](int count_after) {
        KeepRightPlanner p("auto");
        p.c.w.right->lane_rank=1;p.c.w.right->lane_count=3;p.c.w.right->lane_counts={{p.c.w.right->start_s+170,1,count_after}};
        p.c.w.objects={{5,110,-7,0,15,5,2}};
        return p.run(0,100);
    };
    EXPECT_EQ(start(2),-1);
    EXPECT_EQ(start(3),60);   // the lane goes on: the vehicle stays in it
}

/// @brief 곧 왼쪽으로 합쳐지며 끝나는 우측 차로로 복귀하지 않음
TEST(BehaviorTree,KeepRightNotIntoALaneThatEnds) {
    // 2026-12-24 23:01:08: back to the right into a lane merging left 480 m on, and left again 10 s later.
    KeepRightPlanner p("auto");
    const auto& right=*p.c.w.right;
    const double here=right.start_s+right.project(p.c.w.x,p.c.w.y).s;
    p.c.w.right->lane_ends={{here+480,-1}};
    EXPECT_EQ(p.run(0,100),-1);
    p.c.w.right->lane_ends={{here+480,1}};   // the lane right of it ends into it
    EXPECT_EQ(p.run(100,250),160);
}

/// @brief 경로를 벗어나는 우측 복귀 방지
TEST(BehaviorTree,KeepRightNotAgainstTheRoute) {
    KeepRightPlanner p("auto");
    // The route wants the left lane 800 m ahead (the truck in lane 1 of 2, lane 0 reaches the exit):
    // the route branch wants the left (no lane there: it aborts), never the right.
    p.c.w.route={{800,{0},1}};
    EXPECT_EQ(p.run(0,150),-1);
    EXPECT_FALSE(planning::keep_right_ready(p.c,1500));
    // Beyond the range: back to the right after the hold.
    p.c.w.route={{1800,{0},1}};
    EXPECT_EQ(p.run(150,300),210);
    // The route wanting the right: the route branch moves over.
    KeepRightPlanner q("auto");
    q.c.w.route={{800,{1,2},0}};
    q.tick(0);
    EXPECT_EQ(q.c.decision,"lane change right (route): signalling");
    // The route no longer wanting it before the change: the decision says it was not made (S49).
    q.c.w.route.clear();
    q.tick(1);
    EXPECT_NE(q.c.decision.find("the route's lane change to the right not made (signalling)"),std::string::npos)<<q.c.decision;
    // The right lane misses the route's exit 500 m on and this one does not: no keep right (S49).
    KeepRightPlanner r("auto");
    r.c.w.right->route_needs={{800,{0},1}};
    EXPECT_EQ(r.run(0,100),-1);
}

/// @brief 확인이 필요한 상황에서는 우측 복귀를 제안만 함
TEST(BehaviorTree,KeepRightOnlyProposedWhenConfirming) {
    KeepRightPlanner p("confirm");
    EXPECT_EQ(p.c.overtake_policy,planning::Context{}.overtake_policy);   // the default
    EXPECT_EQ(p.run(0,59),-1);
    EXPECT_EQ(p.c.decision,"keep lane");
    EXPECT_EQ(p.run(59,200),-1);
    EXPECT_EQ(p.c.decision,"keep right possible: signal right to confirm");
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Idle);
    EXPECT_EQ(planning::turn_signal(p.c),0);
    // The driver's signal confirms: the driver's lane change.
    p.c.w.signal=1;p.c.signal_since=20;
    EXPECT_EQ(p.tick(200),"lane change right (driver): signalling");
}

/// @brief 옆 트레일러가 차지하는 공간으로 복귀 금지
TEST(BehaviorTree,KeepRightBlockedByATrailerInTheGap) {
    KeepRightPlanner p("auto");
    // An AI trailer alone (its tractor not in the list) beside the truck in the right lane.
    p.c.w.objects={{7,-4,-3.5,0,25,13.6,2.55,NAN,NAN,99}};
    EXPECT_EQ(planning::gap_problem(p.c.w,*p.c.w.right),"vehicle beside");
    EXPECT_EQ(p.run(0,150),-1);
    // Gone: the hold starts again from then.
    p.c.w.objects.clear();
    EXPECT_EQ(p.run(150,300),210);
}

// Its own change once signalling waits for the gap in WaitGap, as a route change does. The 2026-12-10 drive
// withdrew it at 03:14:20.116 after 0.2 s of signal for a car coming up at 102 km/h in the right lane, and the 6 s
// hold started over.
/// @brief 우측 간격이 좁아도 변경 대기 중 방향지시 유지
TEST(BehaviorTree,KeepRightKeepsItsSignalWhileTheGapIsBlocked) {
    KeepRightPlanner p("auto");
    EXPECT_EQ(p.run(0,61),60);
    ASSERT_EQ(p.c.fsm.state(),LaneChangeFsm::Signal);
    // 102 km/h (28.3 m/s) in the right lane, its front 7.75 m behind the truck's rear end.
    p.c.w.objects={{8,-25,-3.5,0,28.3,4.5,1.8}};
    ASSERT_NE(planning::gap_problem(p.c.w,*p.c.w.right),"");
    for(int k=61;k<121;++k) {
        p.tick(k);
        ASSERT_TRUE(p.c.fsm.state()==LaneChangeFsm::Signal || p.c.fsm.state()==LaneChangeFsm::WaitGap)<<k<<" "<<p.c.decision;
        ASSERT_EQ(planning::turn_signal(p.c),1)<<k;
    }
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::WaitGap);
    EXPECT_NE(p.c.decision.find("(keep right): waiting: "),std::string::npos)<<p.c.decision;
    // Before its own change starts the gap is still a condition: the hold does not begin.
    KeepRightPlanner q("auto");
    q.c.w.objects=p.c.w.objects;
    EXPECT_EQ(q.run(0,100),-1);
}

/// @brief 정지선과 다른 차로 변경 직후에는 우측 복귀 보류
TEST(BehaviorTree,KeepRightHeldNearAStopAndByOtherLaneChanges) {
    KeepRightPlanner p("auto");
    p.c.signals=true;
    // A red 54 m ahead at 25 m/s needs 6 m/s^2, more than signal_red_decel_mps2 (3.2: passed since P1-8);
    // here every red stops, for a stop in force within 80 m.
    p.c.signal_settings.red_decel_mps2=INFINITY;
    p.c.w.lights={[] {planning::TrafficLight l;l.s=60;l.prefab_uid=1;l.known=true;l.state=2;return l;}()};p.c.w.semaphores_age_s=.05;
    EXPECT_EQ(p.run(0,100),-1);
    EXPECT_EQ(p.c.decision,"keep right lane change held: stopping at a traffic light; traffic light: stop (red)");
    // drive_speed's own lane change under way (another one): no keep right, and the hold restarts.
    p.c.w.lights.clear();p.c.w.change_request=-1;
    EXPECT_EQ(p.run(100,200),-1);
    p.c.w.change_request=0;
    EXPECT_EQ(p.run(200,300),260);
}

// Bug B (2026-12-01 02:30:49-02:31:21): a reason other than the driver's signal that still wants
// the same side after a change (the route two lanes over) starts over once the truck follows the
// new lane and the lever is off; the driver's signal holds Done while it stays on.
/// @brief 운전자 요청 외의 사유로 같은 방향에 한 차로 더 이동
TEST(LaneChangeFsm,AnotherLaneToTheSameSideForANonDriverReason) {
    LaneChangeFsm fsm;
    const auto route=[](double t,int active=0) {auto i=in(t,true,1,active);i.driver=false;return i;};
    fsm.update(route(0));fsm.update(route(3));
    EXPECT_EQ(fsm.update(route(4,1)),LaneChangeFsm::Execute);
    EXPECT_EQ(fsm.update(route(9)),LaneChangeFsm::Done);
    EXPECT_EQ(fsm.note(),"in the new lane");
    // The planner's lane is still the old one (the truck not on it): Done.
    auto r=route(9.5);r.lever=1;
    EXPECT_EQ(fsm.update(r),LaneChangeFsm::Done);EXPECT_EQ(fsm.note(),"in the new lane");
    // On the new lane, the lever still on: Done until it is off.
    r=route(10);r.lever=1;r.followed=true;
    EXPECT_EQ(fsm.update(r),LaneChangeFsm::Done);
    EXPECT_EQ(fsm.note(),"another lane to the right is needed: turn signal off first");
    // Off: signalling again, a full 3 s from now.
    r=route(10.5);r.followed=true;
    EXPECT_EQ(fsm.update(r),LaneChangeFsm::Signal);
    EXPECT_EQ(fsm.note(),"another lane to the right is needed: signalling");
    EXPECT_EQ(fsm.update(route(13.4)),LaneChangeFsm::Signal);
    EXPECT_EQ(fsm.update(route(13.5)),LaneChangeFsm::WaitGap);
    EXPECT_EQ(fsm.note(),"gap free");
    // The driver's signal: Done held while it stays on, on the new lane and whatever the lever.
    LaneChangeFsm driver;
    driver.update(in(0,true,1));driver.update(in(3,true,1));driver.update(in(4,true,1,1));
    EXPECT_EQ(driver.update(in(9,true,1)),LaneChangeFsm::Done);
    auto d=in(10,true,1);d.followed=true;d.lever=0;
    EXPECT_EQ(driver.update(d),LaneChangeFsm::Done);
    EXPECT_EQ(driver.note(),"in the new lane");
    // The other side wanted after a non-driver change (S49: the route back after an automatic
    // overtake): once on the new lane, over again to that side; before that Done.
    LaneChangeFsm other;
    other.update(route(0));other.update(route(3));other.update(route(4,1));other.update(route(9));
    auto o=in(10,true,-1);o.driver=false;
    EXPECT_EQ(other.update(o),LaneChangeFsm::Done);EXPECT_EQ(other.note(),"in the new lane");
    o.t=10.1;o.followed=true;
    EXPECT_EQ(other.update(o),LaneChangeFsm::Signal);EXPECT_EQ(other.side(),-1);
}

namespace {
// Lanes 4.5 m wide along x: rank 0 at y = 0, 1 at y = -4.5, 2 at y = -9 (ranked from the left).
LanePath rank_lane(int rank) {
    std::vector<std::array<double,2>> xy;
    for(double x=-300;x<=3000;x+=5) xy.push_back({x,-4.5*rank});
    return LanePath(xy,4.5);
}
// The planner commanding the turn signal over the real tree, and drive_speed as gt_drive_node.cpp
// runs it: TurnSignalControl presses for the planner's wish (turn_signal_command; the lever follows
// at the next tick), the lever observed with the last wish before LaneChangeRequest (its own signal
// 3 s; a junction's turn signal is none: lane_change_signal), a change that takes 5 s; the planner
// sees drive_speed's attribution one tick late (AssistState after the powertrain state). The
// provider's files follow the truck's lane 0.5 s after a change. route_exit: the rank the route
// wants (-1 none). 10 Hz, t = k / 10.
struct CommandedPlanner {
    planning::Context c;
    BT::BehaviorTreeFactory factory;
    BT::Tree tree;
    TurnSignalControl signals;LaneChangeRequest change;
    int lever=0,pressed=0,truck=0,files=0,by_seen=0,route_exit=-1,wanted=0;
    double done_at=NAN,switch_at=NAN;
    std::vector<double> starts,lever_on,lever_off;std::vector<std::string> decisions;
    CommandedPlanner(int rank,int exit) {
        truck=files=rank;route_exit=exit;
        planning::register_nodes(factory,c);
        tree=factory.createTreeFromFile(ETS2_BEHAVIOR_TREE);
        c.commands_signal=true;
        c.w.acc=c.w.lcc=true;c.w.speed=c.w.set_speed=23.7;c.w.gap_front_m=6;c.w.gap_rear_m=15;
        place_files();c.w.y=-4.5*truck;
    }
    void place_files() {
        c.w.lane=rank_lane(files);
        if(files>0) c.w.left=rank_lane(files-1); else c.w.left.reset();
        if(files<2) c.w.right=rank_lane(files+1); else c.w.right.reset();
        c.w.route.clear();
        if(route_exit>=0) c.w.route={{1000,{route_exit},files}};
    }
    void tick(double t) {c.w.t=t;c.begin();tree.tickOnce();c.end();}
    void step(int k) {
        const double t=k/10.0;const auto now=LaneChangeRequest::Clock::time_point{}+std::chrono::milliseconds(k*100);
        // The press of the last tick shows on the lever now.
        if(pressed) {
            lever=lever==pressed?0:pressed;pressed=0;
            (lever?lever_on:lever_off).push_back(t);
        }
        // drive_speed's frame: the lever observed with the planner's last wish, then the request
        // (ready on the provider's lane).
        signals.observe(t,lever,wanted);
        const auto e=change.update(signals.lane_change_signal(lever),now,true,files==truck && !change.changing,signals.by==2,
            [&](int side) {
                const int rank=truck+side;
                return rank<0 || rank>2?LaneChangeRequest::Target{}:LaneChangeRequest::Target{true,4.5*side,4.5};
            },[] {return LaneGap{};});
        if(e.start) {starts.push_back(t);done_at=t+5;}
        if(change.changing && t>=done_at) {truck+=change.changing;change.finish(false,true);c.w.y=-4.5*truck;switch_at=t+.5;}
        if(files!=truck && t>=switch_at) {files=truck;place_files();}
        // The planner's tick: the lever now, the attribution of the last frame.
        c.w.signal=lever;c.w.signal_by=by_seen;by_seen=signals.by;
        c.w.change_request=change.request;c.w.change_active=change.changing;c.w.change_interrupted=change.interrupted;
        tick(t);
        decisions.push_back(c.decision);
        // drive_speed presses for the planner's wish.
        const auto before=signals.left+signals.right;const auto left=signals.left;
        wanted=planning::turn_signal_command(c);
        signals.update(t,wanted,lever);
        if(signals.left+signals.right!=before) pressed=signals.left!=left?-1:1;
    }
    bool decided(const std::string& text) const {return std::find(decisions.begin(),decisions.end(),text)!=decisions.end();}
};
} // namespace

// Bug A, the planner's side (2026-12-01 02:30:43.680): its own signal on the lever before
// drive_speed's attribution arrived read as the driver's for one tick (its wish went to 0).
/// @brief 제어기 지시등을 운전자 요청으로 오인하지 않음
TEST(BehaviorTree,OwnSignalNotTheDriversBeforeItsAttribution) {
    CommandedPlanner p(0,1);
    p.tick(0);
    EXPECT_EQ(p.c.decision,"lane change right (route): signalling");
    ASSERT_EQ(planning::turn_signal(p.c),1);
    // The lever on, drive_speed's AssistState still says off (signal_by 0): still the route's.
    p.c.w.signal=1;p.c.w.signal_by=0;
    p.tick(.1);
    EXPECT_EQ(p.c.decision,"lane change right (route): signalling");
    EXPECT_EQ(planning::turn_signal(p.c),1);
    // In shadow (not commanding) the same lever is the driver's, as before.
    p.c.commands_signal=false;
    p.tick(.2);
    EXPECT_EQ(p.c.decision,"lane change right (driver): signalling");
    // Commanding right, a left lever not attributed yet: the driver's.
    CommandedPlanner q(1,2);
    q.tick(0);
    ASSERT_EQ(planning::turn_signal(q.c),1);
    q.c.w.signal=-1;q.c.w.signal_by=0;
    q.tick(.1);
    EXPECT_EQ(q.c.want_reason,"driver");EXPECT_EQ(q.c.want_side,-1);
}

// Bug B through the real tree and drive_speed's signal handling: the route's exit two lanes to
// the right. First change, the signal off, the second signal for its own 3 s, the second change.

/// 두 차로 오른쪽으로 이동할 때의 방향지시등과 차로 변경 순서
/// [통합 시험](../../../../docs/requirements.md#req-ets-route)
TEST(BehaviorTree,RouteTwoLanesOverChangesTwice) {
    CommandedPlanner p(0,2);
    for(int k=0;k<400;++k) p.step(k);
    ASSERT_EQ(p.starts.size(),2u);
    EXPECT_EQ(p.truck,2);
    // The executor's own 3 s from each lever on, and the lever off between the two changes.
    ASSERT_GE(p.lever_on.size(),2u);
    EXPECT_NEAR(p.starts[0]-p.lever_on[0],3,.11);
    EXPECT_NEAR(p.starts[1]-p.lever_on[1],3,.11);
    ASSERT_GE(p.lever_off.size(),1u);
    EXPECT_GT(p.lever_off[0],p.starts[0]);EXPECT_LT(p.lever_off[0],p.lever_on[1]);
    EXPECT_GE(p.lever_on[1]-p.lever_off[0],1-1e-9);                     // presses at most once a second
    // What the status said, and never the driver's.
    EXPECT_TRUE(p.decided("lane change right (route): in the new lane"));
    EXPECT_TRUE(p.decided("lane change right (route): another lane to the right is needed: signalling"));
    for(const auto& d:p.decisions) EXPECT_EQ(d.find("(driver)"),std::string::npos)<<d;
    // In the lane the route wants: nothing more, the signal off.
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Idle);
    EXPECT_EQ(p.c.decision,"keep lane");
    EXPECT_EQ(p.lever,0);
}

// 2026-12-07 15:43:21.726: the provider reset its files mid-change, the followed file now the target
// lane (the route's), and the tree's decision read "keep lane" (15:43:22.538) while drive_speed was
// still moving over. While the executor's change lasts the decision is that change.
/// @brief 차로 파일이 목표 차로로 바뀌어도 실행 중인 변경 유지
TEST(BehaviorTree,ChangeUnderWayStaysTheDecisionWhenTheFilesResetToTheTarget) {
    CommandedPlanner p(0,1);
    int k=0;
    for(;k<200 && p.starts.empty();++k) p.step(k);
    ASSERT_EQ(p.starts.size(),1u);
    p.step(k++);
    ASSERT_EQ(p.c.fsm.state(),LaneChangeFsm::Execute);
    EXPECT_EQ(p.c.decision,"lane change right (route): moving over");
    p.files=1;p.place_files();
    for(const int end=k+10;k<end;++k) {
        p.step(k);
        ASSERT_TRUE(p.change.changing);
        EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Execute)<<k;
        EXPECT_EQ(p.c.decision.rfind("lane change right",0),0u)<<k<<": "<<p.c.decision;
    }
}

// The driver's signal is unchanged: one change, Done while it stays on, however long.
/// @brief 한 번 켠 운전자 지시등으로 연속 변경 방지
TEST(BehaviorTree,DriverSignalChangesOnceWhileItStaysOn) {
    CommandedPlanner p(0,-1);
    p.lever=1;p.c.signal_since=0;
    for(int k=0;k<300;++k) p.step(k);
    EXPECT_EQ(p.starts.size(),1u);
    EXPECT_EQ(p.truck,1);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Done);
    EXPECT_EQ(p.c.decision,"lane change right (driver): in the new lane");
    EXPECT_EQ(p.signals.left+p.signals.right,0u);                        // the driver's lever: never pressed
    p.lever=0;p.step(300);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Idle);
}

// A junction's turn signal (docs/39, turn_blinkers): the planner wants it on as 2, drive_speed presses
// the lever, and however long it stays on beside a free lane no lane change starts (before, any
// signal of the assistance started one after 3 s). The driver's own lever still does at once.
/// @brief 교차로 회전 신호가 차로 변경을 유발하지 않음
TEST(BehaviorTree,JunctionTurnSignalStartsNoLaneChange) {
    const auto setup=[](CommandedPlanner& p,int side) {
        p.c.turn_blinkers=true;
        planning::Junction j;j.s=0;j.s_end=5000;j.prefab_uid=1;j.blinkers={{20,5000,side}};
        p.c.w.junctions={j};
    };
    CommandedPlanner p(1,-1);                                             // the middle lane: free lanes both sides
    setup(p,1);
    for(int k=0;k<150;++k) p.step(k);
    EXPECT_EQ(p.lever,1);ASSERT_EQ(p.lever_on.size(),1u);EXPECT_NEAR(p.lever_on[0],.1,1e-9);
    EXPECT_EQ(p.signals.by,2);EXPECT_TRUE(p.signals.turn);
    EXPECT_TRUE(p.starts.empty());EXPECT_EQ(p.truck,1);
    EXPECT_EQ(p.change.request,0);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Idle);
    for(const auto& d:p.decisions) EXPECT_EQ(d.find("(driver)"),std::string::npos)<<d;
    EXPECT_TRUE(p.decided("keep lane; turn signal right for the junction"));
    // The span ends: the signal goes off, and still no change.
    p.c.w.junctions.clear();
    for(int k=150;k<200;++k) p.step(k);
    EXPECT_EQ(p.lever,0);EXPECT_TRUE(p.starts.empty());
    // The driver's own lever while the planner wants its turn signal: the driver's lane change, at once.
    CommandedPlanner d(1,-1);
    setup(d,1);
    d.lever=-1;d.c.signal_since=0;
    for(int k=0;k<100;++k) d.step(k);
    ASSERT_EQ(d.starts.size(),1u);EXPECT_NEAR(d.starts[0],0,1e-9);
    EXPECT_EQ(d.truck,0);
    EXPECT_EQ(d.signals.left+d.signals.right,0u);                         // the driver's lever: never pressed
    EXPECT_TRUE(d.decided("lane change left (driver): moving over; turn signal right for the junction"));
}

// P1-8: at 85 km/h the junction's turn signal comes on 3 s before the front bumper reaches the blinker
// span (30 m alone: 1.3 s, the 2026-12-01 drive's replay), and on that long, beside a free lane to
// that side, it still starts no lane change (drive_speed's lane_change_signal takes the assistance's
// turn signal for none).
/// @brief 주행 속도를 고려해 회전 약 3초 전 방향지시
TEST(BehaviorTree,JunctionTurnSignalThreeSecondsAheadAtSpeed) {
    bool turn_while_on=true;                                              // drive_speed took it for a turn signal throughout
    const auto run=[&turn_while_on](double before_s) {
        CommandedPlanner p(1,-1);                                         // the middle lane: free lanes both sides
        p.c.turn_blinkers=true;p.c.junction_signal.before_s=before_s;
        planning::Junction j;j.s=500;j.s_end=530;j.prefab_uid=1;j.blinkers={{500,530,1}};
        p.c.w.junctions={j};
        const double v=85/3.6,start=500-6-150;                            // the front bumper 150 m before the span
        for(int k=0;k<120;++k) {
            p.c.w.path_s=p.c.w.x=start+v*k/10.0;p.step(k);
            if(p.lever==1) turn_while_on=turn_while_on && p.signals.turn;
        }
        return p;
    };
    const double reach=150/(85/3.6);                                      // 6.35 s: the front bumper at the span
    auto p=run(3);
    ASSERT_GE(p.lever_on.size(),1u);
    EXPECT_GE(reach-p.lever_on[0],2.8);EXPECT_LE(reach-p.lever_on[0],3.1);
    EXPECT_TRUE(p.starts.empty());EXPECT_EQ(p.truck,1);EXPECT_EQ(p.change.request,0);
    EXPECT_TRUE(turn_while_on);
    for(const auto& d:p.decisions) EXPECT_EQ(d.find("lane change"),std::string::npos)<<d;
    // Off once past the span's end (the reference point at 530: 7.9 s), on once only.
    ASSERT_EQ(p.lever_off.size(),1u);EXPECT_NEAR(p.lever_off[0],(530-344)/(85/3.6)+.2,.15);
    EXPECT_EQ(p.lever_on.size(),1u);
    // 30 m alone, as before: 1.3 s.
    auto old=run(0);
    ASSERT_GE(old.lever_on.size(),1u);
    EXPECT_NEAR(reach-old.lever_on[0],1.2,.15);
}

// The state machine's Abort for want of a lane (P1-1's report): a route lane change toward a lane
// that is not there yet waits in Abort; once the lane has been there 0.5 s it starts over with the
// signal's full 3 s, and the change follows.
/// @brief 경로상 필요한 차로가 생기는 시점에 변경 시작
TEST(BehaviorTree,RouteLaneChangeStartsOnceTheLaneIsThere) {
    CommandedPlanner p(0,1);
    p.c.w.right.reset();
    for(int k=0;k<50;++k) p.step(k);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Abort);EXPECT_EQ(p.c.fsm.note(),"no lane on that side");
    EXPECT_EQ(p.lever,0);EXPECT_TRUE(p.starts.empty());
    p.c.w.right=rank_lane(1);
    for(int k=50;k<55;++k) p.step(k);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Abort);EXPECT_EQ(p.c.fsm.note(),"a lane on that side now");
    for(int k=55;k<200;++k) p.step(k);
    ASSERT_EQ(p.starts.size(),1u);
    ASSERT_GE(p.lever_on.size(),1u);EXPECT_NEAR(p.lever_on[0],5.6,1e-9);
    EXPECT_NEAR(p.starts[0]-p.lever_on[0],3,.11);
    EXPECT_EQ(p.truck,1);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Idle);
    EXPECT_EQ(p.lever,0);
}

/// @brief 차로 소실로 취소한 자동 변경은 차로 복구 후 다시 시도
TEST(LaneChangeFsm,ANonDriverAbortForWantOfALaneStartsOverOnceItIsThere) {
    const auto route=[](double t,bool lane,int lever=0) {auto i=in(t,true,1);i.driver=false;i.target_lane=lane;i.lever=lever;return i;};
    LaneChangeFsm fsm;
    EXPECT_EQ(fsm.update(route(0,false)),LaneChangeFsm::Abort);EXPECT_EQ(fsm.note(),"no lane on that side");
    EXPECT_EQ(fsm.update(route(5,false)),LaneChangeFsm::Abort);
    // The lane there: held for 0.5 s; gone again before that, the hold starts over.
    EXPECT_EQ(fsm.update(route(6,true)),LaneChangeFsm::Abort);EXPECT_EQ(fsm.note(),"a lane on that side now");
    EXPECT_EQ(fsm.update(route(6.4,false)),LaneChangeFsm::Abort);EXPECT_EQ(fsm.note(),"no lane on that side");
    EXPECT_EQ(fsm.update(route(7,true)),LaneChangeFsm::Abort);
    EXPECT_EQ(fsm.update(route(7.4,true)),LaneChangeFsm::Abort);
    // The lever still on to that side: off first.
    EXPECT_EQ(fsm.update(route(8,true,1)),LaneChangeFsm::Abort);EXPECT_EQ(fsm.note(),"a lane on that side now: turn signal off first");
    EXPECT_EQ(fsm.update(route(8.1,true)),LaneChangeFsm::Signal);EXPECT_EQ(fsm.note(),"signalling");
    EXPECT_EQ(fsm.update(route(11,true)),LaneChangeFsm::Signal);           // a full 3 s from the restart
    EXPECT_EQ(fsm.update(route(11.2,true)),LaneChangeFsm::WaitGap);
    // From WaitGap too, once the lane seen in it has been missing for lane_gone_hold_s.
    LaneChangeFsm wait;
    wait.update(route(0,true));wait.update(route(3,true));
    ASSERT_EQ(wait.state(),LaneChangeFsm::WaitGap);
    EXPECT_EQ(wait.update(route(4,false)),LaneChangeFsm::WaitGap);
    EXPECT_EQ(wait.update(route(6.5,false)),LaneChangeFsm::Abort);
    wait.update(route(7,true));
    EXPECT_EQ(wait.update(route(7.5,true)),LaneChangeFsm::Signal);
    // The driver's signal: Abort holds while it stays on (drive_speed's own request waits for the
    // lane, and Execute follows it).
    LaneChangeFsm driver;
    auto none=in(0,true,1);none.target_lane=false;
    EXPECT_EQ(driver.update(none),LaneChangeFsm::Abort);
    EXPECT_EQ(driver.update(in(5,true,1)),LaneChangeFsm::Abort);
    EXPECT_EQ(driver.update(in(9,true,1)),LaneChangeFsm::Abort);
    EXPECT_EQ(driver.update(in(9.1,true,1,1)),LaneChangeFsm::Execute);
    // Other aborts of a non-driver reason hold while it stays: the other side wanted (a route change
    // aborted for want of a lane and an overtake to the other side took turns every tick when it
    // started over, S49), the executor's change interrupted.
    LaneChangeFsm other;
    other.update(route(0,true));
    auto left=in(1,true,-1);left.driver=false;
    EXPECT_EQ(other.update(left),LaneChangeFsm::Abort);EXPECT_EQ(other.note(),"the other side wanted");
    left.t=10;EXPECT_EQ(other.update(left),LaneChangeFsm::Abort);
    LaneChangeFsm interrupted;
    interrupted.update(route(0,true));interrupted.update(route(3,true));
    auto moving=route(4,true);moving.active=1;interrupted.update(moving);
    auto stopped=route(5,true);stopped.interrupted=1;
    EXPECT_EQ(interrupted.update(stopped),LaneChangeFsm::Abort);
    stopped.t=10;EXPECT_EQ(interrupted.update(stopped),LaneChangeFsm::Abort);
}

// S49 (the sim's koln route): a route event's lane numbers are its prefab's; they hold here only
// while the followed lane keeps its rank from the left on the way. Before a junction that changes
// it the route wants no change; past it, the change. Lanes on the right coming and going keep it.
/// @brief 경로 이벤트에 필요한 차로 수가 확보되기 전까지 변경 보류
TEST(BehaviorTree,RouteSideWaitsForTheLanesItsEventNumbers) {
    planning::World w;
    w.lane=rank_lane(2);w.path_s=0;
    w.route={{1000,{1},0}};   // rank 1 needed at a prefab 1,000 m on, the followed lane rank 0 there
    w.lane->lane_rank=2;w.lane->lane_count=3;
    EXPECT_EQ(planning::route_side(w),1);                       // no "lanes" events: as before
    w.lane->lane_counts={{300,2,4},{600,0,2},{800,0,2}};        // a lane added on the right, then a branch
    EXPECT_EQ(planning::route_side(w),0);
    w.path_s=650;EXPECT_EQ(planning::route_side(w),1);
    w.route={{1000,{3},2}};w.path_s=0;
    w.lane->lane_counts={{300,2,4},{600,2,3},{900,2,4}};        // a short lane on the right, then the exit lane
    EXPECT_EQ(planning::route_side(w),1);
    w.lane->lane_counts={{300,1,2}};                            // the lane on the left ends on the way
    EXPECT_EQ(planning::route_side(w),0);
}

// The 2026-12-10 drive's file at the missed exit (path 86, revision 144): one lane from s 3017.25, the exit
// lane added on its left at 3605.19 (rank 1 of 2), the route needing rank 0 at the prefab at 3741.69
// (leave_s 3768.24). At s 3322 the recorded route_side was 0 until the truck passed 3605.19 (27 s); a lane
// added on the left keeps the event's numbers, two lanes on the left ending at 3017.25 do not.
/// @brief 왼쪽에 추가된 출구 차로 인식
TEST(BehaviorTree,RouteSideSeesAnExitLaneAddedOnTheLeft) {
    planning::World w;
    w.lane=rank_lane(0);w.lane->lane_rank=2;w.lane->lane_count=3;
    w.lane->lane_counts={{3017.25,0,1},{3605.19,1,2},{3781.77,0,1}};
    w.route={{3741.69,{0},1,3768.24}};
    w.path_s=2900;
    EXPECT_EQ(planning::route_side(w),0);
    w.path_s=3322;
    EXPECT_EQ(planning::route_side(w),-1);
    EXPECT_NEAR(planning::route_lane_start_distance(w),283.19,1e-6);
    w.path_s=3610;
    EXPECT_EQ(planning::route_side(w),-1);
    EXPECT_TRUE(std::isinf(planning::route_lane_start_distance(w)));
}

// The 2026-12-24 drive: the lane the route wants begins farther on, and until there another road's lane lies on
// that side. At 23:29:47 (path 58, s 742) the left lane merged back right 474 m on, before the two lanes on the left
// from 1216.15 that lead to the exit at 2053: three lane changes in 27 s. At 23:29:03 (path 53, s 1198) a slip road
// passed on the right before the exit lane from 1377.6: the turn signal on and off again.
/// @brief 경로가 원하는 차로가 생기기 전의 다른 옆 차로로는 옮기지 않음
TEST(BehaviorTree,RouteChangeWaitsForTheLaneThatLeadsToTheExit) {
    planning::World w;
    const auto at=[&w](double s) {w.path_s=s;w.x=s-300;w.y=w.lane->points.front().y;};
    w.lane=rank_lane(2);w.left=rank_lane(1);w.lane->lane_rank=2;w.lane->lane_count=3;
    w.lane->lane_counts={{740.86,1,2},{1216.15,2,3}};
    w.route={{2036.3,{0,1},2,2053}};
    w.left->start_s=-731;w.left->lane_ends={{474,1}};
    at(742);
    ASSERT_EQ(planning::route_side(w),-1);
    EXPECT_FALSE(planning::route_lane_beside(w));
    EXPECT_NEAR(planning::route_lane_start_distance(w),1216.15-742,1e-6);
    w.left->lane_ends.clear();w.left->start_s=-1216;
    at(1217);
    EXPECT_TRUE(planning::route_lane_beside(w));

    w.lane=rank_lane(1);w.left.reset();w.right=rank_lane(2);w.lane->lane_rank=1;w.lane->lane_count=3;
    w.lane->lane_counts={{930.3,1,2},{1377.6,1,3}};
    w.route={{2028,{2},1,2072}};
    at(900);                                   // the lane there leaves at 930
    ASSERT_EQ(planning::route_side(w),1);
    EXPECT_FALSE(planning::route_lane_beside(w));
    at(1198);EXPECT_FALSE(planning::route_lane_beside(w));
    at(1380);EXPECT_TRUE(planning::route_lane_beside(w));
    w.lane->lane_counts={{1377.6,1,4}};        // the lane beside goes on, another one begins right of it
    at(900);EXPECT_TRUE(planning::route_lane_beside(w));
}

// The same file: from s 3322 the exit lane begins 283.19 m on and runs beside for 3768.24-3605.19 = 163.05 m.
// One change (4 s), its settling (2 s) and a gap to come (4 s) take 10 s: 16.305 m/s there, and at the
// 0.45 m/s^2 of the speed limits' preview sqrt(16.305^2+2*0.45*283.19) = 22.82 m/s now. In that lane: no cap.
/// @brief 출구 차로가 열리기 전부터 나란한 구간 안에 옮길 수 있는 속도로 감속
TEST(BehaviorTree,ExitApproachLeavesTimeToCross) {
    planning::World w;
    w.lane=rank_lane(0);w.lane->lane_rank=2;w.lane->lane_count=3;
    w.lane->lane_counts={{3017.25,0,1},{3605.19,1,2},{3781.77,0,1}};
    w.route={{3741.69,{0},1,3768.24}};
    w.path_s=3322;w.speed=22;
    const auto approach=planning::exit_approach(w);
    EXPECT_EQ(approach.lanes,1);
    EXPECT_NEAR(approach.speed,16.305,1e-3);EXPECT_NEAR(approach.cap,22.82,.01);
    w.path_s=2900;
    EXPECT_TRUE(std::isinf(planning::exit_approach(w).cap));
}

// One vehicle of 4 m at 13 m/s in the lane to enter: 4 m/s below it the truck goes 9 m/s. Its front bumper 6 m ahead,
// the vehicle is in the way until 6+2+(5+.5*9)=17.5 m ahead: from 5 m ahead for 3.125 s. With the change (4 s) that is
// 64.1 m.
/// @brief 옆 차로 흐름에 가까운 속도로도 틈이 제때 오면 그 속도를 지키고, 아니면 더 감속
TEST(BehaviorTree,ExitApproachSlowsFurtherOnlyWhenNoGapComesInTime) {
    planning::World w;
    w.lane=rank_lane(1);w.lane->lane_rank=1;w.lane->lane_count=2;w.left=rank_lane(0);
    w.y=-4.5;w.path_s=300;w.speed=9;
    w.objects={{1,5,0,0,13,4,2}};
    w.route={{365,{0},1}};
    EXPECT_NEAR(planning::exit_approach(w).speed,9,1e-9);
    w.route={{363,{0},1}};
    EXPECT_NEAR(planning::exit_approach(w).speed,6.3,1e-9);   // 63 m in the 10 s of the change, its settling and the gap
}

// The same file in the tree at 12 m/s, no lane on the left yet: 45.19 m before the lane's start the
// change waits for it without a signal (the deadline 208 m on, beyond max(150 m, 10 s x 12 m/s)); 35.19 m
// before it, within the signal's 3 s at 12 m/s (36 m), the signal goes on.
/// @brief 진입 차로가 생기기 전에 신호 유지 시간을 확보
TEST(BehaviorTree,RouteSignalsTheSignalTimeBeforeItsLaneBegins) {
    planning::Context c;
    BT::BehaviorTreeFactory factory;
    planning::register_nodes(factory,c);
    auto tree=factory.createTreeFromFile(ETS2_BEHAVIOR_TREE);
    c.commands_signal=true;
    c.w.acc=c.w.lcc=true;c.w.speed=12;c.w.set_speed=14;
    c.w.lane=rank_lane(0);c.w.lane->lane_rank=0;c.w.lane->lane_count=1;
    c.w.lane->lane_counts={{3605.19,1,2},{3781.77,0,1}};
    c.w.route={{3741.69,{0},1,3768.24}};
    const auto tick=[&](double t,double s) {c.w.t=t;c.w.path_s=s;c.begin();tree.tickOnce();c.end();};
    tick(0,3560);
    EXPECT_EQ(c.fsm.state(),LaneChangeFsm::Abort);EXPECT_EQ(planning::turn_signal_command(c),0);
    tick(.1,3570);
    EXPECT_EQ(c.decision,"lane change left (route): no lane on that side yet: signalling");
    EXPECT_EQ(planning::turn_signal_command(c),-1);
}

// S49: no overtake into a lane whose file misses the route's exit nearer than the followed one.
/// @brief 출구를 더 일찍 놓치는 차로로 진입하지 않음
TEST(BehaviorTree,RouteAllowsNoLaneThatMissesTheExitSooner) {
    planning::World w;
    w.lane=rank_lane(1);w.left=rank_lane(0);w.x=0;w.y=-4.5;w.path_s=300;   // x = 0 is s 300 on both
    EXPECT_TRUE(planning::route_allows(w,-1));
    w.left->route_needs={{800,{1},0}};                          // the left lane misses it 500 m on
    EXPECT_FALSE(planning::route_allows(w,-1));
    w.lane->route_needs={{650,{2},1}};                          // the followed one misses one sooner
    EXPECT_TRUE(planning::route_allows(w,-1));
    w.left->route_needs={{2000,{1},0}};w.lane->route_needs.clear();   // beyond the range
    EXPECT_TRUE(planning::route_allows(w,-1));
    // A game recording's provider events: the followed lane (rank 2 of 3) and the one on its left (rank 1)
    // both miss the route's exit to rank 0 at one junction, the truck 0.00-0.01 m nearer it on either file.
    const std::string prefab="4cd14de4bde6b34a",exit="4cd14de849a6b9e9";
    w.lane->route_needs={{800,{0},2,800,prefab,exit}};
    w.left->route_needs={{799.99,{0},1,799.99,prefab,exit}};
    EXPECT_TRUE(planning::route_allows(w,-1));
    w.route={{800,{0},2,800}};
    EXPECT_EQ(planning::route_side(w),-1);
    w.left->route_needs={{799.99,{0},1,799.99,"4cd14de498e6b32b",exit}};   // another junction's: nearer
    EXPECT_FALSE(planning::route_allows(w,-1));
}

/// @brief 추월 중에도 회전교차로 첫 출구 접근 가능성 유지
TEST(BehaviorTree,OvertakeKeepsFirstRoundaboutExit) {
    planning::Context c;
    BT::BehaviorTreeFactory factory;
    planning::register_nodes(factory,c);
    auto tree=factory.createTreeFromFile(ETS2_BEHAVIOR_TREE);
    c.overtake_policy="auto";
    c.w.acc=c.w.lcc=true;
    c.w.y=-4.5;c.w.path_s=300;c.w.speed=10;c.w.set_speed=15;
    c.w.lead=true;c.w.lead_gap=40;c.w.lead_speed=8;
    c.w.lane=rank_lane(1);c.w.left=rank_lane(0);
    // At 02:09:47 the first exit can be taken from the right lane. The provider reports
    // that the adjacent lane needs another circuit and names the right lane as the direct connection.
    c.w.left->route_needs={{518.1,{1},0,550.8,"54ce15854b0f0d8b","54ce158bd28f3f5f"}};
    const auto tick=[&](double t) {c.w.t=t;c.begin();tree.tickOnce();c.end();};
    for(int k=0;k<=80;++k) tick(k/10.0);
    EXPECT_EQ(c.fsm.state(),LaneChangeFsm::Idle);
    EXPECT_EQ(planning::turn_signal(c),0);
    c.w.left->route_needs.clear();
    tick(8.1);
    EXPECT_EQ(c.fsm.state(),LaneChangeFsm::Signal);
    EXPECT_EQ(planning::turn_signal(c),-1);
}

/// @brief 출구 차로의 이탈 위치를 고려해 조기 진입 방지
TEST(BehaviorTree,RouteSideBlocksPrematureExitLaneAndUsesLeaveS) {
    planning::World w;
    w.lane=rank_lane(0);w.right=rank_lane(1);w.x=0;w.y=0;w.path_s=300;
    w.lane->route_needs={{532,{1},0,532}};
    w.route={{532,{1},0,532}};
    w.right->route_needs={{367.7,{0},1,367.7}};
    EXPECT_EQ(planning::route_side(w),0);
    EXPECT_TRUE(std::isinf(planning::route_distance(w)));
    w.right->route_needs.clear();
    EXPECT_EQ(planning::route_side(w),1);
    EXPECT_NEAR(planning::route_distance(w),232.0,1e-6);

    w.route={{309.3,{0,1},2,332.5}};
    w.lane->route_needs={{309.3,{0,1},2,332.5}};
    w.path_s=315.0;
    EXPECT_EQ(planning::route_side(w),-1);
    EXPECT_NEAR(planning::route_distance(w),17.5,1e-6);
}

// S49: a target lane seen in the change and then missing for a moment (a side lane file that
// failed to read, the provider looking for its side lane again) keeps Signal with the signal on.
/// @brief 목표 차로가 잠시 누락되어도 변경 의도 유지
TEST(LaneChangeFsm,ShortlyMissingTargetLaneKeepsTheChange) {
    const auto route=[](double t,bool lane) {auto i=in(t,true,1);i.driver=false;i.target_lane=lane;return i;};
    LaneChangeFsm fsm;
    EXPECT_EQ(fsm.update(route(0,true)),LaneChangeFsm::Signal);
    EXPECT_EQ(fsm.update(route(1,false)),LaneChangeFsm::Signal);EXPECT_EQ(fsm.note(),"no lane on that side for now");
    EXPECT_EQ(fsm.update(route(2,true)),LaneChangeFsm::Signal);
    EXPECT_EQ(fsm.update(route(3,true)),LaneChangeFsm::WaitGap);   // the signal's 3 s from 0
    EXPECT_EQ(fsm.update(route(4,false)),LaneChangeFsm::WaitGap);
    EXPECT_EQ(fsm.update(route(6.4,false)),LaneChangeFsm::WaitGap);
    EXPECT_EQ(fsm.update(route(6.5,false)),LaneChangeFsm::Abort);  // 2.5 s missing
    EXPECT_EQ(fsm.note(),"no lane on that side");
}

// S49: the route's exit near (early): the signal goes on before the lane is there, and the change
// waits for the gap as soon as it is; not near, the change aborts for want of a lane as before.
/// @brief 가까운 출구에서는 진입 차로 생성 전부터 방향지시
TEST(LaneChangeFsm,NearRouteExitSignalsBeforeItsLaneIsThere) {
    const auto route=[](double t,bool lane,bool early) {auto i=in(t,true,1);i.driver=false;i.target_lane=lane;i.early=early;return i;};
    LaneChangeFsm fsm;
    EXPECT_EQ(fsm.update(route(0,false,false)),LaneChangeFsm::Abort);
    EXPECT_EQ(fsm.update(route(1,false,true)),LaneChangeFsm::Signal);
    EXPECT_EQ(fsm.update(route(5,false,true)),LaneChangeFsm::Signal);EXPECT_EQ(fsm.note(),"no lane on that side yet: signalling");
    EXPECT_EQ(fsm.update(route(5.1,true,true)),LaneChangeFsm::WaitGap);   // the signal's 3 s already on
}

// Problem C in the planner: a route lane change toward a lane that splits off waits with the
// executor's reason; a parallel one is free.
/// @brief 분기하는 차로가 나타날 때까지 경로 변경 대기
TEST(BehaviorTree,RouteLaneChangeWaitsForALaneThatLeaves) {
    CommandedPlanner p(0,1);
    std::vector<std::array<double,2>> xy;
    for(double x=0;x<=1000;x+=2) xy.push_back({x,-3.17-std::tan(7.2*std::numbers::pi/180)*x});
    p.c.w.right=LanePath(xy,4.5);p.c.w.x=5;
    for(int k=0;k<32;++k) p.tick(k/10.0);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::WaitGap);
    EXPECT_EQ(p.c.decision,"lane change right (route): waiting: that lane leaves this one within the lane change");
    p.c.w.right=rank_lane(1);
    p.tick(3.2);
    EXPECT_EQ(p.c.decision,"lane change right (route): gap free, would start");
}

// S48: the route's change into an exit lane that splits off once the merge's path is on it starts (the sim's
// koln exits waited "leaves" until the exit was passed); the overtake's check (lane_beside_problem) refuses it.
/// @brief 늦게 갈라지는 차로도 필요한 출구로 선택
TEST(BehaviorTree,RouteLaneChangeIntoAnExitLaneThatSplitsOffLate) {
    CommandedPlanner p(0,1);p.c.w.x=5;
    const double L=LaneMerge::start(0,4.5,0,p.c.w.speed,.9,4).length,x0=5+.8*L,split=15*std::numbers::pi/180;
    std::vector<std::array<double,2>> xy;
    for(double x=-300;x<=3000;x+=5) xy.push_back({x,x<x0?-4.5:-4.5-std::tan(split)*(x-x0)});
    p.c.w.right=LanePath(xy,4.5);
    EXPECT_EQ(planning::lane_along_problem(p.c.w,*p.c.w.right,1),"");
    EXPECT_EQ(planning::lane_beside_problem(p.c.w,*p.c.w.right,1,1,0).rfind("that lane leaves this one within",0),0u);
    for(int k=0;k<32;++k) p.tick(k/10.0);
    EXPECT_EQ(p.c.decision,"lane change right (route): gap free, would start");
}

// P1-12 F: the overtake and keep right start only toward a lane that stays one lane over along the change
// (lane_along_problem, drive_speed's check). The third drive's overtakes (11:12:07, 11:12:16, 11:14:22,
// 11:14:50) signalled for a lane that merged with, left or ended beside the followed one; drive_speed
// waited and the planner withdrew them after 1-4 s.
namespace {
// A lane at y = 3.5 (left) that runs into the followed one (y = 0) between x = 20 and 60.
LanePath merging_left() {
    std::vector<std::array<double,2>> xy;
    for(double x=-300;x<=600;x+=5) xy.push_back({x,x<20?3.5:x<60?3.5*(60-x)/40:0});
    return LanePath(xy,3.5);
}
}

// S49 (the sim's stuttgart run): a route change to the right aborted for want of a lane holds; the
// overtake to the left below it in the tree does not start (they took turns every tick).
/// @brief 경로상 변경을 기다리는 동안 추월 금지
TEST(BehaviorTree,NoOvertakeWhileARouteChangeWaitsForItsLane) {
    planning::Context c;c.overtake_policy="auto";
    BT::BehaviorTreeFactory factory;
    planning::register_nodes(factory,c);
    auto tree=factory.createTreeFromFile(ETS2_BEHAVIOR_TREE);
    c.w.acc=c.w.lcc=true;c.w.speed=c.w.set_speed=25;c.w.lane=straight(0);c.w.left=straight(3.5);
    c.w.gap_front_m=6;c.w.gap_rear_m=15;
    c.w.lead=true;c.w.lead_gap=60;c.w.lead_speed=20;c.w.lead_id=9;
    c.w.route={{900,{2},1}};   // the right lane needed 900 m on; none there yet
    for(double t=0;t<20;t+=.1) {c.w.t=t;c.begin();tree.tickOnce();c.end();}
    EXPECT_EQ(c.fsm.state(),LaneChangeFsm::Abort);EXPECT_EQ(c.fsm.side(),1);
    EXPECT_EQ(planning::turn_signal(c),0);
    // The lane there: the route change starts over (the overtake did not take its place, S49b).
    c.w.right=straight(-3.5);
    for(double t=20;t<21;t+=.1) {c.w.t=t;c.begin();tree.tickOnce();c.end();}
    EXPECT_EQ(c.fsm.state(),LaneChangeFsm::Signal);EXPECT_EQ(c.fsm.side(),1);EXPECT_EQ(c.want_reason,"route");
}

/// @brief 곧 합류해 사라질 차로로 추월하지 않음
TEST(BehaviorTree,NoOvertakeIntoALaneThatMerges) {
    planning::Context c;c.overtake_policy="auto";
    BT::BehaviorTreeFactory factory;
    planning::register_nodes(factory,c);
    auto tree=factory.createTreeFromFile(ETS2_BEHAVIOR_TREE);
    const auto tick=[&](double t) {c.w.t=t;c.begin();tree.tickOnce();c.end();return c.decision;};
    c.w.acc=c.w.lcc=true;c.w.speed=c.w.set_speed=25;c.w.lane=straight(0);c.w.left=merging_left();
    c.w.gap_front_m=6;c.w.gap_rear_m=15;
    c.w.lead=true;c.w.lead_gap=60;c.w.lead_speed=20;c.w.lead_id=9;
    ASSERT_EQ(planning::lane_along_problem(c.w,*c.w.left,-1),"that lane merges with this one within the lane change");
    for(double t=0;t<12;t+=.1) tick(t);
    EXPECT_EQ(c.fsm.state(),LaneChangeFsm::Idle);EXPECT_EQ(c.decision,"keep lane");
    EXPECT_EQ(planning::turn_signal(c),0);
    // One that stays beside for the lane change but merges before the truck is past the lead and back
    // (the replay's 11:12:08.6: beside for the 63 m change, merged at about 90 m): no overtake either.
    std::vector<std::array<double,2>> later;
    for(double x=-300;x<=600;x+=5) later.push_back({x,x<200?3.5:x<240?3.5*(240-x)/40:0});
    c.w.left=LanePath(later,3.5);c.slow=planning::SlowLead{};
    ASSERT_EQ(planning::lane_along_problem(c.w,*c.w.left,-1),"");
    EXPECT_EQ(planning::lane_beside_problem(c.w,*c.w.left,-1,2,60).rfind("that lane merges with this one within",0),0u);
    for(double t=12;t<24;t+=.1) tick(t);
    EXPECT_EQ(c.fsm.state(),LaneChangeFsm::Idle);EXPECT_EQ(c.decision,"keep lane");
    // A left lane that stays beside: the overtake as before.
    c.w.left=straight(3.5);
    for(double t=24;t<25;t+=.1) tick(t);
    EXPECT_EQ(c.fsm.side(),-1);EXPECT_EQ(c.decision,"lane change left (overtake): signalling");
}

/// 양쪽 차로에서 같은 공간으로 진입할 때 충돌 가능성 판단
/// [단위 시험](../../../../docs/safety_basis.md#req-ets-merge-conflict)
TEST(LaneOptions,TwoVehiclesReachTheSameGapFromOppositeSides) {
    planning::Context c;
    c.w.acc=c.w.lcc=true;c.w.speed=c.w.set_speed=15;
    c.w.lane=straight(0);c.w.left=straight(3.5);
    // It will reach the trailer about four seconds from now.
    c.w.objects={{1,-70,7,-.03,30,4.5,1.9}};
    EXPECT_TRUE(planning::policy::predicted_entry(c,-1));
    c.w.objects.front().yaw=.03;  // moving away
    EXPECT_FALSE(planning::policy::predicted_entry(c,-1));
    c.w.objects.front().yaw=-.03;c.w.objects.front().speed=15;  // stays behind
    EXPECT_FALSE(planning::policy::predicted_entry(c,-1));
}

/// @brief 본선에서 이탈하는 차로를 우측 복귀 대상으로 선택하지 않음
TEST(BehaviorTree,KeepRightNotIntoALaneThatLeaves) {
    KeepRightPlanner p("auto");
    // The right lane splits off at 7.2 degrees (RouteLaneChangeWaitsForALaneThatLeaves's exit lane).
    std::vector<std::array<double,2>> xy;
    for(double x=-300;x<=1000;x+=2) xy.push_back({x,x<0?-3.5:-3.5-std::tan(7.2*std::numbers::pi/180)*x});
    p.c.w.right=LanePath(xy,3.5);
    ASSERT_EQ(planning::lane_along_problem(p.c.w,*p.c.w.right,1),"that lane leaves this one within the lane change");
    EXPECT_EQ(p.run(0,200),-1);
    EXPECT_EQ(p.c.decision,"keep lane");
}

namespace {
// The recorded on-ramp (on_ramp_geometry.hpp) in the planner: the truck on the acceleration lane (the
// followed lane, its lane_end s 554.96 merging left) at main s, 18 m/s, the through lane as the left file.
struct OnRamp {
    planning::Context c;
    BT::BehaviorTreeFactory factory;
    BT::Tree tree;
    LanePath main{on_ramp::main,on_ramp::width};
    OnRamp() {
        planning::register_nodes(factory,c);
        tree=factory.createTreeFromFile(ETS2_BEHAVIOR_TREE);
        main.start_s=on_ramp::main_start_s;main.lane_ends={{on_ramp::lane_end_s,-1}};
        c.commands_signal=true;
        c.w.acc=c.w.lcc=true;c.w.speed=18;c.w.set_speed=25;c.w.gap_front_m=6;c.w.gap_rear_m=15;
        c.w.lane=main;c.w.left=LanePath(on_ramp::left,on_ramp::width);
    }
    void at(double s) {
        const auto l=main.local(s-on_ramp::main_start_s);
        c.w.x=l.x;c.w.y=l.y;c.w.yaw=l.heading;c.w.path_s=s;
    }
    std::string tick(double t) {c.w.t=t;c.begin();tree.tickOnce();c.end();return c.decision;}
};
} // namespace

// Out of the acceleration lane as soon as the through lane runs beside it: at main s 400 the left
// lane is one width (4.5 m) away and the lane's end 155 m ahead; the gap free, the change starts after
// the 3 s signal, not at the end.
/// @brief 가속 차로에서 본선이 나란해지면 합류
TEST(BehaviorTree,AccelerationLaneChangesOverWhenTheLaneIsBeside) {
    OnRamp p;p.at(400);
    EXPECT_EQ(planning::lane_end_side(p.c.w,400),-1);
    EXPECT_EQ(p.tick(0),"lane change left (lane end): signalling");
    EXPECT_EQ(planning::turn_signal_command(p.c),-1);
    for(double t=.1;t<3.05;t+=.1) p.tick(t);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::WaitGap);
    p.tick(3.05);
    EXPECT_EQ(p.c.decision,"lane change left (lane end): gap free, would start");
    // A car in the through lane beside the truck: it waits for the gap and keeps signalling.
    p.c.w.objects={{7,p.c.w.x-4.5*std::cos(p.c.w.yaw-std::numbers::pi/2),p.c.w.y-4.5*std::sin(p.c.w.yaw-std::numbers::pi/2),p.c.w.yaw,18,4.5,1.8}};
    EXPECT_EQ(p.tick(3.1),"lane change left (lane end): waiting: vehicle beside");
    EXPECT_EQ(planning::turn_signal_command(p.c),-1);
    // Blocked until past the end (main s 560): nothing more to change for; the followed lane has
    // joined the through lane.
    p.at(560);p.tick(3.2);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Abort);
    p.tick(3.3);
    EXPECT_EQ(p.c.decision,"keep lane");EXPECT_EQ(planning::turn_signal_command(p.c),0);
}

/// @brief 가속 차로 끝에 도달하기 전에 합류 신호 시작
TEST(BehaviorTree,AccelerationLaneSignalsBeforeTheLaneIsThere) {
    OnRamp p;p.c.w.left.reset();
    // 253 m before the end, no lane beside: beyond the early signal distance (10 s at 18 m/s, 180 m).
    p.at(302);
    EXPECT_EQ(p.tick(0),"keep lane");
    EXPECT_EQ(planning::lane_end_side(p.c.w,400,180),0);
    // 140 m before it: the signal goes on before the lane is there.
    p.at(415);
    EXPECT_EQ(p.tick(.1),"lane change left (lane end): no lane on that side yet: signalling");
    EXPECT_EQ(planning::turn_signal_command(p.c),-1);
    // The lane beside appears 3 s later: the gap decides at once.
    p.c.w.left=LanePath(on_ramp::left,on_ramp::width);
    for(double t=.2;t<3.25;t+=.1) p.tick(t);
    EXPECT_EQ(p.c.decision,"lane change left (lane end): gap free, would start");
    // A lane beside that is not one lane over the truck (another road 115 m away, as at 13:53:30 of
    // that drive) is no reason to ask for the change 253 m out.
    OnRamp q;q.at(302);
    std::vector<std::array<double,2>> far;
    for(const auto& [x,y]:on_ramp::main) far.push_back({x-115,y});
    q.c.w.left=LanePath(far,on_ramp::width);
    EXPECT_EQ(planning::lane_end_side(q.c.w,400,180),0);
    EXPECT_EQ(q.tick(0),"keep lane");
}

namespace {
// The right lane before the roundabout-like junction (turn_lane_end_geometry.hpp) as the followed lane,
// its lane_end (merge left) inside the junction, the left lane beside; the truck at right s, 13 m/s.
struct TurnLaneEnd {
    planning::Context c;
    BT::BehaviorTreeFactory factory;
    BT::Tree tree;
    LanePath right{turn_lane_end::right,turn_lane_end::width};
    TurnLaneEnd() {
        planning::register_nodes(factory,c);
        tree=factory.createTreeFromFile(ETS2_BEHAVIOR_TREE);
        right.lane_ends={{turn_lane_end::lane_end_s,-1}};
        c.commands_signal=true;
        c.w.acc=c.w.lcc=true;c.w.speed=13;c.w.set_speed=14;c.w.gap_front_m=6;c.w.gap_rear_m=15;
        c.w.lane=right;c.w.left=LanePath(turn_lane_end::left,turn_lane_end::width);
    }
    void at(double s) {
        const auto l=right.local(s);
        c.w.x=l.x;c.w.y=l.y;c.w.yaw=l.heading;c.w.path_s=s;
    }
    void junction(double turn_deg) {
        planning::Junction j;j.s=turn_lane_end::junction_s;j.s_end=turn_lane_end::junction_s_end;j.turn_deg=turn_deg;
        c.w.junctions={j};
    }
    std::string tick(double t) {c.w.t=t;c.begin();tree.tickOnce();c.end();return c.decision;}
};
} // namespace

// At right s 20 the left lane is one width over (4.49 m at s 0) and the lane end 81 m ahead: the
// geometry alone asks for the change. The end lies inside the junction where the right lane turns
// right (-90 deg): a turning lane joining the circulating one, no acceleration lane, so the truck keeps
// its lane, from far out (early signal distance 180 m) and inside the junction before the end.
/// @brief 회전 중 차로 종점이 보여도 현재 차로 유지
TEST(BehaviorTree,LaneEndInsideATurningJunctionKeepsTheLane) {
    TurnLaneEnd p;p.at(20);
    EXPECT_EQ(planning::lane_end_side(p.c.w,400),-1);
    p.junction(turn_lane_end::turn_deg);
    EXPECT_EQ(planning::lane_end_side(p.c.w,400),0);
    EXPECT_EQ(planning::lane_end_side(p.c.w,400,180),0);
    EXPECT_EQ(p.tick(0),"keep lane");
    EXPECT_EQ(planning::turn_signal_command(p.c),0);
    p.at(90);
    EXPECT_EQ(planning::lane_end_side(p.c.w,400,180),0);
}

// The same end in a junction the lane goes straight through (a motorway merge's prefab: the sim's
// drive2-exit and drive4-road1 strips have their lane_end inside a 0 deg junction) still asks for the
// change; so does an end (s 100.9) past a turning junction ahead of the truck (s 30 to 70, -90 deg),
// as on a slip road that turns off a street onto an acceleration lane.
/// @brief 직진 교차로에서는 차로 끝에 맞춰 합류
TEST(BehaviorTree,LaneEndInAStraightJunctionStillMerges) {
    TurnLaneEnd p;p.at(20);
    p.junction(0);
    EXPECT_EQ(planning::lane_end_side(p.c.w,400),-1);
    planning::Junction turn_before;turn_before.s=30;turn_before.s_end=70;turn_before.turn_deg=-90;
    p.c.w.junctions={turn_before};
    EXPECT_EQ(planning::lane_end_side(p.c.w,400),-1);
}

// The 2026-12-10 drive at 02:43:27: lane 9's end (815.35, merging right) beyond the left turn (junction
// 531.81 to 598.46, 90 deg), the truck at s 543 inside it with a lane file one width to its right (a flow
// going straight through the junction). The change waits until the truck is past the junction.
/// @brief 회전을 마친 후에 차로 종료에 따른 변경 시작
TEST(BehaviorTree,LaneEndChangeWaitsUntilOutOfATurningJunction) {
    planning::World w;
    w.lane=rank_lane(0);w.right=rank_lane(1);w.lane->lane_ends={{815.35,1}};
    w.x=243;w.y=0;w.path_s=543;w.gap_front_m=6;
    EXPECT_EQ(planning::lane_end_side(w,400),1);
    planning::Junction turn;turn.s=531.81;turn.s_end=598.46;turn.turn_deg=90;
    w.junctions={turn};
    EXPECT_EQ(planning::lane_end_side(w,400),0);
    EXPECT_EQ(planning::lane_end_side(w,400,180),0);
    w.x=302;w.path_s=602;
    EXPECT_EQ(planning::lane_end_side(w,400),1);
}

// The same drive at 02:43:56: on lane 33 (s 80) its end at 342.13 merges left; the lane on the left (34,
// the truck at its s 17) ends at 172.08 merging right, before lane 33's. No change into it.
/// @brief 현재 차로보다 먼저 끝나는 차로로 이동하지 않음
TEST(BehaviorTree,LaneEndChangeNotIntoALaneThatEndsFirst) {
    planning::World w;
    w.lane=rank_lane(1);w.left=rank_lane(0);
    w.lane->lane_ends={{342.13,-1}};
    w.left->start_s=-63;
    w.x=-220;w.y=-4.5;w.path_s=80;
    EXPECT_EQ(planning::lane_end_side(w,400),-1);
    w.left->lane_ends={{172.08,1}};
    EXPECT_EQ(planning::lane_end_side(w,400),0);
}

// A path that loops back to its start (a roundabout's lane, the provider's end_reason loop): at the start
// point the truck is at s 0 and at the loop's end alike. Without a last s the earlier; with one, the part
// near it.
/// @brief 루프 구간이 겹쳐도 현재 진행 위치 보존
TEST(World,LanePathSOnALoopStaysOnItsPart) {
    std::vector<std::array<double,2>> xy;
    for(int k=0;k<=72;++k) {const double a=k*std::numbers::pi/36;xy.push_back({40*std::sin(a),40-40*std::cos(a)});}
    const LanePath loop(xy,4.5);
    const double end=loop.points.back().s;
    EXPECT_NEAR(planning::lane_path_s(loop,0,.5),0,1);
    EXPECT_NEAR(planning::lane_path_s(loop,0,.5,3),0,1);
    EXPECT_NEAR(planning::lane_path_s(loop,0,.5,end-2),end,1);
}

/// @brief 교차하는 복귀 경로 아래에서 차로 변경 시 진행거리 유지
TEST(World,ChangingLanesUnderTheReturnLegKeepsProgress) {
    // 12-13: the right target is still one lane away as we pass under the same path's return leg.
    LanePath ramp({{0,0},{160,0},{160,90},{80,90},{80,-30}},4.5);
    ramp.start_s=600;
    EXPECT_DOUBLE_EQ(ramp.track(78,4.5,0).s,78);
    EXPECT_DOUBLE_EQ(ramp.track(80,4.58,0).s,80);
    EXPECT_DOUBLE_EQ(planning::lane_path_s(ramp,80,4.58,678,20,0),680);
    // Later we really are on the overpass, at the same XY. A fresh acquisition uses direction.
    EXPECT_DOUBLE_EQ(planning::lane_path_s(ramp,80,4.58,NAN,20,-std::numbers::pi/2),600+330+90-4.58);
}

namespace {
// A truck standing 8 m behind a standing car (the ACC lead, id 7) on straight lanes 3.5 m apart, the truck at x 0
// (provider s 300), its front bumper 6 m ahead: the car's rear at x 14, its front at x 18.5 (s 318.5).
struct StandingLeadPlanner {
    planning::Context c;
    BT::BehaviorTreeFactory factory;
    BT::Tree tree;
    StandingLeadPlanner(bool left,bool right,const char* road_class,int urban) {
        planning::register_nodes(factory,c);
        tree=factory.createTreeFromFile(ETS2_BEHAVIOR_TREE);
        c.w.acc=c.w.lcc=true;c.w.speed=0;c.w.set_speed=14;
        c.w.lane=straight(0);c.w.lane->road_start={0,road_class,urban};
        if(left) c.w.left=straight(3.5);
        if(right) c.w.right=straight(-3.5);
        c.w.path_s=300;c.w.gap_front_m=6;
        c.w.lead=true;c.w.lead_gap=8;c.w.lead_speed=0;c.w.lead_id=7;
        c.w.objects.push_back({7,16.25,0,0,0,4.5,1.8});
    }
    std::string run(double from,double to) {
        for(double t=from;t<to;t+=.1) {c.w.t=t;c.begin();tree.tickOnce();c.end();}
        return c.decision;
    }
};
} // namespace

// The user's rule (2026-12-10): behind a car standing in the lane for more than 8 s, a lane change to the lane beside
// is asked for (confirm: proposed), not before.
/// @brief 앞차가 8초간 정지하면 우회 차로 제안
TEST(BehaviorTree,StandingLeadProposesALaneChangeAfterEightSeconds) {
    StandingLeadPlanner p(true,false,"local_road",1);
    EXPECT_EQ(p.run(0,7.9),"keep lane");
    EXPECT_EQ(p.run(7.9,8.2),"overtake possible: signal left to confirm");
}

// Not behind a queue: the car's front 2.5 m before a traffic light's stop line, or the last of three cars 7 m apart
// whose first stands at a junction's entry; neither the standing lead's change nor the overtake.
/// @brief 정지선 대기 행렬의 앞차를 추월하지 않음
TEST(BehaviorTree,StandingLeadInAQueueAtAStopIsNoReasonToChange) {
    StandingLeadPlanner light(true,false,"local_road",1);
    planning::TrafficLight l;l.s=321;
    light.c.w.lights.push_back(l);
    EXPECT_EQ(light.run(0,12).rfind("keep lane;",0),0u);
    StandingLeadPlanner junction(true,false,"local_road",1);
    junction.c.w.objects.push_back({8,27.75,0,0,0,4.5,1.8});   // rear at 25.5: 7 m after the lead's front
    junction.c.w.objects.push_back({9,39.25,0,0,0,4.5,1.8});   // front at 41.5 (s 341.5)
    planning::Junction j;j.s=342;j.s_end=360;j.turn_deg=90;
    junction.c.w.junctions.push_back(j);
    EXPECT_EQ(junction.run(0,12),"keep lane");
    // The same queue's first car 30 m short of the junction: no queue at it.
    junction.c.w.junctions.front().s=372;junction.c.w.junctions.front().s_end=390;
    EXPECT_EQ(junction.run(12,24),"overtake possible: signal left to confirm");
}

// Only a lane on the right: in a town the change past the car goes right; on a motorway or outside towns it does
// not (no passing on the right), and the free right lane is keep right's return instead.
/// @brief 정차 차량의 우측 통과는 시내 조건에서만 허용
TEST(BehaviorTree,StandingLeadPassesOnTheRightOnlyInTown) {
    StandingLeadPlanner town(false,true,"local_road",1);
    EXPECT_EQ(town.run(0,9),"overtake possible: signal right to confirm");
    StandingLeadPlanner motorway(false,true,"motorway",1);
    EXPECT_EQ(motorway.run(0,9),"keep right possible: signal right to confirm");
    StandingLeadPlanner rural(false,true,"local_road",0);
    EXPECT_EQ(rural.run(0,9),"keep right possible: signal right to confirm");
}

// Standing with no lead that StandingLead holds (the 2026-12-11 drive: standing past a toll booth, the nearest vehicle
// 119 m ahead and moving), keep right does not start; driving on, it does.
/// @brief 정차 중 우측 복귀 보류
TEST(BehaviorTree,KeepRightNotWhileStanding) {
    StandingLeadPlanner p(false,true,"motorway",1);
    p.c.w.lead=false;p.c.w.objects.clear();
    EXPECT_EQ(p.run(0,9),"keep lane");
    EXPECT_EQ(p.c.keep_right.failed,"standing");
    p.c.w.speed=14;
    EXPECT_EQ(p.run(9,15.5),"keep right possible: signal right to confirm");
}

// Keep right applies on motorways (in towns too) and outside towns, not on town roads (user decision 2026-12-10).
/// @brief 도로 등급과 시가지 여부에 따른 우측 복귀 규칙 적용
TEST(World,KeepRightRoadByClassAndUrban) {
    planning::World w;
    w.lane=straight(0);w.path_s=300;
    EXPECT_TRUE(planning::keep_right_road(w));                     // unknown: as before
    w.lane->road_start={0,"local_road",1};
    EXPECT_FALSE(planning::keep_right_road(w));
    w.lane->roads={{350,"local_road",0}};
    EXPECT_FALSE(planning::keep_right_road(w));
    w.path_s=351;
    EXPECT_TRUE(planning::keep_right_road(w));
    w.lane->roads={{350,"motorway",1}};
    EXPECT_TRUE(planning::keep_right_road(w));
}

// The 02:36 drive's roundabout at 03:13:29 (lane file 0004, path 5: junction spans in s, turn 25 deg each, roads of
// 8-25 m between them): with the truck at s 7, the turning stretch runs on over gaps shorter than the change (here
// 30 m) to the loop's last prefab; over gaps of at most 10 m it ends at its own prefab.
/// @brief 차로 변경 거리가 부족한 연속 회전을 하나로 취급
TEST(World,TurningJunctionsCloserThanAChangeAreOne) {
    planning::World w;
    w.lane=straight(0);w.gap_front_m=6;w.path_s=7;
    const double spans[][2]={{0,15.09},{31.94,46.41},{62.69,77.12},{87.61,102.7},{120.88,135.97},{135.97,151.06},
                             {160.57,175.66},{188.62,203.71},{214.43,228.86},{228.86,243.95}};
    for(const auto& s:spans) {planning::Junction j;j.s=s[0];j.s_end=s[1];j.turn_deg=25;w.junctions.push_back(j);}
    EXPECT_NEAR(planning::turning_junction_end(w,30),243.95,1e-9);
    EXPECT_NEAR(planning::turning_junction_end(w,10),15.09,1e-9);
    // The route's deadline 25 m ahead (the next prefab's event) and the roundabout's exit (55b1418e at s 160.57) lie
    // inside the stretch: no room after it, the change goes now.
    EXPECT_FALSE(planning::route_change_waits_for_junction(w,25,30));
    EXPECT_FALSE(planning::route_change_waits_for_junction(w,153.57,30));
    // An exit 300 m on: the change waits for the stretch's end.
    EXPECT_TRUE(planning::route_change_waits_for_junction(w,300,30));
    w.path_s=250;
    EXPECT_TRUE(std::isnan(planning::turning_junction_end(w,30)));
}

// Sim kassel l1 seed 3 (t 164.5): drive_speed started a change into a lane the truck headed -1.433 rad against
// (LCC's heading error right after), more than the 1 rad a merge plans from.
/// @brief 진행 방향이 다른 차로로 변경 시작 금지
TEST(LaneChange,NoStartIntoALanePointingAway) {
    LaneChangeRequest r;
    const auto now=LaneChangeRequest::Clock::now();
    const auto gap=[] {return LaneGap{};};
    LaneChangeRequest::Target pointing{true,4.5,4.5,LaneAlong::Beside,INFINITY,-1.433,lane_change_max_heading};
    auto e=r.update(1,now,true,true,false,[&](int) {return pointing;},gap);
    EXPECT_FALSE(e.start);
    EXPECT_EQ(r.waiting,"that lane points away from the truck's way");
    pointing.heading_error=.02;
    e=r.update(1,now,true,true,false,[&](int) {return pointing;},gap);
    EXPECT_TRUE(e.start);
}

// Sim kassel l0 seed 1 with a car standing on the motorway (t 49): the left lane missed the route's exit 600 m on
// (a route_lane_mismatch the followed lane had not), and route_allows over 1500 m kept the truck behind the car to the
// end. Passing it takes two changes of at least 20 m each and the lead's 8 m: a miss 580 m on lies past the change back,
// one 20 m on does not.
/// @brief 나중에 분기하는 차로로 정차 차량을 우회할 수 있는 거리 판정
TEST(BehaviorTree,StandingLeadPassesThroughALaneThatLeavesTheRouteLater) {
    StandingLeadPlanner far(true,false,"motorway",0);
    far.c.w.left->route_needs.push_back({880,{1},0});
    EXPECT_EQ(far.run(0,9),"overtake possible: signal left to confirm");
    StandingLeadPlanner near(true,false,"motorway",0);
    near.c.w.left->route_needs.push_back({320,{1},0});
    EXPECT_EQ(near.run(0,9),"keep lane");
    EXPECT_EQ(near.c.standing.failed,"left: route; right: keep right road");
}

namespace {
// Three straight lanes along x 3.5 m apart: left (y 3.5, path 11), followed (y 0, path 10), right (y -3.5, path 12).
planning::LaneFiles three_lanes() {
    planning::LaneFiles files;
    const double y[3]={3.5,0,-3.5};const long long id[3]={11,10,12};
    for(int i=0;i<3;++i) {
        files[size_t(i)].lane.emplace(std::vector<std::array<double,2>>{{0,y[i]},{200,y[i]}},3.5);
        files[size_t(i)].lane->path_id=id[i];
    }
    return files;
}
}

/// @brief 계획기가 실제 제어 중인 차로를 기준으로 주변 차로 갱신
TEST(LaneFiles,TheWorldFollowsDriveSpeedsLaneInUse) {
    const auto files=three_lanes();
    // The truck at y 3.3: 0.2 m right of the left lane's centre, as drive_speed reports it (offset -0.2).
    EXPECT_EQ(planning::lane_in_use_file(files,planning::LaneInUse{11,-1,-.2},50,3.3),-1);   // its path id
    EXPECT_EQ(planning::lane_in_use_file(files,planning::LaneInUse{10,0,0},50,3.3),0);       // its path id, a spliced turn's offset
    EXPECT_EQ(planning::lane_in_use_file(files,planning::LaneInUse{99,-1,-.2},50,3.3),-1);   // another numbering: the offset
    EXPECT_EQ(planning::lane_in_use_file(files,planning::LaneInUse{99,0,-.2},50,3.3),-1);    // the named file 3.5 m off: the offset
    EXPECT_EQ(planning::lane_in_use_file(files,planning::LaneInUse{99,1,8},50,1.0),1);      // no lane at the offset (8 m): the named file
    EXPECT_EQ(planning::lane_in_use_file(files,std::nullopt,50,3.3),0);                       // no session: the followed file
    // The left file followed: the followed file is the lane on its right, none on its left.
    planning::World w;
    planning::load_world_lanes(w,files,-1,planning::JunctionStopSettings{});
    ASSERT_TRUE(w.lane && w.right);
    EXPECT_EQ(w.lane->path_id,11);EXPECT_EQ(w.right->path_id,10);EXPECT_FALSE(w.left);
    planning::load_world_lanes(w,files,1,planning::JunctionStopSettings{});
    ASSERT_TRUE(w.lane && w.left);
    EXPECT_EQ(w.lane->path_id,12);EXPECT_EQ(w.left->path_id,10);EXPECT_FALSE(w.right);
}
