// The planner without ROS: the lane change state machine's transitions, and the behavior tree
// (config/behavior.xml) ticked over hand-made worlds.
#include "control/turn_signal.hpp"
#include "planning/behavior.hpp"
#include <gtest/gtest.h>
#include <cmath>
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

TEST(LaneChangeFsm,FollowsTheExecutorWhateverWasPlanned) {
    LaneChangeFsm fsm;
    EXPECT_EQ(fsm.update(in(0,false,0,1)),LaneChangeFsm::Execute);
    EXPECT_EQ(fsm.side(),1);
    EXPECT_EQ(fsm.update(in(1,false,0,0)),LaneChangeFsm::Done);
    EXPECT_EQ(fsm.update(in(2,false,0,0)),LaneChangeFsm::Idle);
}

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

TEST(BehaviorTree,ObstacleAheadWithinStoppingDistance) {
    planning::Context c;
    BT::BehaviorTreeFactory factory;
    planning::register_nodes(factory,c);
    auto tree=factory.createTreeFromFile(ETS2_BEHAVIOR_TREE);
    const auto tick=[&](double t) {c.w.t=t;c.begin();tree.tickOnce();c.end();return c.decision;};
    c.w.acc=c.w.lcc=true;c.w.speed=c.w.set_speed=25;
    EXPECT_EQ(tick(0),"keep lane");                                   // no LiDAR (NaN)
    c.w.blocked_m=200;EXPECT_EQ(tick(.1),"keep lane");                // beyond 25 + 78 + 8 m
    c.w.blocked_m=60;EXPECT_EQ(tick(.2),"emergency: obstacle on the lane 60 m ahead");
    c.w.speed=5;EXPECT_EQ(tick(.3),"keep lane");                      // slow: 5 + 3 + 8 m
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
}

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

TEST(BehaviorTree,KeepRightHeldNearAStopAndByOtherLaneChanges) {
    KeepRightPlanner p("auto");
    p.c.signals=true;
    p.c.w.lights={[] {planning::TrafficLight l;l.s=60;l.prefab_uid=1;l.known=true;l.state=2;return l;}()};p.c.w.semaphores_age_s=.05;
    EXPECT_EQ(p.run(0,100),-1);
    EXPECT_EQ(p.c.decision,"keep right lane change held: stopping at a traffic light; traffic light: stop (red)");
    // drive_speed's own lane change under way (another one): no keep right, and the hold restarts.
    p.c.w.lights.clear();p.c.w.change_request=-1;
    EXPECT_EQ(p.run(100,200),-1);
    p.c.w.change_request=0;
    EXPECT_EQ(p.run(200,300),260);
}
