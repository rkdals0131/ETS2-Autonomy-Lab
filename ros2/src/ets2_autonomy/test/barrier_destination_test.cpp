// Barriers and the route's end in the planner without ROS: the toll_gate event and its join with the
// game's barrier entries (planning/world.hpp), the barrier stop (planning/barrier_stop.hpp), the
// route file and the destination stop (planning/destination_stop.hpp), the nearest of the three
// stops (behavior.hpp's stop_output) and the behavior tree with them (config/behavior.xml).
#include "planning/behavior.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <vector>

using planning::Barrier;
using planning::BarrierStopDecision;
using planning::DestinationStopDecision;
using planning::LaneChangeFsm;
namespace bs=planning::barrier_state;

namespace {
// A straight lane along x from 0 to 1200 m at y: its local arc length is x.
LanePath lane_at(double y,long long path_id=1,double start_s=0) {
    std::vector<std::array<double,2>> xy;
    for(double x=0;x<=1200;x+=5) xy.push_back({x,y});
    LanePath lane(xy,3.5);lane.path_id=path_id;lane.start_s=start_s;
    return lane;
}
constexpr uint64_t toll=0x04df141890370001ULL;
Barrier barrier(double s,double s_locator,uint32_t state,bool known=true,uint32_t number=10,const char* type="BarrierAutomatic") {
    Barrier b;b.s=s;b.s_locator=s_locator;b.prefab_uid=toll;b.number=number;b.semaphore_type=type;b.known=known;b.state=state;
    return b;
}
// The truck at x 0 (path_s 0), its front bumper at 6 m; a barrier at s_locator 106, s 103: the
// stop line at 105, 99 m ahead of the bumper.
planning::World world(uint32_t state,bool known=true) {
    planning::World w;
    w.lane=lane_at(0);w.path_s=0;w.gap_front_m=6;w.speed=15;w.semaphores_age_s=.05;
    w.barriers={barrier(103,106,state,known)};
    return w;
}
BarrierStopDecision decide(const planning::World& w,const BarrierStopDecision& previous={}) {
    return planning::barrier_stop(w,planning::BarrierStopSettings{},previous);
}
planning::SemaphoreEntry entry(uint64_t uid,uint32_t number,uint8_t kind,uint32_t state,double x,double y) {
    planning::SemaphoreEntry e;e.prefab_uid=uid;e.number=number;e.kind=kind;e.state=state;e.x=x;e.y=y;
    return e;
}
} // namespace

TEST(BarrierEvent,ParsesTheTollGateEvent) {
    const auto events=nlohmann::json::parse(R"([
        {"type":"toll_gate","s":149.11,"prefab":"4df141890370001","semaphore":10,"semaphore_type":"BarrierAutomatic","descriptor_type":"UseProfile","profile":"ab_toll","s_locator":151.84},
        {"type":"toll_gate","s":149.44,"prefab":"4df141890370001","semaphore":1,"semaphore_type":"BarrierManualTimed"},
        {"type":"traffic_light","s":10,"prefab":"57be2c3c76b0001","semaphore":0,"semaphore_type":"TrafficLightMinor"},
        {"type":"toll_gate","s":50,"prefab":"not hex","semaphore":1}])");
    std::vector<Barrier> barriers;
    for(const auto& e:events) if(auto b=planning::barrier_event(e)) barriers.push_back(*b);
    ASSERT_EQ(barriers.size(),2u);
    EXPECT_DOUBLE_EQ(barriers[0].s,149.11);EXPECT_DOUBLE_EQ(barriers[0].s_locator,151.84);
    EXPECT_EQ(barriers[0].prefab_uid,toll);EXPECT_EQ(barriers[0].number,10u);EXPECT_EQ(barriers[0].semaphore_type,"BarrierAutomatic");
    EXPECT_TRUE(std::isnan(barriers[1].s_locator));EXPECT_EQ(barriers[1].semaphore_type,"BarrierManualTimed");
    EXPECT_FALSE(barriers[0].known);EXPECT_EQ(barriers[0].state,bs::unknown);
    // Toll gate events are not traffic lights.
    EXPECT_FALSE(planning::traffic_light_event(events[0]));
}

TEST(BarrierEvent,JoinsByKeyThenByPositionForEntriesWithoutAPrefab) {
    const std::optional<LanePath> lane=lane_at(0);
    std::vector<Barrier> barriers={barrier(103,106,0,false),barrier(300,NAN,0,false,4)};
    // By key: a barrier entry with the key; a light entry with the same key does not count.
    std::vector<planning::SemaphoreEntry> entries={entry(toll,10,1,8,106,0),entry(toll,10,2,bs::closed,106,3)};
    planning::join_barriers(barriers,entries,lane,6);
    EXPECT_TRUE(barriers[0].known);EXPECT_EQ(barriers[0].state,bs::closed);
    EXPECT_FALSE(barriers[1].known);EXPECT_EQ(barriers[1].state,bs::unknown);
    // By position (s 300 without s_locator: the point (300, 0)): the nearest uid-0 barrier entry
    // within 6 m. A keyed barrier of another prefab nearer is not taken, nor a uid-0 light.
    entries={entry(0,0,2,bs::opening,300,5),entry(0,7,2,bs::open,302,3),entry(0x1234,4,2,bs::closed,300,1),entry(0,1,1,8,300,0)};
    planning::join_barriers(barriers,entries,lane,6);
    EXPECT_FALSE(barriers[0].known);
    EXPECT_TRUE(barriers[1].known);EXPECT_EQ(barriers[1].state,bs::open);    // 3.6 m, nearer than 5 m
    // Beyond 6 m, or without a position: unknown.
    entries={entry(0,0,2,bs::open,300,6.5),entry(0,0,2,bs::open,NAN,NAN)};
    planning::join_barriers(barriers,entries,lane,6);
    EXPECT_FALSE(barriers[1].known);
    // The position match uses s_locator when present: (106, 0).
    entries={entry(0,3,2,bs::closing,106,2)};
    planning::join_barriers(barriers,entries,lane,6);
    EXPECT_TRUE(barriers[0].known);EXPECT_EQ(barriers[0].state,bs::closing);
}

TEST(BarrierStop,StopsUnlessOpen) {
    auto d=decide(world(bs::closed));
    EXPECT_TRUE(d.stop);EXPECT_TRUE(d.barrier);EXPECT_EQ(d.reason,"barrier closed");
    EXPECT_DOUBLE_EQ(d.s,105);EXPECT_DOUBLE_EQ(d.distance_m,99);EXPECT_EQ(d.prefab_uid,toll);EXPECT_EQ(d.number,10u);
    EXPECT_EQ(decide(world(bs::closing)).reason,"barrier closing");
    EXPECT_EQ(decide(world(bs::opening)).reason,"barrier opening");
    EXPECT_EQ(decide(world(bs::unknown)).reason,"barrier state unknown");
    d=decide(world(bs::open,false));                                      // no entry
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"barrier state unknown");
    auto w=world(bs::open);w.semaphores_age_s=.6;                         // a stale topic
    EXPECT_TRUE(decide(w).stop);
    d=decide(world(bs::open));
    EXPECT_FALSE(d.stop);EXPECT_TRUE(d.barrier);EXPECT_EQ(d.reason,"barrier open");
    // A manual booth says so.
    w=world(bs::closed);w.barriers[0].semaphore_type="BarrierManualTimed";
    EXPECT_EQ(decide(w).reason,"barrier closed (manual booth)");
    // No "too close" exception: 30 m/s with the line 5 m ahead still stops.
    w=world(bs::closed);w.speed=30;w.path_s=94;
    EXPECT_TRUE(decide(w).stop);
    // Without s_locator the stop line is s less 1 m.
    w=world(bs::closed);w.barriers[0].s_locator=NAN;
    EXPECT_DOUBLE_EQ(decide(w).s,102);
}

TEST(BarrierStop,RangePassedAndTheNearestFirst) {
    auto w=world(bs::closed);
    EXPECT_FALSE(decide(planning::World{}).barrier);
    w.barriers[0].s_locator=6+151+1;EXPECT_FALSE(decide(w).barrier);    // line 151 m ahead
    w.barriers[0].s_locator=6+149+1;EXPECT_TRUE(decide(w).stop);
    w.barriers[0].s_locator=6-1.5+1;EXPECT_TRUE(decide(w).stop);         // 1.5 m behind the bumper
    w.barriers[0].s_locator=6-2.5+1;EXPECT_FALSE(decide(w).barrier);     // passed
    w.barriers={barrier(300,300,bs::open),barrier(150,151,bs::closed,true,1)};
    const auto d=decide(w);
    EXPECT_TRUE(d.stop);EXPECT_DOUBLE_EQ(d.s,150);EXPECT_EQ(d.number,1u);
}

TEST(BarrierStop,ReleasedWhenOpenAndTheGoHoldsUnderAClosingArm) {
    auto w=world(bs::closed);w.speed=0;w.path_s=97;                       // standing 2 m before the line
    auto d=decide(w);ASSERT_TRUE(d.stop);
    w.barriers[0].state=bs::open;d=decide(w,d);
    EXPECT_FALSE(d.stop);EXPECT_TRUE(d.go_held);                          // released at once, within 15 m: held
    // Under the arm, it starts to close: the go holds until the line is passed.
    w.speed=3;w.path_s=100;w.barriers[0].state=bs::closing;d=decide(w,d);
    EXPECT_FALSE(d.stop);EXPECT_TRUE(d.go_held);EXPECT_EQ(d.reason,"barrier open, passing");
    w.barriers[0].state=bs::closed;w.path_s=100.5;d=decide(w,d);          // line 1.5 m behind the bumper
    EXPECT_FALSE(d.stop);
    w.path_s=102;d=decide(w,d);                                           // passed
    EXPECT_FALSE(d.barrier);EXPECT_FALSE(d.go_held);
    // A go decided far away is not held: a barrier that opened for a vehicle ahead closes again.
    w=world(bs::open);d=decide(w);
    EXPECT_FALSE(d.stop);EXPECT_FALSE(d.go_held);
    w.barriers[0].state=bs::closing;d=decide(w,d);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"barrier closing");
    // A held go belongs to its barrier.
    w=world(bs::open);w.path_s=90;d=decide(w);ASSERT_TRUE(d.go_held);
    w.barriers[0].number=11;w.barriers[0].state=bs::closed;
    EXPECT_TRUE(decide(w,d).stop);
}

TEST(BarrierStop,TheSameStopOnTheLaneFilesBeside) {
    auto w=world(bs::closed);w.lane->path_id=10;
    const auto d=decide(w);ASSERT_TRUE(d.stop);
    // Left (path 11, s from 40): the booth beside, another number, its line 0.4 m further on; a
    // barrier of another prefab 1 m away. Right (path 12): the same prefab 40 m on (no match).
    w.left=lane_at(3.5,11,40);w.left_barriers={barrier(40+103,40+106.4,0,false,1),barrier(40+103,40+105,0,false,2)};
    w.left_barriers[1].prefab_uid=0x1234;
    w.right=lane_at(-3.5,12,0);w.right_barriers={barrier(143,146,0,false,6)};
    const auto lines=planning::barrier_side_stop_lines(w,d,planning::BarrierStopSettings{});
    ASSERT_EQ(lines.size(),1u);
    EXPECT_EQ(lines[0].path_id,11u);EXPECT_NEAR(lines[0].s,145.4,1e-9);EXPECT_EQ(lines[0].side,-1);EXPECT_EQ(lines[0].number,1u);
    EXPECT_TRUE(planning::barrier_side_stop_lines(w,decide(world(bs::open)),planning::BarrierStopSettings{}).empty());
}

namespace {
// A route whose polyline runs along the lane from x -500 to the goal (500, 3).
planning::RouteGoal route(double gx=500,double gy=3) {
    planning::RouteGoal r;r.goal={gx,gy};r.polyline={{-500,0},{0,0},{gx,gy}};
    return r;
}
planning::World destination_world() {
    planning::World w;
    w.lane=lane_at(0);w.path_s=0;w.gap_front_m=6;w.speed=15;w.x=0;w.y=0;
    w.route_goal=route();w.lane_end_reason="distance_limit";
    return w;
}
DestinationStopDecision arrive(const planning::World& w,const DestinationStopDecision& previous={}) {
    return planning::destination_stop(w,planning::DestinationStopSettings{},previous);
}
} // namespace

TEST(RouteFile,TheGoalOrTheLastPoint) {
    auto r=planning::route_goal_from_json(nlohmann::json::parse(R"({"source":"game","goal":[10,20],"polyline":[[0,0,1],[5,5,1],[9,19,1]]})"));
    ASSERT_TRUE(r);EXPECT_DOUBLE_EQ(r->goal[0],10);EXPECT_DOUBLE_EQ(r->goal[1],20);EXPECT_EQ(r->polyline.size(),3u);
    r=planning::route_goal_from_json(nlohmann::json::parse(R"({"polyline":[[0,0,1],[9,19,1]]})"));
    ASSERT_TRUE(r);EXPECT_DOUBLE_EQ(r->goal[0],9);EXPECT_DOUBLE_EQ(r->goal[1],19);
    EXPECT_FALSE(planning::route_goal_from_json(nlohmann::json::parse(R"({"source":"game","unavailable":"no route","detail":""})")));
    EXPECT_FALSE(planning::route_goal_from_json(nlohmann::json::parse(R"({"goal":[1,2],"polyline":[[0,0,0]]})")));
    EXPECT_FALSE(planning::route_goal_from_json(nlohmann::json::parse(R"({"goal":[1,2]})")));
    EXPECT_FALSE(planning::route_goal_from_json(nlohmann::json::parse(R"([1,2])")));
}

TEST(DestinationStop,TheLanePointNearestToTheGoal) {
    auto w=destination_world();
    auto d=arrive(w);
    ASSERT_TRUE(d.stop);EXPECT_DOUBLE_EQ(d.s,500);EXPECT_DOUBLE_EQ(d.distance_m,494);EXPECT_NEAR(d.goal_m,3,1e-9);
    EXPECT_NEAR(d.remaining_m,std::hypot(500.0,3.0),1e-9);EXPECT_FALSE(d.arrived);EXPECT_EQ(d.path_id,1);
    // A goal more than 150 m from the lane: none.
    w.route_goal=route(500,160);EXPECT_FALSE(arrive(w).stop);
    w.route_goal=route(500,140);EXPECT_TRUE(arrive(w).stop);
    // No route, no lane: none.
    w.route_goal.reset();EXPECT_FALSE(arrive(w).stop);
    w=destination_world();w.lane.reset();EXPECT_FALSE(arrive(w).stop);
}

TEST(DestinationStop,AMinimumAtTheFarEndOfAContinuingPathDoesNotCount) {
    // The goal 50 m past the lane's end (1200): the nearest point is the end itself.
    auto w=destination_world();w.route_goal=route(1250,0);
    w.x=900;w.path_s=900;                                               // within 2000 m of the end
    auto d=arrive(w);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"destination beyond the lane's end");
    // A path that does not continue: the end is the stop.
    w.lane_end_reason="road_end";
    d=arrive(w);ASSERT_TRUE(d.stop);EXPECT_DOUBLE_EQ(d.s,1200);
    // 10 m before the end is still a real minimum (the goal beside the lane at 1190).
    w.lane_end_reason="distance_limit";w.route_goal=route(1189,5);
    d=arrive(w);ASSERT_TRUE(d.stop);EXPECT_DOUBLE_EQ(d.s,1189);
    w.route_goal=route(1191,5);EXPECT_FALSE(arrive(w).stop);
}

TEST(DestinationStop,OnlyNearTheRoutesEnd) {
    // A route that passes its own end point early: (500, 3) first, then a 3 km loop back to it.
    auto w=destination_world();
    w.route_goal->polyline={{0,0},{500,3},{1000,0},{1000,1500},{0,1500},{0,500},{500,3}};
    auto d=arrive(w);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"destination far");EXPECT_GT(d.remaining_m,2000);
    // On the way back, about 460 m from the end: the stop is decided.
    w.x=200;w.y=350;w.path_s=0;
    EXPECT_TRUE(arrive(w).stop);
}

TEST(DestinationStop,KeptOnThePathThenArrived) {
    auto w=destination_world();
    auto d=arrive(w);ASSERT_TRUE(d.stop);
    // The truck goes on; the remaining guard no longer matters once decided.
    w.route_goal->polyline={{-5000,0},{500,3}};w.x=w.path_s=300;
    d=arrive(w,d);ASSERT_TRUE(d.stop);EXPECT_DOUBLE_EQ(d.s,500);EXPECT_DOUBLE_EQ(d.distance_m,194);
    // Standing with the front bumper 2 m before the line: arrived, the stop stays.
    w.x=w.path_s=492;w.speed=.05;
    d=arrive(w,d);
    EXPECT_TRUE(d.stop);EXPECT_TRUE(d.arrived);EXPECT_EQ(d.reason,"arrived at the destination: take over");
    w.speed=.5;EXPECT_FALSE(arrive(w,d).arrived);
    // Another path (its own arc length origin): decided anew, not kept.
    w.lane->path_id=2;w.lane->start_s=1000;w.path_s=1492;
    const auto again=arrive(w,d);
    ASSERT_TRUE(again.stop);EXPECT_EQ(again.path_id,2);EXPECT_DOUBLE_EQ(again.s,1500);
    // The lane files beside: each one's point nearest to the goal.
    w=destination_world();d=arrive(w);
    w.left=lane_at(3.5,7,100);
    const auto lines=planning::destination_side_stop_lines(w,d);
    ASSERT_EQ(lines.size(),1u);EXPECT_EQ(lines[0].path_id,7u);EXPECT_DOUBLE_EQ(lines[0].s,600);EXPECT_EQ(lines[0].number,0u);
}

namespace {
// The planner's tree (config/behavior.xml) over a context: ACC and LCC on, a lane with one to the
// right, a route event that wants the right lane, a closed barrier 99 m ahead of the bumper.
struct Planner {
    planning::Context c;
    BT::BehaviorTreeFactory factory;
    BT::Tree tree;
    Planner() {
        planning::register_nodes(factory,c);
        tree=factory.createTreeFromFile(ETS2_BEHAVIOR_TREE);
        c.w=world(bs::closed);
        c.w.acc=c.w.lcc=true;c.w.set_speed=25;c.w.right=lane_at(-3.5,2);
        c.w.route={{500,{1},0}};
    }
    std::string tick(double t) {c.w.t=t;c.begin();tree.tickOnce();c.end();return c.decision;}
};
planning::TrafficLight red_light(double s) {
    planning::TrafficLight l;l.s=s;l.prefab_uid=0x057be2c3c76b0001ULL;l.number=3;l.known=true;l.state=planning::signal_state::red;
    l.time_remaining_s=10;l.green_s=16;l.amber_s=3;l.red_s=24;l.red_amber_s=0;l.cycle_s=43;l.offset_s=0;
    return l;
}
} // namespace

TEST(BehaviorTree,BarrierShownOnlyWhenOff) {
    Planner p;
    EXPECT_EQ(p.tick(0),"lane change right (route): signalling; barrier: stop (barrier closed) [shown only]");
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Signal);
    EXPECT_FALSE(planning::stop_output(p.c));
}

TEST(BehaviorTree,BarrierStopHoldsRouteLaneChangesNearIt) {
    Planner p;p.c.barriers=true;
    p.c.w.path_s=40;                                                     // the line 59 m ahead
    EXPECT_EQ(p.tick(0),"route lane change held: stopping at a barrier; barrier: stop (barrier closed)");
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Idle);
    auto out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,2);EXPECT_DOUBLE_EQ(out->s,105);EXPECT_EQ(out->prefab_uid,toll);EXPECT_EQ(out->number,10u);
    // Open: the lane change starts, the stop point is empty.
    p.c.w.barriers[0].state=bs::open;
    EXPECT_EQ(p.tick(.1),"lane change right (route): signalling; barrier: go (barrier open)");
    out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_TRUE(std::isnan(out->s));EXPECT_EQ(out->reason,0);
}

TEST(BehaviorTree,TheNearestOfTheThreeStops) {
    Planner p;p.c.w.route.clear();
    p.c.signals=p.c.barriers=p.c.destination_stops=true;
    p.c.w.lights={red_light(200)};
    p.c.w.route_goal=route(300,2);p.c.w.lane_end_reason="road_end";
    p.tick(0);
    EXPECT_TRUE(p.c.signal_stop.stop);EXPECT_TRUE(p.c.barrier_stop.stop);EXPECT_TRUE(p.c.destination_stop.stop);
    auto out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,2);EXPECT_DOUBLE_EQ(out->s,105);
    // Barriers off: the light (200) before the destination (300); the barrier still shown.
    p.c.barriers=false;p.tick(.1);
    out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,1);EXPECT_DOUBLE_EQ(out->s,200);EXPECT_EQ(out->number,3u);
    EXPECT_NE(p.c.decision.find("barrier: stop (barrier closed) [shown only]"),std::string::npos);
    // Lights off too: the destination, without a key.
    p.c.signals=false;p.tick(.2);
    out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,3);EXPECT_DOUBLE_EQ(out->s,300);EXPECT_EQ(out->prefab_uid,0u);EXPECT_EQ(out->number,0u);
    // The destination nearer than the barrier, both on: the destination.
    p.c.barriers=true;p.c.w.route_goal=route(60,2);p.c.destination_stop={};p.tick(.3);
    out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,3);EXPECT_DOUBLE_EQ(out->s,60);
    // All off: nothing to publish.
    p.c.barriers=p.c.destination_stops=false;p.tick(.4);
    EXPECT_FALSE(planning::stop_output(p.c));
}

TEST(BehaviorTree,ArrivedAtTheDestination) {
    Planner p;p.c.w.route.clear();p.c.w.barriers.clear();p.c.destination_stops=true;
    p.c.w.route_goal=route(300,2);p.c.w.lane_end_reason="road_end";
    p.c.w.x=p.c.w.path_s=292;p.c.w.speed=0;
    EXPECT_EQ(p.tick(0),"keep lane; arrived at the destination: take over");
    const auto out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,3);EXPECT_DOUBLE_EQ(out->s,300);
}
