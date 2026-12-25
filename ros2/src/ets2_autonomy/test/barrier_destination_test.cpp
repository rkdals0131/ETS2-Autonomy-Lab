/// 검증 수준: 구성요소 시험
/// @covers ../src/planning/barrier_stop.hpp
/// @covers ../src/planning/destination_stop.hpp
/// @covers ../src/planning/behavior.hpp
// Barriers and the route's end in the planner without ROS: the toll_gate event and its join with the
// game's barrier entries (planning/world.hpp), the barrier stop (planning/barrier_stop.hpp), the
// manual booth's payment (planning/toll_activate.hpp), the route file and the destination stop
// (planning/destination_stop.hpp), the nearest of the three stops (behavior.hpp's stop_output) and
// the behavior tree with them (config/behavior.xml).
#include "planning/behavior.hpp"
#include <gtest/gtest.h>
#include <array>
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

/// @brief 요금소 차단기 이벤트의 위치와 식별 정보 해석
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

/// @brief 시설 ID가 없는 차단기는 위치로 상태 연결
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

/// @brief 열림이 확인된 경우에만 차단기 통과
TEST(BarrierStop,StopsUnlessOpen) {
    auto d=decide(world(bs::closed));
    EXPECT_TRUE(d.stop);EXPECT_TRUE(d.barrier);EXPECT_EQ(d.reason,"barrier closed");
    EXPECT_DOUBLE_EQ(d.s,105);EXPECT_DOUBLE_EQ(d.distance_m,99);EXPECT_EQ(d.prefab_uid,toll);EXPECT_EQ(d.number,10u);
    EXPECT_EQ(decide(world(bs::closing)).reason,"barrier closing");
    EXPECT_EQ(decide(world(bs::opening)).reason,"barrier opening");
    EXPECT_EQ(decide(world(bs::unknown)).reason,"barrier state unknown");
    // No entry in a fresh list that reaches it and no barrier entry near it: not in the game.
    d=decide(world(bs::open,false));
    EXPECT_FALSE(d.stop);EXPECT_TRUE(d.barrier);EXPECT_EQ(d.reason,"barrier not in the game");
    // No entry, but a list that ends short of it (64 entries, the farthest 120 m off), a barrier entry
    // of the game 20 m from it, or a list that had it on this approach: unknown, a stop.
    auto u=world(bs::open,false);u.semaphores_reach_m=120;
    EXPECT_EQ(decide(u).reason,"barrier state unknown");
    u=world(bs::open,false);u.barriers[0].entry_near_m=20;
    EXPECT_EQ(decide(u).reason,"barrier state unknown");
    d=decide(world(bs::closed));EXPECT_TRUE(d.listed);
    d=decide(world(bs::open,false),d);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"barrier state unknown");EXPECT_TRUE(d.listed);
    // Beyond absent_near_m 150 m (the line 151 m ahead, range_m 160): unknown.
    u=world(bs::open,false);u.barriers[0].s=u.barriers[0].s_locator=6+151+1;
    planning::BarrierStopSettings wide;wide.range_m=160;
    EXPECT_TRUE(planning::barrier_stop(u,wide,{}).stop);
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
    // The barrier itself, its type and its fresh state (for the booth's payment).
    w=world(bs::closed);w.barriers[0].semaphore_type="BarrierManualTimed";
    d=decide(w);
    EXPECT_DOUBLE_EQ(d.barrier_s,106);EXPECT_EQ(d.semaphore_type,"BarrierManualTimed");EXPECT_EQ(d.state,bs::closed);
    w.semaphores_age_s=.6;EXPECT_EQ(decide(w).state,bs::unknown);
    EXPECT_EQ(decide(world(bs::closed,false)).state,bs::unknown);
}

/// @brief 통과한 차단기를 제외하고 전방에서 가장 가까운 차단기 선택
TEST(BarrierStop,RangePassedAndTheNearestFirst) {
    auto w=world(bs::closed);
    EXPECT_FALSE(decide(planning::World{}).barrier);
    w.barriers[0].s_locator=6+151+1;EXPECT_FALSE(decide(w).barrier);    // line 151 m ahead
    w.barriers[0].s_locator=6+149+1;EXPECT_TRUE(decide(w).stop);
    // The line 1.5 m behind the bumper, the arm 0.5 m: still a stop for the barrier approached (the previous
    // decision's), none for one first met there (beside the truck).
    const auto approached=decide(world(bs::closed));
    w.barriers[0].s_locator=6-1.5+1;EXPECT_TRUE(decide(w,approached).stop);
    EXPECT_FALSE(decide(w).barrier);
    w.barriers[0].s_locator=6-2.5+1;EXPECT_FALSE(decide(w,approached).barrier);     // passed
    w.barriers={barrier(300,300,bs::open),barrier(150,151,bs::closed,true,1)};
    const auto d=decide(w);
    EXPECT_TRUE(d.stop);EXPECT_DOUBLE_EQ(d.s,150);EXPECT_EQ(d.number,1u);
}

/// @brief 열린 차단기 아래로 진입한 뒤 닫히더라도 통과 유지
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

// The 2026-12-11 drive at toll plaza 5ab6c8061e270001 (01:11:31.0): the truck stood with its front bumper 2.0 m
// past booth 6's stop line, and drive_speed's lane in use switched to the lane of booth 7 beside it, whose closed
// arm was abreast of the cab at the same s (its line 2.0 m behind the bumper). Booth 7 held the truck until the
// driver braked. Its arm is beside the truck, not ahead: no stop. An arm still ahead of the bumper after such a
// switch is one.
/// @brief 옆 부스의 차단기를 정지 대상으로 선택하지 않음
TEST(BarrierStop,AnotherBoothsArmBesideTheTruckIsNoStop) {
    auto w=world(bs::open);w.speed=0;w.path_s=101;                       // the line (105) 2.0 m behind the bumper (107)
    w.barriers[0].number=6;
    auto approach=world(bs::open);approach.barriers[0].number=6;
    const auto booth6=decide(w,decide(approach));
    ASSERT_TRUE(booth6.barrier);EXPECT_FALSE(booth6.stop);EXPECT_EQ(booth6.number,6u);
    w.barriers[0].number=7;w.barriers[0].state=bs::closed;
    const auto booth7=decide(w,booth6);
    EXPECT_FALSE(booth7.barrier);EXPECT_FALSE(booth7.stop);
    w.path_s=97.5;                                                       // the arm 2.5 m ahead of the bumper
    EXPECT_TRUE(decide(w,booth6).stop);
}

// A held go lasts while the truck drives through (faster than 0.5 m/s). Standing, it is decided anew
// every tick: the arm closing in front of a truck that has not started is a stop (the 2026-12-09
// drive held "passing" from 18:33:22.0 with the truck standing at an emergency stop).
/// @brief 정지한 차량을 차단기 통과 중으로 판단하지 않음
TEST(BarrierStop,AStandingTruckIsNotPassing) {
    auto w=world(bs::open);w.speed=0;w.path_s=97;                         // standing 2 m before the line
    auto d=decide(w);ASSERT_TRUE(d.go_held);
    w.barriers[0].state=bs::closing;
    for(const double v:{0.0,.3,.5}) {
        w.speed=v;
        const auto again=decide(w,d);
        EXPECT_TRUE(again.stop)<<v;EXPECT_FALSE(again.go_held)<<v;EXPECT_EQ(again.reason,"barrier closing")<<v;
    }
    // Moving 3 m before the arm: a stop.
    w.speed=.6;
    const auto before=decide(w,d);
    EXPECT_TRUE(before.stop);EXPECT_FALSE(before.go_held);EXPECT_EQ(before.reason,"barrier closing");
    // Moving at 3 m/s with the front bumper 0.5 m before the arm: stopping there takes 9 m/s^2 (3^2/(2*0.5)), far
    // beyond any service braking, and it is still a stop: the arm is in the way.
    w.speed=3;w.path_s=99.5;
    const auto late=decide(w,d);
    EXPECT_TRUE(late.stop);EXPECT_FALSE(late.go_held);EXPECT_EQ(late.reason,"barrier closing");
    w.speed=.6;w.path_s=97;
    // Moving with the front bumper at the arm: passing.
    w.path_s=100;
    const auto passing=decide(w,d);
    EXPECT_FALSE(passing.stop);EXPECT_TRUE(passing.go_held);EXPECT_EQ(passing.reason,"barrier open, passing");
    // Standing with the arm still open: a go again, from the state.
    w.speed=0;w.barriers[0].state=bs::open;
    d=decide(w,passing);
    EXPECT_FALSE(d.stop);EXPECT_TRUE(d.go_held);EXPECT_EQ(d.reason,"barrier open");
}

// The 2026-12-10 drive (bag 20261210-023651-7050b5aa), a border gate at 03:03: the game opened it for a
// fire truck 4.5 m ahead, the planner went at 03:03:21.217 with the stop line 14.4 m ahead of the
// standing truck and held the go, the gate began to close at 03:03:26.0 and was closed at 03:03:27.5, and
// the truck hit the arm at 03:03:28.9 at 15 km/h (the next decision, 03:03:29.125: the line 1.4 m behind
// the bumper). The truck's speeds are drive_speed's log lines; its travel is their integral.
/// @brief 앞차 통과 후 다시 닫히는 차단기에 정지
TEST(BarrierStop,AGateOpenedForTheVehicleAheadClosesBeforeTheTruck) {
    const std::vector<std::array<double,2>> speed={{21.217,0},{21.791,.00064},{22.792,.525},{23.792,1.489},{24.795,1.995},
                                                   {25.812,2.353},{26.834,3.208},{27.840,3.369},{28.845,4.154}};
    const auto speed_at=[&](double t) {
        for(size_t i=1;i<speed.size();++i) if(t<=speed[i][0])
            return speed[i-1][1]+(t-speed[i-1][0])/(speed[i][0]-speed[i-1][0])*(speed[i][1]-speed[i-1][1]);
        return speed.back()[1];
    };
    const double closing_at=26.0,closed_at=27.5,contact_at=28.9;
    planning::World w;
    w.lane=lane_at(0);w.gap_front_m=6;w.semaphores_age_s=.05;
    Barrier gate;gate.gate=true;gate.known=true;gate.s=gate.s_locator=100;gate.x=100;gate.y=0;
    w.barriers={gate};
    const double line=100-planning::BarrierStopSettings{}.line_before_m;
    double front=line-14.4;
    const auto at=[&](double t) {
        w.path_s=front-w.gap_front_m;w.speed=speed_at(t);
        w.barriers[0].state=t<closing_at?bs::open:t<closed_at?bs::closing:bs::closed;
    };
    // The front bumper's travel over one planner tick (10 Hz) at the recorded speeds.
    const auto travel=[&](double t) {
        double m=0;
        for(int k=0;k<10;++k) m+=.01*(speed_at(t+k*.01)+speed_at(t+(k+1)*.01))/2;
        return m;
    };
    // Without a stop the recorded speeds bring the front bumper to the arm at the contact.
    double reached=front;
    for(double t=21.217;t<contact_at-1e-9;t+=.1) reached+=travel(t);
    EXPECT_NEAR(reached,gate.s_locator,.5);
    at(21.217);
    auto d=decide(w);
    ASSERT_TRUE(d.go_held);EXPECT_EQ(d.reason,"barrier open");
    double stopped_at=NAN,stopped_line_m=NAN;
    for(double t=21.217;t<contact_at-1e-9;t+=.1) {
        front+=travel(t);
        at(t+.1);
        d=decide(w,d);
        if(t+.1<closing_at) {EXPECT_FALSE(d.stop)<<t+.1;EXPECT_TRUE(d.go_held)<<t+.1;continue;}
        if(d.stop) {stopped_at=t+.1;stopped_line_m=d.distance_m;EXPECT_EQ(d.reason,"barrier closing (gate)");break;}
    }
    // The first tick that sees the gate closing, with the front bumper 8.7 m before the line at 2.5 m/s.
    ASSERT_TRUE(std::isfinite(stopped_at));
    EXPECT_LT(stopped_at,closing_at+.1);
    EXPECT_NEAR(stopped_line_m,8.7,.3);
}

/// @brief 차로 파일이 바뀌어도 같은 차단기에 정지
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
// A manual booth's closed barrier (line 105, the arm 106) with the truck standing, its front bumper 2 m
// before the line (where drive_speed stops it), ACC on.
planning::World booth_world(uint32_t state=bs::closed) {
    auto w=world(state);w.barriers[0].semaphore_type="BarrierManualTimed";
    w.path_s=w.x=97;w.speed=0;w.acc=true;
    return w;
}
// The barrier decision and the payment, ticked at 10 Hz (t = tick / 10).
struct Booth {
    planning::TollActivate toll;planning::TollActivateSettings settings;BarrierStopDecision d;
    bool tick(planning::World& w,int tick,bool on=true) {w.t=tick/10.0;d=decide(w,d);return toll.update(w,d,settings,on);}
    // The ticks in [from, to) that press.
    std::vector<int> run(planning::World& w,int from,int to,bool on=true) {
        std::vector<int> out;
        for(int i=from;i<to;++i) if(tick(w,i,on)) out.push_back(i);
        return out;
    }
};
} // namespace

/// @brief 트럭 부스의 개방이 7초 지연돼도 중복 결제하지 않고, 계속 닫힌 경우에만 재시도 [REQ-ETS-TOLL]
TEST(TollActivate,WaitsForMappedTimedBoothToOpen) {
    auto w=booth_world();
    w.barriers[0].booths={{10,"BarrierManualTimed",true}};
    Booth b;
    EXPECT_EQ(b.run(w,0,50),(std::vector<int>{10}));
    w.barriers[0].booths.clear();
    EXPECT_TRUE(b.run(w,50,81).empty());
    w.barriers[0].state=bs::opening;
    EXPECT_TRUE(b.run(w,81,95).empty());
    w.barriers[0].state=bs::closed;
    EXPECT_TRUE(b.tick(w,95));
}

/// @brief 부스 목록이 없는 기존 경로에서 정차 1초 후 결제 요청을 시작해 5초 간격으로 세 번까지 시도
TEST(TollActivate,PressesAfterOneSecondStoppedThenEveryFiveSecondsThreeTimes) {
    auto w=booth_world();Booth b;
    EXPECT_EQ(b.run(w,0,160),(std::vector<int>{10,60,110}));           // 1 s, 6 s, 11 s
    EXPECT_EQ(b.toll.presses,3u);EXPECT_EQ(b.toll.tries,3);
    EXPECT_EQ(b.toll.prefab_uid,toll);EXPECT_EQ(b.toll.number,10u);
    // The status: the count until a retry would be due, then the driver's turn.
    EXPECT_EQ(b.toll.status,"paying (press 3/3)");                     // 15.9 s
    EXPECT_TRUE(b.run(w,160,300).empty());
    EXPECT_EQ(b.toll.status,"not paid after 3 presses: pay by hand");
    b=Booth{};w=booth_world();
    b.run(w,0,11);EXPECT_EQ(b.toll.status,"paying (press 1/3)");
    b.run(w,11,40);EXPECT_EQ(b.toll.status,"paying (press 1/3)");
}

/// @brief ACC 활성 상태로 정지선 가까이 멈춘 경우에만 결제
TEST(TollActivate,OnlyStoppedNearTheLineWithAccOn) {
    // Rolling at 0.3 m/s: not stopped.
    auto w=booth_world();w.speed=.3;Booth b;
    EXPECT_TRUE(b.run(w,0,30).empty());
    // A moment over 0.3 m/s restarts the second.
    w=booth_world();b=Booth{};
    b.run(w,0,9);w.speed=.4;b.tick(w,9);w.speed=0;
    EXPECT_EQ(b.run(w,10,30),(std::vector<int>{20}));
    // The front bumper 16 m before the line: beyond the 15 m; at 15 m it presses.
    w=booth_world();w.path_s=w.x=105-6-16;b=Booth{};
    EXPECT_TRUE(b.run(w,0,30).empty());
    w.path_s=w.x=105-6-15;
    EXPECT_FALSE(b.run(w,30,40).empty());
    // ACC off (the driver drives): nothing.
    w=booth_world();w.acc=false;b=Booth{};
    EXPECT_TRUE(b.run(w,0,30).empty());EXPECT_TRUE(b.toll.status.empty());
}

/// @brief 닫힌 수동 요금소에서만 결제 요청
TEST(TollActivate,OnlyAtAClosedManualBooth) {
    Booth b;
    // An automatic booth, or the same barrier closing, opening, without an entry or with a stale topic.
    auto w=booth_world();w.barriers[0].semaphore_type="BarrierAutomatic";
    EXPECT_TRUE(b.run(w,0,30).empty());EXPECT_FALSE(b.toll.current);
    for(const uint32_t state:{bs::closing,bs::opening,bs::unknown}) {
        w=booth_world(state);b=Booth{};
        EXPECT_TRUE(b.run(w,0,30).empty())<<state;
        EXPECT_TRUE(b.toll.current)<<state;                              // the barrier being paid, though
    }
    w=booth_world(bs::closed);w.barriers[0].known=false;b=Booth{};
    EXPECT_TRUE(b.run(w,0,30).empty());
    w=booth_world();w.semaphores_age_s=.6;b=Booth{};
    EXPECT_TRUE(b.run(w,0,30).empty());
    // The types are a setting.
    w=booth_world();w.barriers[0].semaphore_type="BarrierAutomatic";b=Booth{};
    b.settings.types={"BarrierManualTimed","BarrierAutomatic"};
    EXPECT_EQ(b.run(w,0,30),(std::vector<int>{10}));
}

/// @brief 결제 요청 후 차단기가 열리면 재시도 중지
TEST(TollActivate,StopsOnceTheBarrierOpensAfterAPress) {
    auto w=booth_world();Booth b;
    ASSERT_EQ(b.run(w,0,11),(std::vector<int>{10}));
    w.barriers[0].state=bs::open;b.tick(w,11);
    EXPECT_TRUE(b.toll.paid);EXPECT_TRUE(b.d.go_held);
    // The arm closing again before the truck is through: no second payment, whatever the stop does.
    w.barriers[0].state=bs::closed;b.d={};
    EXPECT_TRUE(b.run(w,12,200).empty());
    EXPECT_TRUE(b.d.stop);EXPECT_EQ(b.toll.status,"paid, waiting for the barrier");
    // Opened for someone else before any press of ours: not paid, the truck pays when it is closed.
    w=booth_world();w.path_s=w.x=60;w.speed=5;b=Booth{};
    b.run(w,0,10);ASSERT_TRUE(b.toll.current);
    w.barriers[0].state=bs::open;b.run(w,10,20);
    EXPECT_FALSE(b.toll.paid);
    w=booth_world();b.d={};
    EXPECT_EQ(b.run(w,20,40),(std::vector<int>{30}));
}

/// @brief 결제 완료 이벤트 수신 시 재시도 중지
TEST(TollActivate,StopsOnThePaidEvent) {
    auto w=booth_world();Booth b;
    ASSERT_EQ(b.run(w,0,11),(std::vector<int>{10}));
    b.toll.paid_event();
    EXPECT_TRUE(b.run(w,11,200).empty());
    EXPECT_EQ(b.toll.presses,1u);EXPECT_EQ(b.toll.status,"paid, waiting for the barrier");
    // An event with no manual booth ahead (an automatic booth paid before) belongs to none.
    planning::TollActivate fresh;fresh.paid_event();
    EXPECT_FALSE(fresh.paid);EXPECT_FALSE(fresh.current);
    // An event while approaching the booth: paid before stopping, never pressed.
    w=booth_world();w.path_s=w.x=60;w.speed=5;b=Booth{};
    b.run(w,0,5);ASSERT_TRUE(b.toll.current);
    b.toll.paid_event();
    w=booth_world();
    EXPECT_TRUE(b.run(w,5,100).empty());
}

/// @brief 트럭 부스에서 앞차가 받은 개방을 내 통과 허가로 쓰지 않는다. [REQ-ETS-TOLL]
TEST(BarrierStop,WaitForQueueToClearBeforeReleasingTheLine) {
    auto w=world(bs::closed);
    auto& b=w.barriers[0];
    b.booths={{10,"BarrierAutomatic",true}};
    w.objects={{5,102,0,0,1,4.5,1.9}};
    const auto before=decide(w,{});
    b.state=bs::open;
    const auto waiting=decide(w,before);
    EXPECT_TRUE(waiting.stop);
    EXPECT_EQ(waiting.s,before.s);
    w.objects[0].y=4.5;
    EXPECT_FALSE(decide(w,waiting).stop);
    w.objects[0].y=0;
    w.objects[0].x=111;
    EXPECT_FALSE(decide(w,waiting).stop);
}

/// @brief 부스 앞에 다른 차량이 있으면 결제하지 않음
TEST(TollActivate,NotFromBehindAVehicleAtTheBooth) {
    // Queued 9 m before the line behind a car at the booth (its box 99.75 to 104.25 m).
    auto w=booth_world();w.path_s=w.x=90;w.objects={{5,102,0,0,0,4.5,1.9}};Booth b;
    EXPECT_TRUE(b.run(w,0,30).empty());
    // Parked, beside the lane or on another level: not in the way.
    w.parked={5};EXPECT_EQ(b.run(w,30,40),(std::vector<int>{30}));
    w=booth_world();w.path_s=w.x=90;w.objects={{5,102,3.5,0,0,4.5,1.9}};b=Booth{};
    EXPECT_EQ(b.run(w,0,20),(std::vector<int>{10}));
    w.objects={{5,102,0,0,0,4.5,1.9,12,1.5}};b=Booth{};
    EXPECT_EQ(b.run(w,0,20),(std::vector<int>{10}));
    // The car through the arm (its rear past 106 m): pressed.
    w.objects={{5,102,0,0,0,4.5,1.9}};b=Booth{};
    b.run(w,0,30);
    w.objects={{5,108.5,0,0,3,4.5,1.9}};
    EXPECT_EQ(b.run(w,30,40),(std::vector<int>{30}));
    // Traffic not known: no press.
    w=booth_world();w.traffic_age_s=.6;b=Booth{};
    EXPECT_TRUE(b.run(w,0,30).empty());
    w.traffic_age_s=.1;
    EXPECT_EQ(b.run(w,30,40),(std::vector<int>{30}));
}

/// @brief 차단기별 결제 횟수 관리와 기능 해제 시 출력 억제
TEST(TollActivate,CountsPerBarrierAndOnlyPublishesWhenOn) {
    auto w=booth_world();Booth b;
    ASSERT_EQ(b.run(w,0,170).size(),3u);
    // Another booth (a dropped tick keeps the counts; a new key starts them anew).
    w.barriers.clear();b.tick(w,170);
    w=booth_world();
    EXPECT_TRUE(b.run(w,171,250).empty());
    w.barriers[0].number=11;
    EXPECT_EQ(b.run(w,250,270),(std::vector<int>{250}));
    EXPECT_EQ(b.toll.presses,4u);EXPECT_EQ(b.toll.number,11u);
    // Shown only: decided and counted for the status, the published counter stays.
    w=booth_world();b=Booth{};
    EXPECT_TRUE(b.run(w,0,70,false).empty());
    EXPECT_EQ(b.toll.presses,0u);EXPECT_EQ(b.toll.tries,2);EXPECT_EQ(b.toll.status,"paying (press 2/3)");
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

/// @brief GPS가 입구에서 끝나도 서비스 차로의 끝까지 저속으로 진행하고 그 자리에서 정지한다.
/// [차로](../src/control/path_following.hpp) [정지선](../src/planning/destination_stop.cpp) [저속 구역](../src/planning/low_speed_zone.hpp)
TEST(DestinationStop,ServiceLaneBeyondTheGpsPin) {
    auto w=destination_world();
    w.lane_end_reason="route_end";
    nlohmann::json data={{"frame_id","world"},{"lane_width_m",4.5},{"path_id",2},{"start_s",20.},
                         {"end_reason","route_end"},{"points",{{0.,0.},{500.,0.},{700.,0.}}},
                         {"events",{{{"type","service_stop"},{"s",720.}}}}};
    w.path_s=20;
    w.lane=LanePath::of_data(data);
    const auto d=arrive(w);
    ASSERT_TRUE(d.stop);
    EXPECT_DOUBLE_EQ(d.s,720);
    EXPECT_DOUBLE_EQ(d.remaining_m,700);
    EXPECT_TRUE(planning::zone_at(planning::zone_map(w,{}),720,700,0).in);
    w.x=690;w.path_s=710;
    const auto near=arrive(w,d);w.route_goal.reset();
    EXPECT_DOUBLE_EQ(arrive(w,near).s,720);
    // The gate of a service without a truck lane is the handover to the yard planner.
    data["events"]={{{"type","service_entry"},{"prefab","04a67e5c030b0001"},{"s",720.}}};
    w=destination_world();w.path_s=20;w.lane=LanePath::of_data(data);
    EXPECT_EQ(w.lane->service_entry,"04a67e5c030b0001");
    EXPECT_DOUBLE_EQ(arrive(w).s,720);
    // Without a service event the original GPS projection still applies.
    data["events"]=nlohmann::json::array();
    w=destination_world();w.path_s=20;w.lane=LanePath::of_data(data);
    EXPECT_DOUBLE_EQ(arrive(w).s,520);
    EXPECT_FALSE(planning::zone_at(planning::zone_map(w,{}),720,700,0).in);
}

/// @brief 목적지 좌표가 없을 때 마지막 경로점 선택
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

/// @brief 목적지와 가장 가까운 차로 지점에 정지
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

/// @brief 이어지는 경로의 관측 끝점을 목적지로 오인하지 않음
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

/// @brief 경로 종점 근처에서만 도착 판단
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

/// @brief 경로 위에 정지 목표를 유지하다가 도착 처리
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

// P1-16 (the fifth drive, 23:47:03): the game ends its route 14 m before the destination line. The stop
// decided within 100 m stays (on the same path, and placed anew on another), until the front bumper is
// 10 m past it, the truck 300 m from the goal, or a route comes again; a route cancelled farther away
// cancels the stop as before.
/// @brief 게임 경로가 목적지 근처에서 끝나도 정지 목표 유지
TEST(DestinationStop,KeptWhenTheGamesRouteEndsNearIt) {
    auto w=destination_world();
    w.x=w.path_s=480;                                                   // front bumper at 486, the line at 500
    auto d=arrive(w);ASSERT_TRUE(d.stop);EXPECT_NEAR(d.distance_m,14,1e-9);EXPECT_FALSE(d.route_gone);
    w.route_goal.reset();
    d=arrive(w,d);
    ASSERT_TRUE(d.stop);EXPECT_TRUE(d.route_gone);EXPECT_DOUBLE_EQ(d.s,500);EXPECT_TRUE(std::isnan(d.remaining_m));
    EXPECT_EQ(d.reason,"destination (the game's route ended near it)");EXPECT_FALSE(d.reached);
    // The lane files beside take the remembered goal.
    w.left=lane_at(3.5,7,100);
    const auto lines=planning::destination_side_stop_lines(w,d);
    ASSERT_EQ(lines.size(),1u);EXPECT_DOUBLE_EQ(lines[0].s,600);
    w.left.reset();
    // On to the line: arrived; on another path afterwards (out of the yard by its entry): forgotten.
    {
        auto at=w;at.x=at.path_s=492;at.speed=.05;
        const auto reached=arrive(at,d);
        ASSERT_TRUE(reached.stop);EXPECT_TRUE(reached.arrived);EXPECT_TRUE(reached.reached);EXPECT_EQ(reached.reason,"arrived at the destination: take over");
        at.speed=3;const auto still=arrive(at,reached);EXPECT_TRUE(still.stop);EXPECT_TRUE(still.reached);
        at.lane->path_id=9;at.lane->start_s=0;at.x=at.path_s=470;
        const auto left=arrive(at,still);
        EXPECT_FALSE(left.stop);EXPECT_FALSE(left.route_gone);EXPECT_EQ(left.reason,"destination reached, forgotten on another path");
    }
    // Another path (the provider restarted it) before arriving: placed anew ahead of the truck.
    w.speed=5;w.x=470;w.lane->path_id=2;w.lane->start_s=1000;w.path_s=1470;
    auto again=arrive(w,d);
    ASSERT_TRUE(again.stop);EXPECT_EQ(again.path_id,2);EXPECT_DOUBLE_EQ(again.s,1500);EXPECT_TRUE(again.route_gone);
    // The goal behind the truck on a new path: not placed, still remembered.
    w.lane->path_id=3;w.x=520;w.path_s=1520;
    const auto behind=arrive(w,again);
    EXPECT_FALSE(behind.stop);EXPECT_TRUE(behind.route_gone);EXPECT_EQ(behind.reason,"destination remembered, not ahead on this lane");
    // Passed by more than 10 m on its path: dropped and forgotten.
    w.lane->path_id=2;w.x=505;w.path_s=1505;                            // front bumper 11 m past the line at 1500
    const auto passed=arrive(w,again);
    EXPECT_FALSE(passed.stop);EXPECT_FALSE(passed.route_gone);EXPECT_EQ(passed.reason,"destination passed after the route ended");
    EXPECT_FALSE(arrive(w,passed).stop);EXPECT_FALSE(arrive(w,passed).route_gone);
    // 300 m from the goal: forgotten.
    w.x=850;w.path_s=1850;
    const auto far_away=arrive(w,behind);
    EXPECT_FALSE(far_away.stop);EXPECT_FALSE(far_away.route_gone);EXPECT_EQ(far_away.reason,"destination forgotten: the truck is far from it");
    // A route again (another goal): decided from it.
    w=destination_world();w.x=w.path_s=480;
    d=arrive(w);w.route_goal.reset();d=arrive(w,d);ASSERT_TRUE(d.route_gone);
    w.route_goal=route(700,2);
    const auto next=arrive(w,d);
    ASSERT_TRUE(next.stop);EXPECT_DOUBLE_EQ(next.s,700);EXPECT_FALSE(next.route_gone);
    // Arrived while the route was there (the fourth drive: the driver took over at the line, the game cleared
    // the route 18 s later): remembered, and forgotten once the truck is on another path.
    {
        auto at=destination_world();at.x=at.path_s=492;at.speed=.05;
        auto r=arrive(at);ASSERT_TRUE(r.arrived);EXPECT_TRUE(r.reached);EXPECT_FALSE(r.route_gone);
        at.speed=3;at.x=at.path_s=494;r=arrive(at,r);EXPECT_FALSE(r.arrived);EXPECT_TRUE(r.reached);
        at.route_goal.reset();r=arrive(at,r);
        ASSERT_TRUE(r.stop);EXPECT_TRUE(r.route_gone);EXPECT_TRUE(r.reached);
        at.lane->path_id=9;r=arrive(at,r);
        EXPECT_FALSE(r.stop);EXPECT_FALSE(r.route_gone);EXPECT_EQ(r.reason,"destination reached, forgotten on another path");
    }
    // A route cancelled 194 m before the line (over 100 m): the stop goes, as before.
    w=destination_world();w.x=w.path_s=300;
    d=arrive(w);ASSERT_TRUE(d.stop);EXPECT_NEAR(d.distance_m,194,1e-9);
    w.route_goal.reset();
    const auto cancelled=arrive(w,d);
    EXPECT_FALSE(cancelled.stop);EXPECT_FALSE(cancelled.route_gone);EXPECT_TRUE(cancelled.reason.empty());
}

namespace {
// The planner's tree (config/behavior.xml) over a context: ACC and LCC on, a lane with one to the
// right, a route event that wants the right lane, a closed barrier 99 m ahead of the bumper. Its prefab spans
// 6.9 m either side of it, as level crossing 2f99e81860c7242b's on the lane file of recording 20261201-210613; a toll
// plaza's is far longer (TollPlazaHoldsLaneChanges).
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
        planning::Junction prefab;prefab.s=106-6.9;prefab.s_end=106+6.9;prefab.prefab_uid=toll;
        c.w.junctions={prefab};
    }
    std::string tick(double t) {c.w.t=t;c.begin();tree.tickOnce();c.end();return c.decision;}
};
planning::TrafficLight red_light(double s) {
    planning::TrafficLight l;l.s=s;l.prefab_uid=0x057be2c3c76b0001ULL;l.number=3;l.known=true;l.state=planning::signal_state::red;
    l.time_remaining_s=10;l.green_s=16;l.amber_s=3;l.red_s=24;l.red_amber_s=0;l.cycle_s=43;l.offset_s=0;
    return l;
}
} // namespace

/// @brief 차단기 제어 해제 시 판단만 표시
TEST(BehaviorTree,BarrierShownOnlyWhenOff) {
    Planner p;
    EXPECT_EQ(p.tick(0),"lane change right (route): signalling; barrier: stop (barrier closed) [shown only]");
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Signal);
    EXPECT_FALSE(planning::stop_output(p.c));
}

/// @brief 차단기 정지 위치 근처에서 차로 변경 보류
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

/// @brief 선택된 트럭 부스 접근 중에만 임의 변경을 보류한다. 앞선 필수 출구는 계속 허용한다. [REQ-ETS-TOLL]
TEST(BehaviorTree,TruckBoothApproachRequiresAReachableArm) {
    auto file=nlohmann::json::parse(R"({
        "frame_id":"world","lane_width_m":4.5,"points":[[0,0],[600,0]],
        "events":[{"type":"junction","s":250,"s_end":510,"prefab":"abc"},
                  {"type":"toll_gate","s":390,"prefab":"abc","semaphore":25,"semaphore_type":"BarrierAutomatic",
                   "booths":[{"semaphore":25,"taken":true,"trucks":true,"usable":true}]}]})");
    auto lane=LanePath::of_data(file);
    EXPECT_FALSE(lane.approaching_booth(10));
    EXPECT_TRUE(lane.approaching_booth(150));
    EXPECT_FALSE(lane.approaching_booth(500));
    lane.route_needs.push_back({210,{1},0});
    EXPECT_FALSE(lane.approaching_booth(150));
    for(const auto* flag:{"trucks","usable","taken"}) {
        auto other=file;
        other["events"][1]["booths"][0][flag]=false;
        EXPECT_FALSE(LanePath::of_data(other).approaching_booth(150));
    }
}

// A toll plaza's prefab: 145.5 m before its booths to 144 m past them (52d104ce0210001 on the lane file of recording
// 20261201-110804; 5ab6c8061e270001 of the 2026-12-11 drive spans 148.5 m before and 141.5 m past its gates, where the
// truck standing just past its open booth signalled a keep right change into the lane of the closed booth beside).
// No lane change of the tree starts while the truck's body is in it, the barrier open or not; it starts once the
// rear is out.
/// @brief 요금소 안에서 차로 변경 억제
TEST(BehaviorTree,TollPlazaHoldsLaneChanges) {
    Planner p;p.c.barriers=true;
    p.c.w.junctions.front().s=106-145.5;p.c.w.junctions.front().s_end=106+144;
    p.c.w.barriers[0].state=bs::open;
    EXPECT_EQ(p.tick(0),"route lane change held: in a barrier's prefab; barrier: go (barrier open)");
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Idle);
    p.c.w.path_s=p.c.w.x=106+5;p.c.w.barriers[0].state=bs::closed;     // past the booth
    EXPECT_EQ(p.tick(.1),"route lane change held: in a barrier's prefab");
    p.c.w.path_s=p.c.w.x=106+144+p.c.w.gap_rear_m+.5;                    // the rear out of the prefab
    EXPECT_EQ(p.tick(.2),"lane change right (route): signalling");
}

/// @brief 수동 요금소 결제 기능이 켜진 경우에만 실행
TEST(BehaviorTree,PaysAtAManualBoothOnlyWithTollActivate) {
    const auto standing=[](Planner& p) {
        p.c.w.route.clear();p.c.w.right.reset();
        p.c.w.barriers[0].semaphore_type="BarrierManualTimed";p.c.w.path_s=p.c.w.x=97;p.c.w.speed=0;
        p.c.barriers=true;
    };
    Planner p;standing(p);
    for(int i=0;i<=10;++i) p.tick(i/10.0);
    EXPECT_EQ(p.c.decision,"keep lane; barrier: stop (barrier closed (manual booth)); barrier: paying (press 1/3) [shown only]");
    EXPECT_EQ(p.c.toll.presses,0u);
    Planner q;standing(q);q.c.toll_activate=true;
    for(int i=0;i<=10;++i) q.tick(i/10.0);
    EXPECT_EQ(q.c.decision,"keep lane; barrier: stop (barrier closed (manual booth)); barrier: paying (press 1/3)");
    EXPECT_EQ(q.c.toll.presses,1u);
    const auto out=planning::stop_output(q.c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,2);EXPECT_DOUBLE_EQ(out->s,105);
    // Barriers off: the truck is not held there; nothing pressed.
    Planner r;standing(r);r.c.barriers=false;r.c.toll_activate=true;
    for(int i=0;i<=20;++i) r.tick(i/10.0);
    EXPECT_EQ(r.c.toll.presses,0u);
    EXPECT_NE(r.c.decision.find("barrier: paying (press 1/3) [shown only]"),std::string::npos);
}

/// @brief 동시에 발생한 세 정지 조건 중 가까운 지점 선택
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

/// @brief 목적지에 도착하면 주행 상태와 정지 출력 갱신
TEST(BehaviorTree,ArrivedAtTheDestination) {
    Planner p;p.c.w.route.clear();p.c.w.barriers.clear();p.c.destination_stops=true;
    p.c.w.route_goal=route(300,2);p.c.w.lane_end_reason="road_end";
    p.c.w.x=p.c.w.path_s=292;p.c.w.speed=0;
    EXPECT_EQ(p.tick(0),"keep lane; arrived at the destination: take over");
    const auto out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,3);EXPECT_DOUBLE_EQ(out->s,300);
}
