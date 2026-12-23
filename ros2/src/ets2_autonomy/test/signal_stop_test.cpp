/// 검증 수준: 구성요소 시험
/// @covers ../src/planning/signal_stop.hpp
/// @covers ../src/planning/signal_stop.cpp
/// @covers ../src/planning/behavior.hpp
// Traffic lights in the planner without ROS: the lane event joined to the game's semaphore by key,
// the stop decision's rules (planning/signal_stop.hpp) and the behavior tree with them
// (config/behavior.xml).
#include "planning/behavior.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <vector>

using planning::SignalStopDecision;
using planning::TrafficLight;
using planning::LaneChangeFsm;
namespace st=planning::signal_state;

namespace {
LanePath straight_lane(double y) {
    std::vector<std::array<double,2>> xy;
    for(double x=-300;x<=900;x+=5) xy.push_back({x,y});
    return LanePath(xy,3.5);
}
constexpr uint64_t uid=0x057be2c3c76b0001ULL;
// A light of the 16 s green, 3 s amber, 24 s red plan (43 s cycle) seen in the game.
TrafficLight light(double s,uint32_t state,double remaining) {
    TrafficLight l;
    l.s=s;l.prefab_uid=uid;l.number=0;l.semaphore_type="TrafficLightMinor";
    l.known=true;l.state=state;l.time_remaining_s=remaining;
    l.green_s=16;l.amber_s=3;l.red_s=24;l.red_amber_s=0;l.cycle_s=43;l.offset_s=0;
    return l;
}
// The truck's front bumper at 6 m (path_s 0, gap_front_m 6), the light's stop line 100 m ahead of
// it: d = 98 m with the 2 m margin.
planning::World world(uint32_t state,double remaining,double speed) {
    planning::World w;
    w.lane=straight_lane(0);w.path_s=0;w.gap_front_m=6;w.speed=speed;
    w.lights={light(106,state,remaining)};w.semaphores_age_s=.05;
    return w;
}
SignalStopDecision decide(const planning::World& w,const SignalStopDecision& previous={}) {
    return planning::signal_stop(w,planning::SignalStopSettings{},previous);
}
} // namespace

/// @brief 지도 신호와 게임 신호 상태를 교차로 및 신호기 번호로 연결
TEST(TrafficLightEvent,JoinsTheGameStateByKey) {
    EXPECT_EQ(planning::prefab_uid_from_hex("57be2c3c76b0001"),uid);
    EXPECT_EQ(planning::prefab_uid_from_hex("4DF1CA296570001"),0x04df1ca296570001ULL);
    EXPECT_EQ(planning::prefab_uid_from_hex("ffffffffffffffff"),~0ULL);
    EXPECT_FALSE(planning::prefab_uid_from_hex(""));
    EXPECT_FALSE(planning::prefab_uid_from_hex("0x57be"));
    EXPECT_FALSE(planning::prefab_uid_from_hex("1ffffffffffffffff"));
    // The provider's events (docs/34): a traffic light, and a toll gate with the same fields.
    const auto events=nlohmann::json::parse(R"([
        {"type":"traffic_light","s":10.87,"prefab":"57be2c3c76b0001","semaphore":0,"semaphore_type":"TrafficLightMinor","descriptor_type":"UseProfile","profile":"cr_1x1"},
        {"type":"toll_gate","s":173.35,"prefab":"4df1ca296570001","semaphore":10,"semaphore_type":"BarrierAutomatic","descriptor_type":"UseProfile","profile":"ab_toll"},
        {"type":"traffic_light","s":40,"prefab":"57be2c3c76b0001","semaphore":3,"semaphore_type":"TrafficLightMajor"},
        {"type":"traffic_light","s":50,"prefab":"not hex","semaphore":1},
        {"type":"route_lane_mismatch","s":900,"lanes_ok":[1],"lane":0}])");
    std::vector<TrafficLight> lights;
    for(const auto& e:events) if(auto l=planning::traffic_light_event(e)) lights.push_back(*l);
    ASSERT_EQ(lights.size(),2u);
    EXPECT_DOUBLE_EQ(lights[0].s,10.87);EXPECT_EQ(lights[0].prefab_uid,uid);EXPECT_EQ(lights[0].number,0u);
    EXPECT_EQ(lights[0].semaphore_type,"TrafficLightMinor");
    EXPECT_EQ(lights[1].number,3u);EXPECT_EQ(lights[1].semaphore_type,"TrafficLightMajor");
    // The topic's entries: number 0 of the prefab (in another order, with another prefab's entry
    // with the same number); number 3 is missing.
    std::vector<planning::SemaphoreEntry> entries(3);
    entries[0].prefab_uid=0x04ba11321f870001ULL;entries[0].number=0;entries[0].state=st::green;
    entries[1].prefab_uid=uid;entries[1].number=1;entries[1].state=st::green;
    entries[2].prefab_uid=uid;entries[2].number=0;entries[2].kind=1;entries[2].state=st::red;entries[2].time_remaining_s=12.5;
    entries[2].green_s=16;entries[2].amber_s=3;entries[2].red_s=24;entries[2].red_amber_s=0;entries[2].cycle_s=43;entries[2].offset_s=22;
    planning::join_semaphores(lights,entries);
    EXPECT_TRUE(lights[0].known);EXPECT_EQ(lights[0].state,st::red);EXPECT_DOUBLE_EQ(lights[0].time_remaining_s,12.5);
    EXPECT_DOUBLE_EQ(lights[0].red_s,24);EXPECT_DOUBLE_EQ(lights[0].offset_s,22);
    EXPECT_FALSE(lights[1].known);EXPECT_TRUE(std::isnan(lights[1].time_remaining_s));
    // A later message without the entry: unknown again.
    planning::join_semaphores(lights,{});
    EXPECT_FALSE(lights[0].known);
}

/// @brief 적색 및 적황색 신호에서 정지 요청
TEST(SignalStop,RedAndRedAmberStop) {
    auto d=decide(world(st::red,10,20));
    EXPECT_TRUE(d.stop);EXPECT_TRUE(d.light);EXPECT_EQ(d.reason,"red");
    EXPECT_DOUBLE_EQ(d.s,106);EXPECT_DOUBLE_EQ(d.distance_m,100);EXPECT_EQ(d.prefab_uid,uid);EXPECT_EQ(d.number,0u);
    EXPECT_TRUE(d.listed);
    d=decide(world(st::amber_to_green,1,20));
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"red-amber");
    // Even when it needs more than the amber limit: 25 m/s, 98 m, 3.19 m/s^2 (up to 3.2).
    d=decide(world(st::red,10,25));
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"red");
}

// P1-8: a red first seen when the stop would need more than the ACC's emergency threshold (3.2 m/s^2)
// is passed, as amber's "too close to stop" (before, every red was a stop: the replay's 01:09:23.8
// asked for 21.9 m/s^2, 3.8 m ahead at 32 km/h).
/// @brief 감속 여유가 없는 적색 신호의 통과 판단
TEST(SignalStop,ARedTooCloseToStopIsPassed) {
    EXPECT_DOUBLE_EQ(planning::SignalStopSettings{}.red_decel_mps2,3.2);
    auto d=decide(world(st::red,10,26));                                 // 676 / 196 = 3.45 > 3.2
    EXPECT_FALSE(d.stop);EXPECT_TRUE(d.light);EXPECT_EQ(d.reason,"red, too close to stop");
    EXPECT_NEAR(d.decel_mps2,676/196.0,1e-9);
    d=decide(world(st::amber_to_green,1,26));
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"red-amber, too close to stop");
    // The replay's case: the stop line 3.8 m from the front bumper at 32.3 km/h.
    auto w=world(st::red,10,32.3/3.6);w.lights[0].s=6+3.8;
    d=decide(w);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"red, too close to stop");EXPECT_NEAR(d.decel_mps2,22.4,.1);   // the report's 21.9: its own front offset
    // A stop already taken for that red holds however close it gets (the truck braking for it).
    w=world(st::red,10,20);d=decide(w);ASSERT_TRUE(d.stop);
    w.path_s=95;w.speed=12;d=decide(w,d);                                // 5 m ahead: 24 m/s^2
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"red");
    // Slower again (a lead braking in front), within the limit: a stop.
    w=world(st::red,10,26);d=decide(w);ASSERT_FALSE(d.stop);
    w.speed=20;d=decide(w,d);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"red");
    // The threshold is a setting (signal_red_decel_mps2).
    planning::SignalStopSettings strict;strict.red_decel_mps2=100;
    EXPECT_TRUE(planning::signal_stop(world(st::red,10,26),strict,{}).stop);
}

/// @brief 황색 신호에서 필요한 감속도로 정지 여부 선택
TEST(SignalStop,AmberStopsWhenTheDecelerationAllows) {
    // After the 0.6 s reaction: 20 m/s, 98 - 12 = 86 m: 400 / 172 = 2.33 m/s^2 <= 2.5; 25 m/s, 98 - 15 = 83 m:
    // 625 / 166 = 3.77 > 2.5.
    EXPECT_DOUBLE_EQ(planning::SignalStopSettings{}.reaction_s,.6);
    auto d=decide(world(st::amber_to_red,2,20));
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"amber, can stop");
    EXPECT_NEAR(d.decel_mps2,400/196.0,1e-9);EXPECT_NEAR(d.reaction_decel_mps2,400/172.0,1e-9);
    d=decide(world(st::amber_to_red,2,25));
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"amber, too close to stop");EXPECT_NEAR(d.reaction_decel_mps2,625/166.0,1e-9);
}

// The amber rule has the reaction distance, red has none: 21 m/s, 98 m. Without the reaction 441 / 196 =
// 2.25 m/s^2 (amber stopped before); after it 98 - 12.6 = 85.4 m, 441 / 170.8 = 2.58 > 2.5: amber goes, red
// stops (2.25 <= 3.2). The amber stop line at exactly 2.5 m/s^2 after the reaction gives the stop point's
// virtual lead (5 m past the front bumper's stop, control/stop_point.hpp) a TTC of
// (0.6 v + v^2 / 5 + 5) / v: 2.6 s at 5 m/s, against v / 5 + 5 / v = 2.0 s without it.
/// @brief 황색과 적색 판단에 서로 다른 반응 거리 적용
TEST(SignalStop,AmberHasTheReactionDistanceRedHasNot) {
    auto d=decide(world(st::amber_to_red,2,21));
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"amber, too close to stop");
    EXPECT_NEAR(d.decel_mps2,441/196.0,1e-9);EXPECT_NEAR(d.reaction_decel_mps2,441/170.8,1e-9);
    planning::SignalStopSettings old;old.reaction_s=0;
    EXPECT_TRUE(planning::signal_stop(world(st::amber_to_red,2,21),old,{}).stop);
    d=decide(world(st::red,10,21));
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"red");
    d=decide(world(st::amber_to_green,1,21));
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"red-amber");
    // Red's own limit is unchanged: 25 m/s stops (625 / 196 = 3.19), 26 m/s goes (3.45).
    EXPECT_TRUE(decide(world(st::red,10,25)).stop);
    EXPECT_FALSE(decide(world(st::red,10,26)).stop);
    // The stop line where 5 m/s needs 2.5 m/s^2 after the reaction: 3 + 5 + 2 = 10 m ahead (stops), 9.9 m (goes).
    auto w=world(st::amber_to_red,2,5);w.lights[0].s=6+10;
    d=decide(w);EXPECT_TRUE(d.stop);EXPECT_NEAR(d.reaction_decel_mps2,2.5,1e-9);
    w.lights[0].s=6+9.9;EXPECT_FALSE(decide(w).stop);
    w.lights[0].state=st::red;EXPECT_TRUE(decide(w).stop);                    // 25 / 15.8 = 1.58
}

/// @brief 녹색에서 황색으로 바뀔 때 적색 전에 선에 도달할 수 없으면 제동 가능 거리를 확인한다.
/// [구성요소 시험](../../../../docs/learning/56_interactive_policy.md#req-ets-stop)
TEST(SignalStop,AmberOnsetCannotReachLineBeforeRed) {
    // B2 Kassel: 35.32 m at 12.38 m/s. Nominal travel in 3 s only
    // clears the line by 1.82 m before accounting for the observation interval.
    auto edge=world(st::green,0,12.38);
    edge.t=615.9;edge.lights[0].s=edge.gap_front_m+36.56;
    const auto before=decide(edge);
    edge.t=616.;edge.lights[0].state=st::amber_to_red;
    edge.lights[0].s=edge.gap_front_m+35.32;
    EXPECT_TRUE(decide(edge,before).stop);
    edge.lights[0].s=edge.gap_front_m+30;
    EXPECT_FALSE(decide(edge,before).stop);
    // 33.5 m는 같은 속도로 2.9초에 35.9 m를 가면 지나지만, 앞차를 따라 1.5 m/s^2로 줄이는 중이면 29.6 m만 간다.
    edge.accel=-1.5;edge.lights[0].s=edge.gap_front_m+33.5;
    EXPECT_TRUE(decide(edge,before).stop);
    edge.accel=0;
    EXPECT_FALSE(decide(edge,before).stop);
    // 카셀에서 앞차를 따라 감속하다 27.7 m 앞에서 황색을 만난 경우. 2.9초에 25.9 m를 간다.
    // 반응 0.6초 뒤에는 10.25 m/s, 남은 19.3 m에서 2.7 m/s^2로 멈춘다.
    edge.speed=11.18;edge.accel=-1.55;edge.lights[0].s=edge.gap_front_m+27.7;
    EXPECT_TRUE(decide(edge,before).stop);
    edge.accel=0;
    EXPECT_FALSE(decide(edge,before).stop);
    auto w=world(st::green,0,15.37);
    w.t=182.7;w.lights[0].s=w.gap_front_m+56;
    const auto green=decide(w);
    w.t=182.8;w.lights[0].s=w.gap_front_m+54.4;
    w.lights[0].state=st::amber_to_red;
    w.lights[0].time_remaining_s=NAN;  // 실시간 잔여 신호 시간은 필요하지 않다.
    const auto stop=decide(w,green);
    EXPECT_TRUE(stop.stop);
    EXPECT_NEAR(stop.reaction_decel_mps2,2.74,.01);
    w.t+=.1;w.lights[0].s-=1.5;
    EXPECT_TRUE(decide(w,stop).stop);
    // 같은 거리에서 제동 여력이 부족하거나, 황색 동안 통과할 수 있으면 급정지하지 않는다.
    w.brake_factor=rig_brake_factor(112000);
    EXPECT_FALSE(decide(w,green).stop);
    w.brake_factor=rig_brake_factor(20300);
    w.lights[0].amber_s=4;
    EXPECT_FALSE(decide(w,green).stop);
    w.lights[0].amber_s=3;
    w.t=184.;
    EXPECT_FALSE(decide(w,green).stop);
    w.t=182.8;
    w.lights[0].number++;
    EXPECT_FALSE(decide(w,green).stop);
}

// Below 1 m/s there is no reaction distance (the ACC stops within centimetres there), as for the yields:
// the stop line 2.5 m ahead of the bumper. 0.99 m/s: to the line itself, 0.98 / 5 = 0.20 m/s^2, a stop;
// 1 m/s: 2.5 - 0.6 - 2 = -0.1 m of room, too close; red at 1 m/s: 1 / (2 * 0.5) = 1, a stop.
/// @brief 초속 1 m 미만에서 반응 거리 제외
TEST(SignalStop,NoReactionDistanceBelowOneMetrePerSecond) {
    auto w=world(st::amber_to_red,2,.99);w.lights[0].s=6+2.5;
    auto d=decide(w);
    EXPECT_TRUE(d.stop);EXPECT_NEAR(d.reaction_decel_mps2,.99*.99/5,1e-12);
    w.speed=1;d=decide(w);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"amber, too close to stop");EXPECT_EQ(d.reaction_decel_mps2,INFINITY);
    w.lights[0].state=st::red;d=decide(w);
    EXPECT_TRUE(d.stop);EXPECT_DOUBLE_EQ(d.decel_mps2,1);
    // A stale topic (unknown state) the same: 0.99 m/s stops, 1 m/s goes.
    w=world(st::green,10,.99);w.lights[0].s=6+2.5;w.semaphores_age_s=.6;
    EXPECT_TRUE(decide(w).stop);
    w.speed=1;EXPECT_EQ(decide(w).reason,"state unknown, too close to stop");
}

/// @brief 잔여 시간과 무관하게 녹색에서 진행
TEST(SignalStop,GreenGoesWhateverTimeIsLeft) {
    // Green goes: no arrival estimate from the time remaining or the plan. 20 m/s, 98 m: arrival in
    // 4.9 s, past a green with 1 or 2 s left.
    for(const double remaining:{10.0,2.0,1.0,0.0}) {
        const auto d=decide(world(st::green,remaining,20));
        EXPECT_FALSE(d.stop)<<remaining;EXPECT_EQ(d.reason,"green")<<remaining;
    }
    // Green with 1 s left, the stop line 60 m ahead of the bumper, 15 m/s: go.
    auto w=world(st::green,1,15);w.lights[0].s=6+60;
    auto d=decide(w);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"green");
    // Amber at the same place and speed: 15^2 / (2 * (60 - 2)) = 1.94 m/s^2 <= 2.5, stop.
    w.lights[0].state=st::amber_to_red;w.lights[0].time_remaining_s=3;
    d=decide(w,d);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"amber, can stop");EXPECT_NEAR(d.decel_mps2,225/116.0,1e-9);
    // Without a plan or a time remaining, and standing: go.
    w=world(st::green,NAN,0);w.lights[0].green_s=NAN;
    EXPECT_FALSE(decide(w).stop);
    w=world(st::green,0.5,5);                                       // 98 m at 5 m/s: 19.6 s
    EXPECT_FALSE(decide(w).stop);
}

/// @brief 꺼진 신호와 비활성 신호에서 불필요한 정지 방지
TEST(SignalStop,AsleepAndOffDoNotStop) {
    EXPECT_FALSE(decide(world(st::asleep,0,10)).stop);
    EXPECT_EQ(decide(world(st::asleep,0,10)).reason,"asleep");
    EXPECT_FALSE(decide(world(st::off,0,10)).stop);
}

/// @brief 상태가 확인되지 않으면 정지 가능 거리에서 정지
TEST(SignalStop,UnknownStateStopsWhenTheDecelerationAllows) {
    // No fresh state: the topic older than 0.5 s (a known entry in it is unknown too).
    auto w=world(st::green,10,20);w.semaphores_age_s=.6;
    auto d=decide(w);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"state unknown, can stop");   // after the reaction 2.33 <= 2.5
    w.speed=25;d=decide(w);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"state unknown, too close to stop");   // 3.77 > 2.5
    // The limit is 2.5 m/s^2 after the 0.6 s reaction, below the ACC's emergency threshold (dreq_on 3.2).
    EXPECT_DOUBLE_EQ(planning::SignalStopSettings{}.unknown_decel_mps2,2.5);
    w.speed=20.5;EXPECT_TRUE(decide(w).stop);                             // 420.25 / 171.4 = 2.45
    w.speed=21;EXPECT_FALSE(decide(w).stop);                              // 441 / 170.8 = 2.58
    w=world(st::green,10,20);w.semaphores_age_s=INFINITY;                 // none received yet
    EXPECT_EQ(decide(w).reason,"state unknown, can stop");
    // A fresh topic without the light, but a full list (64 entries) that ends 80 m from the truck: the
    // light may be one it left out, so its state is unknown too.
    w=world(st::green,10,20);w.lights[0].known=false;w.semaphores_reach_m=80;
    EXPECT_EQ(decide(w).reason,"state unknown, can stop");
    // A list that reaches past the light's head (stop line 100 m from the bumper, 6 m bumper, 30 m
    // margin): the light is not in the game.
    w.semaphores_reach_m=137;EXPECT_EQ(decide(w).reason,"not in the game");
    w.semaphores_reach_m=135;EXPECT_EQ(decide(w).reason,"state unknown, can stop");
}

// The topic's reach (World::semaphores_reach_m): every semaphore the game has is listed until the
// list is full (64 entries, nearest first); a full list ends at its farthest entry.
/// @brief 신호 목록 용량에 도달했을 때 유효 탐색 범위 산출
TEST(TrafficLightEvent,TheListReachesItsFarthestEntryWhenFull) {
    std::vector<planning::SemaphoreEntry> entries(63);
    for(size_t i=0;i<entries.size();++i) {entries[i].x=10.0+double(i);entries[i].y=0;}
    EXPECT_EQ(planning::semaphore_reach(entries,0,0),INFINITY);           // 63: not full
    EXPECT_EQ(planning::semaphore_reach({},0,0),INFINITY);                 // an empty list: none near
    planning::SemaphoreEntry far;far.x=0;far.y=-120;
    entries.push_back(far);                                                // 64: full
    EXPECT_DOUBLE_EQ(planning::semaphore_reach(entries,0,0),120);
    EXPECT_DOUBLE_EQ(planning::semaphore_reach(entries,0,-20),100);
    for(auto& e:entries) e.x=NAN;                                          // without positions: no reach
    EXPECT_DOUBLE_EQ(planning::semaphore_reach(entries,0,0),0);
    EXPECT_EQ(planning::semaphore_list_limit,64u);
}

/// @brief 이미 지난 신호를 제외하고 가장 가까운 전방 신호 선택
TEST(SignalStop,RangePassedLightsAndTheNearestFirst) {
    auto w=world(st::red,10,20);
    EXPECT_FALSE(decide(planning::World{}).light);                       // no lane
    w.lights[0].s=6+251;EXPECT_FALSE(decide(w).light);                   // beyond 250 m
    w.lights[0].s=6+249;EXPECT_TRUE(decide(w).stop);
    w.lights[0].s=6-1;EXPECT_TRUE(decide(w).light);                      // 1 m behind the bumper: not yet passed
    w.lights[0].s=6-2.5;EXPECT_FALSE(decide(w).light);                   // passed
    w.lights={light(300,st::green,10),light(150,st::red,10)};w.lights[1].number=2;
    const auto d=decide(w);
    EXPECT_TRUE(d.stop);EXPECT_DOUBLE_EQ(d.s,150);EXPECT_EQ(d.number,2u);
}

/// @brief 녹색이 되기 전까지 정지 요청 유지
TEST(SignalStop,KeepsTheStopUntilTheLightIsGreen) {
    // Amber decided at 20 m/s (can stop); a tick later the numbers say it could not: still stopping.
    auto w=world(st::amber_to_red,2,20);
    auto d=decide(w);ASSERT_TRUE(d.stop);
    w.speed=30;d=decide(w,d);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"amber, stopping until green");
    // Red, red-amber, a stale topic: still stopping.
    w.lights[0].state=st::red;w.speed=5;d=decide(w,d);EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"red");
    w.lights[0].state=st::amber_to_green;d=decide(w,d);EXPECT_TRUE(d.stop);
    w.semaphores_age_s=3;w.lights[0].state=st::green;d=decide(w,d);EXPECT_TRUE(d.stop);
    EXPECT_EQ(d.reason,"state unknown, stopping until green");
    // Green, the truck standing at the line: go.
    w.semaphores_age_s=.05;w.lights[0].time_remaining_s=16;w.speed=0;w.path_s=98;d=decide(w,d);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"green");
    // A stop held for one light does not carry to another.
    w=world(st::red,10,20);d=decide(w);ASSERT_TRUE(d.stop);
    w.lights[0].number=1;w.lights[0].state=st::amber_to_red;w.speed=30;
    EXPECT_FALSE(decide(w,d).stop);
    // Asleep or off end it.
    w=world(st::red,10,20);d=decide(w);
    w.lights[0].state=st::asleep;EXPECT_FALSE(decide(w,d).stop);
    // Passing the line ends it.
    w=world(st::red,10,20);d=decide(w);
    w.path_s=103;EXPECT_FALSE(decide(w,d).light);
}

namespace {
// The planner's tree (config/behavior.xml) over a context: ACC and LCC on, the truck on a lane with
// one to the right, a route event that wants the right lane, a red light 54 m ahead of the bumper.
struct Planner {
    planning::Context c;
    BT::BehaviorTreeFactory factory;
    BT::Tree tree;
    explicit Planner(bool signals) {
        c.signals=signals;
        planning::register_nodes(factory,c);
        tree=factory.createTreeFromFile(ETS2_BEHAVIOR_TREE);
        c.w.acc=c.w.lcc=true;c.w.speed=15;c.w.set_speed=25;
        c.w.lane=straight_lane(0);c.w.right=straight_lane(-3.5);c.w.path_s=0;c.w.gap_front_m=6;
        c.w.route={{500,{1},0}};
        c.w.lights={light(60,st::red,10)};c.w.semaphores_age_s=.05;
    }
    std::string tick(double t) {c.w.t=t;c.begin();tree.tickOnce();c.end();return c.decision;}
};
} // namespace

/// @brief 신호 제어 해제 시 정지 명령 없이 판단만 표시
TEST(BehaviorTree,TrafficLightShownOnlyWithSignalsOff) {
    Planner p(false);
    EXPECT_EQ(p.tick(0),"lane change right (route): signalling; traffic light: stop (red) [shown only]");
    EXPECT_TRUE(p.c.signal_stop.stop);EXPECT_DOUBLE_EQ(p.c.signal_stop.distance_m,54);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Signal);              // the route lane change as before
    EXPECT_FALSE(planning::stop_output(p.c));                      // nothing to publish
}

/// @brief 신호 정지 지점 근처에서 경로상 차로 변경 보류
TEST(BehaviorTree,TrafficLightStopHoldsRouteLaneChangesNearIt) {
    Planner p(true);
    EXPECT_EQ(p.tick(0),"route lane change held: stopping at a traffic light; traffic light: stop (red)");
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Idle);
    auto out=planning::stop_output(p.c);
    ASSERT_TRUE(out);
    EXPECT_EQ(out->path_id,uint64_t(p.c.w.lane->path_id));EXPECT_DOUBLE_EQ(out->s,60);EXPECT_EQ(out->reason,1);
    EXPECT_EQ(out->prefab_uid,uid);EXPECT_EQ(out->number,0u);
    // The driver's own signal still changes lanes.
    p.c.w.signal=1;p.c.signal_since=.1;
    EXPECT_EQ(p.tick(.1),"lane change right (driver): signalling; traffic light: stop (red)");
    p.c.w.signal=0;p.tick(.2);p.tick(.3);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Idle);
    // The stop line 194 m ahead (beyond 80 m): the route lane change starts.
    p.c.w.lights[0].s=200;
    EXPECT_EQ(p.tick(.4),"lane change right (route): signalling; traffic light: stop (red)");
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Signal);
    // One that has started moving over carries on when the stop comes within 80 m.
    p.c.w.change_active=1;p.tick(.5);
    ASSERT_EQ(p.c.fsm.state(),LaneChangeFsm::Execute);
    p.c.w.path_s=130;p.tick(.6);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Execute);
    p.c.w.change_active=0;p.c.w.route.clear();p.tick(.7);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Done);
    // Green: no stop, an empty stop point (s NaN).
    p.c.w.lights[0].state=st::green;p.c.w.lights[0].time_remaining_s=16;
    EXPECT_EQ(p.tick(.8),"keep lane; traffic light: go (green)");
    out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_TRUE(std::isnan(out->s));EXPECT_EQ(out->reason,0);EXPECT_EQ(out->prefab_uid,0u);
}

/// @brief 신호 정차 중 추월 금지
TEST(BehaviorTree,TrafficLightStopHoldsOvertaking) {
    Planner p(true);
    p.c.w.route.clear();p.c.w.left=straight_lane(3.5);p.c.overtake_policy="auto";
    p.c.w.lead=true;p.c.w.lead_gap=40;p.c.w.lead_speed=5;            // a slow lead (the virtual stop lead, say)
    for(double t=0;t<10;t+=.1) p.tick(t);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Idle);
    EXPECT_EQ(p.c.decision,"overtake lane change held: stopping at a traffic light; traffic light: stop (red)");
    // Without the stop the overtake starts.
    p.c.w.lights.clear();p.tick(10);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Signal);
    EXPECT_EQ(p.c.fsm.side(),-1);
}

namespace {
// A lane file beside: path_id, start_s (its own arc length origin) and lateral offset.
LanePath side_lane(double y,long long path_id,double start_s) {
    auto lane=straight_lane(y);lane.path_id=path_id;lane.start_s=start_s;
    return lane;
}
TrafficLight event(double s,uint64_t prefab,uint32_t number) {
    TrafficLight l;l.s=s;l.prefab_uid=prefab;l.number=number;
    return l;
}
} // namespace

/// @brief 옆 차로의 같은 신호를 동일한 정지 대상으로 인식
TEST(SignalStop,TheSameStopOnTheLaneFilesBeside) {
    // The followed lane (path 10, s from 0): the red light's stop line at s 106 (x -194).
    auto w=world(st::red,10,10);
    w.lane->path_id=10;
    const auto d=decide(w);
    ASSERT_TRUE(d.stop);
    // Left (path 11, s from 40): the same junction's light 0.5 m further on, another number; one of
    // the same junction 60 m on (another stop line on that lane's way through it); one of another
    // junction 2 m away.
    w.left=side_lane(3.5,11,40);
    w.left_lights={event(40+106.5,uid,3),event(40+166,uid,0),event(40+108,0x1234,0)};
    // Right (path 12, s from 0): the same junction, but 40 m away (not the same approach).
    w.right=side_lane(-3.5,12,0);
    w.right_lights={event(146,uid,0)};
    const planning::SignalStopSettings settings;
    auto lines=planning::side_stop_lines(w,d,settings);
    ASSERT_EQ(lines.size(),1u);
    EXPECT_EQ(lines[0].path_id,11u);EXPECT_DOUBLE_EQ(lines[0].s,146.5);EXPECT_EQ(lines[0].side,-1);EXPECT_EQ(lines[0].number,3u);
    // Within 25 m on the right: both.
    w.right_lights={event(110,uid,1)};
    lines=planning::side_stop_lines(w,d,settings);
    ASSERT_EQ(lines.size(),2u);
    EXPECT_EQ(lines[1].path_id,12u);EXPECT_DOUBLE_EQ(lines[1].s,110);EXPECT_EQ(lines[1].side,1);
    // No stop (green): nothing; no side lights: nothing.
    EXPECT_TRUE(planning::side_stop_lines(w,decide(world(st::green,16,10)),settings).empty());
    w.left_lights.clear();w.right_lights.clear();
    EXPECT_TRUE(planning::side_stop_lines(w,d,settings).empty());
}

/// @brief 옆 차로 파일로 전환해도 정지 위치 전달
TEST(BehaviorTree,TrafficLightStopPublishedOnTheLaneFilesBeside) {
    Planner p(true);
    p.c.w.route.clear();
    p.c.w.lane->path_id=10;
    p.c.w.right=side_lane(-3.5,12,100);p.c.w.right_lights={event(100+59.2,uid,2)};
    p.c.w.left=side_lane(3.5,11,0);p.c.w.left_lights={event(61,uid,5)};
    p.tick(0);
    auto out=planning::stop_output(p.c);
    ASSERT_TRUE(out);
    EXPECT_EQ(out->path_id,10u);EXPECT_DOUBLE_EQ(out->s,60);EXPECT_EQ(out->number,0u);       // as before
    ASSERT_EQ(out->other_path_id.size(),2u);ASSERT_EQ(out->other_s.size(),2u);
    EXPECT_EQ(out->other_path_id[0],11u);EXPECT_DOUBLE_EQ(out->other_s[0],61);
    EXPECT_EQ(out->other_path_id[1],12u);EXPECT_DOUBLE_EQ(out->other_s[1],159.2);
    // Green: no stop, no other entries.
    p.c.w.lights[0].state=st::green;p.c.w.lights[0].time_remaining_s=16;
    p.tick(.1);
    out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_TRUE(std::isnan(out->s));EXPECT_TRUE(out->other_path_id.empty());EXPECT_TRUE(out->other_s.empty());
    // Signals off: nothing at all.
    Planner q(false);q.c.w.left=p.c.w.left;q.c.w.left_lights=p.c.w.left_lights;q.tick(0);
    EXPECT_FALSE(planning::stop_output(q.c));
}

/// @brief 게임에 없는 프로필 전용 신호 구분
TEST(TrafficLightEvent,AUseProfileLightIsNotInTheGame) {
    // The provider found no profile slot for the number: the game spawns no semaphore for it.
    const auto e=nlohmann::json::parse(R"({"type":"traffic_light","s":12,"prefab":"4df141890370001","semaphore":15,"semaphore_type":"UseProfile","descriptor_type":"UseProfile","profile":"ab_toll"})");
    EXPECT_FALSE(planning::traffic_light_event(e));
    auto other=e;other["semaphore_type"]="TrafficLightMajor";
    EXPECT_TRUE(planning::traffic_light_event(other));
}

/// @brief 탐색 범위에 들어왔지만 목록에 없는 신호 처리
TEST(SignalStop,ALightWithoutAnEntryInRangeIsNotInTheGame) {
    // Fresh topic, no entry with the key, the stop line 25 m ahead of the bumper: no stop.
    auto w=world(st::red,10,5);w.lights[0].known=false;w.lights[0].s=6+25;
    auto d=decide(w);
    EXPECT_FALSE(d.stop);EXPECT_TRUE(d.light);EXPECT_EQ(d.reason,"not in the game");EXPECT_FALSE(d.listed);
    // P1-8: within the whole 250 m range (the game lists its lights from 400 m out). The replay's two
    // stops: 133.1 m at 60.5 km/h (1.08 m/s^2) and 76.0 m at 53.5 km/h (1.49 m/s^2), "state unknown".
    EXPECT_DOUBLE_EQ(planning::SignalStopSettings{}.absent_near_m,250);
    for(const auto& [ahead,kmh]:std::vector<std::pair<double,double>>{{133.1,60.5},{76.0,53.5},{249,90}}) {
        w=world(st::red,10,kmh/3.6);w.lights[0].known=false;w.lights[0].s=6+ahead;
        d=decide(w);
        EXPECT_FALSE(d.stop)<<ahead;EXPECT_EQ(d.reason,"not in the game")<<ahead;
    }
    // It releases a stop held for that light, decided while the topic was stale (10 m/s, 38 m: 1.32 m/s^2).
    w=world(st::red,10,10);w.lights[0].known=false;w.lights[0].s=6+40;w.semaphores_age_s=.6;
    d=decide(w);ASSERT_TRUE(d.stop);EXPECT_EQ(d.reason,"state unknown, can stop");
    w.semaphores_age_s=.05;w.path_s=1;d=decide(w,d);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"not in the game");
    // A stale topic changes nothing: the unknown rule, also within 30 m (5 m/s, 23 m: 0.54 m/s^2).
    w=world(st::red,10,5);w.lights[0].known=false;w.lights[0].s=6+25;w.semaphores_age_s=.6;
    d=decide(w);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"state unknown, can stop");
    // A message that is no list (not available, misaligned arrays: the node's reach 0): unknown.
    w=world(st::red,10,5);w.lights[0].known=false;w.lights[0].s=6+25;w.semaphores_reach_m=0;
    EXPECT_EQ(decide(w).reason,"state unknown, can stop");
    // A known light that close is decided by its state.
    w=world(st::red,10,5);w.lights[0].s=6+25;
    EXPECT_EQ(decide(w).reason,"red");
    // The old 30 m (signal_absent_near_m): beyond it the unknown rule as before.
    planning::SignalStopSettings old;old.absent_near_m=30;
    w=world(st::red,10,60.5/3.6);w.lights[0].known=false;w.lights[0].s=6+133.1;
    d=planning::signal_stop(w,old,{});
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"state unknown, can stop");EXPECT_NEAR(d.decel_mps2,1.08,.01);
}

// A light the game listed on this approach and that then drops out of a fresh list is not one the game
// does not have: its state is unknown (a stop held for its red stays).
/// @brief 이전에 관측한 신호가 누락되면 처음부터 없던 신호와 구별
TEST(SignalStop,ALightOnceListedIsNotTakenForAnAbsentOne) {
    auto w=world(st::red,10,10);
    auto d=decide(w);ASSERT_TRUE(d.stop);EXPECT_TRUE(d.listed);
    w.lights[0].known=false;w.path_s=20;d=decide(w,d);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"state unknown, stopping until green");EXPECT_TRUE(d.listed);
    // Without a stop held (green when listed): the unknown rule (10 m/s, 80 m: after the reaction 0.69 m/s^2, not needed yet).
    w=world(st::green,30,10);d=decide(w);ASSERT_FALSE(d.stop);EXPECT_TRUE(d.listed);
    w.lights[0].known=false;w.path_s=20;d=decide(w,d);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"state unknown, not needed yet");
    w.speed=14;d=decide(w,d);                                            // 196 / 139.2 = 1.41 m/s^2
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"state unknown, can stop");
    // Another light: no memory carried over.
    w.lights[0].number=1;d=decide(w,d);
    EXPECT_EQ(d.reason,"not in the game");
}

/// @brief 멀리 있는 미확인 신호는 감속이 필요한 시점까지 대기
TEST(SignalStop,AFarUnknownLightWaitsUntilAStopIsNeeded) {
    // A stale topic, 98 m, after the reaction: 10 m/s needs 0.54 m/s^2 (below 1.0: not yet), 20 m/s 2.33
    // (stop), 25 m/s 3.77 (too close).
    auto w=world(st::green,10,10);w.semaphores_age_s=.6;
    auto d=decide(w);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"state unknown, not needed yet");
    w.speed=14.5;EXPECT_EQ(decide(w).reason,"state unknown, can stop");   // 210.25 / 178.6 = 1.18
    w.speed=20;EXPECT_EQ(decide(w).reason,"state unknown, can stop");
    w.speed=25;EXPECT_EQ(decide(w).reason,"state unknown, too close to stop");
    // Within unknown_wait_far_m (30 m, the old absent_near_m), no wait: 5 m/s, 23 m, after the reaction 0.63 m/s^2.
    EXPECT_DOUBLE_EQ(planning::SignalStopSettings{}.unknown_wait_far_m,30);
    w=world(st::green,10,5);w.semaphores_age_s=.6;w.lights[0].s=6+25;
    EXPECT_EQ(decide(w).reason,"state unknown, can stop");
    // A fresh topic whose full list does not reach the light: the same bands.
    w=world(st::green,10,10);w.lights[0].known=false;w.semaphores_reach_m=50;
    EXPECT_EQ(decide(w).reason,"state unknown, not needed yet");
    // A stop held for the light stays, however low the deceleration now.
    w=world(st::green,10,20);w.lights[0].known=false;w.semaphores_age_s=.6;
    d=decide(w);ASSERT_TRUE(d.stop);
    w.speed=5;d=decide(w,d);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"state unknown, stopping until green");
    // Once the game lists it: its state decides (asleep: no stop).
    w.semaphores_age_s=.05;w.lights[0].known=true;w.lights[0].state=st::asleep;
    EXPECT_FALSE(decide(w,d).stop);
    EXPECT_DOUBLE_EQ(planning::SignalStopSettings{}.unknown_wait_decel_mps2,1.0);
}

// Amber 98 m ahead (with the margin) at 20 m/s needs 400 / (2 * 86) = 2.33 m/s^2 after the reaction. A 20 t
// rig (and one of 40 t) stops as before. The 80 t cargo rig of 112 t (a 12 t truck, a 20 t special transport lowbed)
// reaches about 9.6 * 0.257 * 86.6 / 112 = 1.9 m/s^2 at full brake at this speed (the 86.6 t rig's
// measured gain over the 20.3 t brake map, its brake force fixed): it goes.
/// @brief 중량 차량이 정지할 수 없는 황색 신호에서 진행 판단
TEST(SignalStop,AmberGoesWhenTheHeavyRigCannotStop) {
    for(const double rig:{20000.0,40000.0}) {
        auto w=world(st::amber_to_red,2,20);w.brake_factor=rig_brake_factor(rig);
        const auto d=decide(w);
        EXPECT_TRUE(d.stop) << rig;EXPECT_EQ(d.reason,"amber, can stop");
    }
    auto w=world(st::amber_to_red,2,20);w.brake_factor=rig_brake_factor(11967+20000+80000);
    const auto d=decide(w);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"amber, too close to stop");
    // At 11 m/s (121 / 182.8 = 0.66 m/s^2) it stops.
    w.speed=11;EXPECT_TRUE(decide(w).stop);
}
