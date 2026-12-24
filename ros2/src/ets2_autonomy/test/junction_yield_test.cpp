/// 검증 수준: 통합 시험
/// @covers ../src/planning/junction_yield.hpp
/// @covers ../src/planning/junction_yield.cpp
/// @covers ../src/planning/behavior.hpp
// Junctions in the planner without ROS: the junction and conflict events (contract C3, docs/39) and
// their traffic lights (planning/world.hpp), the yield decision and the turn signal for a junction
// (planning/junction_yield.hpp), the yield among the stops (behavior.hpp's stop_output) and the
// behavior tree with it (config/behavior.xml).
#include "planning/behavior.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <numbers>
#include <vector>

using planning::Conflict;
using planning::ConflictFlow;
using planning::Junction;
using planning::LaneChangeFsm;
using planning::YieldDecision;

namespace {
constexpr uint64_t junction_uid=0x04ba11321f870001ULL,light_uid=0x057be2c3c76b0001ULL;
constexpr double pi=std::numbers::pi;
// A straight lane along x from 0 to 1200 m at y: its local arc length is x.
LanePath lane_at(double y,long long path_id=1,double start_s=0) {
    std::vector<std::array<double,2>> xy;
    for(double x=0;x<=1200;x+=5) xy.push_back({x,y});
    LanePath lane(xy,3.5);lane.path_id=path_id;lane.start_s=start_s;
    return lane;
}
// A line from (x0, y0) to (x1, y1), points about 3 m apart (the provider's spacing).
std::vector<std::array<double,2>> line(double x0,double y0,double x1,double y1) {
    std::vector<std::array<double,2>> out;
    const int n=int(std::ceil(std::hypot(x1-x0,y1-y0)/3));
    for(int i=0;i<=n;++i) out.push_back({x0+(x1-x0)*i/n,y0+(y1-y0)*i/n});
    return out;
}
Junction junction(double s,double s_end,double stop_line,uint64_t uid=junction_uid,double turn=-89.5) {
    Junction j;j.s=s;j.s_end=s_end;j.stop_line_s=stop_line;j.prefab_uid=uid;j.turn_deg=turn;j.priority=5;
    return j;
}
// The other flow crossing at x = s from the right (going +y): its approach from 80 m out.
Conflict crossing(double s,int other_priority,int own=5,uint64_t uid=junction_uid) {
    Conflict c;c.s=s;c.prefab_uid=uid;c.kind="cross";c.radius_m=6;c.own_priority=own;
    ConflictFlow f;f.priority=other_priority;f.approach=line(s,-80,s,0);
    c.others.push_back(f);
    return c;
}
// A vehicle on that flow `left` m before the conflict point at x (heading +y).
TrafficObject crosser(uint64_t id,double x,double left,double speed,double length=4.5) {return {id,x,-left,pi/2,speed,length,2};}
// The truck at x = path_s on the lane (front bumper 6 m ahead, rear end 15 m behind), 10 m/s held (the
// set speed): its zone interval at the conflict (115, radius 6) is (112 - path_s - 6) / 10 to
// (118 - path_s + 15) / 10. A junction from 100 to 130 with its stop line at 98, one crossing at 115
// with a priority 12 flow over our 5.
planning::World world(double path_s=0) {
    planning::World w;
    w.lane=lane_at(0);w.path_s=path_s;w.x=path_s;w.gap_front_m=6;w.gap_rear_m=15;
    w.speed=w.set_speed=10;w.acc=w.lcc=true;w.semaphores_age_s=.05;
    w.junctions={junction(100,130,98)};
    w.conflicts={crossing(115,12)};
    return w;
}
// The overlap rule as it was before the courtesy at crossings and the margin's cap (the tests of that rule).
planning::YieldSettings overlap_rule() {
    planning::YieldSettings s;s.cross_follow=false;s.margin_max_s=INFINITY;s.standing_timeout_s=INFINITY;
    return s;
}
YieldDecision decide(const planning::World& w,const YieldDecision& previous={}) {
    return planning::junction_yield(w,overlap_rule(),previous);
}
} // namespace

/// @brief 결제 후 먼 합류에 양보할 때 정지선이 범퍼와 함께 이동하지 않는다.
TEST(JunctionYield,TollDepartureWaitsBeforeTheConflict) {
    auto w=world(130);
    w.speed=w.set_speed=4;
    w.junctions={junction(100,230,98)};
    w.conflicts={crossing(180,13,13)};
    w.objects={crosser(7,180,65,7)};
    planning::Barrier booth;
    booth.s=120;booth.prefab_uid=junction_uid;booth.semaphore_type="BarrierManualTimed";
    w.barriers.push_back(booth);
    const auto first=decide(w);
    ASSERT_TRUE(first.stop);
    EXPECT_DOUBLE_EQ(first.s,177);
    w.path_s=w.x=131;
    const auto next=decide(w,first);
    ASSERT_TRUE(next.stop);
    EXPECT_DOUBLE_EQ(next.s,first.s);
}

/// @brief 지도에서 교차로 진입 구간과 충돌 지점 추출
TEST(JunctionEvents,ParseTheProvidersEvents) {
    const auto events=nlohmann::json::parse(R"([
        {"type":"junction","s":281.2,"s_end":309.8,"prefab":"4ba11321f870001","turn_deg":-89.5,"priority":10,
         "blinkers":[{"s":281.2,"s_end":309.8,"side":"right"},{"s":1,"s_end":2,"side":"up"},{"s":3,"side":"left"}],"stop_line_s":280.4},
        {"type":"junction","s":400,"s_end":410,"prefab":"4ba11321f870001","turn_deg":0.4,"priority":0,"blinkers":[],"stop_line_s":null},
        {"type":"conflict","s":296.4,"prefab":"4ba11321f870001","kind":"cross","radius_m":7.3,"own_priority":10,
         "others":[{"priority":12,"curve":33,"signal":{"prefab":"57be2c3c76b0001","semaphore":1},"approach":[[1,2],[3,4],[5,6]],"approach_m":5.66,"in_prefab_m":2},
                   {"priority":4,"curve":34,"signal":null,"approach":[[1,2],[3,4]]},
                   {"priority":6,"curve":35,"signal":null,"approach":[[1,2]]},
                   {"priority":6,"curve":36,"signal":{"prefab":"zz","semaphore":1},"approach":[[1,2],["x",4]]}]},
        {"type":"junction","s":"no","s_end":1,"prefab":"4ba11321f870001"},
        {"type":"conflict","s":5,"prefab":"not hex"},
        {"type":"traffic_light","s":10,"prefab":"57be2c3c76b0001","semaphore":0}])");
    std::vector<Junction> junctions;std::vector<Conflict> conflicts;
    for(const auto& e:events) {
        if(auto j=planning::junction_event(e)) junctions.push_back(*j);
        if(auto c=planning::conflict_event(e)) conflicts.push_back(*c);
    }
    ASSERT_EQ(junctions.size(),2u);ASSERT_EQ(conflicts.size(),1u);
    const auto& j=junctions[0];
    EXPECT_DOUBLE_EQ(j.s,281.2);EXPECT_DOUBLE_EQ(j.s_end,309.8);EXPECT_EQ(j.prefab_uid,junction_uid);
    EXPECT_DOUBLE_EQ(j.turn_deg,-89.5);EXPECT_EQ(j.priority,10);EXPECT_DOUBLE_EQ(j.stop_line_s,280.4);EXPECT_DOUBLE_EQ(j.stop_s(),280.4);
    ASSERT_EQ(j.blinkers.size(),1u);                                   // "up" and the one without s_end left out
    EXPECT_EQ(j.blinkers[0].side,1);EXPECT_DOUBLE_EQ(j.blinkers[0].s,281.2);EXPECT_DOUBLE_EQ(j.blinkers[0].s_end,309.8);
    EXPECT_TRUE(std::isnan(junctions[1].stop_line_s));EXPECT_DOUBLE_EQ(junctions[1].stop_s(),400);
    const auto& c=conflicts[0];
    EXPECT_DOUBLE_EQ(c.s,296.4);EXPECT_EQ(c.prefab_uid,junction_uid);EXPECT_EQ(c.kind,"cross");EXPECT_DOUBLE_EQ(c.radius_m,7.3);EXPECT_EQ(c.own_priority,10);
    ASSERT_EQ(c.others.size(),2u);                                     // one point, a bad point: left out
    EXPECT_EQ(c.others[0].priority,12);EXPECT_TRUE(c.others[0].signal);EXPECT_EQ(c.others[0].signal_prefab_uid,light_uid);EXPECT_EQ(c.others[0].signal_number,1u);
    ASSERT_EQ(c.others[0].approach.size(),3u);EXPECT_DOUBLE_EQ(c.others[0].approach[2][1],6);
    EXPECT_FALSE(c.others[1].signal);EXPECT_EQ(c.others[1].priority,4);
    // The flows' lights joined by key; others unknown.
    std::vector<planning::SemaphoreEntry> entries(2);
    entries[0].prefab_uid=light_uid;entries[0].number=0;entries[0].state=8;
    entries[1].prefab_uid=light_uid;entries[1].number=1;entries[1].state=2;
    planning::join_conflict_signals(conflicts,entries);
    EXPECT_TRUE(conflicts[0].others[0].signal_known);EXPECT_EQ(conflicts[0].others[0].signal_state,2u);
    EXPECT_FALSE(conflicts[0].others[1].signal_known);
    planning::join_conflict_signals(conflicts,{});
    EXPECT_FALSE(conflicts[0].others[0].signal_known);
}

/// @brief 통과 시간이 겹치면 우선순위가 높은 차량에 양보
TEST(JunctionYield,GivesWayToAHigherPriorityFlowWhenTheTimesOverlap) {
    // Ours: 10.6 to 13.3 s. Theirs at 7 m/s from 70 m: 9.25 to 10.75 s, within the 2 s margin.
    auto w=world();
    w.objects={crosser(7,115,70,7)};
    auto d=decide(w);
    EXPECT_TRUE(d.stop);EXPECT_TRUE(d.junction);
    EXPECT_DOUBLE_EQ(d.s,98);EXPECT_DOUBLE_EQ(d.distance_m,92);EXPECT_EQ(d.prefab_uid,junction_uid);
    EXPECT_EQ(d.reason,"a vehicle with priority 12 over our 5");EXPECT_EQ(d.vehicle,7u);
    EXPECT_NEAR(d.ours_in,10.6,1e-6);EXPECT_NEAR(d.ours_out,13.3,1e-6);
    EXPECT_NEAR(d.theirs_in,9.25,1e-3);EXPECT_NEAR(d.theirs_out,10.75,1e-3);
    // At 14 m/s it is through by 5.4 s, before ours less the margin (8.6 s): go.
    w.objects={crosser(7,115,70,14)};
    d=decide(w);
    EXPECT_FALSE(d.stop);EXPECT_TRUE(d.junction);EXPECT_EQ(d.reason,"clear");
    // Arriving 12.5 s after ours ends (from 70 m at 2.5 m/s: 25.9 s): go.
    w.objects={crosser(7,115,70,2.5)};
    EXPECT_FALSE(decide(w).stop);
    // A flow below ours: not watched.
    w=world();w.conflicts={crossing(115,4)};w.objects={crosser(7,115,70,7)};
    d=decide(w);
    EXPECT_FALSE(d.stop);EXPECT_TRUE(d.junction);EXPECT_EQ(d.reason,"our priority");
    // Beyond the range (the conflict 154 m ahead of the front bumper): not watched.
    w=world();w.path_s=w.x=-45;w.objects={crosser(7,115,70,7)};
    EXPECT_FALSE(decide(w).junction);
    // Off the approach (3 m beside it) or going the other way: not on that flow.
    w=world();w.objects={{7,118,-70,pi/2,7,4.5,2}};
    EXPECT_FALSE(decide(w).stop);
    w.objects={{7,115,-70,-pi/2,7,4.5,2}};
    EXPECT_FALSE(decide(w).stop);
    // On another level (a bridge 8 m up): not on that flow.
    w.objects={crosser(7,115,70,7)};w.objects[0].z=9;w.objects[0].height=3;
    EXPECT_FALSE(decide(w).stop);
    // The truck starting from standstill (P1-13: 0.75 s, then 0.7 m/s^2 to 20 m/s): in at 18.15 s, out
    // at 20.24 s; theirs at 4.5 m/s from 70 m, 14.4 to 16.7 s, within the margin (3.9 s at 14.4 s).
    w=world();w.speed=0;w.set_speed=20;w.objects={crosser(7,115,70,4.5)};
    d=decide(w);
    EXPECT_TRUE(d.stop);
    EXPECT_NEAR(d.ours_in,.75+std::sqrt(2*106/.7),.01);EXPECT_NEAR(d.ours_out,.75+std::sqrt(2*133/.7),.01);
}

/// @brief 우선순위가 같을 때 도착 순서 적용
TEST(JunctionYield,EqualPriorityFirstComeFirstServed) {
    auto w=world();w.conflicts={crossing(115,5)};
    w.objects={crosser(7,115,70,7)};                                   // in at 9.25 s, before ours (10.6 s)
    auto d=decide(w);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"a vehicle that arrives first, equal priority 5");
    w.objects={crosser(7,115,70,5.5)};                                 // in at 11.8 s: the truck first
    d=decide(w);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"clear");
    // Its stopped vehicles are not counted (they wait for the truck).
    w=world(60);w.conflicts={crossing(115,5)};w.objects={crosser(7,115,10,0)};
    EXPECT_FALSE(decide(w).stop);
}

/// @brief 적색 신호로 차단된 접근 차량 제외
TEST(JunctionYield,ARedLightEmptiesTheFlow) {
    auto w=world();
    w.conflicts[0].others[0].signal=true;w.conflicts[0].others[0].signal_prefab_uid=light_uid;w.conflicts[0].others[0].signal_number=2;
    w.objects={crosser(7,115,70,7)};
    const auto with_state=[&](uint32_t state) {
        planning::SemaphoreEntry e;e.prefab_uid=light_uid;e.number=2;e.state=state;
        planning::join_conflict_signals(w.conflicts,{e});
        return decide(w);
    };
    namespace st=planning::signal_state;
    auto d=with_state(st::red);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"clear");
    EXPECT_FALSE(with_state(st::amber_to_green).stop);                 // red-amber
    EXPECT_TRUE(with_state(st::green).stop);
    EXPECT_TRUE(with_state(st::amber_to_red).stop);
    // A stale state is no state: the moving vehicle counts.
    with_state(st::red);w.semaphores_age_s=.6;
    EXPECT_TRUE(decide(w).stop);
    // No entry: the same.
    w.semaphores_age_s=.05;planning::join_conflict_signals(w.conflicts,{});
    EXPECT_TRUE(decide(w).stop);
}

/// @brief 정차한 차량의 대기와 출발 가능성 구분
TEST(JunctionYield,StoppedVehiclesWaitingOrAboutToGo) {
    // The truck 60 m on: its interval 4.6 to 7.3 s.
    auto w=world(60);
    w.objects={crosser(7,115,25,0)};                                   // 19.75 m from the zone: waiting
    auto d=decide(w);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"clear");
    w.objects={crosser(7,115,15,0)};                                   // 9.75 m: it may go now (1.5 m/s^2)
    d=decide(w);
    EXPECT_TRUE(d.stop);
    EXPECT_NEAR(d.theirs_in,std::sqrt(2*9.75/1.5),1e-6);EXPECT_NEAR(d.theirs_out,std::sqrt(2*20.25/1.5),1e-6);
    // In a flow with a light whose state is not known: it waits at the light.
    w.conflicts[0].others[0].signal=true;w.conflicts[0].others[0].signal_prefab_uid=light_uid;
    EXPECT_FALSE(decide(w).stop);
    // A parked vehicle there is no traffic.
    w=world(60);w.objects={crosser(9,115,15,0)};
    EXPECT_TRUE(decide(w).stop);
    w.parked={9};
    EXPECT_FALSE(decide(w).stop);
}

/// @brief 트랙터와 연결된 트레일러를 함께 이동시켜 점유 시간 계산
TEST(JunctionYield,AnAiTrailerMovesWithItsTractor) {
    auto w=world(60);                                                  // ours 4.6 to 7.3 s
    // The tractor (6 m) past the conflict point, 10 m/s; its trailer (13.6 m, its own speed 0 in the
    // message) still straddling the zone: through at 1.41 s with the tractor's speed.
    w.objects={{20,115,6,pi/2,10,6,2.5},{21,115,-4.3,pi/2,0,13.6,2.55,NAN,NAN,20}};
    auto d=decide(w);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"clear");
    // The trailer alone (its tractor not in the list): its own speed 0, in the zone: it may go now. The
    // vehicle given way to is its combination's (the tractor's id).
    w.objects={{21,115,-4.3,pi/2,0,13.6,2.55,NAN,NAN,20}};
    d=decide(w);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.vehicle,20u);
    // A tractor coming at 10 m/s, its trailer behind: the combination's rear end leaves at 6.01 s.
    w.objects={{20,115,-40,pi/2,10,6,2.5},{21,115,-50.3,pi/2,10,13.6,2.55,NAN,NAN,20}};
    d=decide(w);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.vehicle,20u);
    EXPECT_NEAR(d.theirs_in,3.4,1e-3);EXPECT_NEAR(d.theirs_out,6.01,1e-3);
    // The tractor alone counts its trailers' length behind it (59.6 m: 5.96 s).
    w.objects={{20,115,-40,pi/2,10,6,2.5},{21,115,-200,pi/2,10,13.6,2.55,NAN,NAN,20}};
    d=decide(w);
    EXPECT_NEAR(d.theirs_out,5.96,1e-3);
    // A parked trailer behind a parked tractor: nothing.
    w.objects={{30,115,-12,pi/2,0,6,2.5},{31,115,-22,pi/2,0,13.6,2.55,NAN,NAN,30}};w.parked={30,31};
    EXPECT_FALSE(decide(w).stop);
}

/// @brief 고속도로 합류를 교차로 정지 대상으로 처리하지 않음
TEST(JunctionYield,MotorwayMergesAreNotStops) {
    // The other flow merging from the right at about 10 degrees into the conflict point at 115.
    auto w=world(60);
    w.conflicts[0].kind="merge";w.conflicts[0].others[0].approach=line(36,-14,115,0);
    const double heading=std::atan2(14.0,79.0);
    w.objects={{7,108,-1.24,heading,2,4.5,2}};                          // 7 m before the merge point, 2 m/s
    // An acceleration lane: straight on (5 degrees), the path's left turn signal span.
    w.junctions[0].turn_deg=5;w.junctions[0].blinkers={{100,130,-1}};
    EXPECT_FALSE(decide(w).junction);
    // Two motorway lanes joining: no turn signal, a long zone.
    w.junctions[0].blinkers.clear();w.conflicts[0].radius_m=39.3;
    EXPECT_FALSE(decide(w).junction);
    // Straight across a main road whose turn merges into the exit: short, no turn signal: watched.
    w.conflicts[0].radius_m=6;
    auto d=decide(w);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.vehicle,7u);
    // A junction that turns: watched, whatever the zone.
    w.junctions[0].turn_deg=-25;w.junctions[0].blinkers={{100,130,1}};w.conflicts[0].radius_m=39.3;
    d=decide(w);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.vehicle,7u);
    w.conflicts[0].radius_m=6;
    // A vehicle in the truck's own lane before the zone (its lead), near the approach line too: the
    // truck's own flow, not counted.
    w.objects={{8,108,0,0,4,4.5,2}};
    EXPECT_FALSE(decide(w).stop);
    // A route straight through a roundabout turns 0 degrees too and has the exit's turn signal, but
    // winds: an S of 90 degrees left and back right (20 m radii) from 100 m on.
    std::vector<std::array<double,2>> xy;
    for(double x=0;x<100;x+=1) xy.push_back({x,0});
    for(double a=-pi/2;a<0;a+=.02) xy.push_back({100+20*std::cos(a),20+20*std::sin(a)});
    for(double a=pi;a>pi/2;a-=.02) xy.push_back({140+20*std::cos(a),20+20*std::sin(a)});
    for(double x=140;x<=600;x+=1) xy.push_back({x,40});
    const LanePath s_lane(xy,3.5);
    auto j=junction(95,170,NAN,junction_uid,0);j.blinkers={{150,170,1}};
    // 180 degrees, less what the lane's smoothing (a quadratic over +-8 m) takes off the S's peak.
    EXPECT_NEAR(planning::yield_detail::winding_deg(s_lane,j),170,10);
    EXPECT_NEAR(planning::yield_detail::winding_deg(lane_at(0),j),0,1e-6);
    Conflict merge;merge.kind="merge";merge.radius_m=7.4;
    EXPECT_FALSE(planning::yield_detail::on_ramp_merge(s_lane,j,merge,{}));
    EXPECT_TRUE(planning::yield_detail::on_ramp_merge(lane_at(0),j,merge,{}));
    merge.kind="cross";
    EXPECT_FALSE(planning::yield_detail::on_ramp_merge(lane_at(0),j,merge,{}));
}

/// @brief 정지 위치를 지난 뒤 이미 결정한 통과 유지
TEST(JunctionYield,CommittedOncePastTheStopPosition) {
    auto w=world(60);w.objects={crosser(7,115,15,0)};
    const auto held=decide(w);
    ASSERT_TRUE(held.stop);
    w.path_s=w.x=92.5;                                                 // front bumper 0.5 m past the line
    auto d=decide(w,held);
    EXPECT_FALSE(d.stop);EXPECT_FALSE(d.junction);
    // Without a stop line: the prefab's entry (100).
    w=world(60);w.junctions[0].stop_line_s=NAN;w.objects={crosser(7,115,15,0)};
    d=decide(w);
    EXPECT_TRUE(d.stop);EXPECT_DOUBLE_EQ(d.s,100);
    w.path_s=w.x=94.5;
    EXPECT_FALSE(decide(w,d).junction);
    // A conflict outside every junction's span of its prefab: no stop position, not watched.
    w=world(60);w.junctions[0].s_end=110;w.objects={crosser(7,115,15,0)};
    EXPECT_FALSE(decide(w).junction);
}

/// @brief 점유 시간이 겹치지 않는 상태가 주행 중 1.5초 이어지면 양보 해제
TEST(JunctionYield,ReleasedOnceTheOverlapStaysGone) {
    auto w=world(60);w.t=10;w.objects={crosser(7,115,15,0)};
    auto d=decide(w);
    ASSERT_TRUE(d.stop);
    w.objects.clear();w.t=10.1;
    d=decide(w,d);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"clearing");EXPECT_DOUBLE_EQ(d.clear_since,10.1);
    w.t=11.5;d=decide(w,d);
    EXPECT_TRUE(d.stop);
    w.t=11.7;d=decide(w,d);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"clear");
    // Another vehicle while clearing: held again, the clearing time gone.
    w=world(60);w.t=0;w.objects={crosser(7,115,15,0)};
    d=decide(w);w.objects.clear();w.t=.1;d=decide(w,d);
    w.objects={crosser(8,115,15,0)};w.t=.2;d=decide(w,d);
    EXPECT_TRUE(d.stop);EXPECT_NE(d.reason,"clearing");EXPECT_TRUE(std::isnan(d.clear_since));
}

/// @brief 멀리 있는 차가 0.8초까지 인식에서 빠져도 달리는 트럭은 양보를 유지한다.
TEST(JunctionYield,AMovingTruckKeepsTheYieldThroughADropout) {
    auto w=world(60);w.t=42.6;w.objects={crosser(7,115,15,0)};
    auto d=decide(w);
    ASSERT_TRUE(d.stop);
    const auto seen=w.objects;
    // The recorded approach at 22:07:42: the vehicle was off its line from 42.7 to 43.3 s and from 43.5 to 44.1 s.
    for(int k=427;k<=442;++k) {
        w.t=k/10.;w.objects=k==434 || k==442?seen:decltype(seen){};
        d=decide(w,d);
        EXPECT_TRUE(d.stop)<<w.t;
    }
    w.objects.clear();
    w.t=44.3;d=decide(w,d);w.t=45.7;d=decide(w,d);
    EXPECT_TRUE(d.stop);
    w.t=45.9;d=decide(w,d);
    EXPECT_FALSE(d.stop);
}

/// @brief 남은 거리에서 정지할 수 없을 때 통과 선택
TEST(JunctionYield,TooCloseToStopGoesThrough) {
    // 20 m/s, the stop line 30 m ahead of the front bumper: 7.1 m/s^2 to stop 2 m before it.
    auto w=world(62);w.speed=w.set_speed=20;
    w.objects={crosser(7,115,30,10)};
    auto d=decide(w);
    EXPECT_FALSE(d.stop);EXPECT_TRUE(d.junction);EXPECT_EQ(d.reason,"too close to stop");
    // At 10 m/s: 1.8 m/s^2, a yield (a vehicle 30 m out at 10 m/s: in 2.5 to 3.5 s, ours from 4.4 s).
    w.speed=w.set_speed=10;w.objects={crosser(7,115,30,10)};
    d=decide(w);
    ASSERT_TRUE(d.stop);
    // A yield taken holds however close.
    w.speed=20;w.objects={crosser(7,115,30,10)};
    EXPECT_TRUE(decide(w,d).stop);
}

// The stopping distance of a late yield: 0.6 s at the truck's speed, then 2.5 m/s^2. The ACC goes to its
// emergency below 2.0 s TTC to the stop point's virtual lead (closing faster than 3 m/s): a line moved to
// 2.5 m/s^2 alone gave TTC v/5 + 5/v, 2.0 s at 5 m/s.
/// @brief 늦게 나타난 양보선에서도 반응 거리 확보
TEST(JunctionYield,ALateYieldLineLeavesTheReactionDistance) {
    // 5 m/s, the front bumper at 92, 6 m before the stop line: 3 + 5 m to stop, the line moved to 92 + 8 + 2.
    auto w=world(86);w.speed=5;w.objects={crosser(7,115,30,7)};
    auto d=decide(w);
    ASSERT_TRUE(d.stop) << d.reason;
    EXPECT_NEAR(d.s,102,1e-9);EXPECT_NEAR(d.distance_m,10,1e-9);
    // The stop point's virtual lead: 10 - 2 + 5 = 13 m ahead of the front bumper, TTC 2.6 s.
    const auto lead=stop_line_lead(d.s-w.path_s,w.gap_front_m,2);
    EXPECT_NEAR(lead.gap,13,1e-9);EXPECT_NEAR(lead.gap/w.speed,2.6,1e-9);
    // Without the reaction: the line at 92 + 5 + 2, gap 10 m, TTC 2.0 s.
    auto no_reaction=overlap_rule();no_reaction.reaction_s=0;
    EXPECT_NEAR(planning::junction_yield(w,no_reaction,{}).s,99,1e-9);
    // 10 m/s with the front bumper at 90: 6 + 20 m to stop, past the zone's start (112): through. At 2.5
    // m/s^2 alone (20 m) it would have stopped at 110.
    w=world(84);w.objects={crosser(7,115,30,7)};
    d=decide(w);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"too close to stop");
    EXPECT_TRUE(planning::junction_yield(w,no_reaction,{}).stop);
    // Past the stop line (front bumper at 99) at 8 m/s: 4.8 + 12.8 m, past the zone: committed. At 2.5 m/s^2
    // alone (12.8 m: 111.8) it would still be watched.
    w=world(93);w.speed=8;w.objects={crosser(7,115,30,7)};
    EXPECT_FALSE(decide(w).junction);
    EXPECT_TRUE(planning::junction_yield(w,no_reaction,{}).junction);
    // Below 1 m/s no reaction distance (the ACC stops within centimetres there).
    planning::YieldSettings s;
    EXPECT_DOUBLE_EQ(planning::yield_detail::stopping_m(s,.9),.9*.9/5);
    EXPECT_DOUBLE_EQ(planning::yield_detail::stopping_m(s,1),.6+.2);
}

/// @brief 오래된 교통 정보를 빈 도로로 오인하지 않음
TEST(JunctionYield,StaleTrafficIsNoEmptyRoad) {
    // Nobody in the list, but the traffic 0.6 s old: a yield at the stop line.
    auto w=world(60);w.traffic_age_s=.6;
    auto d=decide(w);
    EXPECT_TRUE(d.stop);EXPECT_TRUE(d.traffic_unknown);EXPECT_EQ(d.reason,"traffic unknown");
    EXPECT_DOUBLE_EQ(d.s,98);EXPECT_EQ(d.prefab_uid,junction_uid);EXPECT_EQ(d.vehicle,0u);EXPECT_TRUE(std::isnan(d.theirs_in));
    // Never received; at the threshold it is still known.
    w.traffic_age_s=INFINITY;EXPECT_TRUE(decide(w).stop);
    w.traffic_age_s=.5;d=decide(w);
    EXPECT_FALSE(d.stop);EXPECT_FALSE(d.traffic_unknown);EXPECT_EQ(d.reason,"clear");
    // The threshold is a setting.
    w.traffic_age_s=.6;
    planning::YieldSettings later;later.traffic_stale_s=1;
    EXPECT_FALSE(planning::junction_yield(w,later,{}).stop);
    // Equal priority is checked too; a flow below ours is not.
    w=world(60);w.traffic_age_s=.6;w.conflicts={crossing(115,5)};
    EXPECT_TRUE(decide(w).stop);
    w.conflicts={crossing(115,4)};
    d=decide(w);EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"our priority");
    // A flow its fresh red light empties needs no traffic.
    w=world(60);w.traffic_age_s=.6;
    auto& f=w.conflicts[0].others[0];f.signal=true;f.signal_known=true;f.signal_state=planning::signal_state::red;
    d=decide(w);EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"clear");
    w.semaphores_age_s=.6;                                             // a stale light empties nothing
    EXPECT_TRUE(decide(w).stop);
    // Beyond the range, or a motorway merge: nothing to check.
    w=world(-45);w.traffic_age_s=.6;
    EXPECT_FALSE(decide(w).junction);
    w=world(60);w.traffic_age_s=.6;w.conflicts[0].kind="merge";w.conflicts[0].radius_m=39.3;w.junctions[0].turn_deg=5;
    EXPECT_FALSE(decide(w).junction);
}

/// @brief 교통 정보가 없고 정지할 여유도 없는 경우의 진행 판단
TEST(JunctionYield,TrafficUnknownTooCloseToStopGoesThrough) {
    // 20 m/s with the stop line 30 m ahead (7.1 m/s^2): through, as for a vehicle.
    auto w=world(62);w.speed=w.set_speed=20;w.traffic_age_s=.6;
    const auto d=decide(w);
    EXPECT_FALSE(d.stop);EXPECT_TRUE(d.junction);EXPECT_EQ(d.reason,"too close to stop");EXPECT_FALSE(d.traffic_unknown);
}

/// @brief 새 교통 정보가 들어올 때까지 정지 상태 유지
TEST(JunctionYield,TrafficUnknownHeldUntilFreshTrafficSaysGo) {
    auto w=world(60);w.t=10;w.traffic_age_s=.6;
    auto d=decide(w);
    ASSERT_TRUE(d.stop);ASSERT_TRUE(d.traffic_unknown);
    // Taken: it holds however close (no deceleration check).
    w.t=10.1;w.speed=20;d=decide(w,d);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"traffic unknown");
    // Fresh traffic with nobody coming: released at once, no clearing time.
    w.t=10.2;w.speed=10;w.traffic_age_s=.05;d=decide(w,d);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"clear");EXPECT_FALSE(d.traffic_unknown);EXPECT_TRUE(std::isnan(d.clear_since));
    // Stale again, then fresh with a vehicle to give way to: the yield goes on for it, and clears as usual.
    w.t=11;w.traffic_age_s=.6;d=decide(w,d);
    ASSERT_TRUE(d.stop);ASSERT_TRUE(d.traffic_unknown);
    w.t=11.1;w.traffic_age_s=.05;w.objects={crosser(7,115,15,0)};d=decide(w,d);
    EXPECT_TRUE(d.stop);EXPECT_FALSE(d.traffic_unknown);EXPECT_EQ(d.vehicle,7u);
    w.t=11.2;w.objects.clear();d=decide(w,d);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"clearing");
    // A held yield whose traffic goes stale: held as unknown.
    w.t=11.3;w.traffic_age_s=.6;d=decide(w,d);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"traffic unknown");
    // Past the stop position: committed, whatever the traffic.
    w.path_s=w.x=92.5;
    EXPECT_FALSE(decide(w,d).junction);
}

/// @brief 실제로 양보가 필요한 가장 가까운 교차로 선택
TEST(JunctionYield,TheNearestJunctionThatGivesWay) {
    constexpr uint64_t second=0x04ba11321f880001ULL;
    auto w=world(60);
    w.junctions.push_back(junction(150,170,148,second));
    w.conflicts.push_back(crossing(160,12,5,second));
    w.objects={crosser(7,115,15,0),crosser(8,160,15,0)};
    auto d=decide(w);
    ASSERT_TRUE(d.stop);EXPECT_EQ(d.prefab_uid,junction_uid);EXPECT_DOUBLE_EQ(d.s,98);
    // The first clear: the second's (ours there 9.1 to 11.8 s, theirs 7.07 to 10.07 s).
    w.objects={crosser(8,160,30,3.5)};
    d=decide(w);
    ASSERT_TRUE(d.stop);EXPECT_EQ(d.prefab_uid,second);EXPECT_DOUBLE_EQ(d.s,148);EXPECT_EQ(d.vehicle,8u);
    // Both clear: the first is reported.
    w.objects.clear();
    d=decide(w);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.prefab_uid,junction_uid);
}

/// @brief 옆 차로에서도 같은 양보 정지선 식별
TEST(JunctionYield,TheSameStopOnTheLanesBeside) {
    auto w=world(60);w.objects={crosser(7,115,15,0)};
    w.left=lane_at(3.5,2,100);                                         // provider s = x + 100
    w.left_junctions={junction(198,230,197),junction(190,200,195,0x1234)};
    w.right=lane_at(-3.5,3);
    w.right_junctions={junction(400,430,398)};                          // 300 m away: not the same
    const auto d=decide(w);
    const auto lines=planning::yield_side_stop_lines(w,d,planning::YieldSettings{});
    ASSERT_EQ(lines.size(),1u);
    EXPECT_EQ(lines[0].path_id,2u);EXPECT_DOUBLE_EQ(lines[0].s,197);EXPECT_EQ(lines[0].side,-1);
}

/// @brief 교차로 구간 전방 30 m부터 구간 끝까지 방향지시 적용
TEST(JunctionBlinker,FromThirtyMetresBeforeTheSpanToItsEnd) {
    auto w=world();
    w.junctions[0].blinkers={{110,125,1}};
    // The front bumper 6 m ahead of path_s.
    for(const auto& [path_s,side]:std::vector<std::pair<double,int>>{{73.9,0},{74,1},{110,1},{125,1},{125.1,0}}) {
        w.path_s=path_s;
        EXPECT_EQ(planning::junction_blinker(w),side)<<path_s;
    }
    // The first span in path order wins where two windows meet.
    w.junctions.push_back(junction(140,150,NAN));w.junctions[1].blinkers={{140,150,-1}};
    w.path_s=115;EXPECT_EQ(planning::junction_blinker(w),1);
    w.path_s=126;EXPECT_EQ(planning::junction_blinker(w),-1);
}

// P1-8: 3 s at the speed when that is farther than 30 m (30 m alone was 1.3 s at 85 km/h before an
// exit in the 2026-12-01 drive's replay).
/// @brief 속도에 따라 회전 3초 전에 지시등 작동
TEST(JunctionBlinker,ThreeSecondsAheadAtSpeed) {
    auto w=world();
    w.junctions[0].blinkers={{200,230,1}};
    w.speed=85/3.6;                                                    // 3 s: 70.8 m
    w.path_s=200-6-71;EXPECT_EQ(planning::junction_blinker(w),0);
    w.path_s=200-6-70.5;EXPECT_EQ(planning::junction_blinker(w),1);
    w.speed=5;                                                         // 15 m: the 30 m floor
    w.path_s=200-6-30.5;EXPECT_EQ(planning::junction_blinker(w),0);
    w.path_s=200-6-30;EXPECT_EQ(planning::junction_blinker(w),1);
    w.speed=NAN;EXPECT_EQ(planning::junction_blinker(w),1);            // no speed: 30 m
    // The numbers are settings (turn_blinker_before_m, turn_blinker_before_s).
    w.speed=85/3.6;w.path_s=200-6-60;
    EXPECT_EQ(planning::junction_blinker(w,30,2),0);                   // 2 s: 47 m
    EXPECT_EQ(planning::junction_blinker(w,30,3),1);
}

// Once on, the signal holds to the span's end however the speed falls (a truck braking for a red light
// before the exit: the 3 s window shrinks behind it); the stateless window would turn it off.
/// @brief 교차로 구간을 빠져나갈 때까지 지시등 유지
TEST(JunctionBlinker,HeldToTheSpansEnd) {
    auto w=world();
    w.junctions[0].blinkers={{200,230,1}};
    planning::JunctionSignal signal;
    w.speed=85/3.6;w.path_s=200-6-65;
    EXPECT_EQ(signal.update(w),1);
    w.speed=0;w.path_s=200-6-50;                                       // standing 50 m before it
    EXPECT_EQ(planning::junction_blinker(w),0);
    EXPECT_EQ(signal.update(w),1);
    w.path_s=230;EXPECT_EQ(signal.update(w),1);                        // to the end
    w.path_s=230.1;EXPECT_EQ(signal.update(w),0);
    // A new path from the provider (the span's s moved): the hold ends, the window decides again.
    w.path_s=200-6-65;w.speed=85/3.6;ASSERT_EQ(signal.update(w),1);
    w.junctions[0].blinkers={{1200,1230,1}};w.path_s=1200-6-50;w.speed=0;
    EXPECT_EQ(signal.update(w),0);
    // A span of the other side: its own window.
    w.junctions[0].blinkers={{200,230,-1}};w.path_s=200-6-20;
    EXPECT_EQ(signal.update(w),-1);
}

namespace {
// The planner's tree (config/behavior.xml) over a context: ACC and LCC on at 10 m/s, the truck 60 m
// on, a lane to the right that the route wants, the junction and a vehicle that makes it give way.
struct Planner {
    planning::Context c;
    BT::BehaviorTreeFactory factory;
    BT::Tree tree;
    Planner() {
        planning::register_nodes(factory,c);
        tree=factory.createTreeFromFile(ETS2_BEHAVIOR_TREE);
        c.w=world(60);c.w.objects={crosser(7,115,15,0)};
        c.w.right=lane_at(-3.5,2);c.w.route={{500,{1},0}};
    }
    std::string tick(double t) {c.w.t=t;c.begin();tree.tickOnce();c.end();return c.decision;}
};
} // namespace

/// @brief 양보 제어 해제 시 판단만 표시
TEST(BehaviorTree,JunctionYieldShownOnlyWhenOff) {
    Planner p;
    EXPECT_EQ(p.tick(0),"lane change right (route): signalling; junction: yield (a vehicle with priority 12 over our 5) [shown only]");
    EXPECT_FALSE(planning::stop_output(p.c));
}

/// @brief 교차로 양보 결정을 정지 목표로 전달
TEST(BehaviorTree,JunctionYieldIsAStopPoint) {
    Planner p;p.c.yields=true;
    EXPECT_EQ(p.tick(0),"route lane change held: stopping at a junction to give way; junction: yield (a vehicle with priority 12 over our 5)");
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Idle);
    auto out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,4);EXPECT_DOUBLE_EQ(out->s,98);EXPECT_EQ(out->prefab_uid,junction_uid);EXPECT_EQ(out->number,0u);
    EXPECT_EQ(out->path_id,1u);
    // The nearest stop wins: a red light 10 m before the junction's line (22 m from the front bumper at
    // 10 m/s: 2.5 m/s^2, a red the truck stops for).
    p.c.signals=true;
    planning::TrafficLight l;l.s=88;l.prefab_uid=light_uid;l.number=3;l.known=true;l.state=planning::signal_state::red;
    p.c.w.lights={l};
    p.tick(.1);
    out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,1);EXPECT_DOUBLE_EQ(out->s,88);
    p.c.w.lights.clear();p.c.signal_stop={};
    // The vehicle gone: clearing for 1.5 s on the move, then no stop and the route's lane change starts.
    p.c.w.objects.clear();
    p.tick(.2);
    out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,4);
    p.tick(1.8);
    out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_TRUE(std::isnan(out->s));EXPECT_EQ(out->reason,0);
    EXPECT_EQ(p.c.decision,"lane change right (route): signalling; junction: go (clear)");
}

/// @brief 교통 정보가 없을 때 양보 사유와 정지 출력 확인
TEST(BehaviorTree,JunctionYieldWithTrafficUnknown) {
    Planner p;p.c.yields=true;p.c.w.objects.clear();p.c.w.traffic_age_s=INFINITY;
    EXPECT_EQ(p.tick(0),"route lane change held: stopping at a junction to give way; junction: yield (traffic unknown)");
    auto out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,4);EXPECT_DOUBLE_EQ(out->s,98);
    // Fresh traffic, nobody coming: released in the same tick and the route's lane change starts.
    p.c.w.traffic_age_s=.05;
    EXPECT_EQ(p.tick(.1),"lane change right (route): signalling; junction: go (clear)");
    out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_TRUE(std::isnan(out->s));
}

/// @brief 회전 방향에 맞춰 교차로 지시등 전달
TEST(BehaviorTree,TurnSignalForTheJunction) {
    Planner p;p.c.w.route.clear();p.c.w.objects.clear();p.c.commands_signal=true;
    p.c.w.junctions[0].blinkers={{110,125,1}};
    p.c.w.path_s=p.c.w.x=80;
    EXPECT_EQ(p.tick(0),"keep lane; junction: go (clear) [shown only]; turn signal right for the junction [shown only]");
    EXPECT_EQ(planning::turn_signal_command(p.c),0);                   // turn_blinkers off
    p.c.turn_blinkers=true;
    EXPECT_EQ(p.tick(.1),"keep lane; junction: go (clear) [shown only]; turn signal right for the junction");
    EXPECT_EQ(planning::turn_signal_command(p.c),2);EXPECT_EQ(planning::turn_signal(p.c),0);
    // The lever on the right, drive_speed's attribution not there yet: the planner's own, no driver intent.
    p.c.w.signal=1;p.c.w.signal_by=0;p.tick(.2);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Idle);EXPECT_EQ(p.c.want_side,0);
    // Attributed to the assistance: the same.
    p.c.w.signal_by=2;p.tick(.3);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Idle);
    // A lane change of its own comes first (the route wanting the left lane).
    p.c.w.left=lane_at(3.5,3);p.c.w.route={{500,{0},1}};p.c.w.signal=0;p.c.w.signal_by=0;
    p.tick(.4);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Signal);
    EXPECT_EQ(planning::turn_signal_command(p.c),-1);
    // Past the span: no turn signal.
    p.c.w.route.clear();p.tick(.5);p.c.w.path_s=p.c.w.x=126;p.tick(.6);
    EXPECT_EQ(planning::turn_signal_command(p.c),0);
}

// drive_speed's junction speed cap in the yield's timing (YieldSettings::junction_speed_cap, the planner's
// yield_junction_speed_cap; control/junction_speed.hpp): the profile the yield assumes is the one
// drive_speed's cap gives on the same lane (control/junction_turn.hpp), before and in the span; off, the
// old model.
#include "control/junction_turn.hpp"
namespace {
// Straight 100 m along +x, a 90 deg arc of radius r to the right, straight 100 m; points 1.5 m apart.
LanePath right_turn(double r) {
    std::vector<std::array<double,2>> xy;
    const double before=100,arc=r*pi/2,total=before+arc+100;
    for(int k=0;k*1.5<=total+1e-9;++k) {
        const double s=k*1.5;
        if(s<=before) xy.push_back({s,0});
        else if(s<=before+arc) {const double th=(s-before)/r;xy.push_back({before+r*std::sin(th),-(r-r*std::cos(th))});}
        else xy.push_back({before+r,-(r+s-before-arc)});
    }
    LanePath lane(xy,4.5);lane.path_id=1;
    return lane;
}
} // namespace

/// @brief 실제 회전 제한속도를 사용해 교차로 점유 시간 예측
TEST(JunctionYield,PassingSpeedIsDriveSpeedsJunctionCap) {
    const auto lane=right_turn(10);
    const auto j=junction(100,100+5*pi,98);
    // The old margin (2 s flat) and the cap as drive_speed's (no passing fraction): this test is about the
    // passing speed.
    auto off=overlap_rule(),on=overlap_rule();on.junction_speed_cap=true;
    off.margin_s=on.margin_s=2;off.margin_per_s=on.margin_per_s=0;off.passing_fraction=on.passing_fraction=1;
    const double curve=planning::yield_detail::passing_speed(lane,j,off);
    EXPECT_DOUBLE_EQ(curve,planning::yield_detail::passing_speed(lane,j,off.lateral_accel_mps2));   // the old model
    const double capped=planning::yield_detail::passing_speed(lane,j,on);
    EXPECT_LT(capped,curve);
    EXPECT_NEAR(capped,junction_cap(junction_radius(lane,j.s,j.s_end)),1e-12);
    EXPECT_NEAR(capped*3.6,std::sqrt(2.0*10.0)*3.6,.6);                // about 16.1 km/h at R 10 (a 2.0 there)
    // drive_speed's cap on the same lane, the reference point at x: the yield profile's cap there.
    junction_turn::Turns turns;
    LanePath driven=lane;
    const std::vector<junction_turn::Span> spans{{j.s,j.s_end,"4ba11321f870001"}};
    double t_drive=0,v=10;
    for(double x=0;x<j.s_end;x+=.5) {
        driven.progress=x;
        junction_turn::Inputs in;in.cap=true;in.deceleration=on.curve_decel_mps2;
        const auto frame=turns.update(driven,spans,in);
        planning::YieldProfile p;p.cruise=INFINITY;p.curve_from=j.s-x;p.curve_to=j.s_end-x;p.v_curve=capped;p.curve_decel=on.curve_decel_mps2;
        ASSERT_NEAR(p.cap(0),frame.cap,1e-9)<<x;
        // The time to the span's end on drive_speed's cap, from 10 m/s held (no acceleration needed).
        const double next=std::min(10.0,frame.cap);
        t_drive+=.5/((v+std::min(v,next))/2);v=std::min(v,next);
    }
    planning::YieldProfile p;p.v0=10;p.cruise=10;p.curve_from=j.s;p.curve_to=j.s_end;p.v_curve=capped;p.curve_decel=on.curve_decel_mps2;
    // time_to steps 0.5 m and caps at the step's end; the loop above at its start: within one step.
    EXPECT_NEAR(p.time_to(j.s_end),t_drive,.5/capped);
    // The truck's interval at a conflict in the turn (106, zone 103-109) is longer with the cap: a vehicle
    // that comes 2 s after the old model's interval, before the capped one's end, is given way to only
    // with the cap.
    planning::YieldProfile po,pn;
    po.v0=pn.v0=10;po.cruise=pn.cruise=10;po.accel=pn.accel=on.launch_mps2;po.curve_from=pn.curve_from=j.s;po.curve_to=pn.curve_to=j.s_end;
    po.v_curve=curve;pn.v_curve=capped;
    const double out_old=po.time_to(109+15),out_new=pn.time_to(109+15);   // the rear end 15 m behind out of the zone
    ASSERT_GT(out_new,out_old+1);
    const double arrive=(out_old+out_new)/2+2,speed=(75-3-2.25)/arrive;  // its front at the zone then
    auto w=world();
    w.lane=lane;w.junctions={j};w.conflicts={crossing(106,12)};
    w.objects={crosser(7,106,75,speed)};
    const auto old_model=planning::junction_yield(w,off,{});
    const auto with_cap=planning::junction_yield(w,on,{});
    EXPECT_FALSE(old_model.stop);EXPECT_EQ(old_model.reason,"clear");
    EXPECT_TRUE(with_cap.stop);EXPECT_EQ(with_cap.vehicle,7u);
    EXPECT_NEAR(with_cap.ours_out,out_new,1e-9);
}

// P1-12 D: the flow's line (yield_detail::flow_line). Prefab 4cd14de47826a1d4's merge bundle ends two
// flows 7.5 m before the merge point, at the start of the curve that joins: a vehicle turning along that
// curve was off the approach extended straight (its heading 45 degrees off) and the planner said go.
// Here a merge at 115 (radius 10.5, ours 9, theirs 12), the flow coming up from the right along x = 109
// and ending at (109, -6); the curve that joins is a quarter circle of radius 6 to (115, 0).
namespace {
planning::World merge_world(double path_s,std::vector<std::array<double,2>> approach) {
    auto w=world(path_s);
    Conflict c;c.s=115;c.prefab_uid=junction_uid;c.kind="merge";c.radius_m=10.5;c.own_priority=9;
    ConflictFlow f;f.priority=12;f.approach=std::move(approach);c.others.push_back(f);
    w.conflicts={c};
    return w;
}
// On the joining quarter circle (centre (115, -6), radius 6) at the angle a from the centre (180 degrees
// at (109, -6), 90 at (115, 0)), heading along it.
TrafficObject on_arc(uint64_t id,double a_deg,double speed) {
    const double a=a_deg*pi/180;
    return {id,115+6*std::cos(a),-6+6*std::sin(a),a-pi/2,speed,4.5,2};
}
}

/// @brief 충돌 지점 전에 끊긴 접근 경로 연결
TEST(JunctionYield,BridgesAnApproachThatEndsBeforeTheConflictPoint) {
    // The truck 52 m from the stop line at 10 m/s: zone in 6.4 s. A vehicle half way round the joining
    // curve at 2 m/s: in the zone now, out in 5.9 s: overlaps.
    auto w=merge_world(40,line(109,-80,109,-6));
    w.objects={on_arc(7,135,2)};
    // The approach extended straight up x = 109: the vehicle 1.8 m beside it but 45 degrees off it.
    const auto old=planning::on_approach(w.conflicts[0].others[0].approach,w.objects[0].x,w.objects[0].y,20);
    EXPECT_LT(old.d,2.5);EXPECT_LT(std::cos(w.objects[0].yaw-old.heading),std::cos(30*pi/180));
    // The bridge to (115, 0): chord 8.5 m, the arc's bow 1.76 m and its half turn 45 degrees allowed.
    const auto f=planning::yield_detail::flow_line(&*w.lane,{},w.conflicts[0],w.conflicts[0].others[0]);
    EXPECT_NEAR(f.bridge_lateral_m,6*std::sqrt(2.0)/2*std::tan(pi/8),1e-9);EXPECT_NEAR(f.bridge_heading_deg,45,1e-9);
    const auto p=planning::yield_detail::on_flow(f,w.objects[0].x,w.objects[0].y);
    EXPECT_TRUE(p.bridge);EXPECT_NEAR(p.d,1.76,.01);EXPECT_NEAR(p.left,6*std::sqrt(2.0)/2,.05);
    auto d=decide(w);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.vehicle,7u);EXPECT_EQ(d.reason,"a vehicle with priority 12 over our 9");
    // The same with an approach that ends at the merge point along the arc (contract C3): the same answer.
    std::vector<std::array<double,2>> arc=line(109,-80,109,-6);
    for(double a=175;a>=90;a-=5) arc.push_back({115+6*std::cos(a*pi/180),-6+6*std::sin(a*pi/180)});
    auto conforming=merge_world(40,arc);conforming.objects=w.objects;
    EXPECT_TRUE(decide(conforming).stop);
    // Farther round, already in the truck's lane past the merge point going its way: the truck's lead.
    w.objects={{8,118,0,0,1,4.5,2}};
    d=decide(w);EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"clear");
}

/// @brief 회전교차로 순환 차량을 같은 차로 앞차와 구분
TEST(JunctionYield,ACircleFlowComingRoundAlongTheTrucksLaneIsNoLead) {
    // A roundabout's circle flow: its approach runs along the truck's lane past the merge point (x 130 to 160),
    // round (160, -30), (100, -30) and back to the point (115, 0): 30 + 30 + 60 + 33.54 = 153.54 m.
    std::vector<std::array<double,2>> round=line(130,0,160,0);
    for(const auto& piece:{line(160,0,160,-30),line(160,-30,100,-30),line(100,-30,115,0)}) round.insert(round.end(),piece.begin()+1,piece.end());
    auto w=merge_world(40,round);
    // At (145, 0) going +x at 15 m/s: in the truck's lane 30 m past the point, and 138.54 m before it along the flow.
    // Its front reaches the zone in (138.54 - 5.25 - 2.25) / 15 = 8.74 s, its rear leaves it at (138.54 + 7.5) / 15 =
    // 9.74 s; the truck is there 6.375-9.525 s (the world's), margin 2 s: they overlap.
    w.objects={{9,145,0,0,15,4.5,2}};
    auto s=overlap_rule();s.merge_follow=false;
    const auto d=planning::junction_yield(w,s,{});
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.vehicle,9u);
    EXPECT_NEAR(d.theirs_in,(153.541-15-7.5)/15,.01);EXPECT_NEAR(d.theirs_out,(153.541-15+7.5)/15,.01);
    // 3 m past the point (on the flow line's way on along the truck's lane): the truck's lead.
    w.objects={{9,118,0,0,15,4.5,2}};
    EXPECT_FALSE(planning::junction_yield(w,s,{}).stop);
}

/// @brief 짧은 접근 경로를 뒤로 연장해 진입 시각 계산
TEST(JunctionYield,ExtendsAShortApproachBack) {
    // The crossing flow's approach only 20 m (the provider stopped at a prefab without curves): the
    // vehicle 70 m out at 7 m/s (GivesWayToAHigherPriorityFlowWhenTheTimesOverlap's) is on its straight
    // extension back to 80 m.
    auto w=world();
    w.conflicts[0].others[0].approach=line(115,-20,115,0);
    w.objects={crosser(7,115,70,7)};
    auto d=decide(w);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.vehicle,7u);EXPECT_NEAR(d.theirs_in,9.25,1e-3);
    // Off it (another road 5 m to the side): not seen.
    w.objects={crosser(7,120,70,7)};
    EXPECT_FALSE(decide(w).stop);
}

// P1-12 E: the roundabout 57be5087aeb0000 (third drive, 11:09:49): the exit's right turn signal span came
// right after 45 degrees of the circle turning left; 30 m before the span the planner signalled right
// while the truck turned left. Here a lane straight to 100 m, 45 degrees left over 100-112 m, 45 degrees
// right over 112-140 m (the exit), straight on; a right blinker span 120-140 m; 3 m/s (30 m ahead).
/// @brief 반대 방향으로 휘는 차로에서 잘못된 방향지시 방지
TEST(JunctionBlinker,NotWhileTheLaneTurnsTheOtherWay) {
    std::vector<std::array<double,2>> xy;
    double x=-200,y=0,h=0;
    for(double s=-200;s<=600;s+=1) {
        xy.push_back({x,y});
        const double turn=s>=100 && s<112?45.0/12:s>=112 && s<140?-45.0/28:0;
        h+=turn*pi/180;x+=std::cos(h);y+=std::sin(h);
    }
    planning::World w;
    w.lane=LanePath(xy,3.5);w.lane->start_s=-200;w.gap_front_m=6;w.speed=3;
    Junction j=junction(100,140,NAN);j.blinkers={{120,140,1}};w.junctions={j};
    const auto front=[&](double f) {w.path_s=f-6;return planning::junction_blinker(w);};
    EXPECT_EQ(front(91),0);                                            // in the left turn's lead: not yet
    EXPECT_EQ(front(104),0);
    EXPECT_NEAR(planning::blinker_start(w,j.blinkers[0],30),108,1.5);  // 15 degrees of left turn before the span
    EXPECT_EQ(front(110),1);
    EXPECT_EQ(front(125),1);
    // A straight lane before it: 30 m ahead as before.
    std::vector<std::array<double,2>> straight;
    for(double s=-200;s<=600;s+=1) straight.push_back({s,0});
    w.lane=LanePath(straight,3.5);w.lane->start_s=-200;
    EXPECT_EQ(front(89),0);EXPECT_EQ(front(91),1);
    // Against the turn by less than 15 degrees: no change (a road that bends a little).
    std::vector<std::array<double,2>> bend;
    x=-200;y=0;h=0;
    for(double s=-200;s<=600;s+=1) {
        bend.push_back({x,y});
        h+=(s>=95 && s<115?10.0/20:0)*pi/180;x+=std::cos(h);y+=std::sin(h);
    }
    w.lane=LanePath(bend,3.5);w.lane->start_s=-200;
    EXPECT_EQ(front(91),1);
}

// P1-12: a truck creeping to its stop inside the 2 m margin needed an infinite deceleration ("too close
// to stop") for every stop rule; at a stop sign the yield took over, read "go (too close to stop)" with a
// vehicle coming and the city simulator's truck was hit (de-start seed 4: 0.19 m/s).
/// @brief 정지 여유 거리 안에서 서행할 때도 정지 가능성 확인
TEST(JunctionYield,NotTooCloseWhenCreepingInsideTheMargin) {
    EXPECT_DOUBLE_EQ(planning::stop_decel_mps2(10,52,2),100/100.0);    // at speed: to 2 m before it
    EXPECT_EQ(planning::stop_decel_mps2(10,1.5,2),INFINITY);
    EXPECT_NEAR(planning::stop_decel_mps2(.19,1.5,2),.19*.19/3,1e-12);  // creeping: to the stop position
    EXPECT_EQ(planning::stop_decel_mps2(.19,-.5,2),INFINITY);          // past it
    EXPECT_EQ(planning::stop_decel_mps2(.05,-.5,2),0);                 // standing
    EXPECT_TRUE(std::isnan(planning::stop_decel_mps2(1,NAN,2)));
    // The truck's bumper 1.5 m before the stop line (98) at 0.19 m/s, a priority vehicle due: a yield.
    auto w=world(98-1.5-6);w.speed=.19;
    w.objects={crosser(7,115,40,7)};
    auto d=decide(w);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.vehicle,7u);
    // At 2 m/s there (more than 1 m/s: the margin counts) the line is too close, but the truck still stops
    // before the zone (112): decided on the traffic, not "too close" (TooCloseToStopGoesThrough: one that cannot).
    w.speed=2;d=decide(w);
    EXPECT_NE(d.reason,"too close to stop");
}

// The city simulator's drive4-road1 seed 3, roundabout 2f99e818ba0726ba: a yield for a priority 12 vehicle
// on the ring at a merge whose zone starts 8.65 m after the stop line (14.3 m after it, radius 11.3 m). The
// truck's front bumper rolled over the line at 0.80 m/s and was 0.13 m past it at 0.66 m/s, the vehicle
// 28 m from the point at 7.74 m/s; the yield ended there, the truck went into the ring and the vehicle hit
// it 5 s later. Recorded too: holding the yield the truck stood 0.5 m past the line and the vehicle went by.
/// @brief 양보선을 지나도 충돌 구역 전에 정지할 수 있으면 대기 유지
TEST(JunctionYield,HeldPastTheLineWhileItCanStopBeforeTheZone) {
    auto w=world(60);w.conflicts={crossing(112.3,12,6)};w.conflicts[0].radius_m=11.3;
    w.objects={crosser(56,112.3,28,7.74)};
    const auto held=decide(w);
    ASSERT_TRUE(held.stop);ASSERT_DOUBLE_EQ(held.s,98);
    w.path_s=w.x=98.13-6;w.speed=.66;
    auto d=decide(w,held);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.vehicle,56u);
    EXPECT_GT(d.s,98.13);EXPECT_LT(d.s,112.3-11.3/2);                 // ahead of the bumper, before the zone
    // Standing 0.5 m past the line: still yielding, the line not behind the bumper.
    w.path_s=w.x=98.5-6;w.speed=0;
    d=decide(w,d);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.vehicle,56u);EXPECT_GE(d.s,98.5);
    // At 8 m/s there it cannot stop before the zone: committed.
    w.speed=8;
    EXPECT_FALSE(decide(w,d).junction);
}

// The same map, seed 1 (roundabout 2f99e818e2c7253a): the truck stood with its front bumper 3.6 m past the
// stop line, a priority 12 vehicle stood short of the merge zone waiting for it, and both waited out the
// run (583 s). A standing vehicle short of the zone holds the truck before its line, not past it.
/// @brief 양보선과 충돌 구역 사이에 정지한 차량의 대기 판단
TEST(JunctionYield,PastTheLineAStandingVehicleShortOfTheZoneWaits) {
    auto w=world(60);w.conflicts={crossing(112.3,12,6)};w.conflicts[0].radius_m=11.3;
    w.speed=0;w.objects={crosser(38,112.3,12,0)};
    w.path_s=w.x=97-6;
    EXPECT_TRUE(decide(w).stop);
    w.path_s=w.x=101.6-6;
    auto d=decide(w);
    EXPECT_FALSE(d.stop);EXPECT_TRUE(d.junction);
    // One standing in the zone still holds it.
    w.objects={crosser(38,112.3,3,0)};
    EXPECT_TRUE(decide(w).stop);
}

// P1-13: the truck's launch after a yield (YieldProfile's delay). In the fourth drive (2026-12-01) the
// truck with its trailer covered 2, 5, 10, 20, 30 and 40 m from the yield's release in about 3.0, 4.3,
// 6.2, 9.4, 12.5 and 15.5 s (four releases at roundabouts, the junction cap 3.29-3.68 m/s; here 3.37).
// The planner's model (0.8 m/s^2 from the release) said 2.2-13.9 s, 0.75-1.7 s too early; the fitted
// one (0.75 s, then 0.7 m/s^2 to 94 % of the cap) is within 0.3 s.
/// @brief 정차 후 출발하는 차량의 도달 시간을 실측과 비교
TEST(JunctionYield,LaunchFromStandstillAsMeasured) {
    const planning::YieldSettings s;
    planning::YieldProfile p;p.v0=0;p.accel=s.launch_mps2;p.delay=s.launch_delay_s;
    p.curve_from=-1;p.curve_to=1000;p.v_curve=s.passing_fraction*3.37;
    planning::YieldProfile old;old.v0=0;old.accel=.8;old.curve_from=-1;old.curve_to=1000;old.v_curve=3.37;
    const std::vector<std::array<double,2>> real{{2,3.05},{5,4.35},{10,6.24},{20,9.48},{30,12.52},{40,15.5}};
    for(const auto& [d,t]:real) {
        EXPECT_NEAR(p.time_to(d),t,.3)<<d;
        EXPECT_LT(old.time_to(d),t-.7)<<d;
    }
    EXPECT_DOUBLE_EQ(p.time_to(0),0);
    EXPECT_NEAR(p.time_to(1),.75+std::sqrt(2/.7),1e-9);                // standing for the delay, then 0.7 m/s^2
    // positions() is the same motion: at time_to(d) the displacement is d.
    const auto x=p.positions(20,.1);
    ASSERT_EQ(x.size(),201u);
    EXPECT_DOUBLE_EQ(x[5],0);                                          // still standing at 0.5 s
    for(const double d:{1.0,5.0,12.0,30.0}) EXPECT_NEAR(x[size_t(std::lround(p.time_to(d)/.1))],d,.25)<<d;
    // Moving: no delay (junction_yield sets it from standstill only).
    p.v0=5;p.delay=0;p.curve_from=INFINITY;p.cruise=5;
    EXPECT_NEAR(p.time_to(50),10,1e-9);
}

/// @brief 예측 시간이 길어질수록 양보 판단 여유 확대
TEST(JunctionYield,MarginGrowsWithTheHorizon) {
    const planning::YieldSettings s;
    EXPECT_DOUBLE_EQ(planning::yield_detail::margin(s,0),1);
    EXPECT_DOUBLE_EQ(planning::yield_detail::margin(s,2.5),1.5);
    EXPECT_DOUBLE_EQ(planning::yield_detail::margin(s,5),2);
    EXPECT_DOUBLE_EQ(planning::yield_detail::margin(s,10),2);          // the user's cap
    EXPECT_DOUBLE_EQ(planning::yield_detail::margin(s,-1),1);
    EXPECT_DOUBLE_EQ(planning::yield_detail::margin(s,INFINITY),1);
    EXPECT_DOUBLE_EQ(planning::yield_detail::margin(overlap_rule(),10),3);
}

// The margin's cap in a decision: the truck at 10 m/s is in the zone 10.6-13.3 s. A vehicle at 5 m/s,
// 85.25 m out on a 150 m approach, is in at (85.25 - 3 - 2.25) / 5 = 16 s: uncapped the margin is 1 + 0.2 *
// 16 = 4.2 s and 16 < 13.3 + 4.2 overlaps; capped at 2 s, 16 > 15.3 is clear.
/// @brief 먼 차량까지 막지 않도록 시간 여유 상한 적용
TEST(JunctionYield,TheMarginsCapLetsAFarVehicleBy) {
    auto w=world();w.conflicts[0].others[0].approach=line(115,-150,115,0);
    w.objects={crosser(7,115,85.25,5)};
    auto plain=overlap_rule();
    auto d=planning::junction_yield(w,plain,{});
    EXPECT_TRUE(d.stop);EXPECT_NEAR(d.theirs_in,16,1e-6);
    plain.margin_max_s=2;
    d=planning::junction_yield(w,plain,{});
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"clear");
}

namespace {
// The truck at 10 m/s from x 0 at the crossing of world(): its front at the zone (112) at 10.6 s, its rear (15
// m behind) out of it (118) at 13.3 s.
planning::yield_detail::MergeMotion crossing_motion(double decel) {
    planning::yield_detail::MergeMotion m;
    planning::YieldProfile p;p.v0=10;p.cruise=10;
    m.x=p.positions(30,.1);m.front_to_zone=105.95;m.rear_to_point=132.95;m.crossing=true;m.zone_m=6;m.decel_mps2=decel;   // samples 106 and 133
    return m;
}
}

// The courtesy at a crossing (cross_follow): a vehicle at 10 m/s, its front f m before the point, taken 1 s
// further on, brakes at a from the truck's entry (10.6 s) and must stay 3 m + 1 s * its speed before the zone
// (3 m before the point) until the truck's rear is out (13.3 s, 2.7 s later), without stopping. At 13.3 s:
// -f + 116 + 27 - a 2.7^2 / 2 <= -6 - (10 - 2.7 a), so a >= (159 - f) / 6.345.
/// @brief 교차 상황에서 상대 차량에 필요한 양보 판단
TEST(JunctionYield,CourtesyAtACrossing) {
    planning::YieldSettings s;
    double needed=NAN;
    // f 153.75 (a vehicle 156 m out): a >= 0.827, the 0.05 steps give 0.85.
    EXPECT_TRUE(planning::yield_detail::can_follow(s,crossing_motion(1),153.75,10,&needed));EXPECT_NEAR(needed,.85,1e-9);
    // f 147.75: a >= 1.773, more than 1 m/s^2 asked; at 2 m/s^2 asked it is 1.8.
    EXPECT_FALSE(planning::yield_detail::can_follow(s,crossing_motion(1),147.75,10));
    EXPECT_TRUE(planning::yield_detail::can_follow(s,crossing_motion(2),147.75,10,&needed));EXPECT_NEAR(needed,1.8,1e-9);
    // f 137.75: a >= 3.35, beyond any deceleration asked.
    EXPECT_FALSE(planning::yield_detail::can_follow(s,crossing_motion(2),137.75,10));
    // f 161.25 or more: no braking at all.
    EXPECT_TRUE(planning::yield_detail::can_follow(s,crossing_motion(1),161.25,10,&needed));EXPECT_DOUBLE_EQ(needed,0);
    // In a decision: the vehicle 156 m out on a 200 m approach overlaps (in at 15.1 s, the truck out at 13.3 s
    // with the 2 s margin) and lets the truck through; 150 m out it is given way to.
    auto w=world();w.conflicts[0].others[0].approach=line(115,-200,115,0);
    w.objects={crosser(7,115,156,10)};
    planning::YieldTrace trace;
    auto d=planning::junction_yield(w,s,{},&trace);
    EXPECT_FALSE(d.stop);
    ASSERT_EQ(trace.junctions.at(0).conflicts.at(0).flows.at(0).vehicles.size(),1u);
    EXPECT_EQ(trace.junctions[0].conflicts[0].flows[0].vehicles[0].verdict.substr(0,22),"lets the truck through");
    EXPECT_TRUE(planning::junction_yield(w,overlap_rule(),{}).stop);
    w.objects={crosser(7,115,150,10)};
    EXPECT_TRUE(planning::junction_yield(w,s,{}).stop);
}

// The same motion at a merge (zone 6 m): until the truck's rear is past the point (13.3 s) the vehicle stays 3 m
// + 1 s * its speed short of the zone; the last sample before, 13.2 s: -f + 116 + 26 - a 2.6^2 / 2 <= -6 - (10 -
// 2.6 a), so a >= (158 - f) / 5.98. From 13.3 s it keeps that gap to the truck's rear (0.05 m past the point
// then, a >= (155.95 - f) / 6.345), which pulls away at 10 m/s. Kept behind the rear projected onto its line
// from the truck's entry on (10.6 s, the rear then 106 - 132.95 = 26.95 m before the point) it would have to be
// 39.95 m short of the point before any braking: -f + 116 <= -39.95, f >= 155.95 whatever it brakes at.
/// @brief 합류 시 후미가 빠져나갈 때까지 상대 차량의 감속 필요량 계산
TEST(JunctionYield,CourtesyAtAMergeBeforeTheRearIsPast) {
    planning::YieldSettings s;
    auto merge=[](double decel) {auto m=crossing_motion(decel);m.crossing=false;return m;};
    double needed=NAN;
    // f 153.75: a >= 0.711, the 0.05 steps give 0.75.
    EXPECT_TRUE(planning::yield_detail::can_follow(s,merge(1),153.75,10,&needed));EXPECT_NEAR(needed,.75,1e-9);
    // f 147.75: a >= 1.714, more than 1 m/s^2 asked; at 2 m/s^2 asked it is 1.75.
    EXPECT_FALSE(planning::yield_detail::can_follow(s,merge(1),147.75,10));
    EXPECT_TRUE(planning::yield_detail::can_follow(s,merge(2),147.75,10,&needed));EXPECT_NEAR(needed,1.75,1e-9);
    // f 161.25: no braking at all.
    EXPECT_TRUE(planning::yield_detail::can_follow(s,merge(1),161.25,10,&needed));EXPECT_DOUBLE_EQ(needed,0);
}

// The impatience: the deceleration asked is 1 m/s^2 up to 5 s of standing at the yield, rising linearly to 2
// m/s^2 at 15 s and staying there.
/// @brief 대기 시간에 따라 상대 차량에 허용하는 감속 수준 조절
TEST(JunctionYield,TheDecelerationAskedRisesWithTheWait) {
    const planning::YieldSettings s;
    using planning::yield_detail::courtesy_decel;
    EXPECT_DOUBLE_EQ(courtesy_decel(s,NAN),1);
    EXPECT_DOUBLE_EQ(courtesy_decel(s,3),1);
    EXPECT_DOUBLE_EQ(courtesy_decel(s,5),1);
    EXPECT_DOUBLE_EQ(courtesy_decel(s,10),1.5);
    EXPECT_DOUBLE_EQ(courtesy_decel(s,15),2);
    EXPECT_DOUBLE_EQ(courtesy_decel(s,40),2);
    // The wait starts when the truck stands at the yield and is kept while it holds, and through a go the truck
    // stays standing in (the yield taken again goes on from it); it ends when the truck moves off.
    // A vehicle 85 m out at 8 m/s (in at 10 s) overlaps the truck's launch and cannot let it through.
    auto w=world(60);w.speed=0;w.conflicts[0].others[0].approach=line(115,-150,115,0);w.objects={crosser(7,115,85,8)};
    w.t=100;
    auto d=planning::junction_yield(w,s,{});
    ASSERT_TRUE(d.stop);EXPECT_TRUE(std::isnan(d.waiting_since));   // not yet standing at it
    w.t=100.1;d=planning::junction_yield(w,s,d);
    ASSERT_TRUE(d.stop);EXPECT_DOUBLE_EQ(d.waiting_since,100.1);
    w.t=110;d=planning::junction_yield(w,s,d);
    ASSERT_TRUE(d.stop);EXPECT_DOUBLE_EQ(d.waiting_since,100.1);
    const auto crosser_back=w.objects;
    w.objects.clear();w.t=111;d=planning::junction_yield(w,s,d);
    w.t=112;d=planning::junction_yield(w,s,d);
    EXPECT_FALSE(d.stop);EXPECT_DOUBLE_EQ(d.waiting_since,100.1);   // a go, the truck still standing
    EXPECT_DOUBLE_EQ(d.released_at,112);
    // The launch delay (0.75 s) counts from that go: 0.5 s later the truck's window starts 0.5 s sooner than
    // from a fresh stand at the same place.
    w.objects=crosser_back;w.t=112.5;
    planning::YieldTrace fresh,released;
    planning::junction_yield(w,s,{},&fresh);
    d=planning::junction_yield(w,s,d,&released);
    EXPECT_NEAR(released.junctions.at(0).conflicts.at(0).ours_in,fresh.junctions.at(0).conflicts.at(0).ours_in-.5,1e-9);
    ASSERT_TRUE(d.stop);EXPECT_DOUBLE_EQ(d.waiting_since,100.1);   // taken again: 12.4 s waited, 1.74 m/s^2 asked
    EXPECT_TRUE(std::isnan(d.released_at));
    w.objects.clear();w.t=113.5;d=planning::junction_yield(w,s,d);
    w.t=114;d=planning::junction_yield(w,s,d);
    w.speed=1;w.t=115;d=planning::junction_yield(w,s,d);
    EXPECT_FALSE(d.stop);EXPECT_TRUE(std::isnan(d.waiting_since));   // moved off
}

// The standing timeout: the truck 60 m on at 10 m/s (in the zone 4.6-7.3 s); a vehicle standing 9.75 m from
// the zone may start now (in at sqrt(2 9.75 / 1.5) = 3.6 s) and is given way to until it has stood 3 s, then
// it is parked or yields. It moving again at 3 m/s (in at 3.25 s) is a vehicle again.
/// @brief 3초 이상 서 있는 차량의 주차와 양보 가능성 판단
TEST(JunctionYield,AVehicleStandingThreeSecondsParksOrYields) {
    const planning::YieldSettings s;
    auto w=world(60);w.objects={crosser(7,115,15,0)};
    YieldDecision d;
    const auto verdict_now=[&] {
        planning::YieldTrace trace;d=planning::junction_yield(w,s,d,&trace);
        return trace.junctions.at(0).conflicts.at(0).flows.at(0).vehicles.at(0).verdict;
    };
    w.t=10;EXPECT_EQ(verdict_now(),"overlaps, given way to");EXPECT_TRUE(d.stop);
    w.t=12.9;EXPECT_EQ(verdict_now(),"overlaps, given way to");EXPECT_TRUE(d.stop);
    w.t=13;EXPECT_EQ(verdict_now(),"standing 3.0 s: parked or yields");
    w.t=14.6;verdict_now();EXPECT_FALSE(d.stop);                       // after release_moving_s
    w.objects={crosser(7,115,15,3)};
    w.t=14.7;EXPECT_EQ(verdict_now(),"overlaps, given way to");EXPECT_TRUE(d.stop);
    // Standing again: its time starts over.
    w.objects={crosser(7,115,15,0)};
    w.t=14.8;EXPECT_EQ(verdict_now(),"overlaps, given way to");
    w.t=17.7;EXPECT_EQ(verdict_now(),"overlaps, given way to");
    w.t=17.9;EXPECT_EQ(verdict_now(),"standing 3.1 s: parked or yields");
}

namespace {
// A merge at 115 (radius 8) of a flow of priority 12 over our 6 coming in from the right at 15 degrees
// along the line from (40, -20); the truck at path_s on the straight lane at 8 m/s held.
planning::World merging(double path_s) {
    auto w=world(path_s);
    w.speed=w.set_speed=8;
    Conflict c;c.s=115;c.prefab_uid=junction_uid;c.kind="merge";c.radius_m=8;c.own_priority=6;
    ConflictFlow f;f.priority=12;f.approach=line(40,-20,115,0);c.others={f};
    w.conflicts={c};
    return w;
}
// A vehicle on that line `left` m before the merge point.
TrafficObject merger(uint64_t id,double left,double speed) {
    const double h=std::atan2(20.0,75.0);
    return {id,115-left*std::cos(h),-left*std::sin(h),h,speed,4.5,2};
}
// The verdict on vehicle 7 in the decision's trace ("" when not timed).
std::string verdict(const planning::World& w,const planning::YieldSettings& s,YieldDecision* d=nullptr) {
    planning::YieldTrace trace;
    const auto decision=planning::junction_yield(w,s,{},&trace);
    if(d) *d=decision;
    for(const auto& j:trace.junctions) for(const auto& c:j.conflicts) for(const auto& f:c.flows)
        for(const auto& v:f.vehicles) if(v.id==7) return v.verdict;
    return "";
}
}

// P1-13: the merge rule. A vehicle of the flow above ours that the overlap rule gives way to may come
// behind the truck when it can follow it (braking at most 1 m/s^2 after the truck enters the zone,
// keeping 3 m + 1 s short of the zone until the truck's rear is past the point, behind that rear projected
// onto its line after it), or pass first (its rear past the merge point, with the margin, before the truck's
// front reaches the zone).
/// @brief 합류 차량이 뒤따라올 때와 먼저 통과할 때 구분
TEST(JunctionYield,MergeComeBehindOrPassFirst) {
    planning::YieldSettings on,off;off.merge_follow=false;
    on.decel_mps2=off.decel_mps2=100;                                  // not "too close to stop" here
    // The truck's front 25 m before the zone (in at 3.1 s, its rear past the point at 6.25 s, out of the
    // zone at 6.75 s). A vehicle 75 m out at 8 m/s: in at 8.6 s, overlapping by the margin (2.7 s).
    auto w=merging(80);w.objects={merger(7,75,8)};
    YieldDecision d;
    EXPECT_EQ(verdict(w,off,&d),"overlaps, given way to");EXPECT_TRUE(d.stop);
    // It reaches the point 1.1 s after the truck's rear (with the 1 s margin) at the same speed: it can
    // follow without braking.
    EXPECT_EQ(verdict(w,on,&d),"follows the truck (braking 0.00 m/s^2, 1.00 asked at most)");EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"clear");
    planning::yield_detail::MergeMotion m;
    planning::YieldProfile p;p.v0=8;p.cruise=8;p.accel=on.launch_mps2;
    m.x=p.positions(30,.1);m.front_to_zone=25;m.rear_to_point=50;
    double needed=NAN;
    EXPECT_TRUE(planning::yield_detail::can_follow(on,m,72.75,8,&needed));EXPECT_DOUBLE_EQ(needed,0);
    // Faster (8.5 m/s) it has to brake: within 1 m/s^2.
    EXPECT_TRUE(planning::yield_detail::can_follow(on,m,72.75,8.5,&needed));EXPECT_GT(needed,0);EXPECT_LE(needed,1);
    // At 10 m/s, taken 1 s on at the truck's entry (3.2 s: -72.75 + 10 * 4.2 = -30.75), it would have to brake at
    // 2.17 m/s^2 to be 3 m + 1 s short of the zone (4 m before the point) at 6.2 s, the last sample before the
    // truck's rear is past the point: -0.75 - 4.5 a <= -17 + 3 a.
    EXPECT_FALSE(planning::yield_detail::can_follow(on,m,72.75,10));
    // 60 m out the same at 1.98 m/s^2 (-0.15 - 4.5 a <= -15 + 3 a).
    w.objects={merger(7,60,8)};
    EXPECT_EQ(verdict(w,on,&d),"overlaps, given way to");EXPECT_TRUE(d.stop);
    EXPECT_FALSE(planning::yield_detail::can_follow(on,m,57.75,8));
    // A vehicle 6 m before the point at 6 m/s: its rear is past the point at 1.4 s, 2.65 s with the
    // margin, before the truck's front enters at 2.85 s; its rear is 8.85 m past the point then and the
    // truck slows from 8 to 6 m/s over 9.85 m (0.2 m/s^2): it passes first (the ACC follows it). The
    // overlap rule needs its rear out of the zone (2.04 s) plus the margin (1 s): 3.04 s, after 2.85.
    w=merging(82.2);w.objects={merger(7,6,6)};
    EXPECT_EQ(verdict(w,off,&d),"overlaps, given way to");
    EXPECT_EQ(verdict(w,on,&d),"passes first");EXPECT_FALSE(d.stop);
    // A slow one (2 m/s, 3 m before the point) is through in time (4.1 s with the margin, the truck in at
    // 4.3 s) but only 3.35 m past the point then: the truck would brake at 4.1 m/s^2 behind it.
    w=merging(70.6);w.objects={merger(7,3,2)};
    EXPECT_EQ(verdict(w,on,&d),"overlaps, given way to");EXPECT_TRUE(d.stop);
    // Standing near the zone, taken to start now at 1.5 m/s^2 (1 s earlier): 12.75 m from the point it is past
    // it when the truck enters, so it cannot come behind the truck either.
    w.objects={merger(7,12,0)};
    EXPECT_EQ(verdict(w,on,&d),"overlaps, given way to");EXPECT_TRUE(d.stop);
    // An equal flow (first come): the merge rule does not apply.
    w=merging(80);w.objects={merger(7,75,8)};w.conflicts[0].others[0].priority=6;
    EXPECT_EQ(verdict(w,on,&d),"truck arrives first");
    // The same as a crossing (cross_follow): the truck's front at the zone at 3.2 s, its rear out of it (119)
    // at 6.8 s; the vehicle 72.75 m from the point, 1 s further on, is at -39.15 m then and must stay 4 m + 3
    // m + 1 s * its speed short of the point: -39.15 + 8 3.6 - a 3.6^2 / 2 <= -7 - (8 - 3.6 a), a >= 0.461.
    w=merging(80);w.objects={merger(7,75,8)};w.conflicts[0].kind="cross";
    EXPECT_EQ(verdict(w,on,&d),"lets the truck through (braking 0.50 m/s^2, 1.00 asked at most)");EXPECT_FALSE(d.stop);
    on.cross_follow=false;
    EXPECT_EQ(verdict(w,on,&d),"overlaps, given way to");EXPECT_TRUE(d.stop);
}

// P1-13: the fourth drive's roundabout 2f99e818f9874f92 (2026-12-01 21:22:30-21:23:20): the lane file's
// path into it and the circle's flow (its last 40 m) as recorded. P1-8 put the stop 8.3 m before the
// merge (6618.8); the truck's front stood at 6616.74 and the vehicles on the circle stopped 12 m short of
// the merge, 4-5 s each, while the yield waited for them (42 s). Now 11.7 m before it, the radius (8.7
// m) and 3 m, where the AI waits at the other entries (3.0-3.8 m beyond the radius).
/// @brief 기록된 회전교차로에서 상대 차량의 실제 대기 위치와 정지선 대조
TEST(JunctionYield,RecordedRoundaboutStopsWhereTheAiWaits) {
    const std::vector<std::array<double,2>> path{{-8215.18,-51144.52},{-8214.15,-51145.60},{-8213.12,-51146.69},{-8212.09,-51147.78},{-8211.06,-51148.87},{-8210.03,-51149.95},{-8209.00,-51151.05},{-8207.97,-51152.13},{-8206.94,-51153.22},{-8205.90,-51154.31},{-8204.87,-51155.40},{-8203.83,-51156.48},{-8202.79,-51157.57},{-8201.75,-51158.65},{-8200.70,-51159.73},{-8199.66,-51160.81},{-8198.60,-51161.89},{-8197.55,-51162.96},{-8196.50,-51164.04},{-8195.43,-51165.10},{-8194.37,-51166.17},{-8193.30,-51167.23},{-8192.23,-51168.30},{-8191.15,-51169.34},{-8190.07,-51170.40},{-8188.98,-51171.45},{-8187.91,-51172.49},{-8186.85,-51173.55},{-8185.81,-51174.62},{-8184.78,-51175.72},{-8183.77,-51176.83},{-8182.78,-51177.95},{-8181.81,-51179.10},{-8180.86,-51180.26},{-8179.94,-51181.44},{-8179.04,-51182.63},{-8178.16,-51183.85},{-8177.40,-51185.05},{-8176.76,-51186.32},{-8176.22,-51187.65},{-8175.77,-51189.02},{-8175.41,-51190.43},{-8175.11,-51191.86},{-8174.87,-51193.29},{-8174.68,-51194.73},{-8174.51,-51196.16},{-8174.28,-51197.52},{-8173.91,-51198.87},{-8173.40,-51200.17},{-8172.76,-51201.42},{-8172.00,-51202.59},{-8171.13,-51203.66},{-8170.20,-51204.57},{-8169.17,-51205.41},{-8168.06,-51206.16},{-8166.88,-51206.79},{-8165.65,-51207.29},{-8164.39,-51207.64},{-8163.11,-51207.84},{-8161.77,-51207.91},{-8160.43,-51207.89},{-8159.11,-51207.73}};
    const std::vector<std::array<double,2>> circle{{-8146.03,-51174.79},{-8148.40,-51176.63},{-8150.87,-51178.34},{-8153.51,-51179.75},{-8156.33,-51180.77},{-8159.25,-51181.41},{-8162.24,-51181.67},{-8165.18,-51182.23},{-8167.88,-51183.52},{-8170.24,-51185.36},{-8172.17,-51187.65},{-8173.57,-51190.30},{-8174.40,-51193.17},{-8174.51,-51196.16}};
    LanePath lane(path,4.5);lane.start_s=6560.06;
    Junction j=junction(6597.64,6696.07,NAN,0x2f99e818f9874f92ULL,90);j.give_way_sign=true;
    Conflict c;c.s=6627.1;c.prefab_uid=j.prefab_uid;c.kind="merge";c.radius_m=8.7;c.own_priority=6;
    ConflictFlow f;f.priority=12;f.approach=circle;c.others={f};
    std::vector<Junction> js{j};
    planning::junction_conflict_stops(js,{c},lane);
    EXPECT_NEAR(js[0].stop_s(),6627.1-8.7-3,1e-9);
    EXPECT_LT(js[0].stop_s(),6616.74);                                 // behind where the truck's front stood
    // The corner rule alone: 9.4 m before the merge, the corners 3.25 m (2.25 + 1) from the circle.
    planning::JunctionStopSettings corners;corners.zone_standoff_m=-20;
    planning::junction_conflict_stops(js,{c},lane,corners);
    EXPECT_NEAR(6627.1-js[0].stop_s(),9.4,.3);
    const auto p=lane.at(js[0].stop_s()-lane.start_s),b=lane.at(js[0].stop_s()-5-lane.start_s);
    const double h=std::atan2(p.y-b.y,p.x-b.x);
    for(const double side:{-1.0,1.0})
        EXPECT_GE(planning::polyline_distance(circle,p.x-side*1.275*std::sin(h),p.y+side*1.275*std::cos(h)),3.25);
}
