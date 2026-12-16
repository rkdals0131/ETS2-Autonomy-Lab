/// 검증 수준: 구성요소 시험
/// @covers ../src/planning/stop_sign.hpp
/// @covers ../src/planning/behavior.hpp
// Stop and give way signs (P2-8, contract C4) in the planner without ROS: the junction event's flags
// (planning/world.hpp), the stop sign's full stop (planning/stop_sign.hpp), the give way sign in the
// junction yield (junction_yield.hpp), the stop sign among the stops (behavior.hpp's stop_output, reason
// 5) with the behavior tree (config/behavior.xml), and the limit ahead the status shows (world.hpp's
// limit_ahead).
#include "planning/behavior.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <numbers>
#include <vector>

using planning::Junction;
using planning::StopSignDecision;

namespace {
constexpr uint64_t junction_uid=0x4cd14de4dfa67fb5ULL,light_uid=0x057be2c3c76b0001ULL;
constexpr double pi=std::numbers::pi,kmh=1/3.6;
LanePath straight(double y,long long path_id=1,double start_s=0) {
    std::vector<std::array<double,2>> xy;
    for(double x=0;x<=1200;x+=5) xy.push_back({x,y});
    LanePath lane(xy,3.5);lane.path_id=path_id;lane.start_s=start_s;
    return lane;
}
std::vector<std::array<double,2>> line(double x0,double y0,double x1,double y1) {
    std::vector<std::array<double,2>> out;
    const int n=int(std::ceil(std::hypot(x1-x0,y1-y0)/3));
    for(int i=0;i<=n;++i) out.push_back({x0+(x1-x0)*i/n,y0+(y1-y0)*i/n});
    return out;
}
// A junction from 100 to 130 with its stop line at 98 and a stop sign.
Junction stop_junction(uint64_t uid=junction_uid,double s=100,double stop_line=98) {
    Junction j;j.s=s;j.s_end=s+30;j.stop_line_s=stop_line;j.prefab_uid=uid;j.turn_deg=-90;j.priority=5;j.stop_sign=true;
    return j;
}
// A flow crossing at x = s from the right (going +y), priority other over our own.
planning::Conflict crossing(double s,int other,int own=5,uint64_t uid=junction_uid) {
    planning::Conflict c;c.s=s;c.prefab_uid=uid;c.kind="cross";c.radius_m=6;c.own_priority=own;
    planning::ConflictFlow f;f.priority=other;f.approach=line(s,-80,s,0);
    c.others.push_back(f);
    return c;
}
TrafficObject crosser(uint64_t id,double x,double left,double speed) {return {id,x,-left,pi/2,speed,4.5,2};}
// The truck at x = path_s at 10 m/s (front bumper 6 m ahead), the stop sign junction ahead.
planning::World world(double path_s=0) {
    planning::World w;
    w.lane=straight(0);w.path_s=path_s;w.x=path_s;w.gap_front_m=6;w.gap_rear_m=15;
    w.speed=w.set_speed=10;w.acc=w.lcc=true;w.semaphores_age_s=.05;
    w.junctions={stop_junction()};
    return w;
}
StopSignDecision decide(const planning::World& w,const StopSignDecision& previous={}) {
    return planning::stop_sign(w,planning::StopSignSettings{},previous);
}
// The truck standing with its front bumper 2 m before the stop line (where drive_speed stops it).
void at_the_line(planning::World& w,double t,double speed=0) {w.path_s=w.x=90;w.speed=speed;w.t=t;}
} // namespace

/// @brief 교차로의 일시정지와 양보 표지 속성 해석
TEST(StopSign,ParseTheJunctionFlags) {
    const auto events=nlohmann::json::parse(R"([
        {"type":"junction","s":25.04,"s_end":51.58,"prefab":"49ce22980a8f088a","turn_deg":-90,"priority":5,
         "blinkers":[{"s":35.51,"s_end":48.67,"side":"right"}],"stop_line_s":null,"stop_sign":true},
        {"type":"junction","s":60,"s_end":70,"prefab":"2f99e818098718a1","priority":4,"stop_line_s":null,"give_way_sign":true},
        {"type":"junction","s":80,"s_end":90,"prefab":"2f99e818098718a1","stop_sign":"yes","give_way_sign":1},
        {"type":"junction","s":95,"s_end":99,"prefab":"2f99e818098718a1","stop_sign":false}])");
    std::vector<Junction> j;
    for(const auto& e:events) if(auto parsed=planning::junction_event(e)) j.push_back(*parsed);
    ASSERT_EQ(j.size(),4u);
    EXPECT_TRUE(j[0].stop_sign);EXPECT_FALSE(j[0].give_way_sign);EXPECT_DOUBLE_EQ(j[0].stop_s(),25.04);
    EXPECT_FALSE(j[1].stop_sign);EXPECT_TRUE(j[1].give_way_sign);
    EXPECT_FALSE(j[2].stop_sign);EXPECT_FALSE(j[2].give_way_sign);   // only the boolean true
    EXPECT_FALSE(j[3].stop_sign);
}

/// @brief 일시정지를 마친 다음 교차로 진입 가능 여부 판단
TEST(StopSign,FullStopThenTheJunctionIsChecked) {
    // Beyond 250 m of the front bumper: not yet (the lights' range).
    auto w=world(-160);
    EXPECT_FALSE(decide(w).junction);
    w=world(-156);
    EXPECT_TRUE(decide(w).stop);
    w=world();
    auto d=decide(w);
    EXPECT_TRUE(d.stop);EXPECT_TRUE(d.junction);EXPECT_EQ(d.reason,"stopping");
    EXPECT_DOUBLE_EQ(d.s,98);EXPECT_DOUBLE_EQ(d.distance_m,92);EXPECT_EQ(d.prefab_uid,junction_uid);
    // Standing at the line (front bumper 2 m before it) below 0.3 m/s: 1.0 s, then the stop is made.
    at_the_line(w,10,.2);d=decide(w,d);
    EXPECT_TRUE(d.stop);EXPECT_DOUBLE_EQ(d.still_since,10);
    w.t=10.5;w.speed=0;d=decide(w,d);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"stopping");
    w.t=10.99;d=decide(w,d);
    EXPECT_TRUE(d.stop);
    w.t=11;d=decide(w,d);
    EXPECT_FALSE(d.stop);EXPECT_TRUE(d.junction);EXPECT_EQ(d.reason,"stopped, checking the junction");EXPECT_TRUE(d.made(junction_uid));
    // Moving off, and standing again before the line (a vehicle ahead, the yield): no second stop.
    w.t=11.5;w.speed=2;w.path_s=w.x=91;d=decide(w,d);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"stopped, checking the junction");
    w.t=12;w.speed=0;d=decide(w,d);
    w.t=14;d=decide(w,d);
    EXPECT_FALSE(d.stop);
    // Past the stop line: nothing more about it, and forgotten 5 s later.
    w.t=15;w.speed=3;w.path_s=w.x=95;d=decide(w,d);
    EXPECT_FALSE(d.junction);EXPECT_TRUE(d.made(junction_uid));
    w.t=20.5;d=decide(w,d);
    EXPECT_FALSE(d.made(junction_uid));
}

/// @brief 정지선에서 완전히 멈춘 경우에만 일시정지 인정
TEST(StopSign,OnlyAFullStopAtTheLineCounts) {
    auto w=world();
    auto d=decide(w);
    // Above 0.3 m/s at the line: the time does not run.
    at_the_line(w,10,.35);d=decide(w,d);
    EXPECT_TRUE(d.stop);EXPECT_TRUE(std::isnan(d.still_since));
    w.t=12;d=decide(w,d);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"stopping");
    // Rolling again in between starts it over.
    w.t=12.1;w.speed=0;d=decide(w,d);
    w.t=12.8;w.speed=.5;d=decide(w,d);
    w.t=12.9;w.speed=0;d=decide(w,d);
    w.t=13.5;d=decide(w,d);
    EXPECT_TRUE(d.stop);EXPECT_DOUBLE_EQ(d.still_since,12.9);
    // Stopped 20 m back (behind a queue): not at the line, it does not count.
    w=world(70);w.speed=0;w.t=20;
    d=decide(w,decide(world()));
    w.t=25;d=decide(w,d);
    EXPECT_TRUE(d.stop);EXPECT_TRUE(std::isnan(d.still_since));
    // A stop that runs a little long (front bumper 1 m past the line) still counts; 3 m past it is a
    // stop passed (the truck went through).
    w=world();d=decide(w);
    w.path_s=w.x=93;w.speed=0;w.t=1;d=decide(w,d);
    EXPECT_TRUE(d.stop);EXPECT_DOUBLE_EQ(d.distance_m,-1);
    w.t=2;d=decide(w,d);
    EXPECT_FALSE(d.stop);EXPECT_TRUE(d.made(junction_uid));
    w=world();d=decide(w);
    w.path_s=w.x=95;d=decide(w,d);
    EXPECT_FALSE(d.stop);EXPECT_FALSE(d.junction);
}

/// @brief 표지를 늦게 인식해 정지할 수 없는 경우 통과 처리
TEST(StopSign,SeenTooLateGoesThrough) {
    // 20 m/s with the stop line 30 m ahead of the front bumper: 7.1 m/s^2 to stop 2 m before it.
    auto w=world(62);w.speed=20;
    auto d=decide(w);
    EXPECT_FALSE(d.stop);EXPECT_TRUE(d.junction);EXPECT_EQ(d.reason,"too close to stop");
    w.path_s=w.x=80;d=decide(w,d);
    EXPECT_FALSE(d.stop);
    // Past it: gone, never made.
    w.path_s=w.x=93;d=decide(w,d);
    EXPECT_FALSE(d.junction);EXPECT_FALSE(d.made(junction_uid));
    // At 10 m/s from the same place: 1.8 m/s^2, a stop; taken, it holds however fast.
    w=world(62);d=decide(w);
    ASSERT_TRUE(d.stop);
    w.speed=20;w.path_s=w.x=80;
    EXPECT_TRUE(decide(w,d).stop);
    // Standing near the line when first seen: a stop (no deceleration needed).
    w=world(91);w.speed=0;
    EXPECT_TRUE(decide(w).stop);
}

/// @brief 가까운 표지를 먼저 처리하고 다른 교차로의 상태와 분리
TEST(StopSign,TheNearestSignAndOtherJunctions) {
    constexpr uint64_t second=0x4cd14de4dfa67fb6ULL;
    auto w=world();
    auto plain=stop_junction(0x1234,40,NAN);plain.stop_sign=false;        // no sign: nothing
    w.junctions={plain,stop_junction(second,300,NAN),stop_junction()};
    auto d=decide(w);
    ASSERT_TRUE(d.stop);EXPECT_EQ(d.prefab_uid,junction_uid);EXPECT_DOUBLE_EQ(d.s,98);
    // The first made: the second's stop next, once the truck is past the first.
    at_the_line(w,1);d=decide(w,d);w.t=2;d=decide(w,d);
    ASSERT_TRUE(d.made(junction_uid));
    w.path_s=w.x=200;w.speed=10;w.t=3;d=decide(w,d);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.prefab_uid,second);EXPECT_DOUBLE_EQ(d.s,300);
    // No lane: no decision (the made ones kept).
    w.lane.reset();
    d=decide(w,d);
    EXPECT_FALSE(d.junction);EXPECT_TRUE(d.made(junction_uid));
    // A new path from the provider (s moved by 1000) keeps the made junction by its prefab.
    w=world(1090);w.junctions={stop_junction(junction_uid,1100,1098)};w.lane=straight(0,2,1000);w.speed=0;w.t=4;
    StopSignDecision made;made.done={{junction_uid,3}};
    d=decide(w,made);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"stopped, checking the junction");
}

// P1-8, P1-13: a junction without a stop line stops before its first conflict point, not at the prefab
// entry (world.hpp's junction_conflict_stops): the farther back of the conflict less its radius and 3 m
// (where the game's AI waits) and, from the conflict less half its zone, back while a front corner (1.275
// m either side) is within the other lane's half width (the followed lane's: 1.75 m here) + 1 m of
// another flow's centre line; never before the entry. The stop sign and the yield use it
// (Junction::stop_s).
/// @brief 정지선이 없으면 첫 충돌 지점 앞에 정지 위치 설정
TEST(StopSign,WithoutAStopLineBeforeTheFirstConflict) {
    const auto lane=straight(0);
    const auto cross=[](double s,double radius,uint64_t uid=junction_uid) {auto c=crossing(s,12,5,uid);c.radius_m=radius;return c;};
    auto j=stop_junction(junction_uid,100,NAN);j.s_end=170;
    std::vector<Junction> js{j};
    // A crossing at 165 (its flow coming up x = 165 from the right) with a 7 m radius: 155, its radius
    // and 3 m before it (the corners at 161.5 are 3.5 m from the flow, clear of 2.75).
    planning::junction_conflict_stops(js,{cross(165,7)},lane);
    EXPECT_DOUBLE_EQ(js[0].conflict_stop_s,155);EXPECT_DOUBLE_EQ(js[0].stop_s(),155);
    // A small zone (2.8 m): the radius rule gives 159.2; the corner rule from 163.6 back in 0.5 m steps
    // until 2.75 m clear (162.1) is nearer: 159.2.
    planning::junction_conflict_stops(js,{cross(165,2.8)},lane);
    EXPECT_NEAR(js[0].stop_s(),159.2,1e-9);
    // Without the radius rule (a standoff that puts it past the zone's start): the corner rule alone.
    planning::JunctionStopSettings corners;corners.zone_standoff_m=-10;
    planning::junction_conflict_stops(js,{cross(165,2.8)},lane,corners);
    EXPECT_NEAR(js[0].stop_s(),162.1,1e-9);
    // The first of several, and only this junction's (by prefab, within its span).
    planning::junction_conflict_stops(js,{cross(165,7),cross(140,7),cross(120,7,0x77),cross(200,7)},lane);
    EXPECT_DOUBLE_EQ(js[0].stop_s(),130);
    // A zone that starts before the prefab entry: the entry (as before).
    planning::junction_conflict_stops(js,{cross(102,10)},lane);
    EXPECT_DOUBLE_EQ(js[0].stop_s(),100);
    // No conflict: the entry; a stop line: the line, whatever the conflicts.
    planning::junction_conflict_stops(js,{},lane);
    EXPECT_TRUE(std::isnan(js[0].conflict_stop_s));EXPECT_DOUBLE_EQ(js[0].stop_s(),100);
    js[0].stop_line_s=98;
    planning::junction_conflict_stops(js,{cross(165,7)},lane);
    EXPECT_TRUE(std::isnan(js[0].conflict_stop_s));EXPECT_DOUBLE_EQ(js[0].stop_s(),98);
    // The replay's 4cd14de4dfa67fb5 (2026-12-01 02:31:47.9): a 71.4 m prefab, no stop line, its one
    // conflict a merge 70.4 m in (radius 21.7 m) with a flow of priority 12 coming in at a shallow
    // angle (10 deg here). P1-8: 153.05, 17.35 m before the merge (its centre line 3 m from the bumper's
    // centre). Now the right front corner must be 2.75 m from that flow: 147.05 (the bumper's centre
    // 2.75 + 1.275 cos 10 = 4.01 m away); the radius rule is farther back: 145.7, 24.7 m before the merge.
    js[0].stop_line_s=NAN;js[0].s_end=171.4;
    planning::Conflict merge;merge.s=170.4;merge.prefab_uid=junction_uid;merge.kind="merge";merge.radius_m=21.7;merge.own_priority=8;
    planning::ConflictFlow main;main.priority=12;
    const double a=10*pi/180;
    main.approach=line(170.4-80*std::cos(a),-80*std::sin(a),170.4,0);
    merge.others={main};
    planning::junction_conflict_stops(js,{merge},lane);
    EXPECT_NEAR(js[0].stop_s(),145.7,1e-6);
    planning::junction_conflict_stops(js,{merge},lane,corners);
    EXPECT_NEAR(js[0].stop_s(),147.05,1e-6);
    EXPECT_GE(planning::polyline_distance(main.approach,147.05,-1.275),2.75);
    EXPECT_LT(planning::polyline_distance(main.approach,147.55,-1.275),2.75);
    EXPECT_GE(planning::polyline_distance(main.approach,147.05,0),2.75+1.275*std::cos(a)-1e-3);
    // The settings: a wider side margin, a larger standoff.
    planning::JunctionStopSettings wide=corners;wide.side_margin_m=4;
    planning::junction_conflict_stops(js,{merge},lane,wide);
    EXPECT_LT(js[0].stop_s(),147.05-15);
    planning::JunctionStopSettings far;far.zone_standoff_m=10;
    planning::junction_conflict_stops(js,{merge},lane,far);
    EXPECT_NEAR(js[0].stop_s(),170.4-21.7-10,1e-6);
}

// P1-13: the approach's angle. The front corners are 1.275 m either side of the bumper across the
// truck's heading, so a flow at the same distance from the bumper's centre is nearer the corners when it
// runs beside the truck than across its way: 3.5 m off, a flow across the path (90 degrees) is 3.5 m from
// both corners, clear of 2.25 + 1 m (a 4.5 m lane); one parallel to it is 3.5 - 1.275 = 2.225 m from
// the right corner, too near.
/// @brief 진입 각도에 따라 정지 위치 보정
TEST(StopSign,TheApproachsAngleCounts) {
    std::vector<std::array<double,2>> xy;
    for(double x=0;x<=300;x+=1) xy.push_back({x,0});
    const LanePath lane(xy,4.5);
    auto j=stop_junction(junction_uid,100,NAN);j.s_end=200;
    std::vector<Junction> js{j};
    planning::Conflict c;c.s=165;c.prefab_uid=junction_uid;c.kind="cross";c.radius_m=2;c.own_priority=5;
    planning::ConflictFlow f;f.priority=12;
    planning::JunctionStopSettings corners;corners.zone_standoff_m=-10;   // the corner rule alone
    f.approach=line(167.5,-80,167.5,80);c.others={f};                 // across, 3.5 m ahead of 164
    planning::junction_conflict_stops(js,{c},lane,corners);
    EXPECT_DOUBLE_EQ(js[0].stop_s(),164);                              // the zone's start
    f.approach=line(100,-3.5,170,-3.5);c.others={f};                   // beside, 3.5 m to the right
    planning::junction_conflict_stops(js,{c},lane,corners);
    EXPECT_DOUBLE_EQ(js[0].stop_s(),100);                              // back to the entry
    f.approach=line(100,-4.6,170,-4.6);c.others={f};                   // 4.6 m: 3.325 from the corner
    planning::junction_conflict_stops(js,{c},lane,corners);
    EXPECT_DOUBLE_EQ(js[0].stop_s(),164);
}

// The stop sign and the yield at such a junction both stop there.
/// @brief 일시정지와 양보 모두 첫 충돌 지점 전에 수행
TEST(StopSign,TheStopSignAndTheYieldStopBeforeTheFirstConflict) {
    auto w=world();
    w.junctions[0].stop_line_s=NAN;w.junctions[0].s_end=170;
    w.conflicts={crossing(165,12)};w.conflicts[0].radius_m=7;
    planning::junction_conflict_stops(w.junctions,w.conflicts,*w.lane);
    auto d=decide(w);
    ASSERT_TRUE(d.stop);EXPECT_DOUBLE_EQ(d.s,155);EXPECT_DOUBLE_EQ(d.distance_m,149);
    // The yield: a vehicle on that flow 15 m out, standing: the same stop position.
    w.objects={crosser(7,165,15,0)};w.path_s=w.x=100;
    const auto y=planning::junction_yield(w,planning::YieldSettings{},{});
    ASSERT_TRUE(y.stop);EXPECT_DOUBLE_EQ(y.s,155);
    // The stop sign's stop is made there (the front bumper 2 m before it), not at the prefab entry.
    w.objects.clear();w.path_s=w.x=147;w.speed=0;w.t=1;d=decide(w,d);w.t=2;d=decide(w,d);
    EXPECT_FALSE(d.stop);EXPECT_TRUE(d.made(junction_uid));
}

/// @brief 양보 표지에서 동순위 교통에도 우선권 부여
TEST(GiveWaySign,AnEqualFlowHasPriority) {
    // The truck 60 m on (its zone interval 4.6 to 7.3 s), an equal-priority flow (5) whose vehicle
    // arrives after the truck (in at 11.8 s): first come, the truck goes.
    auto w=world(60);w.junctions[0].stop_sign=false;w.conflicts={crossing(115,5)};
    w.objects={crosser(7,115,70,5.5)};
    const planning::YieldSettings s;
    auto d=planning::junction_yield(w,s,{});
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"clear");
    // A give way sign: that flow has priority over the truck, which gives way when the intervals
    // overlap with the 2 s margin, whoever arrives first. This one comes after the truck is through
    // with the margin (11.8 s against 7.3 + 2 s): go.
    w.junctions[0].give_way_sign=true;
    d=planning::junction_yield(w,s,{});
    EXPECT_FALSE(d.stop);
    w.objects={crosser(7,115,45,5.5)};                                 // in at 7.2 s, after the truck's 4.6 s
    w.junctions[0].give_way_sign=false;
    d=planning::junction_yield(w,s,{});
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"clear");                   // equal, the truck first: go
    w.junctions[0].give_way_sign=true;
    d=planning::junction_yield(w,s,{});
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"a vehicle with equal priority 5 (give way sign)");EXPECT_EQ(d.vehicle,7u);
    // Its stopped vehicles near the zone count too (it may go now); without the sign they wait for us.
    w.objects={crosser(7,115,15,0)};
    EXPECT_TRUE(planning::junction_yield(w,s,{}).stop);
    w.junctions[0].give_way_sign=false;
    EXPECT_FALSE(planning::junction_yield(w,s,{}).stop);
    // A lower flow stays below ours with the sign.
    w.junctions[0].give_way_sign=true;w.conflicts={crossing(115,4)};w.objects={crosser(7,115,45,5.5)};
    d=planning::junction_yield(w,s,{});
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"our priority");
}

namespace {
// The planner's tree over a context: the stop sign junction ahead, a flow of priority 12 over our 5.
struct Planner {
    planning::Context c;
    BT::BehaviorTreeFactory factory;
    BT::Tree tree;
    Planner() {
        planning::register_nodes(factory,c);
        tree=factory.createTreeFromFile(ETS2_BEHAVIOR_TREE);
        c.w=world(60);
        c.w.conflicts={crossing(115,12)};
    }
    std::string tick(double t) {c.w.t=t;c.begin();tree.tickOnce();c.end();return c.decision;}
};
} // namespace

/// @brief 표지 제어가 꺼져 있으면 정보만 표시
TEST(BehaviorTree,StopSignShownOnlyWhenOff) {
    Planner p;
    EXPECT_EQ(p.tick(0),"keep lane; stop sign: stopping [shown only]; junction: go (clear) [shown only]");
    EXPECT_FALSE(planning::stop_output(p.c));
    // Seen too late to stop: said so.
    Planner q;q.c.w.path_s=q.c.w.x=62;q.c.w.speed=20;
    EXPECT_EQ(q.tick(0),"keep lane; stop sign: too close to stop [shown only]; junction: go (clear) [shown only]");
}

/// @brief 일시정지 완료 후 양보 판단으로 제어 전환
TEST(BehaviorTree,StopSignStopsThenTheYieldDecides) {
    Planner p;p.c.stop_signs=p.c.yields=true;
    EXPECT_EQ(p.tick(0),"keep lane; stop sign: stopping; junction: go (clear)");
    auto out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,5);EXPECT_DOUBLE_EQ(out->s,98);EXPECT_EQ(out->prefab_uid,junction_uid);EXPECT_EQ(out->number,0u);
    // A vehicle coming that the yield gives way to: the stop sign's stop is in force at the same line.
    // (40 m out at 7 m/s: in 4.96 to 7.18 s; the truck from the line, standing, in at 7.5 s.)
    p.c.w.objects={crosser(7,115,40,7)};
    EXPECT_EQ(p.tick(.1),"keep lane; stop sign: stopping; junction: yield (a vehicle with priority 12 over our 5)");
    out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,5);EXPECT_DOUBLE_EQ(out->s,98);
    // At the line for 1 s: the stop is made, the yield holds the truck there.
    at_the_line(p.c.w,1);p.tick(1);
    p.tick(2);
    EXPECT_EQ(p.c.decision,"keep lane; stop sign: stopped, checking the junction; junction: yield (a vehicle with priority 12 over our 5)");
    out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,4);EXPECT_DOUBLE_EQ(out->s,98);
    // The vehicle gone: clearing for 0.5 s, then the stop is cancelled.
    p.c.w.objects.clear();
    p.tick(2.1);
    out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,4);
    EXPECT_EQ(p.tick(2.7),"keep lane; stop sign: stopped, checking the junction; junction: go (clear)");
    out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_TRUE(std::isnan(out->s));EXPECT_EQ(out->reason,0);
    // Moving off, standing again before the line: no second stop sign stop.
    p.c.w.speed=0;p.c.w.path_s=p.c.w.x=91;p.tick(3);p.tick(5);
    out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_TRUE(std::isnan(out->s));
}

/// @brief 접근 차량이 없으면 완전히 멈춘 직후 진행
TEST(BehaviorTree,StopSignWithNothingComingGoesAtOnce) {
    Planner p;p.c.stop_signs=p.c.yields=true;
    at_the_line(p.c.w,0);p.tick(0);
    auto out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,5);
    // The stop made: the yield finds nothing, the stop is cancelled in the same tick.
    EXPECT_EQ(p.tick(1),"keep lane; stop sign: stopped, checking the junction; junction: go (clear)");
    out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_TRUE(std::isnan(out->s));
    // Without the yield on: the same (nothing decides against going).
    Planner q;q.c.stop_signs=true;
    at_the_line(q.c.w,0);q.tick(0);
    ASSERT_EQ(planning::stop_output(q.c)->reason,5);
    q.tick(1);
    EXPECT_TRUE(std::isnan(planning::stop_output(q.c)->s));
}

/// @brief 여러 정지 사유 중 가장 가까운 목표 선택
TEST(BehaviorTree,TheNearestStopWinsWithTheStopSign) {
    Planner p;p.c.stop_signs=p.c.signals=true;
    // A red light 10 m before the stop sign's line (2.5 m/s^2 at 10 m/s, a red the truck stops for): the light.
    planning::TrafficLight l;l.s=88;l.prefab_uid=light_uid;l.number=3;l.known=true;l.state=planning::signal_state::red;
    p.c.w.lights={l};
    p.tick(0);
    auto out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,1);EXPECT_DOUBLE_EQ(out->s,88);
    // A route lane change waits for the stop sign as for the light.
    p.c.w.lights.clear();p.c.signal_stop={};
    p.c.w.right=straight(-3.5,2);p.c.w.route={{500,{1},0}};
    EXPECT_EQ(p.tick(.1),"route lane change held: stopping at a stop sign; stop sign: stopping; junction: go (clear) [shown only]");
    out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,5);EXPECT_DOUBLE_EQ(out->s,98);
    // The same stop on the lane beside (the yield's rule).
    p.c.w.right_junctions={stop_junction(junction_uid,100,97.5)};
    out=planning::stop_output(p.c);
    ASSERT_TRUE(out);ASSERT_EQ(out->other_path_id.size(),1u);EXPECT_EQ(out->other_path_id[0],2u);EXPECT_DOUBLE_EQ(out->other_s[0],97.5);
    // A yield at a nearer junction without a sign wins over the stop sign farther on.
    p.c.yields=true;
    auto near=stop_junction(0x77,60,NAN);near.stop_sign=false;
    p.c.w.path_s=p.c.w.x=20;p.c.w.junctions.push_back(near);p.c.w.conflicts.push_back(crossing(75,12,5,0x77));
    p.c.w.objects={crosser(9,75,15,0)};
    p.tick(.2);
    out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,4);EXPECT_DOUBLE_EQ(out->s,60);EXPECT_EQ(out->prefab_uid,0x77u);
}

/// @brief 전방의 더 낮은 제한속도를 상태에 표시
TEST(LimitAhead,TheLowerLimitTheStatusShows) {
    planning::World w;
    w.lane=straight(0);w.path_s=0;w.gap_front_m=6;w.speed_limit_mps=80*kmh;
    w.speed_limits={{500,60*kmh}};
    // 80 to 60 takes 281 m at 0.45 m/s^2 (with drive_speed's tolerance): shown from 100 m before that.
    EXPECT_FALSE(planning::limit_ahead(w));                             // 492 m before 498: not yet
    w.path_s=150;
    auto a=planning::limit_ahead(w);
    ASSERT_TRUE(a);EXPECT_DOUBLE_EQ(a->limit_mps,60*kmh);EXPECT_DOUBLE_EQ(a->s,500);EXPECT_DOUBLE_EQ(a->distance_m,344);
    EXPECT_EQ(planning::limit_ahead_text(*a),"limit 60 in 340 m");
    w.path_s=310;
    EXPECT_EQ(planning::limit_ahead_text(*planning::limit_ahead(w)),"limit 60 in 180 m");
    // The front bumper 2 m before it: passed for the preview, no longer shown.
    w.path_s=492;
    EXPECT_FALSE(planning::limit_ahead(w));
    // The same limit as the game's (the provider's 2 decimals), or a higher one: nothing.
    w.path_s=310;w.speed_limit_mps=60*kmh;w.speed_limits={{500,16.67},{600,80*kmh}};
    EXPECT_FALSE(planning::limit_ahead(w));
    // Without the game's limit (unknown, or none): within 300 m; limit 0 never.
    w.speed_limit_mps=NAN;w.speed_limits={{500,30*kmh},{450,0}};
    EXPECT_EQ(planning::limit_ahead_text(*planning::limit_ahead(w)),"limit 30 in 180 m");
    w.speed_limit_mps=0;w.path_s=100;
    EXPECT_FALSE(planning::limit_ahead(w));
}
