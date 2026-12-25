/// 검증 수준: 통합 시험
/// @covers ../src/planning/junction_flow.hpp
/// @covers ../src/planning/junction_flow.cpp
/// @covers ../src/planning/behavior.hpp
#include "planning/behavior.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <numbers>
#include <vector>

using planning::Conflict;
using planning::ConflictFlow;
using planning::Junction;
using planning::LaneChangeFsm;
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
} // namespace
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

/// @brief 옆 차로에서도 같은 양보 정지선 식별
TEST(JunctionFlow,TheSameStopOnTheLanesBeside) {
    auto w=world(60);w.objects={crosser(7,115,15,0)};
    w.left=lane_at(3.5,2,100);                                         // provider s = x + 100
    w.left_junctions={junction(198,230,197),junction(190,200,195,0x1234)};
    w.right=lane_at(-3.5,3);
    w.right_junctions={junction(400,430,398)};                          // 300 m away: not the same
    const auto lines=planning::junction_side_stop_lines(w,98,junction_uid,{});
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

/// @brief 주행 쪽 대기선이 가까우면 경로 변경을 보류하고 해제되면 진행한다.
TEST(BehaviorTree,DriveWaitHoldsTheLaneChange) {
    Planner p;
    p.c.junction_wait={1,98,junction_uid,32};
    p.tick(0);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Idle);
    auto out=planning::stop_output(p.c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,stop_reason::none);EXPECT_FALSE(std::isfinite(out->s));
    EXPECT_EQ(p.c.stop_in_force().reason,stop_reason::yield);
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
    p.c.junction_wait={};
    p.tick(1.8);
    EXPECT_EQ(p.c.fsm.state(),LaneChangeFsm::Signal);
}

/// @brief 회전 방향에 맞춰 교차로 지시등 전달
TEST(BehaviorTree,TurnSignalForTheJunction) {
    Planner p;p.c.w.route.clear();p.c.w.objects.clear();p.c.commands_signal=true;
    p.c.w.junctions[0].blinkers={{110,125,1}};
    p.c.w.path_s=p.c.w.x=80;
    EXPECT_EQ(p.tick(0),"keep lane; turn signal right for the junction [shown only]");
    EXPECT_EQ(planning::turn_signal_command(p.c),0);                   // turn_blinkers off
    p.c.turn_blinkers=true;
    EXPECT_EQ(p.tick(.1),"keep lane; turn signal right for the junction");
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

/// @brief 짧은 접근선의 연장 위 차량과 옆 도로의 차량을 구분한다.
TEST(JunctionFlow,ExtendsAShortApproachBack) {
    auto w=world();
    auto& c=w.conflicts[0];
    c.others[0].approach=line(115,-20,115,0);
    const auto flow=planning::junction_flow::flow_line(&*w.lane,{},c,c.others[0]);
    const auto on=planning::junction_flow::flow_match(flow,{},115,-70,pi/2);
    ASSERT_TRUE(on);
    EXPECT_NEAR(on->left,70,.001);
    EXPECT_FALSE(planning::junction_flow::flow_match(flow,{},120,-70,pi/2));
}

/// @brief 긴 고속도로 합류와 같은 방향으로 나가는 회전교차로의 교차 흐름을 구분한다.
TEST(JunctionFlow,OnlyStraightMergesAreExcluded) {
    std::vector<std::array<double,2>> xy;
    for(double x=0;x<100;x+=1) xy.push_back({x,0});
    for(double a=-pi/2;a<0;a+=.02) xy.push_back({100+20*std::cos(a),20+20*std::sin(a)});
    for(double a=pi;a>pi/2;a-=.02) xy.push_back({140+20*std::cos(a),20+20*std::sin(a)});
    for(double x=140;x<=600;x+=1) xy.push_back({x,40});
    const LanePath s_lane(xy,3.5);
    auto j=junction(95,170,NAN,junction_uid,0);j.blinkers={{150,170,1}};
    // 180 degrees, less what the lane's smoothing (a quadratic over +-8 m) takes off the S's peak.
    EXPECT_NEAR(planning::junction_flow::winding_deg(s_lane,j),170,10);
    EXPECT_NEAR(planning::junction_flow::winding_deg(lane_at(0),j),0,1e-6);
    Conflict merge;merge.kind="merge";merge.radius_m=7.4;
    EXPECT_FALSE(planning::junction_flow::on_ramp_merge(s_lane,j,merge,{}));
    EXPECT_TRUE(planning::junction_flow::on_ramp_merge(lane_at(0),j,merge,{}));
    merge.kind="cross";
    EXPECT_FALSE(planning::junction_flow::on_ramp_merge(lane_at(0),j,merge,{}));
}
