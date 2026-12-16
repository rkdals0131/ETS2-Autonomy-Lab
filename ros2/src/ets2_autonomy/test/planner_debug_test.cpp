/// 검증 수준: 구성요소 시험
// The planner's debug record (planning/planner_debug.hpp, P1-10): the junction yield's trace gives the
// same decision as without it and lists the vehicles it timed with their verdicts; every stop kind with
// why the one in force is in force and the others are not; the traffic lights on the lane with the
// game's state; the lane change block; the record's size.
#include "planning/planner_debug.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <cstdio>
#include <map>
#include <numbers>

using planning::YieldDecision;

namespace {
constexpr uint64_t junction_uid=0x04ba11321f870001ULL,light_uid=0x057be2c3c76b0001ULL;
LanePath straight(double y,long long path_id=1) {
    std::vector<std::array<double,2>> xy;
    for(double x=0;x<=1200;x+=5) xy.push_back({x,y});
    LanePath lane(xy,3.5);lane.path_id=path_id;
    return lane;
}
std::vector<std::array<double,2>> line(double x0,double y0,double x1,double y1) {
    std::vector<std::array<double,2>> out;
    const int n=int(std::ceil(std::hypot(x1-x0,y1-y0)/3));
    for(int i=0;i<=n;++i) out.push_back({x0+(x1-x0)*i/n,y0+(y1-y0)*i/n});
    return out;
}
// junction_yield_test.cpp's scene: a junction from 100 to 130 (stop line 98), a crossing at 115 with a
// priority 12 flow over our 5 coming from -y, the truck at path_s 0 at 10 m/s.
planning::World yield_world() {
    planning::World w;
    w.lane=straight(0);w.path_s=0;w.x=0;w.gap_front_m=6;w.gap_rear_m=15;
    w.speed=w.set_speed=10;w.acc=w.lcc=true;w.semaphores_age_s=.05;
    planning::Junction j;j.s=100;j.s_end=130;j.stop_line_s=98;j.prefab_uid=junction_uid;j.turn_deg=-89.5;j.priority=5;
    w.junctions={j};
    planning::Conflict c;c.s=115;c.prefab_uid=junction_uid;c.kind="cross";c.radius_m=6;c.own_priority=5;
    planning::ConflictFlow f;f.priority=12;f.approach=line(115,-80,115,0);
    planning::ConflictFlow low;low.priority=3;low.approach=line(115,80,115,0);
    c.others={f,low};
    w.conflicts={c};
    return w;
}
TrafficObject crosser(uint64_t id,double left,double speed) {return {id,115,-left,std::numbers::pi/2,speed,4.5,2};}
} // namespace

/// @brief 양보 판단 기록이 의사결정을 바꾸지 않고 고려한 차량을 남김
TEST(PlannerDebug,YieldTraceGivesTheSameDecisionAndListsTheVehiclesTimed) {
    auto w=yield_world();
    // Car 7 overlaps (9.25-10.75 s against ours 10.6-13.3 s), car 8 passes long before, car 9 waits far out.
    w.objects={crosser(7,70,7),crosser(8,30,14),crosser(9,40,0)};
    const planning::YieldSettings settings;
    const auto plain=planning::junction_yield(w,settings,{});
    planning::YieldTrace trace;
    const auto traced=planning::junction_yield(w,settings,{},&trace);
    EXPECT_EQ(plain.stop,traced.stop);EXPECT_EQ(plain.reason,traced.reason);EXPECT_EQ(plain.vehicle,traced.vehicle);
    EXPECT_EQ(plain.ours_in,traced.ours_in);EXPECT_EQ(plain.theirs_out,traced.theirs_out);
    ASSERT_TRUE(traced.stop);EXPECT_EQ(traced.vehicle,7u);
    ASSERT_EQ(trace.junctions.size(),1u);
    const auto& j=trace.junctions[0];
    EXPECT_EQ(j.prefab_uid,junction_uid);EXPECT_DOUBLE_EQ(j.stop_s,98);EXPECT_DOUBLE_EQ(j.distance_m,92);
    EXPECT_EQ(j.result,"yield: a vehicle with priority 12 over our 5");
    ASSERT_EQ(j.conflicts.size(),1u);
    const auto& c=j.conflicts[0];
    EXPECT_TRUE(c.skip.empty());EXPECT_NEAR(c.ours_in,10.6,1e-6);EXPECT_NEAR(c.ours_out,13.3,1e-6);
    ASSERT_EQ(c.flows.size(),1u);   // the yield ends the search: the priority 3 flow is not looked at
    const auto& f=c.flows[0];
    EXPECT_EQ(f.priority,12);ASSERT_EQ(f.vehicles.size(),3u);   // every group of the flow timed is listed
    int given=0,clear=0,waiting=0;
    for(const auto& v:f.vehicles) {
        if(v.id==7) {EXPECT_EQ(v.verdict,"overlaps, given way to");EXPECT_NEAR(v.in,9.25,1e-3);++given;}
        if(v.id==8) {EXPECT_EQ(v.verdict,"clear");++clear;}
        if(v.id==9) {EXPECT_EQ(v.verdict,"waiting");EXPECT_TRUE(std::isnan(v.in));++waiting;}
    }
    EXPECT_EQ(given+clear+waiting,3);
    // A go: both flows looked at, the lower one skipped with why.
    w.objects={crosser(8,30,14)};
    trace.clear();
    const auto go=planning::junction_yield(w,settings,{},&trace);
    EXPECT_FALSE(go.stop);EXPECT_EQ(go.reason,planning::junction_yield(w,settings,{}).reason);
    ASSERT_EQ(trace.junctions.size(),1u);EXPECT_EQ(trace.junctions[0].result,"go: clear");
    ASSERT_EQ(trace.junctions[0].conflicts[0].flows.size(),2u);
    EXPECT_EQ(trace.junctions[0].conflicts[0].flows[1].skip,"lower priority");
    // Stale traffic: the flow is to be given way to without vehicles.
    w.traffic_age_s=1;trace.clear();
    const auto unknown=planning::junction_yield(w,settings,{},&trace);
    EXPECT_TRUE(unknown.stop);EXPECT_FALSE(trace.traffic_known);EXPECT_EQ(trace.junctions[0].conflicts[0].flows[0].skip,"traffic unknown");
}

/// @brief 적용된 정지 사유와 다른 사유의 제외 이유를 구분
TEST(PlannerDebug,StopsSayWhichIsInForceAndWhyTheOthersAreNot) {
    planning::Context c;
    c.w=yield_world();c.w.path_s=10;
    c.signals=true;c.yields=true;c.barriers=false;
    // A red light at 60, a barrier at 50 (its kind off: shown only), a yield at 98 (farther).
    c.signal_stop.light=c.signal_stop.stop=true;c.signal_stop.s=60;c.signal_stop.distance_m=44;c.signal_stop.decel_mps2=1.19;
    c.signal_stop.reason="red";c.signal_stop.prefab_uid=light_uid;c.signal_stop.number=1;c.signal_stop.listed=true;
    c.barrier_stop.barrier=c.barrier_stop.stop=true;c.barrier_stop.s=50;c.barrier_stop.distance_m=34;c.barrier_stop.reason="closed";c.barrier_stop.prefab_uid=0x99;
    c.yield_stop.junction=c.yield_stop.stop=true;c.yield_stop.s=98;c.yield_stop.distance_m=82;c.yield_stop.prefab_uid=junction_uid;c.yield_stop.reason="a vehicle";
    c.yield_stop.vehicle=7;c.yield_stop.ours_in=8;c.yield_stop.ours_out=11;c.yield_stop.theirs_in=9;c.yield_stop.theirs_out=10;
    // The lights on the lane: one listed red, one 400 m out (beyond range), one passed long ago.
    planning::TrafficLight red;red.s=60;red.prefab_uid=light_uid;red.number=1;red.known=true;red.state=planning::signal_state::red;red.time_remaining_s=12.3;
    planning::TrafficLight far=red;far.s=450;
    planning::TrafficLight unlisted=red;unlisted.s=70;unlisted.number=2;unlisted.known=false;
    c.w.lights={red,far,unlisted};
    const auto j=planning::debug::planner_debug(c);
    EXPECT_EQ(j["stop_in_force"],"traffic_light");
    ASSERT_EQ(j["stops"].size(),3u);
    std::map<std::string,nlohmann::json> stops;
    for(const auto& s:j["stops"]) stops[s["kind"].get<std::string>()]=s;
    EXPECT_EQ(stops["traffic_light"]["verdict"],"in force");EXPECT_EQ(stops["traffic_light"]["prefab"],"57be2c3c76b0001");
    EXPECT_EQ(stops["traffic_light"]["number"],1);EXPECT_DOUBLE_EQ(stops["traffic_light"]["decel_mps2"].get<double>(),1.19);
    EXPECT_EQ(stops["barrier"]["verdict"],"off (shown only)");EXPECT_EQ(stops["barrier"]["on"],false);
    EXPECT_EQ(stops["yield"]["verdict"],"farther than traffic_light");EXPECT_EQ(stops["yield"]["vehicle"],7);
    // v^2 / (2 (82 - 2)) at 10 m/s.
    EXPECT_DOUBLE_EQ(stops["yield"]["decel_mps2"].get<double>(),.63);
    ASSERT_EQ(j["lights"].size(),2u);
    EXPECT_EQ(j["lights"][0]["state"],"red");EXPECT_DOUBLE_EQ(j["lights"][0]["remaining_s"].get<double>(),12.3);EXPECT_EQ(j["lights"][0]["in_list"],true);
    EXPECT_EQ(j["lights"][1]["in_list"],false);EXPECT_FALSE(j["lights"][1].contains("state"));
    EXPECT_DOUBLE_EQ(j["lights"][0]["distance_m"].get<double>(),44);
    // The lane change block: no wish, the gaps (no side lanes here).
    EXPECT_EQ(j["lane_change"]["want_side"],0);EXPECT_EQ(j["lane_change"]["fsm"]["state"],"Idle");
    EXPECT_TRUE(j["lane_change"]["gaps"]["left"].is_null());
    EXPECT_EQ(j["lane"]["path_id"],1);
    // The kind taken first at one line stays: a stop sign at the yield's line.
    c.signals=false;c.stop_signs=true;
    c.stop_sign.junction=c.stop_sign.stop=true;c.stop_sign.s=98;c.stop_sign.distance_m=82;c.stop_sign.reason="stopping";c.stop_sign.prefab_uid=junction_uid;
    const auto k=planning::debug::planner_debug(c);
    EXPECT_EQ(k["stop_in_force"],"stop_sign");
    for(const auto& s:k["stops"]) if(s["kind"]=="yield") EXPECT_EQ(s["verdict"],"same line as stop_sign");
    // The record stays small: about 1.5 KB here.
    EXPECT_LT(j.dump().size(),2500u)<<j.dump();
    std::printf("planner debug record: %zu bytes\n",j.dump().size());
}

/// @brief 행동 트리에서 생성한 판단 기록을 다시 읽을 수 있는지 확인
TEST(PlannerDebug,TreeTickFillsTheTraceAndTheRecordParses) {
    // The tree's JunctionYield node passes the trace when the context traces.
    planning::Context c;
    c.w=yield_world();c.trace=true;c.yields=true;
    c.w.objects={crosser(7,70,7)};
    BT::BehaviorTreeFactory factory;
    planning::register_nodes(factory,c);
    auto tree=factory.createTreeFromFile(ETS2_BEHAVIOR_TREE);
    c.begin();tree.tickOnce();c.end();
    EXPECT_TRUE(c.yield_stop.stop);
    ASSERT_EQ(c.yield_trace.junctions.size(),1u);
    const auto text=planning::debug::planner_debug(c).dump();
    const auto j=nlohmann::json::parse(text);
    ASSERT_TRUE(j.contains("junctions"));
    EXPECT_EQ(j["junctions"][0]["prefab"],"4ba11321f870001");
    EXPECT_EQ(j["junctions"][0]["conflicts"][0]["flows"][0]["vehicles"][0]["id"],7);
    EXPECT_EQ(j["stop_in_force"],"yield");
    // Without trace nothing is gathered; begin() clears the last tick's.
    c.trace=false;c.begin();tree.tickOnce();c.end();
    EXPECT_TRUE(c.yield_trace.junctions.empty());
    EXPECT_FALSE(planning::debug::planner_debug(c).contains("junctions"));
}
