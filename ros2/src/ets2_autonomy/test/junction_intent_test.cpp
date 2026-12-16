/// 검증 수준: 구성요소 시험
/// @covers ../src/planning/junction_yield.hpp
/// @covers ../src/planning/behavior.hpp
// The AI's exit intent in the junction yield (P1-17): the verdict per vehicle and conflict
// (planning/junction_intent.hpp: by uid, by position, auto), the TrafficState arrays as AiIntent, the
// conflict event's curve and in_prefab_m (world.hpp), the yield with the intent off, shadow and on
// (junction_yield.hpp: the exclusion and its exception near the zone), the debug record and the tree's
// decision the other way (behavior.hpp's yield_other).
#include "planning/behavior.hpp"
#include "planning/planner_debug.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <numbers>
#include <vector>

using planning::AiIntent;
using planning::ExitIntent;
using planning::IntentMatch;
using planning::IntentQuery;
using planning::YieldSettings;

namespace {
constexpr uint64_t prefab=0x04ba11321f870001ULL,other_prefab=0x04ba11321f870002ULL;
constexpr double pi=std::numbers::pi;
constexpr uint8_t road=AiIntent::road_lane,part=AiIntent::prefab_part;

AiIntent::Segment road_lane(double length,uint64_t uid=0) {return {road,length,uid,-1,-1,-1,-1};}
AiIntent::Segment prefab_part(double length,uint64_t uid,int node_in,int node_out,int first=0,int last=0) {return {part,length,uid,node_in,node_out,first,last};}
AiIntent intent(uint64_t id,std::vector<AiIntent::Segment> segments,std::vector<AiIntent::Slot> slots) {
    AiIntent a;a.id=id;a.segments=std::move(segments);a.slots=std::move(slots);
    return a;
}
// The conflict's other curves {12, 14}; the vehicle 4.5 m long at to_entry (centre to the prefab's entry).
IntentQuery query(double to_entry=NAN,uint64_t uid=prefab) {
    IntentQuery q;q.prefab=uid;q.curves={12,14};q.to_entry_m=to_entry;q.length_m=4.5;
    return q;
}

// junction_yield_test.cpp's scene: a straight lane along x, a junction from 100 to 130 (stop line 98), a
// crossing at 115 (radius 6) whose priority 12 flow (curve 12) comes from (115, -80) going +y and enters
// the prefab 20 m before the conflict point (in_prefab_m 20: the prefab's entry at y = -20).
LanePath lane_at(double y) {
    std::vector<std::array<double,2>> xy;
    for(double x=0;x<=1200;x+=5) xy.push_back({x,y});
    LanePath lane(xy,3.5);lane.path_id=1;lane.start_s=0;
    return lane;
}
std::vector<std::array<double,2>> line(double x0,double y0,double x1,double y1) {
    std::vector<std::array<double,2>> out;
    const int n=int(std::ceil(std::hypot(x1-x0,y1-y0)/3));
    for(int i=0;i<=n;++i) out.push_back({x0+(x1-x0)*i/n,y0+(y1-y0)*i/n});
    return out;
}
planning::World world(double path_s=0,double speed=10) {
    planning::World w;
    w.lane=lane_at(0);w.path_s=path_s;w.x=path_s;w.gap_front_m=6;w.gap_rear_m=15;
    w.speed=speed;w.set_speed=10;w.acc=w.lcc=true;w.semaphores_age_s=.05;
    planning::Junction j;j.s=100;j.s_end=130;j.stop_line_s=98;j.prefab_uid=prefab;j.turn_deg=-89.5;j.priority=5;
    w.junctions={j};
    planning::Conflict c;c.s=115;c.prefab_uid=prefab;c.kind="cross";c.radius_m=6;c.own_priority=5;
    planning::ConflictFlow f;f.priority=12;f.approach=line(115,-80,115,0);f.curve=12;f.in_prefab_m=20;
    c.others.push_back(f);
    w.conflicts={c};
    w.intents_known=true;
    return w;
}
// A vehicle on that flow `left` m (its centre) before the conflict point.
TrafficObject crosser(uint64_t id,double left,double speed,double length=4.5) {return {id,115,-left,pi/2,speed,length,2};}
// Its plan: on the road before the prefab (60 m), the prefab from node 0 to node out_node, a road after.
// With a slot of curve slot_curve on the prefab part (another curve: it leaves before the conflict).
AiIntent approaching(uint64_t id,int slot_curve,int out_node=1) {
    return intent(id,{road_lane(60),prefab_part(30,prefab,0,out_node,3,slot_curve),road_lane(200)},{{1,slot_curve}});
}
// Already inside the prefab (segment 0).
AiIntent inside(uint64_t id,int slot_curve) {return intent(id,{prefab_part(30,prefab,-1,1,3,slot_curve),road_lane(200)},{{0,slot_curve}});}
planning::YieldDecision decide(const planning::World& w,YieldSettings::Intent use,planning::YieldTrace* trace=nullptr) {
    YieldSettings s;s.intent=use;
    return planning::junction_yield(w,s,{},trace);
}
const planning::YieldTrace::Vehicle* traced(const planning::YieldTrace& t,uint64_t id) {
    for(const auto& j:t.junctions) for(const auto& c:j.conflicts) for(const auto& f:c.flows) for(const auto& v:f.vehicles) if(v.id==id) return &v;
    return nullptr;
}
} // namespace

/// @brief 충돌 곡선과 같은 연결 구간을 지나는 차량 식별
TEST(JunctionIntent,PassesWithASlotOfTheConflictsCurve) {
    const auto a=intent(7,{road_lane(60),prefab_part(30,prefab,0,1,3,12),road_lane(200)},{{1,9},{1,14}});
    const auto v=planning::exit_intent(&a,query());
    EXPECT_EQ(v.exit,ExitIntent::Passes);EXPECT_EQ(v.by,"uid");EXPECT_EQ(v.segment,1);
    EXPECT_EQ(v.why,"slot of curve 14 on segment 1");
}

/// @brief 진입 구간과 출구 정보로 먼저 빠져나갈 차량 식별
TEST(JunctionIntent,LeavesWithoutASlotAndAnExitNode) {
    const auto a=intent(7,{road_lane(60),prefab_part(30,prefab,0,2,3,9),road_lane(200)},{{1,9}});
    auto v=planning::exit_intent(&a,query());
    EXPECT_EQ(v.exit,ExitIntent::Leaves);EXPECT_EQ(v.by,"uid");
    EXPECT_EQ(v.why,"leaves at node 2 on segment 1, no slot of curve 12, 14");
    EXPECT_EQ(v.position,ExitIntent::Unknown);   // no place on the flow line given
    // The end of the published segments after the exit node is as good as a road lane.
    const auto last=intent(7,{road_lane(60),prefab_part(30,prefab,0,2)},{{1,9}});
    EXPECT_EQ(planning::exit_intent(&last,query()).exit,ExitIntent::Leaves);
    // Out into another prefab: by uid (another map item) it leaves; by position the next item is unknown.
    const auto into=intent(7,{road_lane(60),prefab_part(30,prefab,0,2),prefab_part(20,other_prefab,1,0)},{{1,9}});
    EXPECT_EQ(planning::exit_intent(&into,query()).exit,ExitIntent::Leaves);
    const auto into_unread=intent(7,{road_lane(60),prefab_part(30,prefab,0,2),prefab_part(20,0,1,0)},{{1,9}});
    v=planning::exit_intent(&into_unread,query());
    EXPECT_EQ(v.exit,ExitIntent::Unknown);EXPECT_EQ(v.why,"leaves into a prefab part of an unknown map item");
}

/// @brief 차량 진로를 특정할 수 없을 때 미상으로 유지
TEST(JunctionIntent,UnknownWhenTheListsCannotTell) {
    // No intent, no curve for the flow.
    EXPECT_EQ(planning::exit_intent(nullptr,query()).exit,ExitIntent::Unknown);
    EXPECT_EQ(planning::exit_intent(nullptr,query()).why,"no intent for it");
    const auto a=intent(7,{road_lane(60),prefab_part(30,prefab,0,2),road_lane(200)},{{1,9}});
    auto q=query();q.curves.clear();
    EXPECT_EQ(planning::exit_intent(&a,q).why,"the lane file names no curve for this flow");
    // The prefab not on its path.
    EXPECT_EQ(planning::exit_intent(&a,query(NAN,other_prefab)).exit,ExitIntent::Unknown);
    // The path ends inside the prefab.
    const auto ends=intent(7,{road_lane(60),prefab_part(30,prefab,0,-1)},{{1,9}});
    EXPECT_EQ(planning::exit_intent(&ends,query()).why,"its published path ends inside the prefab");
    // Eight slots, the last on the prefab's part: the list may have been cut before a slot of curve 12.
    std::vector<AiIntent::Slot> full;
    for(int k=0;k<8;++k) full.push_back({1,20+k});
    const auto cut=intent(7,{road_lane(60),prefab_part(30,prefab,0,2),road_lane(200)},full);
    EXPECT_EQ(planning::exit_intent(&cut,query()).why,"slot list full before its exit");
    // Eight slots, the last on a later segment: complete through the prefab.
    full.back().segment=3;
    const auto complete=intent(7,{road_lane(60),prefab_part(30,prefab,0,2),road_lane(50),prefab_part(20,other_prefab,0,1)},full);
    EXPECT_EQ(planning::exit_intent(&complete,query()).exit,ExitIntent::Leaves);
    // No slot at all from the prefab on: the rule list may not have been read that far.
    const auto none=intent(7,{road_lane(60),prefab_part(30,prefab,0,2),road_lane(200)},{});
    EXPECT_EQ(planning::exit_intent(&none,query()).exit,ExitIntent::Unknown);
}

/// @brief 식별자가 없는 차량은 위치로 출구 추정
TEST(JunctionIntent,ByPositionWithoutTheUid) {
    // Inside the prefab by the flow line (centre 20 m past its entry): segment 0, uids not read.
    const auto in=intent(7,{prefab_part(30,0,-1,1),road_lane(200)},{{0,9}});
    auto v=planning::exit_intent(&in,query(-20));
    EXPECT_EQ(v.exit,ExitIntent::Leaves);EXPECT_EQ(v.by,"position");EXPECT_EQ(v.uid,ExitIntent::Unknown);EXPECT_EQ(v.segment,0);
    // Inside by the line but on a road lane by its path: unknown.
    const auto on_road=intent(7,{road_lane(30),prefab_part(30,0,0,1),road_lane(200)},{{1,9}});
    EXPECT_EQ(planning::exit_intent(&on_road,query(-20)).exit,ExitIntent::Unknown);
    // At the entry (within half its length + 1 m): unknown.
    EXPECT_EQ(planning::exit_intent(&in,query(2)).why,"at the prefab's entry");
    // Before it: the one prefab part that can start 40 m ahead (segment 0 is 60 m long, progress unknown).
    const auto before=intent(7,{road_lane(60),prefab_part(30,0,0,1),road_lane(200),prefab_part(20,0,0,1)},{{1,9},{3,12}});
    v=planning::exit_intent(&before,query(40));
    EXPECT_EQ(v.exit,ExitIntent::Leaves);EXPECT_EQ(v.segment,1);
    // Two parts that can be that far: unknown.
    const auto two=intent(7,{road_lane(60),prefab_part(10,0,0,1),road_lane(5),prefab_part(20,0,0,1)},{{1,9},{3,12}});
    EXPECT_EQ(planning::exit_intent(&two,query(40)).why,"several prefab parts that far ahead on its path");
    // With the progress known (a later core) the window is narrow: 50 m along segment 0, the part 10 m ahead.
    auto known=two;known.progress_m=50;
    v=planning::exit_intent(&known,query(10));
    EXPECT_EQ(v.exit,ExitIntent::Leaves);EXPECT_EQ(v.segment,1);
    // Position alone (match position) also with uids; uid alone ignores the position.
    const auto both=intent(7,{prefab_part(30,prefab,-1,1),road_lane(200)},{{0,9}});
    EXPECT_EQ(planning::exit_intent(&both,query(-20),IntentMatch::Position).by,"position");
    EXPECT_EQ(planning::exit_intent(&both,query(NAN),IntentMatch::Uid).by,"uid");
}

/// @brief 차량 식별자와 위치로 추정한 출구의 일치 여부 확인
TEST(JunctionIntent,AutoTakesTheUidAndChecksItAgainstThePosition) {
    // By uid the prefab is segment 2 and left without a slot; by position (inside a prefab now) segment 0,
    // which has a slot of curve 12: they disagree, unknown.
    const auto a=intent(7,{prefab_part(30,other_prefab,-1,1),road_lane(40),prefab_part(30,prefab,0,1)},{{0,12},{2,9}});
    auto v=planning::exit_intent(&a,query(-20));
    EXPECT_EQ(v.uid,ExitIntent::Leaves);EXPECT_EQ(v.position,ExitIntent::Passes);
    EXPECT_EQ(v.exit,ExitIntent::Unknown);EXPECT_EQ(v.why,"uid and position disagree");
    // Uid alone takes it.
    EXPECT_EQ(planning::exit_intent(&a,query(-20),IntentMatch::Uid).exit,ExitIntent::Leaves);
    // Not found by uid, found by position on a part with another prefab's uid: unknown (auto), the position's
    // verdict with match position.
    const auto wrong=intent(7,{prefab_part(30,other_prefab,-1,1),road_lane(200)},{{0,9}});
    v=planning::exit_intent(&wrong,query(-20));
    EXPECT_EQ(v.exit,ExitIntent::Unknown);EXPECT_EQ(v.position,ExitIntent::Leaves);
    EXPECT_EQ(v.why,"by position on segment 0, whose uid is another prefab's");
    EXPECT_EQ(planning::exit_intent(&wrong,query(-20),IntentMatch::Position).exit,ExitIntent::Leaves);
}

namespace {
// A TrafficState stand-in with the message's field names (intents_from_message is a template).
struct Message {
    std::vector<uint64_t> id;
    std::vector<uint32_t> path_first;std::vector<uint8_t> path_count;std::vector<float> path_progress_m;
    std::vector<uint8_t> path_kind;std::vector<float> path_length_m;std::vector<uint64_t> path_item_uid;
    std::vector<int8_t> path_node_in,path_node_out;std::vector<int16_t> path_curve_first,path_curve_last;
    std::vector<uint32_t> blinker_first;std::vector<uint8_t> blinker_count,blinker_side;std::vector<float> blinker_start_m,blinker_end_m;
    std::vector<uint32_t> slot_first;std::vector<uint8_t> slot_count,slot_segment;std::vector<uint16_t> slot_curve;
};
Message two_vehicles() {
    Message m;
    m.id={7,8,9};                                   // 8: a trailer (no intent), 9: two segments
    m.path_first={0,1,1};m.path_count={1,0,2};m.path_progress_m={NAN,NAN,12.5f};
    m.path_kind={1,2,1};m.path_length_m={50,30,100};m.path_item_uid={0x10,prefab,0x11};
    m.path_node_in={-1,0,-1};m.path_node_out={-1,2,-1};m.path_curve_first={-1,3,-1};m.path_curve_last={-1,9,-1};
    m.blinker_first={0,0,0};m.blinker_count={0,0,1};m.blinker_side={2};m.blinker_start_m={10};m.blinker_end_m={NAN};
    m.slot_first={0,0,0};m.slot_count={0,0,2};m.slot_segment={0,0};m.slot_curve={9,4};
    return m;
}
} // namespace

/// @brief 교통 상태 배열에서 차량별 회전 의도 복원
TEST(JunctionIntent,FromTheTrafficStateArrays) {
    auto m=two_vehicles();
    auto out=planning::intents_from_message(m);
    ASSERT_TRUE(out);ASSERT_EQ(out->size(),2u);
    EXPECT_EQ((*out)[0].id,7u);EXPECT_EQ((*out)[0].segments.size(),1u);EXPECT_TRUE(std::isnan((*out)[0].progress_m));
    const auto& b=(*out)[1];
    EXPECT_EQ(b.id,9u);ASSERT_EQ(b.segments.size(),2u);EXPECT_DOUBLE_EQ(b.progress_m,12.5);
    EXPECT_EQ(b.segments[0].kind,part);EXPECT_EQ(b.segments[0].item_uid,prefab);EXPECT_EQ(b.segments[0].node_in,0);EXPECT_EQ(b.segments[0].node_out,2);
    EXPECT_EQ(b.segments[0].curve_first,3);EXPECT_EQ(b.segments[0].curve_last,9);EXPECT_EQ(b.segments[1].kind,road);
    ASSERT_EQ(b.slots.size(),2u);EXPECT_EQ(b.slots[1].curve,4);
    ASSERT_EQ(b.blinkers.size(),1u);EXPECT_EQ(b.blinkers[0].side,1);EXPECT_TRUE(std::isnan(b.blinkers[0].end));
    // An older relay: no intent arrays while there are vehicles.
    Message old;old.id={7,8};
    EXPECT_FALSE(planning::intents_from_message(old));
    // A span past its array, or arrays that do not line up: none at all.
    m=two_vehicles();m.path_count[2]=3;
    EXPECT_FALSE(planning::intents_from_message(m));
    m=two_vehicles();m.slot_curve.pop_back();
    EXPECT_FALSE(planning::intents_from_message(m));
}

/// @brief 교차로 내부 곡선과 충돌 이벤트 연결
TEST(JunctionIntent,ConflictEventCurveAndInPrefab) {
    const auto e=nlohmann::json::parse(R"({"type":"conflict","s":296.4,"prefab":"4ba11321f870001","kind":"merge","radius_m":7.3,"own_priority":6,
        "others":[{"priority":12,"curve":33,"signal":null,"approach":[[1,2],[3,4]],"approach_m":2.83,"in_prefab_m":61.5},
                  {"priority":12,"signal":null,"approach":[[1,2],[3,4]]}]})");
    const auto c=planning::conflict_event(e);
    ASSERT_TRUE(c);ASSERT_EQ(c->others.size(),2u);
    EXPECT_EQ(c->others[0].curve,33);EXPECT_DOUBLE_EQ(c->others[0].in_prefab_m,61.5);
    EXPECT_EQ(c->others[1].curve,-1);EXPECT_TRUE(std::isnan(c->others[1].in_prefab_m));   // an older lane file
    // Without its own curve a flow's intent is unknown (no curves asked).
    EXPECT_TRUE(planning::yield_detail::intent_curves(*c,c->others[1]).empty());
    EXPECT_EQ(planning::yield_detail::intent_curves(*c,c->others[0]),std::vector<int>{33});
}

/// @brief 진로 예측 해제와 관찰 전용 및 제어 적용의 차이 비교
TEST(JunctionIntentYield,OffShadowAndOn) {
    // The truck at 10 m/s from 0 (in the zone 10.6-13.3 s), a vehicle 70 m out at 7 m/s (9.25-10.75 s):
    // it gives way to it. The vehicle's plan leaves the prefab at node 1 without the conflict's slot.
    auto w=world();
    w.objects={crosser(7,70,7)};w.intents={approaching(7,9)};
    planning::YieldTrace trace;
    auto d=decide(w,YieldSettings::Intent::Off,&trace);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.vehicle,7u);EXPECT_EQ(d.intent,"");
    ASSERT_TRUE(traced(trace,7));EXPECT_EQ(traced(trace,7)->intent,"");
    // Shadow: the same decision, the vehicle's intent in the trace and on the decision.
    trace.clear();
    d=decide(w,YieldSettings::Intent::Shadow,&trace);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.vehicle,7u);
    EXPECT_EQ(d.intent,"leaves (uid: leaves at node 1 on segment 1, no slot of curve 12)");
    auto v=traced(trace,7);
    ASSERT_TRUE(v);EXPECT_EQ(v->intent,"leaves");EXPECT_EQ(v->intent_by,"uid");EXPECT_EQ(v->intent_uid,"leaves");
    EXPECT_EQ(v->intent_position,"leaves");   // centre 10 m from the line's start: 50 m before the prefab, segment 1
    EXPECT_FALSE(v->intent_kept);EXPECT_EQ(v->verdict,"overlaps, given way to");
    // A vehicle already out of the zone is not judged.
    w.objects.push_back(crosser(8,-10,7));w.intents.push_back(approaching(8,9));
    trace.clear();
    EXPECT_TRUE(decide(w,YieldSettings::Intent::Shadow,&trace).stop);
    ASSERT_TRUE(traced(trace,8));EXPECT_EQ(traced(trace,8)->verdict,"out of the zone");EXPECT_EQ(traced(trace,8)->intent,"");
    w.objects.pop_back();w.intents.pop_back();
    // On: passed over, the truck goes.
    trace.clear();
    d=decide(w,YieldSettings::Intent::On,&trace);
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason,"clear");
    v=traced(trace,7);
    ASSERT_TRUE(v);EXPECT_EQ(v->verdict,"leaves before the conflict (intent)");
    // A vehicle that passes (a slot of curve 12), one without intent and traffic without intent arrays: given way to.
    w.intents={approaching(7,12)};
    EXPECT_TRUE(decide(w,YieldSettings::Intent::On).stop);
    w.intents.clear();
    EXPECT_TRUE(decide(w,YieldSettings::Intent::On).stop);
    w.intents={approaching(7,9)};w.intents_known=false;
    trace.clear();
    EXPECT_TRUE(decide(w,YieldSettings::Intent::On,&trace).stop);
    EXPECT_EQ(traced(trace,7)->intent,"");
}

/// @brief 충돌 구역 근처에서 기존 진로 추정 유지
TEST(JunctionIntentYield,KeptNearTheZone) {
    // The truck standing at its stop line (front at 96: in the zone 7.5-11.8 s). A vehicle inside the
    // prefab at 1 m/s that leaves before the conflict:
    //   its centre 14 m out (front 8.75 m before the zone's start, beyond r / 2 + 3 m = 6 m): passed over;
    //   its centre 10 m out (front 4.75 m before it): kept, the truck gives way.
    auto w=world(90,0);
    w.objects={crosser(7,14,1)};w.intents={inside(7,9)};
    planning::YieldTrace trace;
    auto d=decide(w,YieldSettings::Intent::Off);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.vehicle,7u);
    d=decide(w,YieldSettings::Intent::On,&trace);
    EXPECT_FALSE(d.stop);
    EXPECT_EQ(traced(trace,7)->verdict,"leaves before the conflict (intent)");
    EXPECT_EQ(traced(trace,7)->intent_position,"leaves");   // 6 m inside the prefab by the line: segment 0
    w.objects={crosser(7,10,1)};
    trace.clear();
    d=decide(w,YieldSettings::Intent::On,&trace);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.vehicle,7u);
    EXPECT_EQ(d.intent,"leaves (uid: leaves at node 1 on segment 0, no slot of curve 12), kept near the zone");
    EXPECT_TRUE(traced(trace,7)->intent_kept);
    // A larger keep distance keeps the farther one too.
    YieldSettings s;s.intent=YieldSettings::Intent::On;s.intent_keep_m=7;
    w.objects={crosser(7,14,1)};
    EXPECT_TRUE(planning::junction_yield(w,s,{}).stop);
}

/// @brief 관측 변화에도 확정된 진로 판단 유지
TEST(JunctionIntentYield,TheVerdictHolds) {
    // Judged to leave at t 0: the truck goes. Its intent then gone (unknown): still leaving for 3 s after
    // the last definite verdict, then given way to again.
    YieldSettings s;s.intent=YieldSettings::Intent::On;
    auto w=world();
    w.objects={crosser(7,70,7)};w.intents={approaching(7,9)};
    auto d=planning::junction_yield(w,s,{});
    EXPECT_FALSE(d.stop);
    ASSERT_EQ(d.intent_memo.size(),1u);
    EXPECT_EQ(d.intent_memo[0].vehicle,7u);EXPECT_EQ(d.intent_memo[0].curve,12);EXPECT_EQ(d.intent_memo[0].exit,ExitIntent::Leaves);
    w.intents.clear();w.t=2;
    planning::YieldTrace trace;
    d=planning::junction_yield(w,s,d,&trace);
    EXPECT_FALSE(d.stop);
    ASSERT_TRUE(traced(trace,7));EXPECT_EQ(traced(trace,7)->intent_by,"held");
    EXPECT_EQ(traced(trace,7)->intent_why,"held 2.0 s: it was judged to leave (now unknown: no intent for it)");
    EXPECT_DOUBLE_EQ(d.intent_memo[0].since,0);   // held from the last definite verdict
    w.t=3.5;
    d=planning::junction_yield(w,s,d);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.vehicle,7u);EXPECT_TRUE(d.intent_memo.empty());
    // Judged to pass, then to leave: it still passes.
    w.t=0;w.intents={approaching(7,12)};
    d=planning::junction_yield(w,s,{});
    EXPECT_TRUE(d.stop);ASSERT_EQ(d.intent_memo.size(),1u);EXPECT_EQ(d.intent_memo[0].exit,ExitIntent::Passes);
    w.t=.1;w.intents={approaching(7,9)};
    trace.clear();
    d=planning::junction_yield(w,s,d,&trace);
    EXPECT_TRUE(d.stop);EXPECT_EQ(traced(trace,7)->intent,"passes");EXPECT_EQ(traced(trace,7)->intent_by,"held");
    // Without a previous decision it would leave.
    EXPECT_FALSE(planning::junction_yield(w,s,{}).stop);
}

/// @brief 진로 예측을 다르게 적용했을 때의 양보 결정을 기록
TEST(JunctionIntentYield,TheTreeRecordsTheOtherWay) {
    planning::Context c;
    BT::BehaviorTreeFactory factory;
    planning::register_nodes(factory,c);
    auto tree=factory.createTreeFromFile(ETS2_BEHAVIOR_TREE);
    c.trace=true;c.yields=true;
    c.w=world();c.w.objects={crosser(7,70,7)};c.w.intents={approaching(7,9)};
    const auto tick=[&](double t) {c.w.t=t;c.begin();tree.tickOnce();c.end();};
    // Off: nothing the other way, no intent in the record.
    tick(0);
    EXPECT_TRUE(c.yield_stop.stop);EXPECT_FALSE(c.yield_other.junction);
    auto record=planning::debug::planner_debug(c);
    EXPECT_FALSE(record.contains("yield_intent"));
    // Shadow: the truck still gives way; with the intent it would go.
    c.yield_settings.intent=YieldSettings::Intent::Shadow;
    tick(.1);
    EXPECT_TRUE(c.yield_stop.stop);EXPECT_FALSE(c.yield_other.stop);EXPECT_EQ(c.yield_other.reason,"clear");
    record=planning::debug::planner_debug(c);
    ASSERT_TRUE(record.contains("yield_intent"));
    const auto& yi=record["yield_intent"];
    EXPECT_EQ(yi["mode"],"shadow");EXPECT_EQ(yi["available"],true);EXPECT_EQ(yi["differs"],true);
    EXPECT_EQ(yi["with_intent"]["stop"],false);EXPECT_EQ(yi["with_intent"]["reason"],"clear");
    EXPECT_EQ(yi["given_way_to"],"leaves (uid: leaves at node 1 on segment 1, no slot of curve 12)");
    const auto& vehicle=record["junctions"][0]["conflicts"][0]["flows"][0]["vehicles"][0];
    EXPECT_EQ(vehicle["id"],7);EXPECT_EQ(vehicle["intent"]["exit"],"leaves");EXPECT_EQ(vehicle["intent"]["by"],"uid");
    EXPECT_EQ(vehicle["intent"]["position"],"leaves");EXPECT_FALSE(vehicle["intent"].contains("kept"));
    auto out=planning::stop_output(c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,4);   // the stop point as without the intent
    // On: the truck goes; without the intent it would give way.
    c.yield_settings.intent=YieldSettings::Intent::On;
    c.yield_stop={};c.yield_other={};
    tick(.2);
    EXPECT_FALSE(c.yield_stop.stop);EXPECT_TRUE(c.yield_other.stop);EXPECT_EQ(c.yield_other.vehicle,7u);
    record=planning::debug::planner_debug(c);
    EXPECT_EQ(record["yield_intent"]["without_intent"]["stop"],true);EXPECT_EQ(record["yield_intent"]["without_intent"]["vehicle"],7);
    out=planning::stop_output(c);
    ASSERT_TRUE(out);EXPECT_EQ(out->reason,0);
}
