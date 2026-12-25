/// 검증 수준: 구성요소 시험
#include "planning/junction_intent.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <numbers>
#include <vector>

using planning::AiIntent;
using planning::ExitIntent;
using planning::IntentMatch;
using planning::IntentQuery;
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

// Its plan: on the road before the prefab (60 m), the prefab from node 0 to node out_node, a road after.
// With a slot of curve slot_curve on the prefab part (another curve: it leaves before the conflict).
AiIntent approaching(uint64_t id,int slot_curve,int out_node=1) {
    return intent(id,{road_lane(60),prefab_part(30,prefab,0,out_node,3,slot_curve),road_lane(200)},{{1,slot_curve}});
}
// Already inside the prefab (segment 0).
AiIntent inside(uint64_t id,int slot_curve) {return intent(id,{prefab_part(30,prefab,-1,1,3,slot_curve),road_lane(200)},{{0,slot_curve}});}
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
}
