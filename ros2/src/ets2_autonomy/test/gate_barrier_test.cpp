/// 검증 수준: 구성요소 시험
/// @covers ../src/planning/barrier_stop.hpp
/// @covers ../src/planning/behavior.hpp
// The game's gates without a lane file event in the planner (planning/world.hpp add_gate_barriers,
// planning/barrier_stop.hpp), on the 2026-12-07 drive's record (test/data/yard-20261207-gate.json,
// bag 20261207-021022-6a40681f): the company gate the truck hit at 02:18:31.5 at 51 km/h. The game
// listed it without a prefab (uid 0) and the lane file had no toll_gate event, so no stop was made.
// northward: the same gate hit again at 02:58:45.5 at 48 km/h with a trailer, driving the other way
// (bag 20261207-025741-3ede7dc0, the lane of the main lane file then): one entry, yaw south, for both
// directions; it began to open 1.1 s before the contact, so opening is no go.
// The other uid-0 entries in the same messages are the gates of the crossing road and of the way
// out; the state-4 kind-2 entries share the keys and places of a junction's traffic lights.
#include "planning/behavior.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <fstream>
#include <numbers>
#include <vector>

namespace bs=planning::barrier_state;

namespace {
const nlohmann::json& fixture() {
    static const nlohmann::json data=[] {
        std::ifstream in(ETS2_TEST_DATA "/yard-20261207-gate.json");
        return nlohmann::json::parse(in);
    }();
    return data;
}
LanePath lane_of(const nlohmann::json& l) {
    std::vector<std::array<double,2>> xy;
    for(const auto& p:l.at("points")) xy.push_back({p.at(0).get<double>(),p.at(1).get<double>()});
    LanePath lane(xy,l.at("lane_width_m").get<double>());
    lane.start_s=l.at("start_s").get<double>();lane.path_id=l.at("path_id").get<long long>();
    return lane;
}
std::vector<planning::SemaphoreEntry> entries_of(const nlohmann::json& list) {
    std::vector<planning::SemaphoreEntry> out;
    for(const auto& j:list) {
        planning::SemaphoreEntry e;
        e.prefab_uid=*planning::prefab_uid_from_hex(j.at("prefab_uid").get<std::string>());
        e.number=j.at("number").get<uint32_t>();e.kind=j.at("kind").get<uint8_t>();e.state=j.at("state").get<uint32_t>();
        e.x=j.at("x").get<double>();e.y=j.at("y").get<double>();e.yaw=j.at("yaw").get<double>();
        out.push_back(e);
    }
    return out;
}
// The planner's world at a recorded pose with the entries of one message, as planner_node fills it.
planning::World world_at(const nlohmann::json& lane,const nlohmann::json& pose,const nlohmann::json& entries) {
    planning::World w;
    w.lane=lane_of(lane);
    w.x=pose.at("x").get<double>();w.y=pose.at("y").get<double>();w.yaw=pose.at("yaw").get<double>();
    w.gap_front_m=fixture().at("truck_front_m").get<double>();
    w.path_s=w.lane->start_s+w.lane->project(w.x,w.y).s;
    w.semaphores_age_s=0;
    const auto list=entries_of(entries);
    planning::join_barriers(w.barriers,list,w.lane,planning::BarrierStopSettings{}.match_m);
    planning::add_gate_barriers(w.barriers,list,w.lane,planning::BarrierStopSettings{}.match_m);
    return w;
}
planning::World tick(size_t i,const char* pass=nullptr) {
    const auto& c=pass?fixture().at(pass):fixture();
    const auto& t=c.at("ticks").at(i);
    return world_at(c.at("lane"),t.at("pose"),t.at("entries"));
}
// The front bumper's place on the lane (provider arc length) at a recorded pose.
double bumper_s(const planning::World& w,const nlohmann::json& pose) {
    const double x=pose.at("x").get<double>(),y=pose.at("y").get<double>(),yaw=pose.at("yaw").get<double>();
    return w.lane->start_s+w.lane->project(x+w.gap_front_m*std::cos(yaw),y+w.gap_front_m*std::sin(yaw)).s;
}
} // namespace

/// @brief 기록된 회사 출입구 충돌 위치에 닫힌 차단기 정지 목표 생성
TEST(GateBarrier,TheClosedCompanyGateIsAStopWhereTheTruckHitIt) {
    const auto w=tick(0);
    ASSERT_EQ(w.barriers.size(),1u)<<"only the gate on the followed lane, not those of the crossing road or the way out";
    const auto& gate=w.barriers[0];
    EXPECT_TRUE(gate.gate);EXPECT_EQ(gate.prefab_uid,0u);EXPECT_TRUE(gate.known);EXPECT_EQ(gate.state,bs::closed);
    // The arm is where the truck's front bumper stopped dead in the crash.
    const double hit=bumper_s(w,fixture().at("crash").at("pose"));
    EXPECT_NEAR(gate.s_locator,hit,.5);
    const auto d=planning::barrier_stop(w,planning::BarrierStopSettings{},{});
    EXPECT_TRUE(d.stop);EXPECT_TRUE(d.gate);EXPECT_EQ(d.reason,"barrier closed (gate)");
    EXPECT_NEAR(d.s,gate.s_locator-planning::BarrierStopSettings{}.line_before_m,1e-9);
    // 02:18:21.8 at 50 km/h: the truck's front bumper 140 m before the line, within range_m.
    EXPECT_NEAR(d.distance_m,(w.y-w.gap_front_m)-(gate.y+1),1.0);   // the lane runs south here
    EXPECT_LT(d.distance_m,planning::BarrierStopSettings{}.range_m);
}

/// @brief 열리는 동안 대기하고 완전히 열린 뒤 통과 유지
TEST(GateBarrier,StopsWhileItOpensAndGoesOnceOpenHoldingThroughIt) {
    const planning::BarrierStopSettings settings;
    planning::BarrierStopDecision previous;
    for(size_t i=0;i<3;++i) {
        const auto d=planning::barrier_stop(tick(i),settings,previous);
        EXPECT_TRUE(d.stop)<<i;
        previous=d;
    }
    EXPECT_EQ(previous.reason,"barrier opening (gate)");
    // 02:18:35.6: open, the truck at its line: go, held until the line is passed.
    const auto open=planning::barrier_stop(tick(3),settings,previous);
    EXPECT_FALSE(open.stop);EXPECT_TRUE(open.go_held);EXPECT_EQ(open.reason,"barrier open");
    // It closes again (as at 02:18:42.6) with the truck driving through, its front bumper past the arm:
    // the go holds for this gate.
    auto w=tick(3);w.speed=2;
    for(auto& b:w.barriers) if(b.gate) b.state=bs::closing;
    const double arm=w.barriers.at(0).s_locator;
    w.path_s=arm-w.gap_front_m+.5;
    const auto closing=planning::barrier_stop(w,settings,open);
    EXPECT_FALSE(closing.stop);EXPECT_TRUE(closing.go_held);
    // Moving off from where drive_speed stands it (2 m before the line, 3 m before the arm): a stop.
    w.path_s=arm-w.gap_front_m-3;
    EXPECT_TRUE(planning::barrier_stop(w,settings,open).stop);
    // The truck still standing at its line: not passing, a stop.
    w.speed=0;
    EXPECT_TRUE(planning::barrier_stop(w,settings,open).stop);
    // Another gate with the same key 0:0 further on is not the one the go was held for.
    w=tick(3);
    for(auto& b:w.barriers) if(b.gate) {b.state=bs::closed;b.s=b.s_locator=b.s_locator+30;b.y-=30;}
    EXPECT_TRUE(planning::barrier_stop(w,settings,open).stop);
}

/// @brief 차단기가 작동하는 접근 거리 안에 정지선 설정
TEST(GateBarrier,TheStopLineIsWithinTheReachThatOpenedTheGate) {
    // The gate began to open (state 1 -> 2) at 02:18:30.5 with the front bumper this far before the
    // arm; the truck stands its stop_margin_m (drive_speed's default 2 m) before the stop line.
    const auto w=tick(2);
    const double arm=w.barriers.at(0).s_locator;
    const double opened_at=arm-bumper_s(w,fixture().at("opening_started").at("pose"));
    EXPECT_NEAR(opened_at,13.3,.3);
    EXPECT_LT(planning::BarrierStopSettings{}.line_before_m+2.0,opened_at);
}

/// @brief 반대편에서 같은 출입구로 접근해도 열릴 때까지 정지
TEST(GateBarrier,TheSameGateTheOtherWayIsAStopUntilOpen) {
    const planning::BarrierStopSettings settings;
    const auto& c=fixture().at("northward");
    const auto w=tick(0,"northward");
    ASSERT_EQ(w.barriers.size(),1u);
    const auto& gate=w.barriers[0];
    EXPECT_TRUE(gate.gate);EXPECT_EQ(gate.state,bs::closed);
    for(const auto& e:entries_of(c.at("ticks").at(0).at("entries")))
        if(e.x==gate.x && e.y==gate.y) EXPECT_GT(std::abs(std::remainder(e.yaw-w.lane->heading(gate.s-w.lane->start_s),2*std::numbers::pi)),3.0)<<"its yaw points against the lane";
    EXPECT_NEAR(gate.s_locator,bumper_s(w,c.at("crash").at("pose")),1.0);
    auto d=planning::barrier_stop(w,settings,{});
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"barrier closed (gate)");
    EXPECT_LT(d.distance_m,settings.range_m);
    // 02:58:44.43 it opens with the truck at 48 km/h, 1.1 s before the contact: still a stop.
    d=planning::barrier_stop(tick(1,"northward"),settings,d);
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.reason,"barrier opening (gate)");
    const auto w1=tick(1,"northward");
    EXPECT_NEAR(w1.barriers.at(0).s_locator-bumper_s(w1,c.at("opening_started").at("pose")),13.3,.3);
}

/// @brief 신호기 정보를 차단기로 오인하지 않음
TEST(GateBarrier,TrafficLightKeysOfKindTwoAreNoGate) {
    const auto& c=fixture().at("light_keys");
    const auto w=world_at(c.at("lane"),c.at("pose"),c.at("entries"));
    EXPECT_TRUE(w.barriers.empty());
    // Entry 0 (the light 3 m beside the lane) is within a gate's reach and faces along the lane: only
    // its state (4) keeps it out.
    const auto lane=lane_of(c.at("lane"));
    const auto& e=c.at("entries").at(0);
    const auto p=lane.project(e.at("x").get<double>(),e.at("y").get<double>());
    EXPECT_LT(p.d,lane.width/2+planning::GateMatch{}.side_m);
    EXPECT_LT(std::abs(std::remainder(e.at("yaw").get<double>()-lane.heading(p.s),2*std::numbers::pi)),.2);
    EXPECT_EQ(e.at("state").get<int>(),4);
}

/// @brief 반복 갱신 시 이전 차단기 항목 교체
TEST(GateBarrier,ReplacesItsOwnEntriesEveryCall) {
    auto w=tick(0);
    const auto list=entries_of(fixture().at("ticks").at(0).at("entries"));
    planning::add_gate_barriers(w.barriers,list,w.lane,6);
    planning::add_gate_barriers(w.barriers,list,w.lane,6);
    EXPECT_EQ(w.barriers.size(),1u);
}

// The crossing barrier 574dcc14aa1103b7:0 (profile crossing) of the 2026-12-07 drive
// (test/data/drive-20261207-toll-not-in-game.json, bag 20261207-030828-b303b1c8): the planner stopped
// for it 149.5 m out at 03:35:45.2 with its state unknown and held the truck at the line until the
// driver took over at 03:36:17. The game never listed an entry with its key on that approach, its
// list was not full (at most 52 of 64), and its nearest barrier entry (a company gate, open) stood
// 46 m from the barrier.
/// @brief 게임에 존재하지 않는 차단기로 인한 정지 방지
TEST(GateBarrier,ABarrierTheGameDoesNotHaveIsNoStop) {
    const auto data=[] {std::ifstream in(ETS2_TEST_DATA "/drive-20261207-toll-not-in-game.json");return nlohmann::json::parse(in);}();
    const planning::BarrierStopSettings settings;
    planning::BarrierStopDecision previous;
    for(const auto& t:data.at("ticks")) {
        planning::World w;
        w.lane=lane_of(data.at("lane"));
        w.x=t.at("pose").at("x").get<double>();w.y=t.at("pose").at("y").get<double>();
        w.gap_front_m=data.at("truck_front_m").get<double>();
        w.path_s=w.lane->start_s+w.lane->project(w.x,w.y).s;
        w.semaphores_age_s=0;
        ASSERT_LT(t.at("listed").get<size_t>(),planning::semaphore_list_limit);
        w.semaphores_reach_m=INFINITY;
        for(const auto& e:data.at("events")) if(auto b=planning::barrier_event(e)) w.barriers.push_back(*b);
        ASSERT_EQ(w.barriers.size(),1u);
        const auto list=entries_of(t.at("entries"));
        planning::join_barriers(w.barriers,list,w.lane,settings.match_m);
        planning::add_gate_barriers(w.barriers,list,w.lane,settings.match_m);
        ASSERT_EQ(w.barriers.size(),1u);
        EXPECT_FALSE(w.barriers[0].known);EXPECT_NEAR(w.barriers[0].entry_near_m,46.05,.1);
        // The stop line the planner logged, s=623.9.
        EXPECT_NEAR(planning::barrier_line(w.barriers[0],settings.line_before_m),623.9,.05);
        // The old decision held a stop for it; the new one ends it.
        previous.barrier=previous.stop=true;previous.prefab_uid=w.barriers[0].prefab_uid;previous.number=0;previous.reason="barrier state unknown";
        const auto d=planning::barrier_stop(w,settings,previous);
        EXPECT_TRUE(d.barrier);EXPECT_FALSE(d.stop)<<t.at("semaphores_time").get<std::string>();
        EXPECT_EQ(d.reason,"barrier not in the game");
        // A barrier entry of the game 10 m from it (a gate the join missed): a stop.
        auto with_gate=list;
        const auto p=w.lane->at(w.barriers[0].s_locator-w.lane->start_s);
        planning::SemaphoreEntry e;e.kind=2;e.state=bs::closed;e.x=p.x+10;e.y=p.y;e.yaw=std::numbers::pi/2;
        with_gate.push_back(e);
        planning::join_barriers(w.barriers,with_gate,w.lane,settings.match_m);
        EXPECT_TRUE(planning::barrier_stop(w,settings,{}).stop);
    }
}

// The toll plaza 4cd14de44866b317 of the 2026-12-09 drive (bag 20261209-182849-70b92e3c, lane file path 10 at
// 18:33:07, lane width 4.5 m): the lane file's toll_gate event names booth 2 (s_locator 911.733) for the lane
// going +x. Its barrier entries (x, y, yaw): 12 (6409.178, 19782.074), 2 (6409.476, 19776.701), 26 (6409.781,
// 19771.199), 3 (6410.230, 19763.113), all yaw 0.0555; 0, 25, 1, 10, 11 the other way at yaw -3.0861. At
// 18:33:21.9 booth 26 opened while booth 2 stayed closed, and the truck drove into arm 2 at 18:33:27.
namespace {
constexpr uint64_t plaza=0x4cd14de44866b317ULL;
std::optional<LanePath> plaza_lane() {
    // The lane file's points at provider s 906.337 to 916.272.
    LanePath lane(std::vector<std::array<double,2>>{{6404.2554,19773.4453},{6405.7515,19773.5273},{6407.2471,19773.6113},{6408.6328,19773.6875},
                                                    {6410.0181,19773.7656},{6411.4038,19773.8418},{6412.7891,19773.9180},{6414.1748,19773.9961}},4.5);
    lane.start_s=906.3373;lane.path_id=10;
    return lane;
}
std::vector<planning::SemaphoreEntry> plaza_entries(uint32_t state_2,uint32_t state_26) {
    std::vector<planning::SemaphoreEntry> out;
    const auto add=[&](uint32_t n,uint32_t state,double x,double y,double yaw) {
        planning::SemaphoreEntry e;e.prefab_uid=plaza;e.number=n;e.kind=2;e.state=state;e.x=x;e.y=y;e.yaw=yaw;out.push_back(e);
    };
    add(12,bs::closed,6409.178,19782.074,.0555);add(2,state_2,6409.476,19776.701,.0555);add(26,state_26,6409.781,19771.199,.0555);
    add(3,bs::closed,6410.230,19763.113,.0555);add(0,bs::closed,6398.705,19806.115,-3.0861);add(25,bs::open,6399.152,19798.074,-3.0861);
    add(1,bs::open,6399.460,19792.527,-3.0861);add(10,bs::closed,6399.761,19787.102,-3.0861);add(11,bs::open,6400.071,19781.519,-3.0861);
    return out;
}
planning::Barrier plaza_event(int number) {
    const auto e=nlohmann::json::parse(R"({"type":"toll_gate","s":909.3336,"prefab":"4cd14de44866b317","semaphore":)"+std::to_string(number)+
        R"(,"semaphore_type":"BarrierManualTimed","s_locator":911.7331,"booths":[{"semaphore":12,"semaphore_type":"BarrierAutomatic"},)"
        R"({"semaphore":2,"semaphore_type":"BarrierManualTimed"},{"semaphore":26,"semaphore_type":"UseProfile"}]})");
    return *planning::barrier_event(e);
}
} // namespace

// By hand: the lane's point at s 911.733 is 0.729 of the way from (6408.633, 19773.688) to (6410.018,
// 19773.766), (6409.643, 19773.744). From pivot 2 that is dx 0.167, dy -2.957: along the forward axis (cos,
// sin 0.0555) 0.003, to its right (sin, -cos) 2.962, within the 6 m arm. Pivot 26: dx -0.138, dy 2.545, to
// the right -2.549 (its arm reaches the other way). Pivot 12: dx 0.465, dy -8.330, 8.343: beyond the arm.
/// @brief 차단봉과 주행 차로의 실제 교차 위치 계산
TEST(GateBarrier,ThePlazaArmThatCrossesTheLaneByHand) {
    const auto lane=plaza_lane();
    const auto p=lane->at(911.7331-lane->start_s);
    EXPECT_NEAR(p.x,6409.643,.005);EXPECT_NEAR(p.y,19773.744,.005);
    EXPECT_NEAR(perception::arm_across(6409.476,19776.701,.0555,p.x,p.y,2),2.962,.01);
    EXPECT_NEAR(perception::arm_across(6409.781,19771.199,.0555,p.x,p.y,2),-2.549,.01);
    EXPECT_NEAR(perception::arm_across(6409.178,19782.074,.0555,p.x,p.y,2),8.343,.01);
    EXPECT_TRUE(perception::arm_crosses(6409.476,19776.701,.0555,p.x,p.y));
    EXPECT_FALSE(perception::arm_crosses(6409.781,19771.199,.0555,p.x,p.y));
    EXPECT_FALSE(perception::arm_crosses(6409.178,19782.074,.0555,p.x,p.y));
    // Three metres past the arm's line: no longer under it.
    EXPECT_TRUE(std::isnan(perception::arm_across(6409.476,19776.701,.0555,p.x+3,p.y,2)));
}

// 18:33:21.9: booth 26 open, booth 2 closed. The plaza's other booths are no gates of their own, so the
// only barrier is booth 2 and it is a stop (booth 26 used to come in as a gate whose stop line lay 6 mm
// nearer, and its open arm was a go).
/// @brief 옆 부스가 열려 있어도 현재 차로 차단봉에 정지
TEST(GateBarrier,TheRecordedPlazaStopsAtTheClosedArmBeside26Open) {
    planning::World w;
    w.lane=plaza_lane();w.path_s=895;w.gap_front_m=6;w.speed=8;w.semaphores_age_s=0;
    w.barriers={plaza_event(2)};
    const auto list=plaza_entries(bs::closed,bs::open);
    planning::join_barriers(w.barriers,list,w.lane,planning::BarrierStopSettings{}.match_m);
    planning::add_gate_barriers(w.barriers,list,w.lane,planning::BarrierStopSettings{}.match_m);
    ASSERT_EQ(w.barriers.size(),1u);
    EXPECT_EQ(w.barriers[0].number,2u);EXPECT_EQ(w.barriers[0].state,bs::closed);EXPECT_FALSE(w.barriers[0].gate);
    const auto d=planning::barrier_stop(w,planning::BarrierStopSettings{},{});
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.number,2u);EXPECT_EQ(d.reason,"barrier closed (manual booth)");
    EXPECT_NEAR(d.s,910.7331,1e-9);
}

// An event that names the booth beside (26) joins the arm that crosses the lane: booth 2, its state and its
// booth's type from the event.
/// @brief 식별자가 가리키는 봉이 차로 밖이면 실제로 가로막는 봉 선택
TEST(GateBarrier,AKeyWhoseArmMissesTheLaneTakesTheArmThatCrossesIt) {
    std::vector<planning::Barrier> barriers={plaza_event(26)};
    planning::join_barriers(barriers,plaza_entries(bs::closed,bs::open),plaza_lane(),6);
    ASSERT_TRUE(barriers[0].known);
    EXPECT_EQ(barriers[0].number,2u);EXPECT_EQ(barriers[0].state,bs::closed);EXPECT_EQ(barriers[0].semaphore_type,"BarrierManualTimed");
    // Without yaws the key decides.
    auto list=plaza_entries(bs::closed,bs::open);
    for(auto& e:list) e.yaw=NAN;
    barriers={plaza_event(26)};
    planning::join_barriers(barriers,list,plaza_lane(),6);
    EXPECT_EQ(barriers[0].number,26u);EXPECT_EQ(barriers[0].state,bs::open);
}
