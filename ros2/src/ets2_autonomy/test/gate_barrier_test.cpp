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
    // It closes again (as at 02:18:42.6): the go holds for this gate.
    auto w=tick(3);
    for(auto& b:w.barriers) if(b.gate) b.state=bs::closing;
    const auto closing=planning::barrier_stop(w,settings,open);
    EXPECT_FALSE(closing.stop);EXPECT_TRUE(closing.go_held);
    // Another gate with the same key 0:0 further on is not the one the go was held for.
    w=tick(3);
    for(auto& b:w.barriers) if(b.gate) {b.state=bs::closed;b.s=b.s_locator=b.s_locator+30;b.y-=30;}
    EXPECT_TRUE(planning::barrier_stop(w,settings,open).stop);
}

TEST(GateBarrier,TheStopLineIsWithinTheReachThatOpenedTheGate) {
    // The gate began to open (state 1 -> 2) at 02:18:30.5 with the front bumper this far before the
    // arm; the truck stands its stop_margin_m (drive_speed's default 2 m) before the stop line.
    const auto w=tick(2);
    const double arm=w.barriers.at(0).s_locator;
    const double opened_at=arm-bumper_s(w,fixture().at("opening_started").at("pose"));
    EXPECT_NEAR(opened_at,13.3,.3);
    EXPECT_LT(planning::BarrierStopSettings{}.line_before_m+2.0,opened_at);
}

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
