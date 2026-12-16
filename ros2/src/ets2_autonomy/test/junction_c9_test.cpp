/// 검증 수준: 구성요소 시험
// The junction entry on C9 (planning/junction_yield.hpp's C9 rules) without ROS: off
// and with its parts off it decides as the rule alone; the real rear; Slow instead of a wait, only one that
// reaches the yield line after the vehicles it lets pass, and after a Slow or a held wait the wait (not a go,
// not a Slow past the line) where no Slow holds; the approach
// cap; the defence against a vehicle below ours that cannot stop; the creep, its confirmation and the
// deadlock; the planner's speed cap and the decision words (behavior.hpp).
#include "planning/behavior.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <numbers>
#include <string>
#include <vector>

using planning::YieldDecision;
using planning::YieldSettings;

namespace {
constexpr uint64_t junction_uid=0x04ba11321f870001ULL;
constexpr double pi=std::numbers::pi;
LanePath lane_at(double y) {
    std::vector<std::array<double,2>> xy;
    for(double x=0;x<=1200;x+=5) xy.push_back({x,y});
    LanePath lane(xy,3.5);lane.path_id=1;
    return lane;
}
std::vector<std::array<double,2>> line(double x0,double y0,double x1,double y1) {
    std::vector<std::array<double,2>> out;
    const int n=int(std::ceil(std::hypot(x1-x0,y1-y0)/3));
    for(int i=0;i<=n;++i) out.push_back({x0+(x1-x0)*i/n,y0+(y1-y0)*i/n});
    return out;
}
planning::Junction junction(double s,double s_end,double stop_line) {
    planning::Junction j;j.s=s;j.s_end=s_end;j.stop_line_s=stop_line;j.prefab_uid=junction_uid;j.turn_deg=-89.5;j.priority=5;
    return j;
}
// The other flow crossing at x = s from the right (going +y), its approach from 80 m out.
planning::Conflict crossing(double s,int other_priority,int own=5) {
    planning::Conflict c;c.s=s;c.prefab_uid=junction_uid;c.kind="cross";c.radius_m=6;c.own_priority=own;
    planning::ConflictFlow f;f.priority=other_priority;f.approach=line(s,-80,s,0);
    c.others.push_back(f);
    return c;
}
TrafficObject crosser(uint64_t id,double x,double left,double speed,double length=4.5) {return {id,x,-left,pi/2,speed,length,2};}
// As junction_yield_test.cpp's: the truck at path_s, 10 m/s, a junction 100-130 with its line at 98, a
// crossing at 115 with a priority 12 flow over our 5. The yield line's reference point: 98 - 6 - 2 = 90.
planning::World world(double path_s=0) {
    planning::World w;
    w.lane=lane_at(0);w.path_s=path_s;w.x=path_s;w.gap_front_m=6;w.gap_rear_m=15;
    w.speed=w.set_speed=10;w.acc=w.lcc=true;w.semaphores_age_s=.05;
    w.junctions={junction(100,130,98)};
    w.conflicts={crossing(115,12)};
    return w;
}
// The overlap rule as before the courtesy at crossings and the margin's cap (the timings these tests solve).
YieldSettings rule_alone() {
    YieldSettings s;s.cross_follow=false;s.margin_max_s=INFINITY;s.standing_timeout_s=INFINITY;
    return s;
}
YieldSettings c9(bool parts=true) {
    YieldSettings s=rule_alone();s.c9=true;
    s.c9_rear=s.c9_slow=s.c9_approach=s.c9_creep=s.c9_defend=parts;
    return s;
}
} // namespace

/// @brief 추가 상호작용 판단을 끄면 기존 양보 규칙과 같은 결과
TEST(JunctionC9,WithItsPartsOffItDecidesAsTheRuleAlone) {
    // Every combination of the truck's place and speed and a crosser's distance and speed, decided once and
    // as a sequence (the hold, the clearing): the same stops, lines, vehicles and reasons (C9 adds the cell).
    const auto parts_off=c9(false);
    int stops=0,cases=0;
    for(const double path_s:{0.0,40.0,70.0,85.0})
        for(const double v:{0.0,5.0,10.0})
            for(const double left:{12.0,25.0,45.0,70.0})
                for(const double speed:{0.0,3.0,7.0,12.0}) {
                    auto w=world(path_s);w.speed=v;w.objects={crosser(7,115,left,speed)};
                    YieldDecision plain,on;
                    for(int k=0;k<12;++k) {
                        w.t=k*.1;
                        plain=planning::junction_yield(w,rule_alone(),plain);
                        on=planning::junction_yield(w,parts_off,on);
                        ASSERT_EQ(plain.stop,on.stop) << path_s << " " << v << " " << left << " " << speed << " t " << w.t;
                        ASSERT_EQ(plain.junction,on.junction);
                        EXPECT_DOUBLE_EQ(plain.s,on.s);
                        EXPECT_EQ(plain.vehicle,on.vehicle);
                        EXPECT_EQ(on.reason.rfind(plain.reason,0),0u) << on.reason << " | " << plain.reason;
                        EXPECT_TRUE(on.change.empty());
                        EXPECT_FALSE(std::isfinite(on.cap_mps));
                        stops+=on.stop;++cases;
                        // The crosser on along its flow.
                        w.objects[0].y+=speed*.1;
                    }
                }
    EXPECT_GT(stops,50);EXPECT_GT(cases-stops,50);   // both kinds were seen
    // Off (the default): no cells, no plan, no cap.
    auto w=world();w.objects={crosser(7,115,70,7)};
    const auto d=planning::junction_yield(w,rule_alone(),{});
    EXPECT_TRUE(d.stop);EXPECT_TRUE(d.cells.empty());EXPECT_FALSE(std::isfinite(d.cap_mps));EXPECT_TRUE(d.change.empty());
}

/// @brief 차체의 실제 후미 길이에 따라 충돌 구역 이탈 시각 보정
TEST(JunctionC9,TheRealRearLeavesTheZoneSooner) {
    // Theirs in at 17.7 s (4 m/s, front 70.8 m before the zone): within ours (out 13.3 s with the 15 m rear)
    // plus the margin (4.54 s), not with the body's real rear (12.6 m: out 13.07 s).
    auto w=world();w.objects={crosser(7,115,70.8+3+2.25,4)};
    w.body_rear_m=planning::body_rear_m(true);
    // The game's box trailer: kingpin 0.50 m behind base_link (GT trailer pose + configuration hook in the
    // 2026-12-07 recordings), the parking check point 5.066 + 7.045 m behind the kingpin.
    EXPECT_NEAR(w.body_rear_m,.50+5.066+7.045,.03);
    EXPECT_NEAR(planning::body_rear_m(false),2.0,1e-9);
    EXPECT_TRUE(planning::junction_yield(w,rule_alone(),{}).stop);
    // The rear alone (the other parts off: a Slow would let it pass too).
    auto s=c9(false);s.c9_rear=true;
    const auto d=planning::junction_yield(w,s,{});
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.reason.rfind("clear",0),0u);
    s.c9_rear=false;
    EXPECT_TRUE(planning::junction_yield(w,s,{}).stop);
    // Unknown (NaN): the gap rear.
    s.c9_rear=true;w.body_rear_m=NAN;
    EXPECT_TRUE(planning::junction_yield(w,s,{}).stop);
}

/// @brief 정지선 앞에서 멈출 여유가 있을 때 대기 대신 감속 선택
TEST(JunctionC9,SlowsInsteadOfWaitingWhileItCanStillStopAtTheLine) {
    // Theirs 9.25-10.75 s (margin 2.85 s), ours 10.6-13.3 s: the rule waits. Slowing lets it pass first:
    // the truck at the zone after 13.6 s. 7.5 m/s would do that but passes the line (90) at 11.6 s, before
    // the crosser is through: with the truck able to stop there (20 m at 2.5 m/s^2 from 10 m/s), not taken.
    auto w=world();w.objects={crosser(7,115,70,7)};
    EXPECT_TRUE(planning::junction_yield(w,rule_alone(),{}).stop);
    const auto d=planning::junction_yield(w,c9(),{});
    EXPECT_FALSE(d.stop);EXPECT_TRUE(d.junction);
    EXPECT_EQ(d.plan,prediction::Plan::Slow);EXPECT_EQ(d.change,"slow");
    EXPECT_LT(d.cap_mps,7.5);EXPECT_GE(d.cap_mps,1.0);
    EXPECT_EQ(d.reason.rfind("slow to ",0),0u) << d.reason;
    ASSERT_GE(d.deciding,0);EXPECT_EQ(d.cells[size_t(d.deciding)].front,7u);
    EXPECT_GT(d.ego_in,d.cells[size_t(d.deciding)].t_out+d.cells[size_t(d.deciding)].margin_s);
    // Without the Slow part: the wait (with the cell in its reason).
    auto s=c9();s.c9_slow=false;
    const auto wait=planning::junction_yield(w,s,{});
    EXPECT_TRUE(wait.stop);EXPECT_EQ(wait.plan,prediction::Plan::Wait);
    EXPECT_NE(wait.reason.find(": vehicle 7 (line"),std::string::npos) << wait.reason;
    // Equal priority, first come: the game's AI decides by arrival (it may wait for a slowing truck): no Slow.
    auto equal=w;equal.conflicts={crossing(115,5)};
    const auto first_come=planning::junction_yield(equal,c9(),{});
    EXPECT_TRUE(first_come.stop);EXPECT_EQ(first_come.plan,prediction::Plan::Wait);
        // A Slow keeps on while a cell's slack is under slow_keep_s (no slow-go-slow): the truck now at the
    // Slow's speed, the crosser nearer.
    w.t=.1;w.speed=d.cap_mps;
    const auto next=planning::junction_yield(w,c9(),d);
    EXPECT_FALSE(next.stop);
}

/// @brief 감속으로 해결할 수 없으면 진행하지 않고 대기로 전환
TEST(JunctionC9,ASlowThatNoLongerHoldsIsTheWaitNotAGo) {
    // The Slow of the test above, then the truck did not slow (10 m/s, front 13 m before the line: 4.5 m/s^2 to
    // stop there) and a crosser comes at once: no Slow holds. The rule alone, not held, stops where it can
    // (0.6 s at 10 m/s, then 2.5 m/s^2: 26 m on, the front at 111, before the zone at 112) past the line, at
    // 111 + 2; after the Slow C9 waits at the line (the rule had held its yield there).
    auto w=world();w.objects={crosser(7,115,70,7)};
    const auto slowed=planning::junction_yield(w,c9(),{});
    ASSERT_EQ(slowed.plan,prediction::Plan::Slow);EXPECT_TRUE(slowed.slow_line);
    w.t=.1;w.path_s=w.x=79;w.objects={crosser(7,115,15,7)};
    const auto plain=planning::junction_yield(w,rule_alone(),{});
    EXPECT_TRUE(plain.stop);EXPECT_NEAR(plain.s,113,1e-9);
    const auto d=planning::junction_yield(w,c9(),slowed);
    EXPECT_TRUE(d.stop) << d.reason;EXPECT_EQ(d.plan,prediction::Plan::Wait);
    EXPECT_DOUBLE_EQ(d.s,98.0);
}

/// @brief 정지선을 지나도 대기 결정을 유지하는 조건 확인
TEST(JunctionC9,PastTheLineItCouldStopAtAHeldWaitStaysAWait) {
    // The truck 1 m past the yield line's reference point (90) at 2.5 m/s, a crosser in 2.1-3.6 s: holding
    // 2.5 m/s it would reach the zone after the crosser, but it is past the line already. Held (a yield last
    // tick): the wait, as the rule alone. Not held: it still stops before the zone (1.25 m at 2.5 m/s^2), so
    // the rule alone yields too, its line past the stop line.
    auto w=world(91);w.speed=2.5;w.objects={crosser(7,115,20,7)};
    YieldDecision held;held.junction=true;held.stop=true;held.plan=prediction::Plan::Wait;held.prefab_uid=junction_uid;held.s=held.junction_stop_s=98;
    EXPECT_TRUE(planning::junction_yield(w,rule_alone(),held).stop);
    const auto d=planning::junction_yield(w,c9(),held);
    EXPECT_TRUE(d.stop) << d.reason;EXPECT_EQ(d.plan,prediction::Plan::Wait);
    const auto plain=planning::junction_yield(w,rule_alone(),{});
    EXPECT_TRUE(plain.stop);EXPECT_GT(plain.s,98);
}

/// @brief 통과 결정 후 교차로 접근 속도 제한
TEST(JunctionC9,TheApproachCapOnAGo) {
    // 20 m/s, a crosser through before ours with 2 s to spare: a go, at most sqrt(2^2 + 2 * 1.5 * (90 - 20)).
    auto w=world();w.speed=w.set_speed=20;w.objects={crosser(7,115,3+2.25+5.4*12,5.4)};
    const auto plain=planning::junction_yield(w,rule_alone(),{});
    ASSERT_FALSE(plain.stop);
    const auto d=planning::junction_yield(w,c9(),{});
    EXPECT_FALSE(d.stop);EXPECT_EQ(d.plan,prediction::Plan::Go);EXPECT_TRUE(d.approach);
    EXPECT_NEAR(d.cap_mps,std::sqrt(4+3*70.0),1e-6);
    EXPECT_NE(d.reason.find("approaching the yield line"),std::string::npos);
    // Nothing within the window (approach_window_s, 10 s; this one 20 s after it): no cap.
    w.objects={crosser(7,115,75,2)};
    EXPECT_FALSE(std::isfinite(planning::junction_yield(w,c9(),{}).cap_mps));
    // Without the part: none.
    auto s=c9();s.c9_approach=false;
    w.objects={crosser(7,115,3+2.25+5.4*12,5.4)};
    EXPECT_FALSE(std::isfinite(planning::junction_yield(w,s,{}).cap_mps));
}

/// @brief 상대가 멈출 수 없는 경우에 방어적 정지 적용
TEST(JunctionC9,DefendsOnlyAgainstOneThatCannotStop) {
    // A flow below ours (4 under 5). At 12 m/s 24.75 m before the zone it needs 2.9 m/s^2 to stop: it may
    // not, and its time overlaps ours (the truck's front 40 m from the zone at 10 m/s): the truck gives way.
    auto w=world(66);w.conflicts={crossing(115,4)};w.objects={crosser(7,115,30,12)};
    const auto plain=planning::junction_yield(w,rule_alone(),{});
    EXPECT_FALSE(plain.stop);EXPECT_EQ(plain.reason,"our priority");
    const auto d=planning::junction_yield(w,c9(),{});
    EXPECT_TRUE(d.stop);EXPECT_EQ(d.change,"defend");EXPECT_EQ(d.vehicle,7u);
    EXPECT_EQ(d.reason.rfind("a vehicle with priority 4 under our 5 that cannot stop before the zone",0),0u) << d.reason;
    // Far enough to stop (1.3 m/s^2 from 60 m): our priority.
    w.objects={crosser(7,115,60,12)};
    EXPECT_FALSE(planning::junction_yield(w,c9(),{}).stop);
    // Standing: it stays for the truck.
    w.objects={crosser(7,115,8,0)};
    EXPECT_FALSE(planning::junction_yield(w,c9(),{}).stop);
    // Without the part: the rule's.
    auto s=c9();s.c9_defend=false;
    w.objects={crosser(7,115,30,12)};
    EXPECT_FALSE(planning::junction_yield(w,s,{}).stop);
}

namespace {
// The truck standing at the yield line of a crossing just past it (102, zone 99-105) and a crosser standing
// 14 m out on the priority flow: the rule waits for its launch as long as it stands.
planning::World standoff() {
    auto w=world(90);w.speed=0;w.conflicts={crossing(102,12)};w.objects={crosser(7,102,14,0)};
    return w;
}
} // namespace

/// @brief 상대가 계속 정지한 경우 천천히 진입한 뒤 통과
TEST(JunctionC9,CreepsThenGoesWhenTheOtherStaysStanding) {
    auto w=standoff();
    YieldDecision plain,d;
    double creep_at=NAN,go_at=NAN;
    for(int k=0;k<120 && !std::isfinite(go_at);++k) {
        w.t=k*.1;
        plain=planning::junction_yield(w,rule_alone(),plain);
        if(w.path_s==90) EXPECT_TRUE(plain.stop) << w.t << " " << plain.reason;   // the rule waits (moved on, it has passed its line)
        d=planning::junction_yield(w,c9(),d);
        if(d.plan==prediction::Plan::Creep) {
            if(!std::isfinite(creep_at)) {
                creep_at=w.t;
                EXPECT_EQ(d.change,"creep");EXPECT_TRUE(d.stop);EXPECT_DOUBLE_EQ(d.cap_mps,1.0);
                EXPECT_NEAR(d.s,92.5+6+2,1e-6);   // to 3 m on, at most 0.5 m before the space (s 93)
            }
            // The truck creeps (the controller's part): there at once here.
            w.path_s=w.x=92.5;
        } else if(!d.stop) go_at=w.t;
        else if(std::isfinite(creep_at)) {
            ADD_FAILURE() << "a wait after the creep at " << w.t << ": " << d.reason;
            break;
        }
    }
    ASSERT_TRUE(std::isfinite(creep_at));
    EXPECT_NEAR(creep_at,4.1,.25);   // stood creep_after_s (4 s) at the line
    ASSERT_TRUE(std::isfinite(go_at));
    EXPECT_NEAR(go_at-creep_at,1.6,.3);   // confirmed after creep_confirm_s (1.5 s) at the creep's end
    EXPECT_EQ(d.reason.rfind("vehicle 7 stayed standing",0),0u) << d.reason;
    EXPECT_EQ(d.interaction.phase,prediction::Interaction::Going);
    // Next decision: still a go (the vehicle yields), the truck past the junction's line.
    w.t+=.1;w.speed=1;
    d=planning::junction_yield(w,c9(),d);
    EXPECT_FALSE(d.stop);
    // The other moving before the truck is in the space: the truck stops where it can.
    auto moved=d;
    w.t+=.1;w.objects[0].speed=3;
    moved=planning::junction_yield(w,c9(),moved);
    EXPECT_TRUE(moved.stop) << moved.reason << " phase " << prediction::Interaction::phase_name(moved.interaction.phase) << " junction " << moved.junction;
}

/// @brief 서행 진입이 불가능할 때 교착 상태 기록
TEST(JunctionC9,ADeadlockIsRecordedWhenNoCreepCanStart) {
    // No creeps allowed: after deadlock_s (6 s) of both standing it says so, waiting on.
    auto w=standoff();
    auto s=c9();s.c9_speed.interaction.max_creeps=0;
    YieldDecision d;
    for(int k=0;k<=70;++k) {w.t=k*.1;d=planning::junction_yield(w,s,d);ASSERT_TRUE(d.stop);}
    EXPECT_EQ(d.change,"deadlock");EXPECT_EQ(d.interaction.deadlocks,1);
    EXPECT_EQ(d.reason.rfind("deadlock with vehicle 7",0),0u) << d.reason;
    // Without the creep part: no interaction at all.
    s.c9_creep=false;d={};
    for(int k=0;k<=70;++k) {w.t=k*.1;d=planning::junction_yield(w,s,d);}
    EXPECT_TRUE(d.change.empty());EXPECT_EQ(d.interaction.phase,prediction::Interaction::None);
}

/// @brief 접근 속도 상한과 표시되는 판단 내용 대조
TEST(JunctionC9,TheSpeedCapAndTheDecisionWords) {
    planning::Context c;
    c.w=world();c.w.objects={crosser(7,115,70,7)};
    c.yields=true;
    // Off: no cap, the words as before.
    c.yield_stop=planning::junction_yield(c.w,c.yield_settings,{});
    EXPECT_FALSE(std::isfinite(c.speed_cap()));
    // On: the Slow's cap while the planner acts on it; shown only, none.
    c.yield_settings=c9();
    c.yield_stop=planning::junction_yield(c.w,c.yield_settings,{});
    ASSERT_EQ(c.yield_stop.plan,prediction::Plan::Slow);
    EXPECT_DOUBLE_EQ(c.speed_cap(),c.yield_stop.cap_mps);
    EXPECT_STREQ(planning::yield_words(c.yield_stop),"slow");
    c.yields=false;
    EXPECT_FALSE(std::isfinite(c.speed_cap()));
}
