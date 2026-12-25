/// 검증 수준: 구성요소 시험
// The C9 junction entry's parts in drive_speed without ROS: the scene's junction lines with their prefab and curve
// (prediction/ego_sweep.hpp scene_space), the intent predictor (prediction/predict.hpp: the line predictor's
// branches narrowed by the AI's plan, E4) and the planner's speed cap (control/planner_cap.hpp).
#include "control/planner_cap.hpp"
#include "planning/world.hpp"
#include "prediction/predict.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <numbers>
#include <vector>

namespace pr=prediction;

namespace {
// Two junction curves of prefab 4ba12bfc0170000 from (0, 0): curve 10 straight on along +x, curve 11 turning
// to +y (a quarter circle of 10 m radius); an older provider's line without the fields.
nlohmann::json scene() {
    nlohmann::json straight=nlohmann::json::array(),turn=nlohmann::json::array();
    for(int i=0;i<=10;++i) straight.push_back({2.0*i,0.0,0.0});
    for(int i=0;i<=10;++i) {const double a=i*std::numbers::pi/20;turn.push_back({10*std::sin(a),10-10*std::cos(a),0.0});}
    return {{"lines",{
        {{"kind","junction"},{"s0",0},{"points",straight},{"prefab","4ba12bfc0170000"},{"curve",10}},
        {{"kind","junction"},{"s0",0},{"points",turn},{"prefab","4ba12bfc0170000"},{"curve",11}},
        {{"kind","junction"},{"s0",0},{"points",{{0,5,0},{20,5,0}}}},
        {{"kind","lane"},{"s0",0},{"points",{{0,-3,0},{20,-3,0}}}}}}};
}
planning::AiIntent plan(uint64_t id,int first,int last,std::vector<int> slots={}) {
    planning::AiIntent a;a.id=id;
    planning::AiIntent::Segment road;road.kind=planning::AiIntent::road_lane;road.length=40;
    planning::AiIntent::Segment part;part.kind=planning::AiIntent::prefab_part;part.length=20;part.item_uid=0x4ba12bfc0170000ULL;part.curve_first=first;part.curve_last=last;
    a.segments={road,part};
    for(const int c:slots) a.slots.push_back({1,c});
    return a;
}
} // namespace

/// @brief 교차로 곡선에 시설과 곡선 식별자 연결
TEST(IntentPredictor,SceneJunctionLinesNameTheirPrefabAndCurve) {
    const auto s=pr::scene_space(scene());
    ASSERT_EQ(s.junction.size(),3u);ASSERT_EQ(s.junction_tags.size(),3u);ASSERT_EQ(s.lane.size(),1u);
    EXPECT_EQ(s.junction_tags[0].prefab,0x4ba12bfc0170000ULL);EXPECT_EQ(s.junction_tags[0].curve,10);
    EXPECT_EQ(s.junction_tags[1].curve,11);
    EXPECT_EQ(s.junction_tags[2].prefab,0u);EXPECT_EQ(s.junction_tags[2].curve,-1);   // an older provider's
}

/// @brief 예상 경로가 없을 때 차로 정보와 속도 순으로 후보 결정
TEST(IntentPredictor,ThePlanNarrowsTheBranchesElseLineThenVelocity) {
    const auto space=pr::scene_space(scene());
    // A car 10 m before the curves' common start heading +x: both curves are branches.
    pr::Actor car;car.id=5;car.front=5;car.x=-10;car.y=0;car.yaw=0;car.speed=8;car.length=4.5;car.width=2;
    pr::PredictContext ctx;ctx.lines=&space.junction;ctx.line_tags=&space.junction_tags;
    pr::PredictSettings s;s.predictor="line";
    const auto line=pr::predict({car},ctx,s);
    ASSERT_EQ(line.hypotheses.size(),2u);
    // Its plan turns (curve 11): that branch alone, from the intent.
    const std::vector<planning::AiIntent> intents{plan(5,11,11)};
    const auto planned=pr::planned_paths(intents);
    ctx.planned=&planned;s.predictor="intent";
    auto p=pr::predict({car},ctx,s);
    ASSERT_EQ(p.hypotheses.size(),1u);
    EXPECT_EQ(p.hypotheses[0].source,pr::Source::Intent);
    const auto& end=p.hypotheses[0].boxes.back();
    EXPECT_GT(end.y,20);   // gone up the turn
    // A plan naming a curve here only in a slot: that one too.
    const std::vector<planning::AiIntent> by_slot{plan(5,3,4,{10})};
    const auto slot_planned=pr::planned_paths(by_slot);
    ctx.planned=&slot_planned;
    p=pr::predict({car},ctx,s);
    ASSERT_EQ(p.hypotheses.size(),1u);EXPECT_EQ(p.hypotheses[0].source,pr::Source::Intent);
    EXPECT_NEAR(p.hypotheses[0].boxes.back().y,0,1e-3);
    // A plan without these curves, no plan for it, lines without tags: line's branches.
    const std::vector<planning::AiIntent> elsewhere{plan(5,3,4)};
    const auto other=pr::planned_paths(elsewhere);
    ctx.planned=&other;
    p=pr::predict({car},ctx,s);
    ASSERT_EQ(p.hypotheses.size(),2u);EXPECT_EQ(p.hypotheses[0].source,pr::Source::Line);
    const pr::PlannedPaths none;ctx.planned=&none;
    EXPECT_EQ(pr::predict({car},ctx,s).hypotheses.size(),2u);
    ctx.planned=&planned;ctx.line_tags=nullptr;
    EXPECT_EQ(pr::predict({car},ctx,s).hypotheses.size(),2u);
    // No branch (heading away): velocity.
    ctx.line_tags=&space.junction_tags;car.yaw=std::numbers::pi;
    p=pr::predict({car},ctx,s);
    ASSERT_EQ(p.hypotheses.size(),1u);EXPECT_EQ(p.hypotheses[0].source,pr::Source::Velocity);
    // A combination's plan is its front vehicle's.
    car.yaw=0;car.id=6;car.front=5;
    p=pr::predict({car},ctx,s);
    ASSERT_EQ(p.hypotheses.size(),1u);EXPECT_EQ(p.hypotheses[0].source,pr::Source::Intent);
}

/// @brief 트럭 도로가 x=0부터 (0, 100)을 중심으로 왼쪽으로 돈다. 왼쪽 4 m 차는 반지름 96 m, 마주 오는 왼쪽 8 m 차는
/// 92 m의 원을 따라 그 간격을 지킨다. 40도로 비껴가는 차는 직진한다.
TEST(IntentPredictor,TrafficAlongTheTrucksRoadKeepsItsDistanceToTheSide) {
    std::vector<pr::Xy> road{{-50,0}};
    for(int i=0;i<=180;++i) {const double a=i*std::numbers::pi/180;road.push_back({100*std::sin(a),100-100*std::cos(a)});}
    pr::PredictContext ctx;ctx.road=&road;
    pr::PredictSettings s;
    const auto at=[&](double x,double y,double yaw,double speed,double t) {
        pr::Actor car;car.id=5;car.front=5;car.x=x;car.y=y;car.yaw=yaw;car.speed=speed;car.length=4.5;car.width=2;
        return pr::predict({car},ctx,s).hypotheses.at(0).boxes.at(std::size_t(t/s.dt_s));
    };
    const double quarter=96*std::numbers::pi/2;
    const auto beside=at(-10,4,0,(10+quarter)/10,10);
    EXPECT_NEAR(beside.x,96,.1);EXPECT_NEAR(beside.y,100,.3);
    const auto oncoming=at(92,100,-std::numbers::pi/2,92*std::numbers::pi/2/10,10);
    EXPECT_NEAR(oncoming.x,0,.3);EXPECT_NEAR(oncoming.y,8,.1);
    const double yaw=40*std::numbers::pi/180;
    const auto leaving=at(-10,4,yaw,10,10);
    EXPECT_NEAR(leaving.x,-10+100*std::cos(yaw),1e-3);EXPECT_NEAR(leaving.y,4+100*std::sin(yaw),1e-3);
}

// Prefab 0xa: curve 1 (0, 0) to (10, 0); curve 2 a quarter circle about (10, 10) in 10 chords to (20, 10); curve 3
// on to (20, 20); curve 4 from curve 1's end straight on to (30, 0). Prefab 0xb: curve 0 (20, 60) to (20, 80).
/// @brief 이름 없는 연결 곡선에서도 누적 길이에 따라 차량 경로 추적
TEST(IntentPredictor,ThePlanIsFollowedThroughUnnamedChainCurvesAndRoadsByTheirLength) {
    nlohmann::json arc=nlohmann::json::array();
    for(int i=0;i<10;++i) {const double a=i*std::numbers::pi/20;arc.push_back({10+10*std::sin(a),10-10*std::cos(a),0.0});}
    arc.push_back({20.0,10.0,0.0});
    const auto line=[](const char* prefab,int curve,nlohmann::json points) {return nlohmann::json{{"kind","junction"},{"s0",0},{"points",points},{"prefab",prefab},{"curve",curve}};};
    const auto space=pr::scene_space({{"lines",{line("a",1,{{0,0,0},{10,0,0}}),line("a",2,arc),line("a",3,{{20,10,0},{20,20,0}}),
                                                line("a",4,{{10,0,0},{30,0,0}}),line("b",0,{{20,60,0},{20,80,0}})}}});
    planning::AiIntent a;a.id=5;
    planning::AiIntent::Segment road;road.kind=planning::AiIntent::road_lane;road.length=40;
    planning::AiIntent::Segment pa;pa.kind=planning::AiIntent::prefab_part;pa.length=35.7;pa.item_uid=0xa;pa.curve_first=1;pa.curve_last=3;
    planning::AiIntent::Segment gap=road;gap.length=50;
    planning::AiIntent::Segment pb=pa;pb.item_uid=0xb;pb.curve_first=0;pb.curve_last=0;pb.length=20;
    a.segments={road,pa,gap,pb};
    const auto planned=pr::planned_paths(std::vector<planning::AiIntent>{a});
    pr::PredictContext ctx;ctx.lines=&space.junction;ctx.line_tags=&space.junction_tags;ctx.planned=&planned;
    pr::PredictSettings s;s.predictor="intent";
    const auto at=[](const pr::Hypothesis& h,double t) {for(const auto& b:h.boxes) if(std::abs(b.t-t)<1e-3) return b;return pr::BoxAt{};};
    // On curve 1 at (5, 0), 10 m/s: curve 2 (10 chords of 2 * 10 * sin(pi / 40) = 1.5692 m) is not named, curve 3 is.
    pr::Actor car;car.id=5;car.front=5;car.x=5;car.y=0;car.yaw=0;car.speed=10;car.length=4.5;car.width=2;
    auto p=pr::predict({car},ctx,s);
    ASSERT_EQ(p.hypotheses.size(),1u);EXPECT_EQ(p.hypotheses[0].source,pr::Source::Intent);
    // 25 m: 5 + 15.692 to curve 3's start, 4.308 up it.
    EXPECT_NEAR(at(p.hypotheses[0],2.5).x,20,.05);EXPECT_NEAR(at(p.hypotheses[0],2.5).y,14.31,.05);
    // 55 m: curve 3 ends at 30.692; the road to prefab 0xb's curve is 50 m long, 40 m straight: 24.308 / 50 of the way.
    EXPECT_NEAR(at(p.hypotheses[0],5.5).x,20,.05);EXPECT_NEAR(at(p.hypotheses[0],5.5).y,39.45,.05);
    // 80 m before curve 1, beyond line_ahead_m: line has no branch, the plan does. 120 m: 115.692 to curve 3's end, 4.308 / 50 on.
    car.x=-80;
    s.predictor="line";
    p=pr::predict({car},ctx,s);
    ASSERT_EQ(p.hypotheses.size(),1u);EXPECT_EQ(p.hypotheses[0].source,pr::Source::Velocity);
    s.predictor="intent";
    p=pr::predict({car},ctx,s);
    ASSERT_EQ(p.hypotheses.size(),1u);EXPECT_EQ(p.hypotheses[0].source,pr::Source::Intent);
    EXPECT_NEAR(at(p.hypotheses[0],12).x,20,.05);EXPECT_NEAR(at(p.hypotheses[0],12).y,23.45,.05);
}

/// @brief 예측값은 0.5초만 유효하고 만료 사실은 한 번만 전달
TEST(PlannerCap,AValueCountsForHalfASecondAndItsLapseIsSaidOnce) {
    PlannerCap cap;
    EXPECT_FALSE(std::isfinite(cap.update(0)));EXPECT_FALSE(cap.lapse);   // nothing received: none, nothing to say
    cap.receive(1,4.2);
    EXPECT_DOUBLE_EQ(cap.update(1.2),4.2);
    EXPECT_DOUBLE_EQ(cap.update(1.5),4.2);
    EXPECT_FALSE(cap.lapse);
    EXPECT_FALSE(std::isfinite(cap.update(1.55)));EXPECT_TRUE(cap.lapse);   // stale: none, said once
    EXPECT_FALSE(std::isfinite(cap.update(1.6)));EXPECT_FALSE(cap.lapse);
    cap.receive(2,NAN);   // none, fresh
    EXPECT_FALSE(std::isfinite(cap.update(2.1)));EXPECT_FALSE(cap.lapse);
    EXPECT_FALSE(std::isfinite(cap.update(2.7)));EXPECT_TRUE(cap.lapse);
}
