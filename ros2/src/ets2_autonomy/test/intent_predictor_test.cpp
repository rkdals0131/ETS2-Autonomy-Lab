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

TEST(IntentPredictor,SceneJunctionLinesNameTheirPrefabAndCurve) {
    const auto s=pr::scene_space(scene());
    ASSERT_EQ(s.junction.size(),3u);ASSERT_EQ(s.junction_tags.size(),3u);ASSERT_EQ(s.lane.size(),1u);
    EXPECT_EQ(s.junction_tags[0].prefab,0x4ba12bfc0170000ULL);EXPECT_EQ(s.junction_tags[0].curve,10);
    EXPECT_EQ(s.junction_tags[1].curve,11);
    EXPECT_EQ(s.junction_tags[2].prefab,0u);EXPECT_EQ(s.junction_tags[2].curve,-1);   // an older provider's
}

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
    const auto planned=pr::planned_curves(intents);
    ctx.planned=&planned;s.predictor="intent";
    auto p=pr::predict({car},ctx,s);
    ASSERT_EQ(p.hypotheses.size(),1u);
    EXPECT_EQ(p.hypotheses[0].source,pr::Source::Intent);
    const auto& end=p.hypotheses[0].boxes.back();
    EXPECT_GT(end.y,20);   // gone up the turn
    // A plan naming a curve here only in a slot: that one too.
    const std::vector<planning::AiIntent> by_slot{plan(5,3,4,{10})};
    const auto slot_planned=pr::planned_curves(by_slot);
    ctx.planned=&slot_planned;
    p=pr::predict({car},ctx,s);
    ASSERT_EQ(p.hypotheses.size(),1u);EXPECT_EQ(p.hypotheses[0].source,pr::Source::Intent);
    EXPECT_NEAR(p.hypotheses[0].boxes.back().y,0,1e-3);
    // A plan without these curves, no plan for it, lines without tags: line's branches.
    const std::vector<planning::AiIntent> elsewhere{plan(5,3,4)};
    const auto other=pr::planned_curves(elsewhere);
    ctx.planned=&other;
    p=pr::predict({car},ctx,s);
    ASSERT_EQ(p.hypotheses.size(),2u);EXPECT_EQ(p.hypotheses[0].source,pr::Source::Line);
    const pr::PlannedCurves none;ctx.planned=&none;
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
