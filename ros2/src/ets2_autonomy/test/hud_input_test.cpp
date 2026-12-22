/// 검증 수준: 구성요소 시험
// hud_node's inputs: points with non-finite coordinates left out, traffic arrays of unequal length,
// the lead's distance text, lane change dashes on a plan with a far point, scene lines and lights with non-finite coordinates.
#include "control/hud_input.hpp"
#include "control/hud_marks.hpp"
#include "control/hud_scene.hpp"
#include <gtest/gtest.h>
#include <limits>

namespace {
constexpr double kInf=std::numeric_limits<double>::infinity(),kNaN=std::numeric_limits<double>::quiet_NaN();
}

/// @brief 경로를 그릴 때 좌표에 NaN이나 무한대가 있는 점은 제외
TEST(HudInput,FinitePoints) {
    const std::vector<std::array<double,2>> in{{1,2},{kNaN,0},{3,kInf},{-kInf,4},{4,5}};
    const auto out=hud::finite_points(in,[](const auto& p) {return p;});
    ASSERT_EQ(out.size(),2u);
    EXPECT_EQ(out[0],(std::array<double,2>{1,2}));
    EXPECT_EQ(out[1],(std::array<double,2>{4,5}));
    EXPECT_TRUE(hud::finite_points(std::vector<std::array<double,2>>{},[](const auto& p) {return p;}).empty());
}

/// @brief 관련 배열이 공유하는 유효 구간만 사용
TEST(HudInput,CommonSize) {
    EXPECT_EQ(hud::common_size({3,3,2,3}),2u);
    EXPECT_EQ(hud::common_size({5}),5u);
    EXPECT_EQ(hud::common_size({}),0u);
}

/// @brief 내리막과 고가에서 경로 표시가 자기 도로의 높이를 따라간다.
TEST(HudInput,MarksFollowTheRoadHeight) {
    hud::Ground ground;
    // A road falling 5 % from 10 m, level from x 100 on, under a bridge at 11 m.
    ground.add({0,2,10},{100,2,5});ground.add({100,2,5},{200,2,5});
    ground.add({120,-50,11},{120,50,11});
    const hud::Stand truck{0,0,10,0,-.05};
    const auto z=hud::heights(ground,{{-10,0},{0,0},{50,0},{100,0},{120,0},{150,0}},truck);
    ASSERT_EQ(z.size(),6u);
    const double expected[]{10.5,10,7.5,5,5,5};
    // Behind the first line its end point is out of reach, so the slope continues.
    for(size_t i=0;i<6;++i) EXPECT_NEAR(z[i],expected[i],1e-9)<<i;
    // Without a map the truck's own slope carries on.
    const auto plane=hud::heights({},{{20,0},{40,3}},truck);
    EXPECT_NEAR(plane[0],9,1e-9);EXPECT_NEAR(plane[1],8,1e-9);
}

/// @brief 앞차 상태에 맞는 거리와 속도 표시
TEST(HudInput,LeadText) {
    // drive_speed without a lead: lead_valid false, lead_gap_m +inf (every such AssistState of the 2026-12-07 21:35 drive).
    EXPECT_EQ(hud::lead_text(false,kInf),"");
    EXPECT_EQ(hud::lead_text(true,kInf),"");
    EXPECT_EQ(hud::lead_text(true,kNaN),"");
    EXPECT_EQ(hud::lead_text(true,37.6),"  lead 37 m");
    EXPECT_EQ(hud::lead_text(false,37.6),"");
}

/// @brief 멀리 있는 계획 지점에도 차로 변경 점선 표시
TEST(HudInput,LaneChangeDashesOnAFarPlanPoint) {
    // A plan whose second point is 1e12 m away: dashes 8-26 m along it as on any straight plan,
    // one lane width to the right (ROS y negative): [8, 10.5], [14, 16.5], [20, 22.5]; the point at 26 m alone is no dash.
    hud::Composer composer;
    hud::Inputs in;in.lane_width=3.5;in.change_request=1;in.plan={{0,0},{1e12,0}};
    const auto marks=composer.update(in,.033);
    ASSERT_EQ(marks.size(),3u);
    for(size_t i=0;i<3;++i) {
        EXPECT_EQ(marks[i].kind,"lane_change");
        ASSERT_EQ(marks[i].points.size(),6u);
        EXPECT_DOUBLE_EQ(marks[i].points.front()[0],8+6.0*i);
        EXPECT_DOUBLE_EQ(marks[i].points.back()[0],10.5+6.0*i);
        EXPECT_DOUBLE_EQ(marks[i].points.front()[1],-3.5);
    }
}

/// @brief 일부 좌표가 NaN이나 무한대여도 나머지 도로와 신호는 표시
TEST(HudInput,SceneSkipsNonFinite) {
    nlohmann::json data{{"frame_id","world"},{"center",{0,0}},{"radius_m",180}};
    data["lines"]=nlohmann::json::array({
        {{"kind","edge"},{"points",{{0,0,0},{10,0,0}}}},
        {{"kind","lane"},{"points",{{0,0,0},{kInf,0,0}}}},
        {{"kind","junction"},{"points",{{0,0,0},{5,kNaN,0}}}},
    });
    data["signals"]=nlohmann::json::array({{{"position",{1,2,3}}},{{"position",{kInf,2,3}}}});
    const auto scene=hud::read_scene(data);
    ASSERT_TRUE(scene.valid);
    EXPECT_EQ(scene.edge.size(),2u);   // one segment: its two ends
    EXPECT_TRUE(scene.lane.empty());
    EXPECT_TRUE(scene.junction.empty());
    ASSERT_EQ(scene.lights.size(),1u);
    EXPECT_EQ(scene.lights[0].position[0],1);
}
