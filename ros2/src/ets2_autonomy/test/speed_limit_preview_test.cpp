/// 검증 수준: 단위 시험
// The lane file's speed limits ahead as drive_speed's cap (control/speed_limit_preview.hpp, docs/32
// contract C4, P2-8): the events, the deceleration profile to a lower limit, no rise before the game's
// limit changes, the hold of a passed limit, limit 0 and null, and the file source.
#include "control/speed_limit_preview.hpp"
#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <vector>

namespace {
constexpr double kmh=1/3.6;
// drive_speed's cap from the game's limit (0 none): its tolerance and margin.
double game_target(double limit_mps,const LimitPreviewSettings& s) {return limit_mps>0?limit_target(limit_mps,s):INFINITY;}
} // namespace

/// @brief 지도 제공기의 제한속도 이벤트 위치와 속도 해석
TEST(SpeedLimitPreview,ParseTheProvidersEvents) {
    const auto events=nlohmann::json::parse(R"([
        {"type":"speed_limit","s":349.61,"limit_mps":22.22,"source":"default","truck":true,"rule":"motorway_st"},
        {"type":"speed_limit","s":114.76,"limit_mps":16.67,"source":"sign","truck":false,"rule":"limit_60"},
        {"type":"speed_limit","s":500,"limit_mps":0,"source":"rule","truck":false,"rule":"gas_area"},
        {"type":"speed_limit","s":600,"limit_mps":null,"source":"default","truck":true,"rule":null},
        {"type":"speed_limit","s":"x","limit_mps":10},
        {"type":"speed_limit","s":700,"limit_mps":-1},
        {"type":"junction","s":10,"s_end":20,"prefab":"1"},
        {"type":"traffic_light","s":5,"limit_mps":3}])");
    const auto limits=speed_limit_events(events);
    ASSERT_EQ(limits.size(),3u);                                       // null, a bad s, a negative limit and other types left out
    EXPECT_DOUBLE_EQ(limits[0].s,114.76);EXPECT_DOUBLE_EQ(limits[0].limit_mps,16.67);   // in s order
    EXPECT_DOUBLE_EQ(limits[1].s,349.61);EXPECT_DOUBLE_EQ(limits[2].limit_mps,0);
    EXPECT_FALSE(speed_limit_event(events[3]));
    EXPECT_TRUE(speed_limit_events(nlohmann::json::object()).empty());
}

/// 표지 2 m 전까지 목표 속도 하향
/// [단위 시험](../../../../docs/game_rules.md#req-ets-limit-preview)
TEST(SpeedLimitPreview,ALowerLimitAheadIsReachedBy2mBeforeItsSign) {
    // 80 km/h now, 60 from s 500: the target falls on a 0.45 m/s^2 ramp to 60's (64.3 km/h with the
    // 9 % tolerance less 0.3 m/s) at the front bumper 2 m before the sign.
    const LimitPreviewSettings s;
    const std::vector<SpeedLimitEvent> events{{500,60*kmh}};
    const double v80=game_target(80*kmh,s),v60=limit_target(60*kmh,s);
    EXPECT_NEAR(v60,60*kmh*1.09-.3,1e-12);
    auto p=limit_preview(events,0,-6,s);
    EXPECT_GT(p.cap,v80);                                              // far: the game's limit rules
    EXPECT_DOUBLE_EQ(p.limit_mps,60*kmh);EXPECT_DOUBLE_EQ(p.s,500);EXPECT_DOUBLE_EQ(p.distance_m,500);EXPECT_FALSE(p.passed);
    const double start=498-(v80*v80-v60*v60)/(2*s.deceleration_mps2); // where the ramp meets 80's target
    EXPECT_NEAR(limit_preview(events,start,start-6,s).cap,v80,1e-9);
    EXPECT_NEAR(limit_preview(events,400,394,s).cap,std::sqrt(v60*v60+2*.45*98),1e-9);
    const double cap=limit_preview(events,498,492,s).cap;
    RecordProperty("adjusted_cap_kmh",std::to_string(cap/kmh));
    EXPECT_NEAR(cap,v60,1e-9);
    // A truck that slows on the ACC's set-speed ramp (0.5 m/s^2 at most) toward the lower of the two
    // targets (50 Hz, the target of the frame's position): at 60's target, within one frame's step, by
    // the front bumper's arrival 2 m before the sign, the ramp never saturated (the profile asks
    // 0.45 m/s^2); the game's change there (it keeps 80 until then) changes nothing.
    double v=v80,front=0,hardest=0;const double dt=.02;
    while(front<498) {
        const double target=std::min(v80,limit_preview(events,front,front-6,s).cap);
        const double next=std::max(target,v-.5*dt);
        hardest=std::max(hardest,(v-next)/dt);
        v=next;front+=v*dt;
    }
    EXPECT_LE(v,v60+.02);EXPECT_GE(v,v60);
    EXPECT_LE(hardest,.46);EXPECT_GE(hardest,.44);
    // Another deceleration: the same place, a longer ramp.
    LimitPreviewSettings gentle;gentle.deceleration_mps2=.3;
    EXPECT_NEAR(limit_preview(events,400,394,gentle).cap,std::sqrt(v60*v60+2*.3*98),1e-9);
    // drive_speed's tolerance and margin 0: the limit itself.
    LimitPreviewSettings exact;exact.tolerance=0;exact.margin_mps=0;
    const double unadjusted=limit_preview(events,498,492,exact).cap;
    RecordProperty("unadjusted_cap_kmh",std::to_string(unadjusted/kmh));
    EXPECT_NEAR(unadjusted,60*kmh,1e-12);
}

/// 게임의 제한속도 갱신 전까지 낮은 상한 유지
/// [단위 시험](../../../../docs/game_rules.md#req-ets-limit-preview)
TEST(SpeedLimitPreview,APassedLowerLimitHoldsUntilTheGameChanges) {
    const LimitPreviewSettings s;
    const std::vector<SpeedLimitEvent> events{{500,60*kmh}};
    const double v60=limit_target(60*kmh,s);
    // The front bumper past 498, the reference point (6 m behind it) not yet 5 m past the sign: the
    // map's limit at the front bumper.
    for(const double front:{498.5,505.0,510.9}) {
        const auto p=limit_preview(events,front,front-6,s);
        EXPECT_NEAR(p.cap,v60,1e-12)<<front;EXPECT_TRUE(p.passed);EXPECT_DOUBLE_EQ(p.distance_m,500-front);
    }
    // The reference point 5 m past it: only the game's limit (a map that disagrees with the game
    // slows the truck for these metres at most).
    EXPECT_TRUE(std::isinf(limit_preview(events,511,505,s).cap));
    // The last event passed is the map's limit: a higher one after the lower one lifts the hold.
    const std::vector<SpeedLimitEvent> two{{500,60*kmh},{503,80*kmh}};
    auto p=limit_preview(two,506,500,s);
    EXPECT_NEAR(p.cap,limit_target(80*kmh,s),1e-12);EXPECT_DOUBLE_EQ(p.limit_mps,80*kmh);
}

/// 앞쪽 표지만 보고 속도 상한을 높이지 않음
/// [단위 시험](../../../../docs/game_rules.md#req-ets-limit-preview)
TEST(SpeedLimitPreview,AHigherLimitAheadWaitsForTheGame) {
    // 60 now, 80 from s 300: the preview's cap is never below 80's target, so drive_speed's target
    // (the lower of the game's and the preview's) stays at 60's until the game changes.
    const LimitPreviewSettings s;
    const std::vector<SpeedLimitEvent> events{{300,80*kmh}};
    const double v60=game_target(60*kmh,s);
    for(double front=0;front<320;front+=1) {
        const auto p=limit_preview(events,front,front-6,s);
        EXPECT_GE(p.cap,limit_target(80*kmh,s)-1e-12)<<front;
        EXPECT_DOUBLE_EQ(std::min(v60,p.cap),v60)<<front;
    }
    // A lower limit behind the higher one still counts: 80 at 300, 50 at 600.
    const std::vector<SpeedLimitEvent> rise_then_fall{{300,80*kmh},{600,50*kmh}};
    const auto p=limit_preview(rise_then_fall,590,584,s);
    EXPECT_DOUBLE_EQ(p.limit_mps,50*kmh);EXPECT_NEAR(p.cap,std::sqrt(std::pow(limit_target(50*kmh,s),2)+2*.45*8),1e-9);
}

/// @brief 제한 해제와 여러 제한 중 가장 낮은 속도 적용
TEST(SpeedLimitPreview,NoLimitAndTheLowestCap) {
    const LimitPreviewSettings s;
    // Limit 0 (no limit) lowers nothing ahead, and passed it is no limit to hold.
    EXPECT_TRUE(std::isinf(limit_preview({{100,0}},90,84,s).cap));
    EXPECT_TRUE(std::isinf(limit_preview({{100,60*kmh},{101,0}},102,96,s).cap));
    EXPECT_TRUE(std::isinf(limit_preview({},0,0,s).cap));
    EXPECT_TRUE(std::isnan(limit_preview({},0,0,s).limit_mps));
    EXPECT_TRUE(std::isinf(limit_preview({{100,60*kmh}},NAN,NAN,s).cap));
    // Two lower limits: the one that needs the lower speed now. 30 at 400 over 60 at 300 from 200
    // (16.0 against 20.2 m/s).
    auto p=limit_preview({{300,60*kmh},{400,30*kmh}},200,194,s);
    EXPECT_DOUBLE_EQ(p.limit_mps,30*kmh);EXPECT_DOUBLE_EQ(p.distance_m,200);
    // 30 at 1000 instead: the 60 first (20.2 against 28.2 m/s), then the 30 once the 60 is passed.
    const std::vector<SpeedLimitEvent> events{{300,60*kmh},{1000,30*kmh}};
    p=limit_preview(events,200,194,s);
    EXPECT_DOUBLE_EQ(p.limit_mps,60*kmh);
    p=limit_preview(events,800,794,s);
    EXPECT_DOUBLE_EQ(p.limit_mps,30*kmh);EXPECT_FALSE(p.passed);
}

/// @brief 현재 차로 경로에 대응하는 제한속도 파일 선택
TEST(SpeedLimitPreview,TheFileOfTheLanesPath) {
    const auto directory=std::filesystem::temp_directory_path()/("ets2_limit_preview_"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(directory);
    const auto file=(directory/"lane.json").string();
    const auto write=[&](long long path_id,const std::string& events) {
        std::ofstream(file)<<R"({"frame_id":"world","path_id":)"<<path_id<<R"(,"events":)"<<events<<"}";
    };
    write(7,R"([{"type":"speed_limit","s":100,"limit_mps":16.67}])");
    SpeedLimitSource source;
    auto events=source.events(file,7);
    ASSERT_EQ(events.size(),1u);EXPECT_DOUBLE_EQ(events[0].s,100);
    source.events(file,7);
    EXPECT_EQ(source.parses(),1u);                                     // the same version: parsed once
    // The provider moved the file on to another path: the lane's path keeps its events.
    write(8,R"([{"type":"speed_limit","s":40,"limit_mps":8.33},{"type":"speed_limit","s":90,"limit_mps":13.89}])");
    events=source.events(file,7);
    ASSERT_EQ(events.size(),1u);EXPECT_DOUBLE_EQ(events[0].s,100);
    events=source.events(file,8);
    ASSERT_EQ(events.size(),2u);EXPECT_DOUBLE_EQ(events[1].limit_mps,13.89);
    EXPECT_TRUE(source.events(file,9).empty());                        // nothing read for that path
    // A half-written file: the last events stay.
    std::ofstream(file)<<"{\"frame_id\":";
    EXPECT_EQ(source.events(file,8).size(),2u);
    EXPECT_TRUE(source.events((directory/"none.json").string(),8).size()==2u);
    std::filesystem::remove_all(directory);
}
