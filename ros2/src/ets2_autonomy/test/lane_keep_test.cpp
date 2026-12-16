/// 검증 수준: 통합 시험
// LCC keeps its lane while the autopilot drives (control/lcc_state.hpp keep, held, retake) and the
// autopilot holds the wheel when nobody steers (control/autopilot.hpp SteerWatch), on the 2026-12-07
// drive's record (test/data/yard-20261207-lane-kept.json, bag 20261207-021022-6a40681f): the lane
// drive_speed steered on (/ets2/drive/lane), its LCC inputs and state (AssistState) and the pose.
//   loop_ramp: after the route's lane change the truck entered a loop ramp too fast for it; LCC's
//     steering saturated, the truck drifted to the lane edge and LCC let go at 02:15:02.144 at
//     54 km/h (offset 2.259 m): nobody steered, it ran off and hit something at 02:15:04.1.
//   wide_turn: in the wide left turn at 456b66b0d36c382b the truck at walking pace drifted out to
//     the lane edge and LCC let go at 02:11:19.075 (offset 2.254 m, 0.144 rad).
// And on the later drive's record (test/data/drive-20261207-junction-lane-kept.json, bag
// 20261207-030828-b303b1c8), the wide left turn at 57e4c2e911330001 at 27 km/h:
//   wide_turn: the steering at its limit from 03:34:55.0, the truck drifted out and LCC let go at
//     03:34:57.539 (offset 2.267 m, 0.168 rad); nobody steered, the truck hit something at 03:34:58.7.
//   taken_lane: LCC steered again on path 177 at 03:34:58.93 and let go at 03:35:00.313 (offset
//     -1.967 m, -0.503 rad, its merge 0.324 m); the autopilot stopped at 03:35:03.4.
#include "control/autopilot.hpp"
#include "control/lcc_state.hpp"
#include "control/path_following.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <string>
#include <vector>

namespace {
const nlohmann::json& fixture() {
    static const nlohmann::json data=[] {
        std::ifstream in(ETS2_TEST_DATA "/yard-20261207-lane-kept.json");
        return nlohmann::json::parse(in);
    }();
    return data;
}
const nlohmann::json& junction_fixture() {
    static const nlohmann::json data=[] {
        std::ifstream in(ETS2_TEST_DATA "/drive-20261207-junction-lane-kept.json");
        return nlohmann::json::parse(in);
    }();
    return data;
}
LaneFit fit_of(const nlohmann::json& s) {
    return lane_fit(s.at("offset").get<double>(),s.at("heading_error").get<double>(),s.at("merge_offset").get<double>(),
                    s.at("width").get<double>(),s.at("speed").get<double>());
}
// LCC's state over a case's samples from its first (LCC steering then), with or without keep.
std::vector<Lcc> run(const nlohmann::json& c,bool keep) {
    LccState lcc;lcc.state=Lcc::Active;
    std::vector<Lcc> out;
    for(const auto& s:c.at("samples")) {lcc.update(true,true,true,false,fit_of(s),false,keep);out.push_back(lcc.state);}
    return out;
}
Lcc recorded(const nlohmann::json& s) {return Lcc(s.at("lcc").get<int>());}
LanePath lane_of(const nlohmann::json& c) {
    std::vector<std::array<double,2>> xy;
    for(const auto& p:c.at("lane")) xy.push_back({p.at(0).get<double>(),p.at(1).get<double>()});
    return LanePath(xy,c.at("samples").at(0).at("width").get<double>());
}
void check_case(const char* name,const char* let_go,const nlohmann::json& data=fixture()) {
    const auto& c=data.at(name);
    const auto& samples=c.at("samples");
    // Without keep the rule is the one that ran: it lets go where drive_speed did.
    const auto before=run(c,false);
    size_t first_search=samples.size();
    for(size_t i=0;i<samples.size();++i) {
        EXPECT_EQ(before[i],recorded(samples[i]))<<name<<" "<<samples[i].at("time").get<std::string>();
        if(before[i]==Lcc::Search && first_search==samples.size()) first_search=i;
    }
    ASSERT_LT(first_search,samples.size());
    EXPECT_GE(samples[first_search].at("time").get<std::string>(),std::string(let_go));
    EXPECT_LT(samples[first_search-1].at("time").get<std::string>(),std::string(let_go));
    // The lane it let go of goes on ahead of the truck there.
    const auto lane=lane_of(c);
    const auto& s=samples[first_search];
    const auto p=lane.project(s.at("x").get<double>(),s.at("y").get<double>());
    EXPECT_GT(lane.points.back().s-p.s,40)<<name;
    // With keep (the autopilot drives) LCC steers on throughout.
    const auto kept=run(c,true);
    for(size_t i=0;i<samples.size();++i) EXPECT_EQ(kept[i],Lcc::Active)<<name<<" "<<samples[i].at("time").get<std::string>();
}
} // namespace

/// @brief 차로 변경 후 루프 진입로에서 기록된 조향 상태 재현
TEST(LaneKept,LoopRampAfterTheLaneChange) {check_case("loop_ramp","02:15:02.144");}
/// @brief 보행 속도의 넓은 회전에서 차로 유지 재현
TEST(LaneKept,WideTurnAtWalkingPace) {check_case("wide_turn","02:11:19.075");}
/// @brief 넓게 회전한 뒤 교차로 내부에서 차로를 다시 확보하는 과정 재현
TEST(LaneKept,WideTurnIntoTheJunctionAndTheLaneTakenThere) {
    check_case("wide_turn","03:34:57.539",junction_fixture());
    check_case("taken_lane","03:35:00.313",junction_fixture());
}

/// @brief 차로 안에서 기준을 되찾되 운전자 개입 직후 강제 복귀 금지
TEST(LaneKept,TakesBackALostLaneWithinItAndNotAfterTheDriver) {
    // A 4.5 m lane: held within 2.25 + 1.275 m, taken back within 2.25 m, both within pi/4 rad; taken
    // back when the merge from there stays within the lane.
    LccState lcc;
    lcc.update(true,true,true,false,lane_fit(0,0,0,4.5,15),false,true);
    ASSERT_EQ(lcc.state,Lcc::Active);
    EXPECT_EQ((lcc.update(true,true,true,false,lane_fit(3.4,.1,0,4.5,15),false,true),lcc.state),Lcc::Active);
    EXPECT_EQ((lcc.update(true,true,true,false,lane_fit(3.6,.1,0,4.5,15),false,true),lcc.state),Lcc::Search);
    EXPECT_TRUE(lcc.lost);
    // Back within the lane heading 0.3 rad toward its centre at 15 m/s: turning that back takes
    // v^2 h^2 / (2 a) = 225 * 0.09 / 2 = 10.1 m of lateral travel at the merge's 1 m/s^2, across the
    // lane and the next: not taken.
    EXPECT_EQ((lcc.update(true,true,true,false,lane_fit(2.0,-.3,0,4.5,15),false,true),lcc.state),Lcc::Search);
    EXPECT_TRUE(lcc.lost);
    // Within the lane, not settled (2.0 m, 0.05 rad toward the centre: 0.28 m to turn back): taken
    // back with a new merge.
    auto step=lcc.update(true,true,true,false,lane_fit(2.0,-.05,0,4.5,15),false,true);
    EXPECT_EQ(lcc.state,Lcc::Active);EXPECT_TRUE(step.merge_start);EXPECT_FALSE(lcc.lost);
    // Heading across the lane is no lane to keep.
    EXPECT_EQ((lcc.update(true,true,true,false,lane_fit(2.4,.9,0,4.5,15),false,true),lcc.state),Lcc::Search);
    // The driver steered meanwhile: the engagement rule again (settled).
    lcc.update(true,true,true,true,lane_fit(3,0,0,4.5,15),false,true);
    EXPECT_FALSE(lcc.lost);
    EXPECT_EQ((lcc.update(true,true,true,false,lane_fit(2.0,0,0,4.5,15),false,true),lcc.state),Lcc::Search);
    EXPECT_EQ((lcc.update(true,true,true,false,lane_fit(1.8,0,0,4.5,15),false,true),lcc.state),Lcc::Active);
}

/// @brief 조향 주체가 없을 때 현재 바퀴 각도 유지
TEST(LaneKept,NobodySteeringHoldsTheWheel) {
    autopilot::SteerWatch watch;std::vector<std::string> lines;
    EXPECT_FALSE(watch.update(0,true,15,"",lines).hold_wheel);
    auto out=watch.update(.02,false,15,"no lane",lines);
    EXPECT_TRUE(out.hold_wheel);EXPECT_TRUE(out.throttle_off);EXPECT_FALSE(out.acc_off);
    out=watch.update(1.1,false,14,"no lane",lines);
    EXPECT_TRUE(out.hold_wheel);EXPECT_TRUE(out.acc_off);
    EXPECT_LE(out.brake,watch.settings.brake);
    EXPECT_FALSE(watch.update(1.2,true,13,"",lines).hold_wheel);
}

// A provider started anew writes its own lane file over the one an earlier provider left
// (test/data/drive-20261207-provider-restart.json: the main lane file as the relay recorded it in
// bag 20261207-025741-3ede7dc0, and drive.log of logs/20261207-025734). drive_speed armed at
// 02:57:51.2 on the file left at 02:23:46 (path 78 revision 17); the new provider wrote path 1
// revisions 1 to 3 from 02:57:57 on, which drive_speed dropped as older revisions. It drove the old
// file to its end: "Speed set by lane end in 133 m (path 78 revision 17, distance_limit)" at
// 02:59:43.5, stopped there at 03:00:04.
/// @brief 지도 제공기 재시작 후 새 차로 파일로 교체
TEST(LaneFile,ARestartedProvidersFileReplacesTheOldOne) {
    const auto data=[] {std::ifstream in(ETS2_TEST_DATA "/drive-20261207-provider-restart.json");return nlohmann::json::parse(in);}();
    const auto dir=std::filesystem::temp_directory_path()/"ets2_provider_restart_test";
    std::filesystem::create_directories(dir);
    const auto file=(dir/"follow-lane.json").string();
    const auto write=[&](size_t i) {std::ofstream(file)<<data.at("files").at(i).at("content").dump();return file;};
    const auto& arm=data.at("arm_pose");
    const double ax=arm.at("x").get<double>(),ay=arm.at("y").get<double>();
    LanePath old(write(0));
    ASSERT_EQ(old.path_id,78);ASSERT_EQ(old.revision,17);
    const auto at_arm=old.project(ax,ay);
    EXPECT_LT(at_arm.d,old.width/2);
    // The new provider's first file: path 1 revision 1, another path whatever its revision.
    EXPECT_THROW(old.extend(write(1)),std::runtime_error);
    EXPECT_EQ(old.revision,17);
    // It is the lane the truck is on, as the old one there: drive_speed takes it over (within 0.3 m
    // and 0.05 rad of the old lane at the truck).
    LanePath fresh(file);
    const auto p=fresh.project(ax,ay);
    EXPECT_LT(std::abs(fresh.offset(ax,ay,p.s)-old.offset(ax,ay,at_arm.s)),.3);
    EXPECT_LT(std::abs(std::remainder(fresh.heading(p.s)-old.heading(at_arm.s),2*std::numbers::pi)),.05);
    // Its revisions 2 and 3 continue it past the old file's end.
    EXPECT_GT(fresh.extend(write(2)),0u);EXPECT_GT(fresh.extend(write(3)),0u);
    EXPECT_EQ(fresh.revision,3);
    const auto& end=data.at("lane_end_pose");
    const double ex=end.at("x").get<double>(),ey=end.at("y").get<double>();
    const double old_left=old.points.back().s-old.project(ex,ey).s,new_left=fresh.points.back().s-fresh.project(ex,ey).s;
    EXPECT_NEAR(old_left,data.at("lane_end_said").at("ahead_m").get<double>(),8);
    EXPECT_GT(new_left,old_left+500);
    // The same path with an older revision is a new provider too.
    EXPECT_THROW(fresh.extend(write(1)),std::runtime_error);
    std::filesystem::remove_all(dir);
}
