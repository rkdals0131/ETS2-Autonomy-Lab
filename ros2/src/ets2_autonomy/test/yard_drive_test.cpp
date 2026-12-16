/// 검증 수준: 통합 시험
// drive_speed's yard mode without ROS (S43): the library folder it reads, what the start button does, the route
// file, the planning threads, the HUD's yard path; and once over the real library (skipped when it is absent).
#include "control/hud_yard.hpp"
#include "planning/yard_drive.hpp"
#include <gtest/gtest.h>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <thread>

namespace fs=std::filesystem;
using planning::YardButton;using planning::YardSessionState;using planning::YardTask;

namespace {
fs::path temp_root(const char* name) {
    const auto root=fs::temp_directory_path()/("ets2_yard_drive_test_"+std::string(name)+"_"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(root);
    return root;
}
void folder(const fs::path& root,const std::string& name,bool index) {
    fs::create_directories(root/name);
    if(index) std::ofstream(root/name/"index.json")<<"{}";
}
}

// The 2026-12-07 14:55 couple (bag 20261207-145353-a583db94): a container gooseneck trailer, its SDK hook
// 3.4447 m ahead of its origin (VehicleConfiguration), the truck's fifth wheel 0.5083 m behind base_link.
// Both attach presses stood 0.04-0.13 m from a box trailer's kingpin (5.066 m) and the game did not couple;
// it began to couple (coupling state 4 at 14:55:18.75) after the driver reversed further.
/// @brief 트레일러 연결점에서 킹핀 좌표 산출
TEST(YardDrive,KingpinFromTheTrailersHook) {
    const double tx=-18509.1161,ty=9738.0726,tyaw=0.337278,hook=3.444671630859375,fifth=0.508342981338501;
    const auto ahead=[&](double x,double y,double yaw,std::array<double,2> k) {
        const double fx=x-fifth*std::cos(yaw),fy=y-fifth*std::sin(yaw);
        return std::array<double,2>{(fx-k[0])*std::cos(tyaw)+(fy-k[1])*std::sin(tyaw),std::hypot(fx-k[0],fy-k[1])};
    };
    const auto kingpin=planning::trailer_kingpin(tx,ty,tyaw,hook,0);
    const auto box=planning::trailer_kingpin(tx,ty,tyaw,5.066,0);
    // The second press (14:55:02.36): 1.66 m ahead of the trailer's kingpin, 0.04 m from the box's.
    const auto press=ahead(-18503.819662449576,9739.921236807902,0.33556670713794073,kingpin);
    EXPECT_NEAR(press[0],1.657,.01);
    EXPECT_NEAR(ahead(-18503.819662449576,9739.921236807902,0.33556670713794073,box)[1],.036,.01);
    // The game's coupling (the last pose before it, 14:55:18.65): within 0.3 m of the trailer's kingpin.
    EXPECT_LT(ahead(-18505.130112418487,9739.495190355268,0.354562174999172,kingpin)[1],.3);
    EXPECT_GT(ahead(-18505.130112418487,9739.495190355268,0.354562174999172,box)[1],1.3);
    // A hook beside the trailer's axis turns with it.
    const auto side=planning::trailer_kingpin(0,0,std::numbers::pi/2,2,1);
    EXPECT_NEAR(side[0],-1,1e-12);EXPECT_NEAR(side[1],2,1e-12);
}

/// @brief 야드 자료 버전을 숫자 구간별로 비교
TEST(YardDrive,ComparesVersionsPartByPart) {
    EXPECT_LT(planning::compare_versions("1.62.3.3","1.62.3.10"),0);
    EXPECT_LT(planning::compare_versions("1.62.3.10","1.63.0.1"),0);
    EXPECT_GT(planning::compare_versions("1.63.0.1","1.62.99.99"),0);
    EXPECT_EQ(planning::compare_versions("1.62.3.3","1.62.3.3"),0);
    EXPECT_LT(planning::compare_versions("unknown","1.0"),0);   // a word below a number
    EXPECT_LT(planning::compare_versions("1.62","1.62.0"),0);
}

/// @brief 게임 버전과 맞는 자료를 우선하고 대체 버전 사용 시 경고
TEST(YardDrive,ChoosesTheGamesFolderElseTheNewestWithAWarning) {
    const auto root=temp_root("choose");
    folder(root,"1.62.3.3",true);
    folder(root,"1.62.3.10",true);
    folder(root,"1.63.0.1.tmp-1234",true);     // the provider's work folders are left out
    folder(root,"1.64.0.0.old-20261204",true);
    folder(root,"1.70.0.0",false);             // no index.json
    const auto exact=planning::choose_yard_library(root,"1.62.3.3");
    EXPECT_EQ(exact.version,"1.62.3.3");EXPECT_EQ(exact.dir,root/"1.62.3.3");EXPECT_TRUE(exact.warning.empty());
    ASSERT_EQ(exact.folders.size(),2u);EXPECT_EQ(exact.folders.back(),"1.62.3.10");
    const auto other=planning::choose_yard_library(root,"1.99.0.0");   // never refused: the newest, a warning
    EXPECT_EQ(other.version,"1.62.3.10");EXPECT_EQ(other.dir,root/"1.62.3.10");EXPECT_FALSE(other.warning.empty());
    const auto unknown=planning::choose_yard_library(root,"");
    EXPECT_EQ(unknown.version,"1.62.3.10");EXPECT_FALSE(unknown.warning.empty());
    const auto empty=planning::choose_yard_library(root/"1.70.0.0","1.62.3.3");
    EXPECT_TRUE(empty.dir.empty());EXPECT_FALSE(empty.warning.empty());
    const auto missing=planning::choose_yard_library(root/"nothing","1.62.3.3");
    EXPECT_TRUE(missing.dir.empty());EXPECT_FALSE(missing.warning.empty());
    EXPECT_TRUE(planning::choose_yard_library("","1.62.3.3").dir.empty());
    std::error_code e;fs::remove_all(root,e);
}

/// @brief 시작 버튼 입력과 야드 작업 상태에 따라 행동 결정
TEST(YardDrive,StartButtonDecision) {
    const auto press=[](planning::YardButtonInputs in) {return planning::yard_button(in).action;};
    planning::YardButtonInputs base;base.enabled=true;base.library=true;base.in_yard=true;
    // Couple and exit ready off a lane in a yard: start; again after a failure.
    auto in=base;in.task=YardTask::Couple;in.state=YardSessionState::Ready;
    EXPECT_EQ(press(in),YardButton::Start);
    in.task=YardTask::Exit;in.state=YardSessionState::Failed;EXPECT_EQ(press(in),YardButton::Start);
    in.state=YardSessionState::Cancelled;EXPECT_EQ(press(in),YardButton::Start);
    // While the yard mode drives: cancel, whatever the session says.
    in.running=true;EXPECT_EQ(press(in),YardButton::Cancel);in.running=false;
    // The autopilot as before: switched off, no library, on a lane, not in a known yard, nothing to do.
    in.state=YardSessionState::Ready;
    {auto x=in;x.enabled=false;EXPECT_EQ(press(x),YardButton::Autopilot);}
    {auto x=in;x.library=false;EXPECT_EQ(press(x),YardButton::Autopilot);}
    {auto x=in;x.on_lane=true;EXPECT_EQ(press(x),YardButton::Autopilot);}
    {auto x=in;x.in_yard=false;EXPECT_EQ(press(x),YardButton::Autopilot);}
    {auto x=base;x.task=YardTask::None;x.state=YardSessionState::Idle;EXPECT_EQ(press(x),YardButton::Autopilot);}
    {auto x=base;x.task=YardTask::Exit;x.state=YardSessionState::Done;EXPECT_EQ(press(x),YardButton::Autopilot);}   // exit done: drive on
    // Park: waiting for the player's choice is refused off a lane, the autopilot on one; chosen: start, also on a lane
    // (the company's marker may be beside the road).
    auto park=base;park.task=YardTask::Park;park.state=YardSessionState::WaitChoice;
    EXPECT_EQ(press(park),YardButton::Refuse);
    park.on_lane=true;EXPECT_EQ(press(park),YardButton::Autopilot);
    park.state=YardSessionState::Ready;EXPECT_EQ(press(park),YardButton::Start);
    park.on_lane=false;EXPECT_EQ(press(park),YardButton::Start);
    park.state=YardSessionState::SkipCheck;EXPECT_EQ(press(park),YardButton::Refuse);
    park.state=YardSessionState::WaitDelivery;EXPECT_EQ(press(park),YardButton::Refuse);
    EXPECT_FALSE(planning::yard_button(park).why.empty());
}

/// @brief 야드 경로 파일의 좌표와 경로 정보 해석
TEST(YardDrive,RouteFile) {
    const auto r=planning::yard_route_from_json(nlohmann::json::parse(R"({"frame_id":"world","revision":3,"polyline":[[1,2,0],[3,4,0.5],["x",1],[5]]})"));
    ASSERT_EQ(r.polyline.size(),2u);EXPECT_EQ(r.polyline[1][0],3);EXPECT_EQ(r.polyline[1][1],4);EXPECT_TRUE(r.lane_ids.empty());
    EXPECT_TRUE(planning::yard_route_from_json(nlohmann::json::parse(R"({"frame_id":"world","unavailable":"no route"})")).polyline.empty());
    EXPECT_TRUE(planning::yard_route_from_json(nlohmann::json::parse(R"({"frame_id":"scs","polyline":[[1,2],[3,4]]})")).polyline.empty());
    EXPECT_TRUE(planning::read_yard_route("").polyline.empty());
    EXPECT_TRUE(planning::read_yard_route((fs::temp_directory_path()/"ets2_yard_drive_test_no_such.route.json").string()).polyline.empty());
}

/// @brief 비동기 주차 계획 요청마다 결과 반환
TEST(YardDrive,PlanWorkerReturnsEveryRequest) {
    planning::YardPlanWorker worker;
    planning::YardPlanRequest r;r.plan_id=7;r.kind=planning::YardPlanKind::Exit;   // no map, no candidates: a quick failure
    worker.start(r);
    for(int k=0;k<500 && worker.running();++k) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    EXPECT_EQ(worker.running(),0u);
    const auto res=worker.take();
    ASSERT_TRUE(res.has_value());EXPECT_EQ(res->plan_id,7u);EXPECT_FALSE(res->ok);EXPECT_FALSE(res->why.empty());
    EXPECT_FALSE(worker.take().has_value());
    EXPECT_NE(planning::yard_plan_line(*res,planning::YardPlanKind::Exit).find("plan 7 (exit) failed"),std::string::npos);
}

/// @brief 야드 주행 경로를 화면 표시 좌표로 변환
TEST(YardDrive,HudYardPath) {
    // Reverse 0..10 m along -x, then forward 10 m along +y from there (C5: the cusp point repeated).
    std::vector<hud::YardPathPoint> path;
    for(int i=0;i<=100;++i) path.push_back({-i*.1,0,-1});
    for(int i=0;i<=100;++i) path.push_back({-10,i*.1,1});
    EXPECT_TRUE(hud::yard_path_shown("executing",.5));
    EXPECT_FALSE(hud::yard_path_shown("executing",1.5));
    EXPECT_FALSE(hud::yard_path_shown("planning",.1));
    // On the first segment, 3 m in: it from there (thick), the next thin.
    auto s=hud::yard_path_strokes(path,std::size_t{0},-3,0);
    ASSERT_EQ(s.size(),2u);
    EXPECT_EQ(s[0].kind,"yard_path");EXPECT_NEAR(s[0].points.front()[0],-3,1e-9);EXPECT_NEAR(s[0].points.back()[0],-10,1e-9);
    EXPECT_GT(s[0].width_m,s[1].width_m);EXPECT_GT(s[0].rgba[3],s[1].rgba[3]);
    EXPECT_LE(s[0].points.size(),16u);   // every 0.5 m: 7 m
    // The maneuver on the second segment: only it, from the point nearest the truck.
    s=hud::yard_path_strokes(path,std::size_t{1},-10,4);
    ASSERT_EQ(s.size(),1u);EXPECT_NEAR(s[0].points.front()[1],4,1e-9);
    // No segment index (or out of range): the nearest point's segment.
    s=hud::yard_path_strokes(path,std::nullopt,-10.2,7);
    ASSERT_EQ(s.size(),1u);EXPECT_NEAR(s[0].points.front()[1],7,1e-9);
    s=hud::yard_path_strokes(path,std::size_t{9},-1,0);
    ASSERT_EQ(s.size(),2u);
    // At a segment's end the stroke keeps its last two points.
    s=hud::yard_path_strokes(path,std::size_t{1},-10,10);
    ASSERT_EQ(s.size(),1u);EXPECT_GE(s[0].points.size(),2u);
    EXPECT_TRUE(hud::yard_path_strokes({},std::nullopt,0,0).empty());
}

#ifdef ETS2_YARD_LIBRARY
// The real library (C8, map_lane_provider --export-yard-library): the folder of game 1.62.3.3 read, every
// yard found at its company point and every spot's yard by its spot; a few yard files read.
/// @brief 실제 야드 자료에서 주차면과 지도 형상 읽기
TEST(YardDrive,RealLibrary) {
    const fs::path root=ETS2_YARD_LIBRARY;
    const auto choice=planning::choose_yard_library(root,"1.62.3.3");
    if(choice.dir.empty()) GTEST_SKIP()<<"no yard library under "<<root.string()<<": "<<choice.warning;
    planning::YardLibrary lib;
    const auto t0=std::chrono::steady_clock::now();
    ASSERT_TRUE(lib.load(choice.dir));
    const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
    std::cout<<"library "<<choice.dir.string()<<" ("<<(choice.warning.empty()?"the game's":choice.warning)<<"): "<<lib.yards().size()<<" yards in "<<ms<<" ms, game "
             <<lib.game_version()<<std::endl;
    EXPECT_GT(lib.yards().size(),100u);
    std::size_t same=0,spots=0,spot_same=0,ambiguous=0;
    for(std::size_t k=0;k<lib.yards().size();++k) {
        const auto& e=lib.yards()[k];
        const auto f=lib.find_by_position(e.company_point[0],e.company_point[1]);
        ASSERT_TRUE(f.found())<<e.file;
        const auto& g=lib.yards()[std::size_t(f.yard)];
        EXPECT_LT(std::hypot(g.company_point[0]-e.company_point[0],g.company_point[1]-e.company_point[1]),1.0)<<e.file<<" found "<<g.file;
        same+=f.yard==int(k);
        for(const auto& s:e.spots) {
            ++spots;
            const auto h=lib.find_by_spot({s.x,s.y,s.yaw},e.company);
            if(!h.found()) {EXPECT_EQ(h.why.rfind("ambiguous",0),0u)<<e.file<<" spot "<<s.index<<": "<<h.why;++ambiguous;continue;}
            spot_same+=h.yard==int(k);
        }
    }
    std::cout<<"company points: "<<same<<" of "<<lib.yards().size()<<" find their own yard; spots: "<<spot_same<<" of "<<spots<<" find their own yard, "
             <<ambiguous<<" ambiguous"<<std::endl;
    EXPECT_GT(same,lib.yards().size()*9/10);
    EXPECT_GT(spot_same,spots*9/10);
    // A few yard files: their spots as the index says.
    for(std::size_t k=0;k<lib.yards().size();k+=lib.yards().size()/5+1) {
        std::string error;
        const auto m=lib.map(int(k),&error);
        ASSERT_TRUE(m)<<error;
        EXPECT_EQ(m->spots.size(),lib.yards()[k].spots.size())<<lib.yards()[k].file;
        std::cout<<"  "<<lib.yards()[k].file<<": "<<m->company<<" "<<m->city<<", "<<m->spots.size()<<" spots, "<<m->entrances.size()<<" entrance(s)"<<std::endl;
    }
}
#endif
