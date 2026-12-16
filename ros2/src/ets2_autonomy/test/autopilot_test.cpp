/// 검증 수준: 통합 시험
// drive_speed's autopilot mode (P1-15): the target speed rule, the map's limit at the truck, the route
// file, the gear's direction, the start sequence and the arrival against a simulated game (control/
// autopilot.hpp), the pad's combination and presses (control/pad_trigger.hpp), the cruise button's own
// press after an autopilot engagement (control/cruise_button.hpp), the ACC's explicit start
// (control/acc_leads.hpp's HoldRelease::start), the debug record's autopilot fields, and closed loops
// on the generated ACC: engaged at a standstill with the parking brake on in reverse, the truck starts,
// waits for what holds it, and stops and parks at the destination.
#include "control/autopilot.hpp"
#include "control/pad_trigger.hpp"
#include "control/cruise_button.hpp"
#include "control/acc_leads.hpp"
#include "control/acc_mpc.hpp"
#include "control/drive_debug.hpp"
#include "control/lead_tracker.hpp"
#include "control/speed_limit_preview.hpp"
#include "control/stop_point.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <optional>
#include <string>
#include <vector>

using autopilot::Gear;

/// @brief 제한속도 보정 후에도 차량 최고 속도 상한 적용
TEST(AutopilotTarget,TheLimitWithTheOffsetUnderTheTopSpeed) {
    const autopilot::TargetSettings ten;   // +10 %, top 90 km/h, 40 km/h without a limit
    // The game's limit first: 50 km/h -> 55 km/h.
    auto t=autopilot::target_speed(50/3.6,80/3.6,ten);
    EXPECT_NEAR(t.mps*3.6,55,1e-9);EXPECT_STREQ(t.source,"game");EXPECT_NEAR(t.limit_mps,50/3.6,1e-12);EXPECT_FALSE(t.capped);
    // None from the game (0: none applies, NaN: unknown): the lane file's.
    for(const double game:{0.0,double(NAN)}) {
        t=autopilot::target_speed(game,60/3.6,ten);
        EXPECT_NEAR(t.mps*3.6,66,1e-9);EXPECT_STREQ(t.source,"map");
    }
    // None anywhere: 40 km/h.
    for(const double map:{0.0,double(NAN)}) {
        t=autopilot::target_speed(0,map,ten);
        EXPECT_NEAR(t.mps*3.6,40,1e-9);EXPECT_STREQ(t.source,"none");EXPECT_TRUE(std::isnan(t.limit_mps));
    }
    // The top speed: 90 -> 99 capped at 90; 80 -> 88 not.
    t=autopilot::target_speed(90/3.6,NAN,ten);EXPECT_NEAR(t.mps*3.6,90,1e-9);EXPECT_TRUE(t.capped);
    EXPECT_NEAR(autopilot::target_speed(80/3.6,NAN,ten).mps*3.6,88,1e-9);
    // km/h instead of %: 50 + 5.
    const autopilot::TargetSettings kmh{0,5,90,40};
    EXPECT_NEAR(autopilot::target_speed(50/3.6,NAN,kmh).mps*3.6,55,1e-9);
    // No offset: the limit itself.
    EXPECT_NEAR(autopilot::target_speed(70/3.6,NAN,{0,0,90,40}).mps*3.6,70,1e-9);
    // The preview's rule with the autopilot's offset (tolerance p / 100, margin -k / 3.6) is the same.
    LimitPreviewSettings preview;preview.tolerance=.1;preview.margin_mps=0;
    EXPECT_NEAR(limit_target(50/3.6,preview),autopilot::limit_rule(50/3.6,ten),1e-12);
    preview.tolerance=0;preview.margin_mps=-5/3.6;
    EXPECT_NEAR(limit_target(50/3.6,preview),autopilot::limit_rule(50/3.6,kmh),1e-12);
}

/// @brief 현재 트럭 위치에 적용되는 지도 제한속도 선택
TEST(AutopilotTarget,TheMapsLimitAtTheTruck) {
    const std::vector<SpeedLimitEvent> events{{100,13.89},{300,22.22}};
    EXPECT_DOUBLE_EQ(map_limit_at(events,16.67,50),16.67);       // before the first event: the file's start
    EXPECT_DOUBLE_EQ(map_limit_at(events,16.67,100),13.89);
    EXPECT_DOUBLE_EQ(map_limit_at(events,16.67,299),13.89);
    EXPECT_DOUBLE_EQ(map_limit_at(events,16.67,400),22.22);
    EXPECT_DOUBLE_EQ(map_limit_at(events,16.67,NAN),16.67);
    EXPECT_TRUE(std::isnan(map_limit_at({},NAN,10)));
    // The lane file's top-level speed_limit_mps through SpeedLimitSource (null: unknown).
    const auto file=std::filesystem::temp_directory_path()/"ets2_autopilot_limits.json";
    {std::ofstream out(file);out<<R"({"path_id":7,"speed_limit_mps":16.67,"events":[{"type":"speed_limit","s":120,"limit_mps":22.22}]})";}
    SpeedLimitSource source;
    const auto& read=source.events(file.string(),7);
    ASSERT_EQ(read.size(),1u);
    EXPECT_DOUBLE_EQ(source.start_limit(7),16.67);
    EXPECT_TRUE(std::isnan(source.start_limit(8)));
    EXPECT_DOUBLE_EQ(map_limit_at(read,source.start_limit(7),130),22.22);
    std::filesystem::remove(file);
    {std::ofstream out(file);out<<R"({"path_id":9,"speed_limit_mps":null,"events":[]})";}
    SpeedLimitSource unknown;unknown.events(file.string(),9);
    EXPECT_TRUE(std::isnan(unknown.start_limit(9)));
    std::filesystem::remove(file);
}

/// @brief 게임의 목적지 좌표와 경로 종료 정보 해석
TEST(AutopilotRoute,TheGamesDestination) {
    EXPECT_EQ(std::filesystem::path(autopilot::route_file("C:/x/gt-path/follow-lane.json")),std::filesystem::path("C:/x/gt-path/follow-lane.route.json"));
    EXPECT_EQ(autopilot::route_file(""),"");
    EXPECT_EQ(autopilot::route_present(nlohmann::json::parse(R"({"frame_id":"world","unavailable":"no route","detail":null})")),false);
    EXPECT_EQ(autopilot::route_present(nlohmann::json::parse(R"({"polyline":[[0,0],[10,0]],"goal":[10,0]})")),true);
    EXPECT_EQ(autopilot::route_present(nlohmann::json::parse(R"({"polyline":[[0,0]]})")),false);
    EXPECT_FALSE(autopilot::route_present(nlohmann::json::parse("[1,2]")).has_value());
    EXPECT_FALSE(autopilot::route_present(std::string("C:/no/such/file.route.json")).has_value());
}

/// @brief 엔진과 표시 기어 상태로 진행 방향 판정
TEST(AutopilotGear,TheDirectionFromTheEngineAndDisplayedGear) {
    EXPECT_EQ(autopilot::gear_direction(false,4,4),Gear::Unknown);
    EXPECT_EQ(autopilot::gear_direction(true,4,4),Gear::Forward);
    EXPECT_EQ(autopilot::gear_direction(true,0,3),Gear::Forward);     // D at a standstill: engine gear 0, shown 3 (the fourth drive)
    EXPECT_EQ(autopilot::gear_direction(true,0,-1),Gear::Reverse);
    EXPECT_EQ(autopilot::gear_direction(true,-1,-1),Gear::Reverse);
    EXPECT_EQ(autopilot::gear_direction(true,0,0),Gear::Neutral);
}

namespace {
// The game's side of the start: each new press count acts after a delay (engine: 400 rpm at 0.5 s, 550
// at 0.9 s; parking brake: toggles at 0.2 s; gearup: one step R -> N -> D at 0.25 s; D shows gear 3 at a
// standstill). ignore: the presses do nothing (the game window not in front); stuck_neutral: gearup from
// N does nothing.
struct SimGame {
    double rpm=0;bool parking=true;int shown=-1;bool ignore=false,stuck_neutral=false;
    uint32_t engine=0,brake=0,gear_up=0;
    struct Event {double t;std::function<void()> act;};
    std::vector<Event> events;
    void presses(uint32_t e,uint32_t b,uint32_t g,double t) {
        for(;engine<e;++engine) if(!ignore) {events.push_back({t+.5,[this]{rpm=std::max(rpm,400.0);}});events.push_back({t+.9,[this]{rpm=550;}});}
        for(;brake<b;++brake) if(!ignore) events.push_back({t+.2,[this]{parking=!parking;}});
        for(;gear_up<g;++gear_up) if(!ignore) events.push_back({t+.25,[this]{if(shown<0) shown=0;else if(shown==0 && !stuck_neutral) shown=3;}});
    }
    void step(double t) {
        for(auto it=events.begin();it!=events.end();) if(it->t<=t) {it->act();it=events.erase(it);} else ++it;
    }
    Gear gear() const {return autopilot::gear_direction(true,0,shown);}
};
// The start against the game at 50 Hz until done or failed (or seconds): the time it ended.
double run_start(autopilot::StartSequence& start,SimGame& game,double seconds=15,double speed=0,bool at_destination=false,bool parking_known=true) {
    for(int k=0;k<=int(seconds/.02);++k) {
        const double t=k*.02;
        game.step(t);
        autopilot::StartInputs in;
        in.t=t;in.speed=speed;in.engine_rpm=game.rpm;in.gear=game.gear();in.at_destination=at_destination;
        if(parking_known) in.parking_brake=game.parking;
        start.update(in);
        if(t<start.settings.first_press_s) {EXPECT_EQ(start.engine_presses+start.parking_brake_presses+start.gear_up_presses,0u);}
        game.presses(start.engine_presses,start.parking_brake_presses,start.gear_up_presses,t);
        if(start.done() || start.failed()) return t;
    }
    return NAN;
}
}

/// @brief 시동이 꺼진 후진 기어 주차 상태에서 출발 준비
TEST(AutopilotStart,FromAParkedTruckInReverseWithTheEngineOff) {
    autopilot::StartSequence start;SimGame game;game.rpm=0;game.parking=true;game.shown=-1;
    const double t=run_start(start,game);
    ASSERT_TRUE(start.done())<<start.failure();
    EXPECT_TRUE(start.standing());
    EXPECT_EQ(start.engine_presses,1u);EXPECT_EQ(start.parking_brake_presses,1u);EXPECT_EQ(start.gear_up_presses,2u);   // R -> N -> D
    EXPECT_EQ(start.steps(),(std::vector<std::string>{"engine","parking brake","gear"}));
    EXPECT_FALSE(game.parking);EXPECT_EQ(game.shown,3);EXPECT_GE(game.rpm,300);
    EXPECT_LT(t,3.0);
    std::printf("[ start    ] engine, parking brake, R -> N -> D done at %.2f s\n",t);
}

/// @brief 이미 준비됐거나 주행 중인 트럭에 중복 출발 명령 방지
TEST(AutopilotStart,NothingToDoReadyOrDriving) {
    // Ready: the engine runs, no parking brake, drive: done at the first press time, no press.
    autopilot::StartSequence ready;SimGame game;game.rpm=550;game.parking=false;game.shown=3;
    EXPECT_NEAR(run_start(ready,game),.2,1e-9);
    EXPECT_TRUE(ready.done());EXPECT_TRUE(ready.standing());EXPECT_TRUE(ready.steps().empty());
    EXPECT_EQ(ready.engine_presses+ready.parking_brake_presses+ready.gear_up_presses,0u);
    // Driving at 36 km/h (engaged on the move): nothing to do, at once (no brake held), not a standing start.
    autopilot::StartSequence driving;SimGame moving;moving.rpm=1200;moving.parking=false;moving.shown=8;
    EXPECT_EQ(run_start(driving,moving,2,10),0);
    EXPECT_TRUE(driving.done());EXPECT_FALSE(driving.standing());
}

/// @brief 출발 요청 거부와 준비 실패의 원인 구분
TEST(AutopilotStart,RefusedOrFailed) {
    // Rolling backwards, or already at the destination: no start, nothing pressed.
    {autopilot::StartSequence s;SimGame g;run_start(s,g,2,-1);EXPECT_TRUE(s.failed());EXPECT_NE(s.failure().find("backwards"),std::string::npos);EXPECT_EQ(s.parking_brake_presses,0u);}
    {autopilot::StartSequence s;SimGame g;run_start(s,g,2,0,true);EXPECT_TRUE(s.failed());EXPECT_EQ(s.failure(),"already at the destination");}
    // The presses do nothing (the game window not in front): the engine twice, then it fails.
    {
        autopilot::StartSequence s;SimGame g;g.ignore=true;
        const double t=run_start(s,g);
        EXPECT_TRUE(s.failed());EXPECT_EQ(s.engine_presses,2u);EXPECT_NE(s.failure().find("engine did not start"),std::string::npos);
        EXPECT_NEAR(t,.2+2*5,.1);
    }
    {
        autopilot::StartSequence s;SimGame g;g.rpm=550;g.ignore=true;
        run_start(s,g);
        EXPECT_TRUE(s.failed());EXPECT_EQ(s.parking_brake_presses,2u);EXPECT_NE(s.failure().find("parking brake is still on"),std::string::npos);
    }
    // No powertrain state: the parking brake unknown for 1 s.
    {autopilot::StartSequence s;SimGame g;g.rpm=550;run_start(s,g,5,0,false,false);EXPECT_TRUE(s.failed());EXPECT_NE(s.failure().find("unknown"),std::string::npos);}
    // Drive does not engage (stuck in neutral) after the parking brake was released: three gearup presses,
    // then the parking brake is set again before the session ends.
    {
        autopilot::StartSequence s;SimGame g;g.rpm=550;g.stuck_neutral=true;
        run_start(s,g);
        EXPECT_TRUE(s.failed());EXPECT_EQ(s.gear_up_presses,3u);EXPECT_NE(s.failure().find("drive not engaged"),std::string::npos);
        EXPECT_EQ(s.parking_brake_presses,2u);EXPECT_TRUE(g.parking);
    }
    // A failure after it was done (drive_speed's wait for the lane): the parking brake set again too.
    {
        autopilot::StartSequence s;SimGame g;g.rpm=550;g.shown=3;
        run_start(s,g);
        ASSERT_TRUE(s.done());ASSERT_FALSE(g.parking);
        autopilot::StartInputs in;in.t=20;in.speed=0;in.engine_rpm=550;in.parking_brake=false;in.gear=Gear::Forward;
        const auto lines=s.abort(in,"no lane to steer on within 10 s");
        ASSERT_FALSE(lines.empty());EXPECT_EQ(s.phase(),autopilot::StartSequence::Phase::Restore);EXPECT_FALSE(s.done());
        g.presses(s.engine_presses,s.parking_brake_presses,s.gear_up_presses,20);
        for(double t=20;t<23 && !s.failed();t+=.02) {g.step(t);in.t=t;in.parking_brake=g.parking;s.update(in);}
        EXPECT_TRUE(s.failed());EXPECT_TRUE(g.parking);EXPECT_EQ(s.failure(),"no lane to steer on within 10 s");
    }
    // A parking brake it did not release is not set again: the first test's failure ends at once.
    {autopilot::StartSequence s;SimGame g;run_start(s,g,2,-1);EXPECT_EQ(s.parking_brake_presses,0u);}
}

// P1-16: standing, nothing is pressed before LCC steers; without LCC within 3 s no start ("not on a lane",
// the fifth drive's parking space 7.6 m from the lane), the parking brake untouched. LCC taking the lane
// within the 3 s: the sequence goes on from then.
/// @brief 정차 중 조향 제어가 준비되기 전에 버튼 입력 억제
TEST(AutopilotStart,StandingNothingPressedBeforeLccSteers) {
    const auto run=[](autopilot::StartSequence& s,SimGame& g,double lane_from,double seconds) {
        std::vector<std::string> lines;
        for(int k=0;k<=int(seconds/.02);++k) {
            const double t=k*.02;
            g.step(t);
            autopilot::StartInputs in;in.t=t;in.speed=0;in.engine_rpm=g.rpm;in.gear=g.gear();in.parking_brake=g.parking;
            in.lane=t>=lane_from;in.no_lane="lane file is 7.56 m from the truck, 0.00 m ahead";
            for(const auto& l:s.update(in)) lines.push_back(l);
            g.presses(s.engine_presses,s.parking_brake_presses,s.gear_up_presses,t);
            if(s.done() || s.failed()) return std::pair<double,std::vector<std::string>>{t,lines};
        }
        return std::pair<double,std::vector<std::string>>{NAN,lines};
    };
    {
        autopilot::StartSequence s;SimGame g;g.rpm=0;g.parking=true;g.shown=-1;
        const auto [t,lines]=run(s,g,INFINITY,10);
        ASSERT_TRUE(s.failed());EXPECT_NEAR(t,3,.03);
        EXPECT_EQ(s.failure(),"not on a lane (lane file is 7.56 m from the truck, 0.00 m ahead): drive onto the lane, then engage");
        EXPECT_EQ(s.engine_presses+s.parking_brake_presses+s.gear_up_presses,0u);EXPECT_TRUE(g.parking);
        ASSERT_FALSE(lines.empty());EXPECT_EQ(lines.front(),"Autopilot: waiting for LCC to take the lane (lane file is 7.56 m from the truck, 0.00 m ahead)");
    }
    {
        autopilot::StartSequence s;SimGame g;g.rpm=0;g.parking=true;g.shown=-1;
        const auto [t,lines]=run(s,g,1.5,10);
        ASSERT_TRUE(s.done())<<s.failure();EXPECT_GT(t,1.5);EXPECT_EQ(s.engine_presses,1u);EXPECT_FALSE(g.parking);
    }
    // Driving already: no lane check (nobody steering while driving is SteerWatch's).
    {
        autopilot::StartSequence s;autopilot::StartInputs in;in.t=0;in.speed=10;in.engine_rpm=1200;in.parking_brake=false;in.gear=Gear::Forward;in.lane=false;
        s.update(in);EXPECT_TRUE(s.done());EXPECT_FALSE(s.standing());
    }
}

// P1-16: nobody steering while driving: the throttle off at once, the ACC off and the brake ramped on after
// 1 s, held at 0.3 once standing; steering again while braking: the ACC on again (resumed once).
/// @brief 조향 공백이 이어지면 가속 해제 후 제동해 정지
TEST(AutopilotSteerWatch,NoThrottleThenTheBrakeThenStopped) {
    autopilot::SteerWatch w;std::vector<std::string> lines;
    auto o=w.update(0,true,15,"",lines);
    EXPECT_FALSE(o.throttle_off);EXPECT_FALSE(o.acc_off);EXPECT_TRUE(lines.empty());
    o=w.update(.02,false,15,"offset 2.50 m",lines);
    EXPECT_TRUE(o.throttle_off);EXPECT_FALSE(o.acc_off);EXPECT_EQ(w.state(),autopilot::SteerWatch::State::Coasting);
    ASSERT_EQ(lines.size(),1u);EXPECT_EQ(lines[0],"Autopilot: nobody steers (offset 2.50 m) at 54 km/h: holding the wheel, no throttle");
    o=w.update(1.0,false,15,"offset 2.50 m",lines);EXPECT_FALSE(o.acc_off);
    o=w.update(1.02,false,15,"offset 2.50 m",lines);
    EXPECT_TRUE(o.acc_off);EXPECT_FLOAT_EQ(o.brake,0);EXPECT_EQ(w.state(),autopilot::SteerWatch::State::Braking);
    o=w.update(1.27,false,14,"x",lines);EXPECT_NEAR(o.brake,.125,1e-6);
    o=w.update(2,false,12,"x",lines);EXPECT_FLOAT_EQ(o.brake,.25f);
    // Steered again while it moves: resumed, nothing held.
    o=w.update(2.02,true,12,"",lines);
    EXPECT_TRUE(o.resumed);EXPECT_FALSE(o.acc_off);EXPECT_FALSE(o.throttle_off);EXPECT_EQ(w.state(),autopilot::SteerWatch::State::Steered);
    EXPECT_EQ(lines.back(),"Autopilot: steered again at 43 km/h: the ACC drives on");
    // Lost again; standing: stopped, held to the end even when LCC comes back.
    w.update(3,false,5,"LCC off",lines);w.update(4.1,false,3,"LCC off",lines);
    o=w.update(6,false,.05,"LCC off",lines);
    EXPECT_TRUE(w.stopped());EXPECT_FLOAT_EQ(o.brake,.3f);EXPECT_EQ(w.why(),"LCC off");
    o=w.update(6.02,true,0,"",lines);
    EXPECT_TRUE(o.acc_off);EXPECT_FLOAT_EQ(o.brake,.3f);EXPECT_FALSE(o.resumed);
    EXPECT_STREQ(autopilot::SteerWatch::state_name(w.state()),"stopped");
}

/// @brief 목적지와 차로 종료 등 자동 운전 종료 조건 구분
TEST(AutopilotArrival,WhereAndHowTheSessionEnds) {
    auto a=autopilot::arrival_at(true,"route_end");
    EXPECT_EQ(a.reason,"destination_arrived");EXPECT_EQ(a.where,"the planner's destination stop");
    a=autopilot::arrival_at(false,"route_end");EXPECT_EQ(a.reason,"destination_arrived");EXPECT_EQ(a.where,"the route's end (route_end)");
    for(const char* r:{"site_entry","ferry","road_end","player_blocked"}) {
        a=autopilot::arrival_at(false,r);EXPECT_EQ(a.reason,"lane_end");EXPECT_EQ(a.where,std::string("the lane's end (")+r+")");
    }
    EXPECT_EQ(autopilot::arrival_at(false,"").where,"the lane's end (no end reason)");
    // Where the truck stops for the lane's end: at an entry the front bumper 2 m short (as a stop line), else
    // the rear point 1 m short (stop_point.hpp).
    EXPECT_TRUE(lane_end_is_entry("route_end"));EXPECT_TRUE(lane_end_is_entry("site_entry"));EXPECT_TRUE(lane_end_is_entry("ferry"));
    EXPECT_FALSE(lane_end_is_entry("road_end"));EXPECT_FALSE(lane_end_is_entry("distance_limit"));EXPECT_FALSE(lane_end_is_entry(""));
}

/// @brief 목적지에서 주차 조작을 마친 뒤 제어권 반환
TEST(AutopilotArrival,ParksThenHandsOver) {
    autopilot::Arrival arrival;bool parking=false;double pressed_at=NAN;
    std::vector<std::string> lines;
    const auto run=[&](double from,double to,bool holding,std::optional<bool> known={}) {
        for(double t=from;t<to && !arrival.done();t+=.02) {
            if(std::isfinite(pressed_at) && t-pressed_at>=.2) {parking=!parking;pressed_at=NAN;}
            const auto before=arrival.parking_brake_presses;
            for(const auto& l:arrival.update(t,holding,known.has_value()?known:std::optional<bool>(parking),"the planner's destination stop")) lines.push_back(l);
            if(arrival.parking_brake_presses!=before) pressed_at=t;
        }
    };
    run(0,5,false);EXPECT_EQ(arrival.phase(),autopilot::Arrival::Phase::Driving);
    run(5,5.5,true);EXPECT_EQ(arrival.phase(),autopilot::Arrival::Phase::Standing);EXPECT_EQ(arrival.parking_brake_presses,0u);
    run(5.5,5.6,false);EXPECT_EQ(arrival.phase(),autopilot::Arrival::Phase::Driving);   // moved off again: count anew
    run(6,10,true);
    EXPECT_TRUE(arrival.done());EXPECT_TRUE(arrival.parked());EXPECT_EQ(arrival.parking_brake_presses,1u);EXPECT_TRUE(parking);
    ASSERT_GE(lines.size(),3u);EXPECT_EQ(lines.back(),"Autopilot: the parking brake is on");
    // Unknown state: no press (it could release it), handed over after hold + 3 s.
    autopilot::Arrival unknown;double done_at=NAN;
    for(double t=0;t<10 && !unknown.done();t+=.02) {unknown.update(t,true,std::nullopt,"x");done_at=t;}
    EXPECT_TRUE(unknown.done());EXPECT_FALSE(unknown.parked());EXPECT_EQ(unknown.parking_brake_presses,0u);EXPECT_NEAR(done_at,4,.05);
    // Already on: done without a press.
    autopilot::Arrival on;
    for(double t=0;t<2 && !on.done();t+=.02) on.update(t,true,true,"x");
    EXPECT_TRUE(on.done());EXPECT_TRUE(on.parked());EXPECT_EQ(on.parking_brake_presses,0u);
    // It does not come on: two presses, then handed over without it.
    autopilot::Arrival never;
    for(double t=0;t<20 && !never.done();t+=.02) never.update(t,true,false,"x");
    EXPECT_TRUE(never.done());EXPECT_FALSE(never.parked());EXPECT_EQ(never.parking_brake_presses,2u);
}

/// @brief 게임패드 버튼 조합 해석
TEST(PadTrigger,CombinationNames) {
    const auto lbrt=parse_pad_combo("LB+RT");
    ASSERT_TRUE(lbrt);EXPECT_EQ(lbrt->buttons,0x0100);EXPECT_TRUE(lbrt->right_trigger);EXPECT_FALSE(lbrt->left_trigger);EXPECT_EQ(lbrt->name,"LB+RT");
    const auto spaced=parse_pad_combo(" lb + rt ");
    ASSERT_TRUE(spaced);EXPECT_EQ(spaced->buttons,lbrt->buttons);EXPECT_EQ(spaced->name,"LB+RT");
    const auto menu=parse_pad_combo("back+start");
    ASSERT_TRUE(menu);EXPECT_EQ(menu->buttons,0x0030);EXPECT_FALSE(menu->right_trigger);
    EXPECT_EQ(parse_pad_combo("VIEW+MENU")->buttons,0x0030);
    EXPECT_FALSE(parse_pad_combo(""));EXPECT_FALSE(parse_pad_combo("LB+XX"));EXPECT_FALSE(parse_pad_combo("LB++RT"));
}

/// @brief 트리거 입력이 흔들려도 한 번 누를 때 한 번만 작동
TEST(PadTrigger,OnePressPerHoldWithTriggerHysteresis) {
    PadPress press(*parse_pad_combo("LB+RT"));
    const auto pad=[](uint16_t buttons,uint8_t rt,bool connected=true) {PadState s;s.connected=connected;s.buttons=buttons;s.right_trigger=rt;s.slot=0;return s;};
    // Held when reading starts: no press until let go.
    EXPECT_FALSE(press.update(pad(0x0100,255)));EXPECT_TRUE(press.held());
    EXPECT_FALSE(press.update(pad(0x0100,255)));
    EXPECT_FALSE(press.update(pad(0,0)));EXPECT_FALSE(press.held());
    // A press: once, however long it is held.
    EXPECT_FALSE(press.update(pad(0x0100,100)));                     // RT under 128: not yet
    EXPECT_TRUE(press.update(pad(0x0100,130)));
    EXPECT_FALSE(press.update(pad(0x0100,255)));
    EXPECT_FALSE(press.update(pad(0x0100,70)));EXPECT_TRUE(press.held());   // still held down to 64
    EXPECT_FALSE(press.update(pad(0x0100,140)));                     // no chatter: the same press
    EXPECT_FALSE(press.update(pad(0x0100,60)));EXPECT_FALSE(press.held());  // let go below 64
    EXPECT_TRUE(press.update(pad(0x0300,200)));                      // with another button too: a press
    EXPECT_FALSE(press.update(pad(0x0200,200)));EXPECT_FALSE(press.held()); // LB let go
    EXPECT_FALSE(press.update(pad(0x0100,200,false)));               // no pad: nothing held
    EXPECT_TRUE(press.update(pad(0x0100,200)));
    // RT alone or LB alone: never.
    PadPress other(*parse_pad_combo("LB+RT"));
    other.update(pad(0,0));
    EXPECT_FALSE(other.update(pad(0,255)));EXPECT_FALSE(other.update(pad(0x0100,0)));
    // The reader never fails without XInput (elsewhere it reads no pad).
    XInputPad reader;const auto state=reader.read(std::chrono::steady_clock::now());
    if(!reader.available()) EXPECT_FALSE(state.connected);
    if(state.connected) EXPECT_GE(state.slot,0);
}

// The pad's LB+RT engages the autopilot and, while moving, the game sets its cruise control too, a moment
// later: within 1 s of the arm that cruise is the engaging press's own. It is cancelled by the brake
// pulse and the session goes on; a later press is the off switch as in cruise mode.
/// @brief 활성화에 사용한 입력과 제어기의 크루즈 명령 구분
TEST(AutopilotCruiseButton,TheEngagingPressOwnCruise) {
    using namespace std::chrono_literals;
    using Clock=std::chrono::steady_clock;
    const auto t0=Clock::time_point{}+1h;
    CruiseButton b(true,t0,t0+1s);
    EXPECT_EQ(b.update(0,true,0,t0+20ms),CruiseButton::Event::None);EXPECT_FALSE(b.cancel_pending);
    EXPECT_EQ(b.update(15,true,0,t0+200ms),CruiseButton::Event::None);EXPECT_TRUE(b.brakes(true,15));   // the press's own cruise
    EXPECT_EQ(b.update(0,true,0,t0+260ms),CruiseButton::Event::None);                                  // cancelled: the session goes on
    EXPECT_FALSE(b.brakes(true,0));
    EXPECT_EQ(b.update(15,true,0,t0+5s),CruiseButton::Event::None);EXPECT_TRUE(b.cancel_pending);       // a later press
    EXPECT_EQ(b.update(0,true,0,t0+5s+60ms),CruiseButton::Event::Off);
    // Cruise mode (no own press time): a cruise right after the arm's cancellation is the off switch, as before.
    CruiseButton c(true,t0);
    EXPECT_EQ(c.update(0,true,0,t0+20ms),CruiseButton::Event::None);
    EXPECT_EQ(c.update(15,true,0,t0+200ms),CruiseButton::Event::None);
    EXPECT_EQ(c.update(0,true,0,t0+260ms),CruiseButton::Event::Off);
}

/// @brief 운전자의 명시적인 출발 요청 처리
TEST(AutopilotHoldRelease,TheDriversExplicitStart) {
    using acc_leads::HoldRelease;
    double t=0;
    const auto step=[&](HoldRelease& r,uint8_t mode,bool lead,double gap,double speed,bool unplaced=false) {t+=.02;return r.update({t,mode,lead,gap,speed,unplaced});};
    // Without a lead: pending while the ACC is OFF, released as it enters HOLD.
    {
        HoldRelease r;r.start();
        EXPECT_FALSE(step(r,AccMpc::Off,false,INFINITY,0).resume);EXPECT_TRUE(r.start_pending());
        const auto out=step(r,AccMpc::Hold,false,INFINITY,0);
        EXPECT_TRUE(out.resume);EXPECT_TRUE(out.released);EXPECT_STREQ(out.why,"lead gone");EXPECT_FALSE(r.start_pending());
    }
    // Already in HOLD when started (the ACC on, waiting for LCC to take the lane): released then.
    {
        HoldRelease r;step(r,AccMpc::Off,false,INFINITY,0);
        for(int k=0;k<20;++k) EXPECT_FALSE(step(r,AccMpc::Hold,false,INFINITY,0).resume);   // an engagement at a standstill holds
        r.start();
        EXPECT_TRUE(step(r,AccMpc::Hold,false,INFINITY,0).resume);
    }
    // A stopped vehicle 6 m ahead: held while it stands; released once it drives away.
    {
        HoldRelease r;r.start();step(r,AccMpc::Off,true,6,0);
        for(int k=0;k<100;++k) EXPECT_FALSE(step(r,AccMpc::Hold,true,6,0).resume);
        EXPECT_TRUE(r.held());
        EXPECT_FALSE(step(r,AccMpc::Hold,true,7,1.5).resume);            // not 2 m beyond
        const auto out=step(r,AccMpc::Hold,true,8.2,1.5);
        EXPECT_TRUE(out.resume);EXPECT_STREQ(out.why,"lead moving away");
    }
    // A red light's line within the creep limit: held until the stop is cancelled; not while a stop is unplaced.
    {
        HoldRelease r;r.start();step(r,AccMpc::Off,true,5.5,0);
        for(int k=0;k<50;++k) EXPECT_FALSE(step(r,AccMpc::Hold,true,5.5,0).resume);
        EXPECT_FALSE(step(r,AccMpc::Hold,false,INFINITY,0,true).resume);
        EXPECT_TRUE(step(r,AccMpc::Hold,false,INFINITY,0).resume);
    }
    // Started while driving (engaged on the move): dropped; a later HOLD from OFF is not released.
    {
        HoldRelease r;r.start();
        step(r,AccMpc::Off,false,INFINITY,10);step(r,AccMpc::Cruise,false,INFINITY,10);
        EXPECT_FALSE(r.start_pending());
        step(r,AccMpc::Off,false,INFINITY,0);
        EXPECT_FALSE(step(r,AccMpc::Hold,false,INFINITY,0).resume);
    }
}

/// @brief 자동 운전 상태와 제어 사유를 주행 기록에 보존
TEST(AutopilotDebug,TheRecordsFields) {
    drive_debug::Frame f;
    EXPECT_FALSE(drive_debug::to_json(f).contains("autopilot"));
    f.autopilot=true;f.pilot_limit_mps=13.889;f.pilot_source="game";f.pilot_start="done";f.pilot_steps={"parking brake","gear"};
    f.pilot_started=true;f.pilot_arrival="driving";f.pilot_wait="acc_hold";
    const auto j=drive_debug::to_json(f).at("autopilot");
    EXPECT_EQ(j.at("source"),"game");EXPECT_DOUBLE_EQ(j.at("limit_mps").get<double>(),13.89);EXPECT_EQ(j.at("start"),"done");
    EXPECT_EQ(j.at("steps"),nlohmann::json::array({"parking brake","gear"}));EXPECT_TRUE(j.at("started").get<bool>());
    EXPECT_EQ(j.at("wait"),"acc_hold");EXPECT_FALSE(j.contains("capped"));
    EXPECT_FALSE(j.contains("arrival_at"));EXPECT_FALSE(j.contains("unsteered"));
    f.pilot_arrival_at="the route's end (route_end)";f.pilot_unsteered="braking";
    const auto k=drive_debug::to_json(f).at("autopilot");
    EXPECT_EQ(k.at("arrival_at"),"the route's end (route_end)");EXPECT_EQ(k.at("unsteered"),"braking");
    // The standby: the pad, the destination, the last attempt.
    drive_debug::EngageAttempt attempt{"pad LB+RT","refused","the game is paused",2.5};
    const auto s=drive_debug::standby_json(0,"",{},NAN,drive_debug::standby_autopilot_json(true,0,true,attempt));
    EXPECT_EQ(s.at("autopilot").at("pad"),true);EXPECT_EQ(s.at("autopilot").at("pad_slot"),0);EXPECT_EQ(s.at("autopilot").at("destination"),true);
    EXPECT_EQ(s.at("autopilot").at("last_attempt").at("why"),"the game is paused");
    EXPECT_TRUE(drive_debug::standby_autopilot_json(false,-1,std::nullopt,{}).at("destination").is_null());
    EXPECT_FALSE(drive_debug::standby_json(0,"",{},NAN).contains("autopilot"));
}

namespace {
// drive_speed's autopilot chain at 50 Hz (gt_drive_node.cpp's order): the start sequence against SimGame
// while the brake is held and the ACC is off, until LCC steers (P1-16: standing, nothing pressed before it;
// after the sequence, 10 s at most), then the generated ACC with the explicit start (HoldRelease::start), the
// stop point and one vehicle as in stop_point_test.cpp's run_chain (P1-12's rules), the lane's end (an entry
// as a stop line, stop_point.hpp), nobody steering (SteerWatch: no throttle, the brake, then the parking
// brake), the arrival with the parking brake. The driver's accelerator over 0.2 is a resume input as in
// drive_speed. The truck: no motion while the parking brake is on or the gear is not drive; below 2 m/s, in
// HOLD or with the ACC off the pedals act directly (throttle 3.4 m/s^2 per unit, docs/29's crawl; brake
// 8.1), above it the acceleration follows the ACC's demand with a 0.4 s lag. The reference point starts at
// s 0 with the front bumper 7.5 m ahead; the game's limit is limit_kmh.
struct PilotRun {
    double started_at=NAN,moved_at=NAN,x=0,v=0,max_v=0,peak_decel=0,min_vehicle_gap=INFINITY,overshoot=-INFINITY;
    bool emergency=false,arrived=false,parked=false;double arrived_at=NAN,ended_at=NAN;
    std::vector<double> stand_x;   // the front bumper where the truck stood still after driving
    std::string end,detail;        // how the session ended (drive_speed's reason and detail), "" not
    uint32_t presses=0;            // engine, parking brake and gearup presses in all
    double x_unsteered=NAN;        // the reference point when nobody steered first
};
struct PilotScene {
    double seconds=60,limit_kmh=50;
    std::function<std::pair<double,uint8_t>(double)> line=[](double) {return std::pair<double,uint8_t>{NAN,0};};
    std::function<std::pair<double,double>(double)> vehicle=[](double) {return std::pair<double,double>{NAN,0};};
    std::function<bool(double,double)> lcc=[](double,double) {return true;};   // LCC steers at (t, x)
    std::function<double(double)> driver_throttle=[](double) {return 0.0;};
    double lane_end_s=3000;std::string end_reason="distance_limit";
};
PilotRun run_pilot(const PilotScene& scene,SimGame game) {
    autopilot::StartSequence start;autopilot::Arrival arrival,park;autopilot::SteerWatch steer;autopilot::ArrivalAt at;
    AccMpc acc;StopPointState stops;LeadTracker tracker;acc_leads::LeadChoice choice;acc_leads::HoldRelease release;
    PilotRun r;
    const double dt=.02,front=7.5,margin=2,th=1.3;
    const auto target=autopilot::target_speed(scene.limit_kmh/3.6,NAN,{});
    double a=0,last_line=NAN,travelled=0,wait_since=NAN;uint8_t mode=AccMpc::Off;bool started=false,standing=true;
    for(int k=0;k<=int(scene.seconds/dt);++k) {
        const double t=k*dt,x=r.x,v=r.v;
        game.step(t);
        if(k%5==0) {
            const auto [s,reason]=scene.line(t);
            if(std::isfinite(s) || std::isfinite(last_line)) stops.receive({1,s,uint8_t(std::isfinite(s)?reason:0),0,0},t);
            last_line=s;
        }
        // The start (standing: LCC first), then the ACC's start once LCC steers (at most 10 s after the sequence).
        const bool lcc=scene.lcc(t,x);
        autopilot::StartInputs si;si.t=t;si.speed=v;si.engine_rpm=game.rpm;si.parking_brake=game.parking;si.gear=game.gear();
        si.lane=lcc;si.no_lane="not settled";
        start.update(si);
        if(start.done() && !started) {
            if(!start.standing() || lcc) {started=true;r.started_at=t;if(start.standing()) release.start();}
            else {
                if(!std::isfinite(wait_since)) wait_since=t;
                if(t-wait_since>10) start.abort(si,"no lane to steer on within 10 s: not settled");
            }
        }
        if(start.failed()) {r.end="autopilot_start_failed";r.detail=start.failure();r.ended_at=t;break;}
        autopilot::SteerWatch::Output so;
        if(started) {
            std::vector<std::string> lines;
            so=steer.update(t,lcc,v,"not settled",lines);
            if(!std::isfinite(r.x_unsteered) && !lcc) r.x_unsteered=x;
            if(so.resumed) release.start();
        }
        const bool run=start.done() && started && !so.acc_off;
        const auto f=stops.update(t,1,x,travelled);
        const double remaining=scene.lane_end_s-x;
        const auto end=lane_end_is_entry(scene.end_reason)?stop_line_lead(remaining,front,margin):lane_end_lead(remaining);
        double vgap=end.gap;uint64_t vid=lane_end_lead_id;
        if(f.ahead) {const auto l=stop_line_lead(*f.ahead,front,margin);if(l.gap<vgap) {vgap=l.gap;vid=stop_point_lead_id;}}
        const auto [rear,vs]=scene.vehicle(t);
        double cgap=std::isfinite(rear)?rear-x-front:INFINITY;
        if(std::isfinite(cgap)) r.min_vehicle_gap=std::min(r.min_vehicle_gap,cgap);
        if(!acc_leads::lead_given(vgap,0,v,mode,th)) vgap=INFINITY;
        if(std::isfinite(cgap) && !acc_leads::lead_given(cgap,vs,v,mode,th)) cgap=INFINITY;
        std::optional<uint64_t> id;double gap=INFINITY,speed=0;
        if(choice.update(cgap,vs,0,vgap,th)) {id=vid;gap=vgap;} else if(std::isfinite(cgap)) {id=7;gap=cgap;speed=vs;}
        const auto lead=tracker.update(id,gap,speed,t,{});
        AccMpc::Input in;
        in.enable=run;in.set_speed_mps=target.mps;in.time_gap_s=th;in.ego_speed_mps=v;in.ego_accel_mps2=a;in.engine_rpm=game.rpm;
        in.gear=v<.15?0:v<5?4:v<10?8:12;
        in.lead_valid=lead.valid;in.lead_gap_m=lead.gap_m;in.lead_speed_mps=lead.speed_mps;in.lead_accel_mps2=lead.accel_mps2;
        const bool unplaced=stops.active() && !f.ahead;
        in.resume=f.resume || release.update({t,mode,lead.valid,lead.valid?lead.gap_m:INFINITY,lead.speed_mps,unplaced}).resume || scene.driver_throttle(t)>.2;
        const auto& out=acc.update(in,t);
        stops.holding(run && out.mode==AccMpc::Hold && id && *id==stop_point_lead_id);
        mode=out.mode;r.emergency|=run && out.mode==AccMpc::Emergency;
        double throttle=run?out.throttle:0,brake=run?AccMpc::folded_brake(out):started && so.acc_off?so.brake:.3;
        if(so.throttle_off) throttle=0;
        // The arrival: holding at the destination's line or at the lane's end.
        if(run && !arrival.done()) {
            const bool hold=out.mode==AccMpc::Hold && std::abs(v)<.1;
            const bool at_stop=id && *id==stop_point_lead_id && stops.active() && stops.stop().reason==3,at_end=id && *id==lane_end_lead_id;
            if(hold && (at_stop || at_end)) at=autopilot::arrival_at(at_stop,scene.end_reason);
            arrival.update(t,hold && (at_stop || at_end),game.parking,at.where);
            if(arrival.done() && !r.arrived) {r.arrived=true;r.arrived_at=r.ended_at=t;r.parked=arrival.parked();r.end=at.reason;r.detail=at.where;}
        }
        // Nobody steering: standing, the parking brake, then the end.
        if(steer.stopped()) {
            park.update(t,true,game.parking,"a standstill without steering");
            if(park.done()) {r.end="autopilot_no_lane";r.parked=park.parked();r.ended_at=t;r.detail=steer.why();}
        }
        game.presses(start.engine_presses,start.parking_brake_presses+arrival.parking_brake_presses+park.parking_brake_presses,start.gear_up_presses,t);
        r.presses=start.engine_presses+start.parking_brake_presses+arrival.parking_brake_presses+park.parking_brake_presses+start.gear_up_presses;
        // The truck.
        const bool free=!game.parking && game.gear()==Gear::Forward;
        const bool low=v<2 || out.mode==AccMpc::Hold || !run;
        const double want=low?throttle*3.4-brake*8.1:out.a_des_mps2;
        a+=(want-a)*dt/.4;
        r.v=free?std::max(0.0,v+a*dt):0.0;if(r.v==0) a=std::max(0.0,a);
        if(!free) a=0;
        r.x+=r.v*dt;travelled+=r.v*dt;r.peak_decel=std::max(r.peak_decel,-a);r.max_v=std::max(r.max_v,r.v);
        if(!std::isfinite(r.moved_at) && r.x>.05) r.moved_at=t;
        if(f.ahead && f.s) r.overshoot=std::max(r.overshoot,r.x+front-*f.s);
        if(!standing && r.v<.01) {standing=true;r.stand_x.push_back(r.x+front);}
        if(r.v>.5) standing=false;
        if(!r.end.empty()) break;
    }
    return r;
}
PilotRun run_pilot(double seconds,double limit_kmh,const std::function<std::pair<double,uint8_t>(double)>& line,
                   const std::function<std::pair<double,double>(double)>& vehicle,SimGame game) {
    PilotScene scene;scene.seconds=seconds;scene.limit_kmh=limit_kmh;scene.line=line;scene.vehicle=vehicle;
    const auto r=run_pilot(scene,game);
    EXPECT_NE(r.end,"autopilot_start_failed")<<r.detail;
    return r;
}
SimGame parked_in_reverse() {SimGame g;g.rpm=550;g.parking=true;g.shown=-1;return g;}
std::pair<double,uint8_t> no_stop(double) {return {NAN,0};}
std::pair<double,double> no_car(double) {return {NAN,0};}
}

// Engaged at a standstill with the parking brake on in reverse, a 50 km/h road: the start releases the
// brake, selects drive, the ACC starts and the truck accelerates to 55 km/h (+10 %) and stays there.
/// @brief 정지 상태에서 출발해 보정된 목표 속도에 도달
TEST(AutopilotClosedLoop,FromAStandstillToTheLimitWithTheOffset) {
    const auto r=run_pilot(90,50,no_stop,no_car,parked_in_reverse());
    ASSERT_TRUE(std::isfinite(r.started_at));EXPECT_LT(r.started_at,2.5);
    ASSERT_TRUE(std::isfinite(r.moved_at));EXPECT_LT(r.moved_at-r.started_at,2.5);
    EXPECT_NEAR(r.v*3.6,55,1);EXPECT_LT(r.max_v*3.6,57);EXPECT_FALSE(r.emergency);
    std::printf("[ pilot    ] start done at %.2f s, moving at %.2f s, %.1f km/h at 90 s (max %.1f), %.0f m\n",r.started_at,r.moved_at,r.v*3.6,r.max_v*3.6,r.x);
}

// A stopped vehicle 6 m ahead when engaged: the truck starts (the sequence) but stands; the vehicle drives
// off at 20 s and the truck follows it.
/// 정지 선행차 대기와 출발 후 추종
/// 정지 상태로 기능을 켠 뒤 선행차가 움직이면 추종을 시작합니다.
/// [ACC](../src/control/acc_mpc.hpp)
/// [통합 시험](../../../../docs/requirements.md#req-ets-resume)
TEST(AutopilotClosedLoop,StandsBehindAStoppedVehicleUntilItGoes) {
    const auto vehicle=[](double t) {
        const double go=t-20;
        return std::pair<double,double>{7.5+6+(go<=0?0:go<=10?.5*go*go:50+10*(go-10)),go>0?std::min(go,10.0):0};
    };
    const auto r=run_pilot(60,50,no_stop,vehicle,parked_in_reverse());
    ASSERT_TRUE(std::isfinite(r.started_at));EXPECT_LT(r.started_at,2.5);
    ASSERT_TRUE(std::isfinite(r.moved_at));EXPECT_GT(r.moved_at,20);EXPECT_LT(r.moved_at,26);
    EXPECT_GT(r.x,150);EXPECT_GT(r.min_vehicle_gap,3.5);EXPECT_FALSE(r.emergency);
    std::printf("[ pilot    ] behind a stopped vehicle: moving at %.2f s, %.0f m at 60 s, closest %.1f m\n",r.moved_at,r.x,r.min_vehicle_gap);
}

// A red light's stop line 3 m ahead of the front bumper when engaged (1 m past where the truck stops for
// it, within the ACC's creep limit): it stands; the light turns green at 15 s (the stop cancelled) and the
// truck drives off. A red light 30 m ahead instead: the truck drives up to its line and stops there.
/// 신호 대기 후 재출발과 정지선 앞 제동
/// [통합 시험](../../../../docs/learning/56_interactive_policy.md#req-ets-stop)
TEST(AutopilotClosedLoop,StandsAtARedLightUntilGreen) {
    const auto light=[](double t) {return t<15?std::pair<double,uint8_t>{7.5+3,1}:std::pair<double,uint8_t>{NAN,0};};
    const auto r=run_pilot(40,50,light,no_car,parked_in_reverse());
    ASSERT_TRUE(std::isfinite(r.moved_at));EXPECT_GT(r.moved_at,15);EXPECT_LT(r.moved_at,19);
    EXPECT_GT(r.v*3.6,30);
    // (not "far": a Windows macro, through pad_trigger.hpp's windows.h)
    const auto ahead=[](double) {return std::pair<double,uint8_t>{7.5+30,1};};
    const auto f=run_pilot(60,50,ahead,no_car,parked_in_reverse());
    ASSERT_FALSE(f.stand_x.empty());EXPECT_NEAR(f.stand_x.back(),7.5+30-2,1.2);EXPECT_LT(f.overshoot,0);EXPECT_LT(f.v,.05);
    std::printf("[ pilot    ] at a red light: moving at %.2f s after green at 15 s; one 30 m ahead: stood at %.1f m (line %.1f)\n",
                r.moved_at,f.stand_x.back(),7.5+30);
}

// The destination 400 m ahead (the planner's stop, reason 3): the truck stops 2 m before its line, sets the
// parking brake and hands over.
/// @brief 목적지에서 감속 후 정차하고 주차 처리
TEST(AutopilotClosedLoop,StopsAndParksAtTheDestination) {
    const auto destination=[](double) {return std::pair<double,uint8_t>{400,3};};
    SimGame game=parked_in_reverse();
    const auto r=run_pilot(180,50,destination,no_car,game);
    ASSERT_TRUE(r.arrived);EXPECT_TRUE(r.parked);
    ASSERT_FALSE(r.stand_x.empty());EXPECT_NEAR(r.stand_x.back(),398,1.2);EXPECT_LT(r.overshoot,0);
    EXPECT_FALSE(r.emergency);EXPECT_LT(r.peak_decel,2.5);
    std::printf("[ pilot    ] destination: stood at %.1f m (line 400), parked and handed over at %.1f s\n",r.stand_x.back(),r.arrived_at);
}

// P1-16 A (the fifth drive, 23:40:59): engaged standing 7.5 m off the lane, ready to go (engine on, no parking
// brake, drive); LCC never steers. The driver's accelerator at 2 s and 6.5 s (a resume input) moves nothing:
// the start fails at 3 s without a press. In the fifth drive the ACC ran in HOLD once the sequence was done
// and the accelerator launched it to 14 km/h unsteered.
/// @brief 차로 밖에 정지한 트럭의 자동 출발 방지
TEST(AutopilotClosedLoop,OffTheLaneStandingNothingMovesTheTruck) {
    PilotScene scene;scene.seconds=20;
    scene.lcc=[](double,double) {return false;};
    scene.driver_throttle=[](double t) {return (t>=2 && t<2.6) || (t>=6.5 && t<7.1)?1.0:0.0;};
    SimGame ready;ready.rpm=550;ready.parking=false;ready.shown=3;
    const auto r=run_pilot(scene,ready);
    EXPECT_EQ(r.end,"autopilot_start_failed");EXPECT_NE(r.detail.find("not on a lane"),std::string::npos)<<r.detail;
    EXPECT_NEAR(r.ended_at,3,.05);EXPECT_EQ(r.presses,0u);
    EXPECT_FALSE(std::isfinite(r.moved_at));EXPECT_EQ(r.x,0);
    // LCC steers while the sequence starts a parked truck (1 s), then the driver's stick takes it: the ACC stays off
    // and the brake held through the accelerator at 5 s; 10 s after the sequence the start fails and sets the
    // parking brake it released again.
    PilotScene lost;lost.seconds=30;
    lost.lcc=[](double t,double) {return t<1;};
    lost.driver_throttle=[](double t) {return t>=5 && t<5.6?1.0:0.0;};
    SimGame game=parked_in_reverse();
    const auto l=run_pilot(lost,game);
    EXPECT_EQ(l.end,"autopilot_start_failed");EXPECT_NE(l.detail.find("within 10 s"),std::string::npos)<<l.detail;
    EXPECT_FALSE(std::isfinite(l.moved_at));EXPECT_EQ(l.x,0);
    std::printf("[ pilot    ] off the lane: no start at %.2f s, %u presses, moved %.2f m; lost after the sequence: no start at %.1f s, moved %.2f m\n",
                r.ended_at,r.presses,r.x,l.ended_at,l.x);
}

// P1-16 B: the destination's line at 250 m with a vehicle standing 10 m before it until 60 s: the truck stops
// behind the vehicle (no arrival there), and once it leaves drives on to the line, stops 2 m before it, parks
// and hands over (destination_arrived).
/// @brief 목적지 앞에 정차 차량이 있을 때 접근과 정지 처리
TEST(AutopilotClosedLoop,DestinationBehindAStandingVehicle) {
    PilotScene scene;scene.seconds=150;
    scene.line=[](double) {return std::pair<double,uint8_t>{250,3};};
    scene.vehicle=[](double t) {
        const double go=t-60;
        return std::pair<double,double>{240+(go<=0?0:go<=10?.5*go*go:50+10*(go-10)),go>0?std::min(go,10.0):0};
    };
    const auto r=run_pilot(scene,parked_in_reverse());
    ASSERT_EQ(r.end,"destination_arrived")<<r.detail;EXPECT_TRUE(r.parked);EXPECT_GT(r.arrived_at,60);
    ASSERT_GE(r.stand_x.size(),2u);
    EXPECT_LT(r.stand_x.front(),240-3.5);                       // behind the vehicle first
    EXPECT_NEAR(r.stand_x.back(),248,1.2);EXPECT_LT(r.overshoot,0);EXPECT_GT(r.min_vehicle_gap,3.5);EXPECT_FALSE(r.emergency);
    std::printf("[ pilot    ] destination behind a vehicle: stood at %.1f m behind it, then at %.1f m (line 250), parked at %.1f s\n",
                r.stand_x.front(),r.stand_x.back(),r.arrived_at);
}

// P1-16 B: the lane ending at the route's end (route_end) 300 m ahead without the planner's stop: the truck stops
// with the front bumper 2 m before it, parks and hands over (destination_arrived). At a facility's entry
// (site_entry) the same place, but the session ends as lane_end (the route goes on); at a road's end
// (road_end) the rear point 1 m short as before, parked, lane_end.
/// @brief 경로 종점과 그 외 차로 종료에서 서로 다른 주행 종료 처리
TEST(AutopilotClosedLoop,LaneEndsAtTheRoutesEndAndOtherEnds) {
    const auto at=[](const char* reason) {
        PilotScene scene;scene.seconds=120;scene.lane_end_s=300;scene.end_reason=reason;
        return run_pilot(scene,parked_in_reverse());
    };
    const auto route=at("route_end");
    ASSERT_EQ(route.end,"destination_arrived");EXPECT_TRUE(route.parked);EXPECT_EQ(route.detail,"the route's end (route_end)");
    ASSERT_FALSE(route.stand_x.empty());EXPECT_NEAR(route.stand_x.back(),298,1.2);EXPECT_LT(route.stand_x.back(),300);
    const auto site=at("site_entry");
    EXPECT_EQ(site.end,"lane_end");EXPECT_TRUE(site.parked);EXPECT_EQ(site.detail,"the lane's end (site_entry)");
    ASSERT_FALSE(site.stand_x.empty());EXPECT_NEAR(site.stand_x.back(),298,1.2);
    const auto road=at("road_end");
    EXPECT_EQ(road.end,"lane_end");EXPECT_TRUE(road.parked);
    ASSERT_FALSE(road.stand_x.empty());EXPECT_GT(road.stand_x.back(),300+7.5-1-3.5);EXPECT_LT(road.stand_x.back(),300+7.5-1+.5);
    std::printf("[ pilot    ] lane ends at 300 m: route_end stood at %.1f m (front bumper), site_entry %.1f m, road_end %.1f m\n",
                route.stand_x.back(),site.stand_x.back(),road.stand_x.back());
}

// P1-16 A: nobody steering while driving (LCC loses the lane at 40 s at 55 km/h): no throttle at once, the
// brake after 1 s, a stop within about 80 m, the parking brake and the end (autopilot_no_lane). LCC back at
// 43 s (while braking): the ACC drives on to 55 km/h.
/// @brief 조향할 주체가 없으면 정지 후 주차 처리
TEST(AutopilotClosedLoop,NobodySteeringStopsAndParks) {
    PilotScene scene;scene.seconds=120;
    scene.lcc=[](double t,double) {return t<40;};
    const auto r=run_pilot(scene,parked_in_reverse());
    ASSERT_EQ(r.end,"autopilot_no_lane");EXPECT_TRUE(r.parked);
    ASSERT_TRUE(std::isfinite(r.x_unsteered));
    EXPECT_LT(r.x-r.x_unsteered,90);EXPECT_LT(r.peak_decel,2.6);EXPECT_EQ(r.v,0);
    EXPECT_LT(r.ended_at,40+1+12);
    PilotScene back;back.seconds=120;
    back.lcc=[](double t,double) {return t<40 || t>=43;};
    const auto b=run_pilot(back,parked_in_reverse());
    EXPECT_TRUE(b.end.empty())<<b.end;EXPECT_NEAR(b.v*3.6,55,1.5);
    std::printf("[ pilot    ] nobody steering at 40 s: stopped %.1f m on, parked, ended at %.1f s (peak %.2f m/s^2); steered again at 43 s: %.1f km/h at 120 s\n",
                r.x-r.x_unsteered,r.ended_at,r.peak_decel,b.v*3.6);
}
