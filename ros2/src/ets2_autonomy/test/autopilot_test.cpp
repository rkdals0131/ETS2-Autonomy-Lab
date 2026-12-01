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

TEST(AutopilotRoute,TheGamesDestination) {
    EXPECT_EQ(std::filesystem::path(autopilot::route_file("C:/x/gt-path/follow-lane.json")),std::filesystem::path("C:/x/gt-path/follow-lane.route.json"));
    EXPECT_EQ(autopilot::route_file(""),"");
    EXPECT_EQ(autopilot::route_present(nlohmann::json::parse(R"({"frame_id":"world","unavailable":"no route","detail":null})")),false);
    EXPECT_EQ(autopilot::route_present(nlohmann::json::parse(R"({"polyline":[[0,0],[10,0]],"goal":[10,0]})")),true);
    EXPECT_EQ(autopilot::route_present(nlohmann::json::parse(R"({"polyline":[[0,0]]})")),false);
    EXPECT_FALSE(autopilot::route_present(nlohmann::json::parse("[1,2]")).has_value());
    EXPECT_FALSE(autopilot::route_present(std::string("C:/no/such/file.route.json")).has_value());
}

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

TEST(AutopilotDebug,TheRecordsFields) {
    drive_debug::Frame f;
    EXPECT_FALSE(drive_debug::to_json(f).contains("autopilot"));
    f.autopilot=true;f.pilot_limit_mps=13.889;f.pilot_source="game";f.pilot_start="done";f.pilot_steps={"parking brake","gear"};
    f.pilot_started=true;f.pilot_arrival="driving";f.pilot_wait="acc_hold";
    const auto j=drive_debug::to_json(f).at("autopilot");
    EXPECT_EQ(j.at("source"),"game");EXPECT_DOUBLE_EQ(j.at("limit_mps").get<double>(),13.89);EXPECT_EQ(j.at("start"),"done");
    EXPECT_EQ(j.at("steps"),nlohmann::json::array({"parking brake","gear"}));EXPECT_TRUE(j.at("started").get<bool>());
    EXPECT_EQ(j.at("wait"),"acc_hold");EXPECT_FALSE(j.contains("capped"));
    // The standby: the pad, the destination, the last attempt.
    drive_debug::EngageAttempt attempt{"pad LB+RT","refused","the game is paused",2.5};
    const auto s=drive_debug::standby_json(0,"",{},NAN,drive_debug::standby_autopilot_json(true,0,true,attempt));
    EXPECT_EQ(s.at("autopilot").at("pad"),true);EXPECT_EQ(s.at("autopilot").at("pad_slot"),0);EXPECT_EQ(s.at("autopilot").at("destination"),true);
    EXPECT_EQ(s.at("autopilot").at("last_attempt").at("why"),"the game is paused");
    EXPECT_TRUE(drive_debug::standby_autopilot_json(false,-1,std::nullopt,{}).at("destination").is_null());
    EXPECT_FALSE(drive_debug::standby_json(0,"",{},NAN).contains("autopilot"));
}

namespace {
// drive_speed's autopilot chain at 50 Hz: the start sequence against SimGame while the brake is held and
// the ACC is off, then the generated ACC with the explicit start (HoldRelease::start), the stop point and
// one vehicle as in stop_point_test.cpp's run_chain (P1-12's rules), the arrival with the parking brake.
// The truck: no motion while the parking brake is on or the gear is not drive; below 2 m/s and in HOLD
// the pedals act directly (throttle 3.4 m/s^2 per unit, docs/29's crawl; brake 8.1), above it the
// acceleration follows the ACC's demand with a 0.4 s lag. The reference point starts at s 0 with the
// front bumper 7.5 m ahead; the game's limit is limit_kmh.
struct PilotRun {
    double started_at=NAN,moved_at=NAN,x=0,v=0,max_v=0,peak_decel=0,min_vehicle_gap=INFINITY,overshoot=-INFINITY;
    bool emergency=false,arrived=false,parked=false;double arrived_at=NAN;
    std::vector<double> stand_x;   // the front bumper where the truck stood still after driving
};
PilotRun run_pilot(double seconds,double limit_kmh,const std::function<std::pair<double,uint8_t>(double)>& line,
                   const std::function<std::pair<double,double>(double)>& vehicle,SimGame game) {
    autopilot::StartSequence start;autopilot::Arrival arrival;
    AccMpc acc;StopPointState stops;LeadTracker tracker;acc_leads::LeadChoice choice;acc_leads::HoldRelease release;
    PilotRun r;
    const double dt=.02,front=7.5,margin=2,th=1.3;
    const auto target=autopilot::target_speed(limit_kmh/3.6,NAN,{});
    double a=0,last_line=NAN,travelled=0;uint8_t mode=AccMpc::Off;bool started=false,standing=true;
    for(int k=0;k<=int(seconds/dt);++k) {
        const double t=k*dt,x=r.x,v=r.v;
        game.step(t);
        if(k%5==0) {
            const auto [s,reason]=line(t);
            if(std::isfinite(s) || std::isfinite(last_line)) stops.receive({1,s,uint8_t(std::isfinite(s)?reason:0),0,0},t);
            last_line=s;
        }
        // The start, then the ACC's start (LCC steers from the first frame here).
        autopilot::StartInputs si;si.t=t;si.speed=v;si.engine_rpm=game.rpm;si.parking_brake=game.parking;si.gear=game.gear();
        start.update(si);
        EXPECT_FALSE(start.failed())<<start.failure();
        if(start.done() && !started) {started=true;r.started_at=t;release.start();}
        const bool run=start.done();
        const auto f=stops.update(t,1,x,travelled);
        const auto end=lane_end_lead(3000-x);
        double vgap=end.gap;uint64_t vid=lane_end_lead_id;
        if(f.ahead) {const auto l=stop_line_lead(*f.ahead,front,margin);if(l.gap<vgap) {vgap=l.gap;vid=stop_point_lead_id;}}
        const auto [rear,vs]=vehicle(t);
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
        in.resume=f.resume || release.update({t,mode,lead.valid,lead.valid?lead.gap_m:INFINITY,lead.speed_mps,unplaced}).resume;
        const auto& out=acc.update(in,t);
        stops.holding(run && out.mode==AccMpc::Hold && id && *id==stop_point_lead_id);
        mode=out.mode;r.emergency|=run && out.mode==AccMpc::Emergency;
        double throttle=run?out.throttle:0,brake=run?AccMpc::folded_brake(out):.3;
        // The arrival: holding at the destination's line.
        if(run && !arrival.done()) {
            const bool at=out.mode==AccMpc::Hold && std::abs(v)<.1 && id && *id==stop_point_lead_id && stops.active() && stops.stop().reason==3;
            arrival.update(t,at,game.parking,"the planner's destination stop");
            if(arrival.done() && !r.arrived) {r.arrived=true;r.arrived_at=t;r.parked=arrival.parked();}
        }
        game.presses(start.engine_presses,start.parking_brake_presses+arrival.parking_brake_presses,start.gear_up_presses,t);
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
        if(r.arrived) break;
    }
    return r;
}
SimGame parked_in_reverse() {SimGame g;g.rpm=550;g.parking=true;g.shown=-1;return g;}
std::pair<double,uint8_t> no_stop(double) {return {NAN,0};}
std::pair<double,double> no_car(double) {return {NAN,0};}
}

// Engaged at a standstill with the parking brake on in reverse, a 50 km/h road: the start releases the
// brake, selects drive, the ACC starts and the truck accelerates to 55 km/h (+10 %) and stays there.
TEST(AutopilotClosedLoop,FromAStandstillToTheLimitWithTheOffset) {
    const auto r=run_pilot(90,50,no_stop,no_car,parked_in_reverse());
    ASSERT_TRUE(std::isfinite(r.started_at));EXPECT_LT(r.started_at,2.5);
    ASSERT_TRUE(std::isfinite(r.moved_at));EXPECT_LT(r.moved_at-r.started_at,2.5);
    EXPECT_NEAR(r.v*3.6,55,1);EXPECT_LT(r.max_v*3.6,57);EXPECT_FALSE(r.emergency);
    std::printf("[ pilot    ] start done at %.2f s, moving at %.2f s, %.1f km/h at 90 s (max %.1f), %.0f m\n",r.started_at,r.moved_at,r.v*3.6,r.max_v*3.6,r.x);
}

// A stopped vehicle 6 m ahead when engaged: the truck starts (the sequence) but stands; the vehicle drives
// off at 20 s and the truck follows it.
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
TEST(AutopilotClosedLoop,StopsAndParksAtTheDestination) {
    const auto destination=[](double) {return std::pair<double,uint8_t>{400,3};};
    SimGame game=parked_in_reverse();
    const auto r=run_pilot(180,50,destination,no_car,game);
    ASSERT_TRUE(r.arrived);EXPECT_TRUE(r.parked);
    ASSERT_FALSE(r.stand_x.empty());EXPECT_NEAR(r.stand_x.back(),398,1.2);EXPECT_LT(r.overshoot,0);
    EXPECT_FALSE(r.emergency);EXPECT_LT(r.peak_decel,2.5);
    std::printf("[ pilot    ] destination: stood at %.1f m (line 400), parked and handed over at %.1f s\n",r.stand_x.back(),r.arrived_at);
}
