/// 검증 수준: 단위 시험
// LCC's state, the driver's steering (control/lcc_state.hpp) and the cruise control button
// (control/cruise_button.hpp). The reference copies are drive_speed's code before the move
// (gt_drive_node.cpp, 2026-11-22); random frames must give the same states, then the rules one
// by one as the code has them.
#include "control/cruise_button.hpp"
#include "control/lcc_state.hpp"
#include <gtest/gtest.h>
#include <random>

using namespace std::chrono_literals;
using Clock=std::chrono::steady_clock;

namespace {
const auto t0=Clock::time_point{}+1h;

// LCC's frame before the move: on_lane/settled, the state, the merge's reset and start.
struct LccBefore {
    Lcc lcc_state=Lcc::Off;bool merge=false;
    void frame(bool lcc,bool lane,bool cruise_engage,bool driver_steering,double offset,double heading_error,double merge_offset,double width,double speed,bool lane_replaced) {
        bool on_lane=false,settled=false;
        if(lane) {
            on_lane=std::abs(offset-merge_offset)<=width/2;
            const auto v=std::max(0.0,speed),h=heading_error;
            settled=std::abs(offset)+(h*offset>0?v*v*h*h/2:0)<=width/2-.4 && std::abs(h)<=.1;
        }
        const auto previous_lcc=lcc_state;
        if(!lcc) lcc_state=Lcc::Off;
        else if(!lane && !cruise_engage) lcc_state=driver_steering?Lcc::Yield:Lcc::Active;
        else if(driver_steering) lcc_state=on_lane?Lcc::Yield:Lcc::Search;
        else if(lcc_state==Lcc::Active?on_lane:settled) lcc_state=Lcc::Active;
        else lcc_state=Lcc::Search;
        if(lcc_state!=Lcc::Active) merge=false;
        else if(lane && (previous_lcc!=Lcc::Active || lane_replaced)) merge=true;
    }
};

// The driver's steering before the move; takeover: the session would end.
struct SteeringBefore {
    Clock::time_point driver_steering_until{},steering_since{},steering_seen{};
    bool takeover=false,driver_steering=false;
    void frame(double steering_manual,bool lcc,Clock::time_point now,double steering_takeover_s) {
        takeover=false;
        if(std::isfinite(steering_manual) && steering_manual!=0) {
            if(now-steering_seen>300ms) steering_since=now;
            steering_seen=now;
            if(lcc) driver_steering_until=now+500ms;
            if(now-steering_since>=std::chrono::duration<double>(steering_takeover_s)) {takeover=true;return;}
        }
        driver_steering=lcc && now<driver_steering_until;
    }
};

// The cruise button before the move; outcome: 0 none, 1 off (Toggle), 2 re-engage, 3 the throw.
struct CruiseBefore {
    bool cancel_pending,toggle_off=false,cruise_seen_off=false;Clock::time_point cancel_until;
    int outcome=0;bool brake=false;
    CruiseBefore(bool cruise_engage,Clock::time_point started):cancel_pending(cruise_engage),cancel_until(started+3s) {}
    void frame(bool cruise_engage,double cruise,bool acc,double throttle_manual,Clock::time_point now) {
        outcome=0;brake=false;
        if(cruise_engage && !std::isnan(cruise)) {
            if(cruise<=0) {
                cruise_seen_off=true;
                if(cancel_pending) {cancel_pending=false;if(toggle_off) {outcome=1;return;}}
            } else if(!cancel_pending && cruise_seen_off) {
                if(!acc) {outcome=2;return;}
                cancel_pending=toggle_off=true;cancel_until=now+3s;cruise_seen_off=false;
            }
            if(cancel_pending && cruise>0) {
                if(throttle_manual>0) cancel_until=std::max(cancel_until,now+1s);
                else if(now>cancel_until) {outcome=3;return;}
            }
        }
        brake=cancel_pending && acc && cruise>0;
    }
};
int outcome(CruiseButton::Event e) {return e==CruiseButton::Event::Off?1:e==CruiseButton::Event::Reengage?2:e==CruiseButton::Event::NotCancelled?3:0;}
} // namespace

/// @brief 무작위 입력에서 분리 전 차로 유지 상태와 합류 초기화 동작 대조
TEST(LccState,SameAsDriveSpeedsCodeOnRandomFrames) {
    std::mt19937 random(3);
    std::uniform_real_distribution<double> u(0,1);
    int states[4]{};
    for(int run=0;run<200;++run) {
        LccBefore before;LccState after;
        const bool cruise=u(random)<.7;
        for(int i=0;i<300;++i) {
            const bool lcc=u(random)<.95,lane=u(random)<.85,driver=u(random)<.15,replaced=u(random)<.05;
            const double width=3+u(random),offset=(u(random)-.5)*5,h=(u(random)-.5)*.4,merge_offset=u(random)<.5?0:(u(random)-.5)*4,v=(u(random)-.1)*30;
            before.frame(lcc,lane,cruise,driver,offset,h,merge_offset,width,v,replaced);
            const auto fit=lane?lane_fit(offset,h,merge_offset,width,v):LaneFit{};
            const auto step=after.update(lcc,lane,cruise,driver,fit,replaced);
            ASSERT_EQ(after.state,before.lcc_state)<<run<<" "<<i;
            if(step.merge_reset) ASSERT_FALSE(before.merge);
            if(step.merge_start) ASSERT_TRUE(before.merge);
            ASSERT_FALSE(step.merge_reset && step.merge_start);
            ++states[int(after.state)];
        }
    }
    for(const int n:states) EXPECT_GT(n,500);
}

/// @brief 안정된 위치에서 조향을 시작하고 차로 폭 안에서 유지
TEST(LccState,TakesTheLaneSettledAndKeepsItWithinHalfAWidth) {
    // 3.5 m lane: settled within 1.35 m (half the width less 0.4) and 0.1 rad, heading away from
    // the centre counting the travel to turn back.
    EXPECT_TRUE(lane_fit(1.34,0,0,3.5,20).settled);
    EXPECT_FALSE(lane_fit(1.36,0,0,3.5,20).settled);
    EXPECT_FALSE(lane_fit(0,.11,0,3.5,20).settled);
    EXPECT_FALSE(lane_fit(.6,.07,0,3.5,20).settled);                 // away: 0.6 + 400 * 0.0049 / 2 = 1.58 m
    EXPECT_TRUE(lane_fit(.6,-.07,0,3.5,20).settled);                 // towards the centre: no extra travel
    EXPECT_TRUE(lane_fit(-.6,-.06,0,3.5,20).settled);                // away to the right: 0.6 + 0.72 = 1.32 m
    EXPECT_TRUE(lane_fit(1.75,0,0,3.5,20).on_lane);EXPECT_FALSE(lane_fit(1.76,0,0,3.5,20).on_lane);
    EXPECT_TRUE(lane_fit(3.2,0,2,3.5,20).on_lane);                   // on the merge's path, 2 m left
    LccState lcc;
    // Off the lane's middle (1.5 m, on it but not settled): searching, then taking it once settled.
    EXPECT_EQ(lcc.update(true,true,true,false,lane_fit(1.5,0,0,3.5,20),false).merge_start,false);
    EXPECT_EQ(lcc.state,Lcc::Search);
    auto step=lcc.update(true,true,true,false,lane_fit(1.2,0,0,3.5,20),false);
    EXPECT_EQ(lcc.state,Lcc::Active);EXPECT_TRUE(step.merge_start);EXPECT_EQ(step.previous,Lcc::Search);
    // Active keeps it while on the lane (1.7 m), loses it beyond half the width.
    step=lcc.update(true,true,true,false,lane_fit(1.7,.05,0,3.5,20),false);
    EXPECT_EQ(lcc.state,Lcc::Active);EXPECT_FALSE(step.merge_start);EXPECT_FALSE(step.merge_reset);
    step=lcc.update(true,true,true,false,lane_fit(1.8,0,0,3.5,20),false);
    EXPECT_EQ(lcc.state,Lcc::Search);EXPECT_TRUE(step.merge_reset);
    // A new lane while active: a new merge.
    lcc.update(true,true,true,false,lane_fit(0,0,0,3.5,20),false);
    EXPECT_TRUE(lcc.update(true,true,true,false,lane_fit(0,0,0,3.5,20),true).merge_start);
    // LCC disabled: off.
    EXPECT_TRUE(lcc.update(false,true,true,false,lane_fit(0,0,0,3.5,20),false).merge_reset);
    EXPECT_EQ(lcc.state,Lcc::Off);
}

/// @brief 운전자 조향 개입과 차로 정보 없는 초기 상태 구분
/// [단위 시험](../../../../docs/requirements.md#req-ets-fallback)
TEST(LccState,YieldsToTheDriverAndStartModeWithoutALane) {
    LccState lcc;
    lcc.update(true,true,true,false,lane_fit(0,0,0,3.5,20),false);
    lcc.update(true,true,true,true,lane_fit(1,0,0,3.5,20),false);
    EXPECT_EQ(lcc.state,Lcc::Yield);
    lcc.update(true,true,true,true,lane_fit(2,0,0,3.5,20),false);
    EXPECT_EQ(lcc.state,Lcc::Search);                                // the driver steered off the lane
    // Let go mid-way into the next lane: not settled, search; then settled: active with a merge.
    lcc.update(true,true,true,false,lane_fit(1.6,.08,0,3.5,20),false);
    EXPECT_EQ(lcc.state,Lcc::Search);
    EXPECT_TRUE(lcc.update(true,true,true,false,lane_fit(.3,0,0,3.5,20),false).merge_start);
    // No lane in cruise mode: search; in start mode: the fixed steering target, yielding to the driver.
    lcc.update(true,false,true,false,{},false);EXPECT_EQ(lcc.state,Lcc::Search);
    LccState start;
    EXPECT_FALSE(start.update(true,false,false,false,{},false).merge_start); // active, but no lane to merge onto
    EXPECT_EQ(start.state,Lcc::Active);
    start.update(true,false,false,true,{},false);EXPECT_EQ(start.state,Lcc::Yield);
}

/// @brief 조향 개입 지속 시간에 따른 인계 판단을 이전 구현과 대조
TEST(DriverSteering,SameAsDriveSpeedsCodeOnRandomFrames) {
    std::mt19937 random(9);
    std::uniform_real_distribution<double> u(0,1);
    int takeovers=0,yields=0;
    for(int run=0;run<300;++run) {
        SteeringBefore before;DriverSteering after;auto now=t0;
        for(int i=0;i<500;++i) {
            now+=std::chrono::milliseconds(5+int(u(random)*120));
            const double stick=u(random)<.4?0:u(random)<.05?NAN:(u(random)-.5);
            const bool lcc=u(random)<.9;const double takeover=u(random)<.5?3:1.5;
            before.frame(stick,lcc,now,takeover);
            const bool t=after.update(stick,lcc,now,takeover);
            ASSERT_EQ(t,before.takeover)<<run<<" "<<i;
            if(t) {++takeovers;break;}
            ASSERT_EQ(after.yields(lcc,now),before.driver_steering)<<run<<" "<<i;
            yields+=before.driver_steering;
        }
    }
    EXPECT_GT(takeovers,50);EXPECT_GT(yields,1000);
}

/// @brief 일시 양보 후 복귀와 운전자에게 완전 인계 구분
/// [단위 시험](../../../../docs/requirements.md#req-ets-fallback)
TEST(DriverSteering,YieldResumeAndTakeover) {
    DriverSteering d;
    // Steering yields at once and 0.5 s after the stick is let go.
    EXPECT_FALSE(d.update(.2,true,t0,3));EXPECT_TRUE(d.yields(true,t0));
    EXPECT_FALSE(d.update(0,true,t0+100ms,3));
    EXPECT_TRUE(d.yields(true,t0+499ms));EXPECT_FALSE(d.yields(true,t0+500ms));
    EXPECT_FALSE(d.yields(false,t0+100ms));                          // LCC off: nothing to yield
    // 3 s of steering, short pauses (the stick crossing centre) included: the takeover.
    DriverSteering t;
    for(auto now=t0;now<t0+2900ms;now+=250ms) EXPECT_FALSE(t.update(.3,true,now,3));
    EXPECT_TRUE(t.update(.3,true,t0+3s,3));
    // A pause over 0.3 s starts the count again.
    DriverSteering p;
    p.update(.3,true,t0,3);
    for(auto now=t0+400ms;now<t0+3s;now+=400ms) EXPECT_FALSE(p.update(.3,true,now,3)); // 0.4 s gaps: each restarts it
    EXPECT_FALSE(p.update(.3,true,t0+3200ms,3));
    DriverSteering q;
    for(auto now=t0;now<t0+3s;now+=300ms) EXPECT_FALSE(q.update(.3,true,now,3));         // 0.3 s gaps are no pause
    EXPECT_TRUE(q.update(.3,true,t0+3s,3));
    // Without LCC the steering still counts towards the takeover (ACC alone ends too).
    DriverSteering a;
    for(auto now=t0;now<t0+3s;now+=100ms) a.update(.3,false,now,3);
    EXPECT_TRUE(a.update(.3,false,t0+3s,3));EXPECT_FALSE(a.yields(true,t0+3s));
    // A NaN stick (no driver input known) is no steering.
    DriverSteering n;
    EXPECT_FALSE(n.update(NAN,true,t0,3));EXPECT_FALSE(n.yields(true,t0));
}

/// @brief 크루즈 버튼 상태 전이를 분리 전 구현과 대조
TEST(CruiseButton,SameAsDriveSpeedsCodeOnRandomFrames) {
    std::mt19937 random(13);
    std::uniform_real_distribution<double> u(0,1);
    int outcomes[4]{};
    for(int run=0;run<2000;++run) {
        const bool cruise_engage=u(random)<.9;
        CruiseBefore before(cruise_engage,t0);CruiseButton after(cruise_engage,t0);auto now=t0;double cruise=22;
        for(int i=0;i<300;++i) {
            now+=std::chrono::milliseconds(20+int(u(random)*200));
            if(u(random)<.1) cruise=u(random)<.4?0:u(random)<.2?NAN:20+u(random)*5;
            const bool acc=u(random)<.95;const double throttle=u(random)<.8?0:u(random);
            before.frame(cruise_engage,cruise,acc,throttle,now);
            int got=0;
            if(cruise_engage && !std::isnan(cruise)) got=outcome(after.update(cruise,acc,throttle,now));
            ASSERT_EQ(got,before.outcome)<<run<<" "<<i;
            if(got) {++outcomes[got];break;}
            ASSERT_EQ(after.brakes(acc,cruise),before.brake)<<run<<" "<<i;
            ASSERT_EQ(after.cancel_pending,before.cancel_pending);ASSERT_EQ(after.toggle_off,before.toggle_off);ASSERT_EQ(after.seen_off,before.cruise_seen_off);
            ++outcomes[0];
        }
    }
    for(const int n:outcomes) EXPECT_GT(n,50);
}

/// @brief 활성화와 취소 이후 다음 버튼 입력으로 해제
TEST(CruiseButton,EngageCancelThenThePressTurnsItOff) {
    CruiseButton b(true,t0);
    // Armed with the game's cruise on: brake until it cancels.
    EXPECT_EQ(b.update(22,true,0,t0+20ms),CruiseButton::Event::None);EXPECT_TRUE(b.brakes(true,22));
    EXPECT_FALSE(b.brakes(false,22));                                // no brake without ACC
    EXPECT_EQ(b.update(0,true,0,t0+300ms),CruiseButton::Event::None);
    EXPECT_FALSE(b.cancel_pending);EXPECT_FALSE(b.brakes(true,0));
    // Unknown (NaN) is no edge: the caller skips update(); no brake either.
    EXPECT_FALSE(b.brakes(true,NAN));
    // The driver presses the button: brake again until the game cancels, then off.
    EXPECT_EQ(b.update(23,true,0,t0+10s),CruiseButton::Event::None);EXPECT_TRUE(b.brakes(true,23));
    EXPECT_EQ(b.update(0,true,0,t0+10200ms),CruiseButton::Event::Off);
}

/// @brief ACC 없이 재활성화하는 조건과 취소 시간 경계 확인
TEST(CruiseButton,ReengageWithoutAccAndTheCancelDeadline) {
    CruiseButton b(true,t0);
    b.update(0,false,0,t0+200ms);                                     // cancelled at arm
    EXPECT_EQ(b.update(21,false,0,t0+5s),CruiseButton::Event::Reengage); // LCC alone: the press engages ACC
    // Not cancelled within 3 s of the arm.
    CruiseButton late(true,t0);
    EXPECT_EQ(late.update(22,true,0,t0+3s),CruiseButton::Event::None);
    EXPECT_EQ(late.update(22,true,0,t0+3001ms),CruiseButton::Event::NotCancelled);
    // The driver's throttle keeps the limit 1 s ahead (LB+RT at value 0 is not seen).
    CruiseButton held(true,t0);
    EXPECT_EQ(held.update(22,true,.4,t0+2900ms),CruiseButton::Event::None);
    EXPECT_EQ(held.update(22,true,0,t0+3800ms),CruiseButton::Event::None);
    EXPECT_EQ(held.update(22,true,0,t0+3901ms),CruiseButton::Event::NotCancelled);
    // Start mode: never brakes for the game's cruise.
    EXPECT_FALSE(CruiseButton(false,t0).brakes(true,22));
}
