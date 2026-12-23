/// 검증 수준: 단위 시험
// drive_speed's stop without a vehicle to stop behind (control/stop_point.hpp): the virtual lead's
// placement at the lane end and before the planner's stop point, the stop point's life, and the
// generated ACC stopping at a stop line and driving off again on the longitudinal test plant.
#include "control/acc_mpc.hpp"
#include "control/stop_point.hpp"
#include "planning/signal_stop.hpp"
#include <gtest/gtest.h>
#include <cmath>

/// @defgroup StopPoint 정지선의 유지와 해제
/// 경로 상의 정지선을 가상 선행차로 표현하고 해제 후 출발까지 확인합니다.
/// [종방향 제어](../src/control/stop_point.hpp) [종방향 제어](../src/control/acc_mpc.hpp)
TEST(StopPoint,VirtualLeadPlacement) {
    // The lane end as before: the 5 m standstill gap leaves the rear point 1 m short.
    for(const double remaining:{0.0,1.0,37.5,300.0}) {
        const auto end=lane_end_lead(remaining);
        EXPECT_DOUBLE_EQ(end.gap,remaining+4);EXPECT_DOUBLE_EQ(end.ahead,remaining);
    }
    // A stop line 50 m ahead of the reference point, the front bumper 7.5 m ahead of it, 2 m margin:
    // the front bumper stops 40.5 m ahead, 5 m behind the virtual lead's rear at 45.5 m.
    const auto line=stop_line_lead(50,7.5,2);
    EXPECT_DOUBLE_EQ(line.ahead,53);EXPECT_DOUBLE_EQ(line.gap,45.5);
    EXPECT_DOUBLE_EQ(line.gap-acc_standstill_gap_m,50-7.5-2);
    // Past the stopping place the gap is under 5 m (the ACC brakes).
    EXPECT_LT(stop_line_lead(8,7.5,2).gap,acc_standstill_gap_m);
    // The PID's ramp: 0 at the stopping place, sqrt(2 a d) before it.
    EXPECT_DOUBLE_EQ(stop_line_speed(9.5,7.5,2,1.5),0);
    EXPECT_DOUBLE_EQ(stop_line_speed(5,7.5,2,1.5),0);
    EXPECT_DOUBLE_EQ(stop_line_speed(59.5,7.5,2,1.5),std::sqrt(2*1.5*50));
    EXPECT_NE(lane_end_lead_id,stop_point_lead_id);
}

TEST(StopPoint,CreepPastTheStopPositionEndsBeforeTheLine) {
    // An amber told late in the simulator: 0.63 m/s, 0.4 m left to the line, the ACC asking for 0.33 m/s^2
    // only. A stop in half of what is left takes 0.63^2/0.4 = 0.992 m/s^2.
    StopPointBrake brake;
    const double gap=.4+acc_standstill_gap_m-2;
    EXPECT_NEAR(brake.update(true,gap,.63,2,-.33,false,3),-.992,1e-3);
    // Before the stop position at this speed, or with the ACC braking harder, nothing.
    EXPECT_TRUE(std::isnan(StopPointBrake{}.update(true,acc_standstill_gap_m+.4,.63,2,-.1,false,3)));
    EXPECT_TRUE(std::isnan(StopPointBrake{}.update(true,gap,.63,2,-1.2,false,3)));
}

TEST(StopPoint,InForceUntilCancelledOnItsPathOnly) {
    StopPointState stops;
    // No message at all: nothing, ever.
    for(double t=0;t<5;t+=.02) {const auto f=stops.update(t,7);EXPECT_FALSE(f.s);EXPECT_FALSE(f.stale_notice);EXPECT_FALSE(f.resume);}
    EXPECT_FALSE(stops.active());
    // An empty message: still nothing.
    EXPECT_FALSE(stops.receive({7,NAN,0,0,0},5));
    EXPECT_FALSE(stops.update(5,7).s);
    // A stop on path 7.
    EXPECT_TRUE(stops.receive({7,120,1,0x57be2c3c76b0001ULL,0},5.1));
    EXPECT_EQ(stops.update(5.1,7).s,120);
    EXPECT_FALSE(stops.update(5.1,8).s);                               // another path: ignored
    EXPECT_FALSE(stops.update(5.1,std::nullopt).s);                    // no lane
    EXPECT_FALSE(stops.receive({7,120,1,0x57be2c3c76b0001ULL,0},5.2)); // the same again
    EXPECT_TRUE(stops.receive({7,180,1,0x57be2c3c76b0001ULL,2},5.3));  // the next light
    EXPECT_EQ(stops.update(5.3,7).s,180);
    // The planner goes quiet: the stop holds, said once.
    int notices=0;
    for(double t=5.32;t<9;t+=.02) {const auto f=stops.update(t,7);EXPECT_EQ(f.s,180);notices+=f.stale_notice;}
    EXPECT_EQ(notices,1);
    // Messages again, then quiet again: said again.
    stops.receive({7,180,1,0,0},9);
    notices=0;
    for(double t=9;t<11;t+=.02) notices+=stops.update(t,7).stale_notice;
    EXPECT_EQ(notices,1);
    // Cancelled while not holding the truck: no resume.
    EXPECT_TRUE(stops.receive({7,NAN,0,0,0},11));
    auto f=stops.update(11,7);
    EXPECT_FALSE(f.s);EXPECT_FALSE(f.resume);EXPECT_FALSE(stops.active());
    for(double t=11;t<14;t+=.02) EXPECT_FALSE(stops.update(t,7).stale_notice);  // nothing in force: nothing to say
}

TEST(StopPoint,CancelledWhileHoldingGivesTheAccItsResume) {
    StopPointState stops;
    stops.receive({3,50,1,0,0},0);
    stops.update(.02,3);stops.holding(true);
    stops.receive({3,NAN,0,0,0},1);
    EXPECT_TRUE(stops.update(1,3).resume);
    EXPECT_TRUE(stops.update(1.28,3).resume);
    EXPECT_FALSE(stops.update(1.31,3).resume);
    // Holding behind something else (a real car) when cancelled: no resume.
    stops.receive({3,50,1,0,0},2);stops.holding(true);stops.holding(false);
    stops.receive({3,NAN,0,0,0},3);
    EXPECT_FALSE(stops.update(3,3).resume);
}

// The generated ACC on the longitudinal test plant (acceleration follows a_des with a 0.4 s lag,
// as AccMpc.FollowsABrakingLeadAtTheNodeRate) at the node's 50 Hz, no real lead: cruising at
// 50 km/h, a red light's stop line 250 m ahead of the front bumper. The planner sends the stop
// at 10 Hz until 70 s, then cancels it. The truck stops with the front bumper 2 m before the line,
// holds, and drives off again without driver input.
/// 정지점 제어와 해제 후 속도 회복
/// [통합 시험](../../../../docs/learning/56_interactive_policy.md#req-ets-stop)
TEST(StopPoint,ClosedLoopStopsBeforeTheLineAndDrivesOff) {
    AccMpc acc;StopPointState stops;
    const double dt=.02,front_offset=7.5,margin=2,line=250+front_offset,cancel_t=70,set=50/3.6;
    const uint64_t path=5;
    double v=set,a=0,x=0;                                     // x: the reference point's provider s
    double hold_t=-1,hold_x=0,max_drift=0,peak_decel=0,go_t=-1,max_v_held=0;
    bool emergency=false;uint8_t mode=0;
    for(int k=0;k<=110*50;++k) {
        const double t=k*dt;
        if(k%5==0) stops.receive({path,t<cancel_t?line:NAN,uint8_t(t<cancel_t?1:0),0x57be2c3c76b0001ULL,0},t);
        const auto f=stops.update(t,path);
        AccMpc::Input in;
        in.enable=true;in.set_speed_mps=set;in.time_gap_s=1.3;in.ego_speed_mps=v;in.ego_accel_mps2=a;
        in.engine_rpm=1200;in.gear=12;
        if(f.s) {const auto lead=stop_line_lead(*f.s-x,front_offset,margin);in.lead_valid=true;in.lead_gap_m=lead.gap;in.lead_speed_mps=0;in.lead_accel_mps2=0;}
        in.resume=f.resume;
        const auto& out=acc.update(in,t);
        stops.holding(out.mode==AccMpc::Hold && in.lead_valid);
        if(out.mode!=mode) std::printf("[ stop     ] %.2f s: mode %d, %.2f m/s, gap %.2f m, a_des %.2f\n",t,int(out.mode),v,in.lead_valid?in.lead_gap_m:NAN,out.a_des_mps2);
        mode=out.mode;emergency|=out.mode==AccMpc::Emergency;
        // In HOLD the controller holds the brake with a_des 0, which the a_des plant would read as
        // keeping the speed: there the plant is AccMpc.StopsAndHoldsWithoutLead's, from the pedals
        // (idle creep 14 kN on 20.3 t without throttle, the brake 8.1 m/s^2 per unit).
        const double target=out.mode==AccMpc::Hold?out.throttle*1.2-out.brake*8.1+(v>.05 && out.throttle==0?14000/20300.0:0):out.a_des_mps2;
        a+=(target-a)*dt/.4;v=std::max(0.0,v+a*dt);if(v==0) a=std::max(0.0,a);x+=v*dt;
        peak_decel=std::max(peak_decel,-a);
        if(hold_t<0 && mode==AccMpc::Hold && v==0) {hold_t=t;hold_x=x;}
        if(hold_t>=0 && t<cancel_t) {max_drift=std::max(max_drift,std::abs(x-hold_x));max_v_held=std::max(max_v_held,v);}
        if(t>=cancel_t && go_t<0 && v>5) go_t=t;
    }
    const double stopped_front=hold_x+front_offset,target=line-margin;
    std::printf("[ stop     ] standing at %.2f s, front bumper %.3f m before the line (target %.1f), peak deceleration %.2f m/s^2; "
                "after the cancel at %.0f s: 5 m/s at %.2f s, final speed %.2f m/s, mode %d\n",
                hold_t,line-stopped_front,margin,peak_decel,cancel_t,go_t,v,int(mode));
    EXPECT_FALSE(emergency);
    ASSERT_GE(hold_t,0);EXPECT_LT(hold_t,cancel_t-20);
    EXPECT_NEAR(stopped_front,target,.5);
    EXPECT_LT(stopped_front,line);
    EXPECT_LT(max_drift,.05);EXPECT_LT(max_v_held,.05);                // stays stopped
    EXPECT_LT(peak_decel,2.5);
    ASSERT_GE(go_t,0);EXPECT_LT(go_t-cancel_t,15);                     // drives off by itself
    EXPECT_NEAR(v,set,.5);EXPECT_EQ(mode,AccMpc::Cruise);
}

// After a lane change drive_speed follows a lane file beside the planner's: the stop comes for the
// followed file and the files beside (other_path_id/other_s). The entry of the followed path is
// used; with none (the planner has read the provider's new main path, drive_speed not yet) the
// last distance is kept, counted down by the distance travelled, for at most 3 s.
TEST(StopPoint,FollowsTheEntryOfTheFollowedPathAndHoldsThroughAGap) {
    StopPointState stops;
    const uint64_t light=0x57be2c3c76b0001ULL;
    const double v=10;                                        // m/s, travelled = v t
    // The planner's followed lane is path 10, the lanes beside 11 (left) and 12 (right).
    StopPointState::Stop first{10,200,1,light,0,{11,12},{205,199}};
    EXPECT_TRUE(stops.receive(first,0));
    // On path 10 at s 100: the line 100 m ahead.
    auto f=stops.update(0,10,100,0);
    ASSERT_TRUE(f.s);EXPECT_DOUBLE_EQ(*f.s,200);ASSERT_TRUE(f.ahead);EXPECT_DOUBLE_EQ(*f.ahead,100);EXPECT_FALSE(f.held);
    // Without path_s and travelled (the old call): s only, as before.
    f=stops.update(0,10);EXPECT_DOUBLE_EQ(*f.s,200);EXPECT_FALSE(f.ahead);
    // The lane change: drive_speed follows path 11 (its own s: 110 there). Its entry is used.
    f=stops.update(1,11,110,v*1);
    ASSERT_TRUE(f.s);EXPECT_DOUBLE_EQ(*f.s,205);EXPECT_DOUBLE_EQ(*f.ahead,95);EXPECT_FALSE(f.held);EXPECT_FALSE(f.held_notice);
    // The provider restarts the main path: the planner now sends path 20 (beside it 21, 22), with
    // the side lane's light number as key; drive_speed still follows 11. The kept distance counts down.
    EXPECT_TRUE(stops.receive({20,300,1,light,4,{21,22},{303,298}},1.1));
    int notices=0;
    for(double t=1.1;t<3.95;t+=.05) {
        f=stops.update(t,11,NAN,v*t);
        ASSERT_TRUE(f.ahead) << t;EXPECT_TRUE(f.held);EXPECT_FALSE(f.s);
        EXPECT_NEAR(*f.ahead,95-v*(t-1),1e-9);
        notices+=f.held_notice;
    }
    EXPECT_EQ(notices,1);
    // drive_speed takes the new main path (s 270 there): its entry again, no longer held.
    f=stops.update(3.95,20,270,v*3.95);
    ASSERT_TRUE(f.s);EXPECT_DOUBLE_EQ(*f.s,300);EXPECT_DOUBLE_EQ(*f.ahead,30);EXPECT_FALSE(f.held);
    // A second gap: released 3 s after the last match.
    f=stops.update(4,31,NAN,v*4);EXPECT_TRUE(f.held);EXPECT_TRUE(f.held_notice);EXPECT_NEAR(*f.ahead,30-v*.05,1e-9);
    f=stops.update(6.9,31,NAN,v*6.9);EXPECT_TRUE(f.held);EXPECT_FALSE(f.held_notice);
    f=stops.update(6.96,31,NAN,v*6.96);EXPECT_FALSE(f.held);EXPECT_FALSE(f.ahead);EXPECT_FALSE(f.s);
    // The stop still in force on its paths.
    EXPECT_TRUE(stops.active());EXPECT_DOUBLE_EQ(*stops.update(7,22,290,v*7).ahead,8);
}

TEST(StopPoint,TheKeptDistanceBelongsToItsLight) {
    StopPointState stops;
    stops.receive({10,200,1,1,0,{11},{205}},0);
    ASSERT_TRUE(stops.update(0,10,100,0).ahead);
    // Another light (another junction) without an entry for the followed path: no hold.
    stops.receive({20,400,1,2,0,{},{}},.1);
    EXPECT_FALSE(stops.update(.2,10,NAN,1).ahead);
    // Cancelled: no hold either.
    stops.receive({10,200,1,1,0,{11},{205}},.3);
    ASSERT_TRUE(stops.update(.3,11,110,1).ahead);
    stops.receive({10,NAN,0,0,0,{},{}},.4);
    EXPECT_FALSE(stops.update(.5,11,NAN,2).ahead);
    // Without travelled there is nothing to count down with: no hold.
    stops.receive({10,200,1,1,0,{11},{205}},.6);
    ASSERT_TRUE(stops.update(.6,11,110,2).ahead);
    stops.receive({20,300,1,1,0,{},{}},.7);
    EXPECT_FALSE(stops.update(.8,11).ahead);
    // No stop at all: nothing, whatever the path.
    StopPointState none;
    for(double t=0;t<5;t+=.1) {const auto g=none.update(t,7,100,t);EXPECT_FALSE(g.ahead);EXPECT_FALSE(g.held);EXPECT_FALSE(g.held_notice);}
}

// Which lead the generated ACC gets and its resume out of HOLD (control/acc_leads.hpp, P1-12), and the
// ACC's mass prior (control/acc_mass_prior.hpp).
#include "control/acc_leads.hpp"
#include "control/acc_mass_prior.hpp"
#include "control/lead_tracker.hpp"
#include <algorithm>
#include <array>
#include <cstdio>
#include <functional>
#include <numbers>
#include <optional>
#include <utility>
#include <vector>

/// @defgroup AccLeads 선행차와 정지점 사이의 추종 대상 선택
/// 움직이는 차량과 정지 조건이 겹칠 때 속도 제한과 재출발 조건을 확인합니다.
/// [종방향 제어](../src/control/acc_leads.hpp) [종방향 제어](../src/control/acc_mpc.hpp)
TEST(AccLeads,FollowRangeAndTheStoppedLeadRange) {
    using namespace acc_leads;
    // The ModeLogic's follow range for a stopped lead: 25 m at standstill, 5 + 1.3 v + v (v + 3.125) / 2.5
    // + 4 v + 20 at speed (193 m at 50 km/h).
    EXPECT_DOUBLE_EQ(follow_range(0,0,1.3),25);
    const double v=50/3.6;
    EXPECT_NEAR(follow_range(v,0,1.3),5+1.3*v+v*(v+3.125)/2.5+4*v+20,1e-9);
    EXPECT_NEAR(follow_range(v,0,1.3),193.1,.1);
    EXPECT_DOUBLE_EQ(follow_range(v,v,1.3),5+1.3*v+20);                // not closing
    EXPECT_DOUBLE_EQ(follow_range(5,0,NAN),follow_range(5,0,1.3));    // no time gap: the default
    // Launching (HOLD or GO below 1 m/s): the creep limit, 8 m; from 1 m/s the follow range; while
    // following or stopping its 30 m release margin too.
    EXPECT_DOUBLE_EQ(stopped_lead_range(0,AccMpc::Hold,1.3),8);
    EXPECT_DOUBLE_EQ(stopped_lead_range(.9,AccMpc::Go,1.3),8);
    EXPECT_DOUBLE_EQ(stopped_lead_range(1,AccMpc::Go,1.3),follow_range(1,0,1.3));
    EXPECT_DOUBLE_EQ(stopped_lead_range(v,AccMpc::Cruise,1.3),follow_range(v,0,1.3));
    for(const uint8_t m:{AccMpc::Follow,AccMpc::Stop,AccMpc::Emergency}) EXPECT_DOUBLE_EQ(stopped_lead_range(v,m,1.3),follow_range(v,0,1.3)+30);
    // A stopped lead within it, a moving lead at any gap; none without a gap.
    EXPECT_TRUE(lead_given(8,0,0,AccMpc::Hold,1.3));EXPECT_FALSE(lead_given(8.1,0,0,AccMpc::Hold,1.3));
    EXPECT_TRUE(lead_given(500,.6,0,AccMpc::Hold,1.3));
    EXPECT_FALSE(lead_given(700,0,v,AccMpc::Cruise,1.3));EXPECT_TRUE(lead_given(150,0,v,AccMpc::Cruise,1.3));
    EXPECT_TRUE(lead_given(180,0,v,AccMpc::Stop,1.3));
    EXPECT_FALSE(lead_given(INFINITY,5,v,AccMpc::Cruise,1.3));
    // 2026-12-10 03:13:01.98: GO at 0.75 m/s, the car it followed standing 24.0 m ahead in the lane. The ACC's
    // lead in the last frame, it stays; another stopped vehicle there does not. 03:12:51.4: in HOLD 28.2 m behind
    // the car it had followed, the launch rule withholds it (the resume, "lead gone").
    EXPECT_TRUE(lead_given(24.0,0,.75,AccMpc::Go,1.3,true));
    EXPECT_FALSE(lead_given(24.0,0,.75,AccMpc::Go,1.3,false));
    EXPECT_FALSE(lead_given(28.2,0,0,AccMpc::Hold,1.3,true));
}

TEST(AccLeads,TheLeadThatAsksForTheLowerSpeed) {
    using namespace acc_leads;
    const double c=1.25/.8;
    // A stopped lead: sqrt(2 A (gap - 5) + c^2) - c; a moving one: its speed plus the profile beyond 5 +
    // 1.3 v; closer than that, its speed less the opening speed (at most 0.5 m/s).
    EXPECT_NEAR(profile_speed(85,0,0,1.3),std::sqrt(2*1.25*80+c*c)-c,1e-9);
    EXPECT_NEAR(profile_speed(5+1.3*15+40,15,0,1.3),15+std::sqrt(2*1.25*40+c*c)-c,1e-9);
    EXPECT_NEAR(profile_speed(5+1.3*15-4,15,0,1.3),15-.2,1e-9);
    EXPECT_NEAR(profile_speed(5+1.3*15-40,15,0,1.3),14.5,1e-9);
    // A braking lead counts where it stops too.
    EXPECT_LT(profile_speed(30,15,-4,1.3),profile_speed(30,15,0,1.3));
    EXPECT_NEAR(profile_speed(30,15,-4,1.3),profile_speed(30+15*15/8.0,0,0,1.3),1e-9);
    // Following at 15 m/s 25 m behind a vehicle (it asks for 15.4 m/s), a stop line ahead: the vehicle
    // until the line asks for less by the hysteresis (its lead 112 m away: where the truck alone at 15
    // m/s would start braking for it), then the line.
    LeadChoice choice;
    EXPECT_FALSE(choice.update(25,15,0,200,1.3));
    EXPECT_FALSE(choice.update(25,15,0,115,1.3));
    EXPECT_TRUE(choice.update(25,15,0,110,1.3));
    // Back to the vehicle only when it asks for less by the hysteresis: it brakes hard.
    EXPECT_TRUE(choice.update(25,13,0,108,1.3));
    EXPECT_FALSE(choice.update(25,8,-4,108,1.3));
    // A virtual lead nearer than the vehicle, or alone: the virtual one; the vehicle alone: the vehicle.
    EXPECT_TRUE(choice.update(25,15,0,20,1.3));
    EXPECT_TRUE(choice.update(INFINITY,0,0,300,1.3));
    EXPECT_FALSE(choice.update(25,15,0,INFINITY,1.3));
    EXPECT_FALSE(choice.update(INFINITY,0,0,INFINITY,1.3));
}

TEST(AccLeads,HoldReleaseOnceWhatTheTruckStoppedForHasGone) {
    using acc_leads::HoldRelease;
    HoldRelease r;
    double t=0;
    const auto step=[&](uint8_t mode,bool lead,double gap,double speed,bool unplaced=false) {t+=.02;return r.update({t,mode,lead,gap,speed,unplaced});};
    // An engagement at standstill (OFF -> HOLD): nothing to release, whatever the lead does.
    step(AccMpc::Off,true,4.5,0);
    for(int k=0;k<100;++k) EXPECT_FALSE(step(AccMpc::Hold,k<50,k<50?4.5:INFINITY,0).resume);
    // Stopped behind a vehicle (STOP -> HOLD at 4.2 m): held while it stands or creeps; released once
    // it moves away faster than 1 m/s and 2 m beyond, for 0.3 s.
    step(AccMpc::Stop,true,4.2,0);
    EXPECT_FALSE(step(AccMpc::Hold,true,4.2,0).resume);
    EXPECT_TRUE(r.held());
    EXPECT_FALSE(step(AccMpc::Hold,true,6.5,.8).resume);               // creeping
    EXPECT_FALSE(step(AccMpc::Hold,true,6.1,1.5).resume);              // moving, not 2 m beyond
    const auto out=step(AccMpc::Hold,true,6.3,1.5);
    EXPECT_TRUE(out.resume);EXPECT_TRUE(out.released);EXPECT_STREQ(out.why,"lead moving away");EXPECT_DOUBLE_EQ(out.gap_stop,4.2);
    int resumes=0;
    for(int k=0;k<30;++k) resumes+=step(AccMpc::Hold,true,8,2).resume;
    EXPECT_EQ(resumes,14);                                             // 0.3 s from the release, once
    // Stopped at a stop line (its virtual lead): held while given; released when it goes (cancelled, or
    // moved beyond the creep limit so no longer given), not while a stop is in force but not placed.
    step(AccMpc::Go,true,4.4,0);step(AccMpc::Stop,true,4.4,0);
    EXPECT_FALSE(step(AccMpc::Hold,true,4.4,0).resume);
    EXPECT_FALSE(step(AccMpc::Hold,true,7.9,0).resume);                // moved, still within 8 m
    EXPECT_FALSE(step(AccMpc::Hold,false,INFINITY,0,true).resume);     // unplaced
    const auto gone=step(AccMpc::Hold,false,INFINITY,0);
    EXPECT_TRUE(gone.resume);EXPECT_STREQ(gone.why,"lead gone");
    // Out of HOLD: nothing held.
    step(AccMpc::Go,false,INFINITY,0);EXPECT_FALSE(r.held());
    // A vehicle creeping beyond the creep limit (de-start seed 2: 196 m ahead at 0.8 m/s): released.
    for(int k=0;k<20;++k) step(AccMpc::Go,false,INFINITY,0);         // past the last resume
    step(AccMpc::Stop,true,4.3,0);
    EXPECT_FALSE(step(AccMpc::Hold,true,4.3,0).resume);
    EXPECT_FALSE(step(AccMpc::Hold,true,7.9,.8).resume);
    EXPECT_TRUE(step(AccMpc::Hold,true,8.1,.8).resume);
    // STOP -> HOLD with the stop already gone in the last frame (de-start seed 1: a stop sign's stop
    // made as the truck stood, the next stop 300 m ahead): held, and released at once.
    for(int k=0;k<20;++k) step(AccMpc::Go,false,INFINITY,0);
    step(AccMpc::Stop,false,INFINITY,0);
    const auto made=step(AccMpc::Hold,false,INFINITY,0);
    EXPECT_TRUE(made.resume);EXPECT_TRUE(made.released);EXPECT_STREQ(made.why,"lead gone");EXPECT_TRUE(std::isnan(made.gap_stop));
}

/// @brief 트레일러가 없을 때 트럭 자체 질량으로 감속 계산
TEST(AccMassPrior,TheTruckAloneWithoutATrailer) {
    const AccCargo stacker{true,true,54000,54000};
    EXPECT_EQ(acc_mass_prior(0).kg,0);EXPECT_EQ(acc_mass_prior(1.9).kg,0);   // a trailer (or a late message), no job yet
    EXPECT_EQ(acc_mass_prior(2).kg,11967);EXPECT_EQ(acc_mass_prior(INFINITY).kg,11967);
    EXPECT_EQ(acc_mass_prior(2,stacker).kg,11967);                           // the job's trailer left behind
    EXPECT_EQ(acc_mass_prior(NAN).kg,0);EXPECT_EQ(acc_mass_prior(NAN,stacker).kg,0);
    EXPECT_EQ(acc_mass_prior(0,AccCargo{true,true,NAN,NAN}).kg,0);          // a job without its cargo mass
    // The generated ACC takes it: the estimate starts there.
    AccMpc acc;AccMpc::Input in;in.enable=true;in.set_speed_mps=20;in.ego_speed_mps=20;in.gear=12;in.engine_rpm=1200;
    in.mass_prior_kg=acc_mass_prior(INFINITY).kg;
    for(int k=0;k<20;++k) acc.update(in,k*.05);
    EXPECT_NEAR(acc.output().mass_kg,11967,600);
}

// The prior with a trailer against the rig's mass measured in the game: the engine torque over the
// acceleration, rolling resistance and grade in the throttle windows of a recording.
/// @brief 트레일러 체결 시 화물 질량을 초기 제어값에 반영
TEST(AccMassPrior,TheJobsCargoWithATrailer) {
    // 2026-12-07 16:14: a 54 t log stacker (one unit) on a 4-axle lowloader; 86.6 t over 450 s.
    const auto stacker=acc_mass_prior(0,AccCargo{true,true,54000,54000});
    EXPECT_LT(std::abs(stacker.kg-86600),stacker.sigma_kg);EXPECT_LT(stacker.sigma_kg,.12*stacker.kg);
    // 2026-12-07 21:35: 2,825 kg of harvest bins (33 units of 85.6 kg) on a curtain sider; 20.45 t over 112 s.
    const auto bins=acc_mass_prior(0,AccCargo{true,true,2824.8,85.6});
    EXPECT_LT(std::abs(bins.kg-20450),bins.sigma_kg);
    // No job, or the cargo not loaded yet: the empty reference box trailer, 19.9-20.6 t with the truck.
    for(const auto& empty:{AccCargo{},AccCargo{true,false,54000,54000}}) {
        const auto p=acc_mass_prior(0,empty);
        EXPECT_LT(std::abs(p.kg-20300),p.sigma_kg);EXPECT_LT(std::abs(p.kg-20300),400);
    }
    // The generated ACC holds the heavy prior, far above the 44 t it was capped at.
    AccMpc acc;AccMpc::Input in;in.enable=true;in.set_speed_mps=20;in.ego_speed_mps=20;in.gear=12;in.engine_rpm=1200;
    in.mass_prior_kg=stacker.kg;
    for(int k=0;k<20;++k) acc.update(in,k*.05);
    EXPECT_NEAR(acc.output().mass_kg,stacker.kg,.02*stacker.kg);
}

// The loaded rig of 2026-12-07 16:14 in the game, as a pedal plant: 86.6 t (above); per unit of input its
// service brake gave 0.257 of the deceleration of the brake map measured with the empty trailer (20.3 t,
// the controller's C.veh.brk_a), over 31 braking windows of that recording; retarder steps 1-4 as output
// shaft torque slopes (Nm per rad/s) and step 5 as 2.3 m/s^2 at 20.3 t, both forces fixed; the throttle
// as the part-load shape 1 - (1 - thr)^1.33 of the full-throttle acceleration measured at 20.3 t;
// rolling resistance 0.0072 g, air 3.0 v^2 N; the acceleration follows with 0.3 s. Flat road. A stop
// line line_m ahead of the front bumper from the start, as the node's virtual lead (stop_line_lead); the
// result is where the front bumper came to rest (or 10 m past the line) relative to the line. Another
// rig mass m keeps those brake and retarder forces (the brake gain 0.257 * 86.6 t / m).
namespace {
struct HeavyStop {double overshoot=0,peak_decel=0,mass_kg=0;bool emergency=false;};
HeavyStop heavy_stop(double prior_kg,double v0,double line_m,double m=86600) {
    const double k_brake=.257*86600/m,dt=.02,margin=2,g=9.81,ratio_fd_r=2.59/.506;
    const std::array<double,4> brk_v{0,5.6,12,30};
    const std::array<double,10> brk_b{0,.02,.05,.1,.2,.3,.4,.5,.75,1};
    const std::array<double,10> lo{0,.36,.85,1.70,3.25,3.95,4.25,5.45,7.20,8.50},hi{0,.48,1.17,2.29,3.30,4.15,4.90,6.00,8.50,9.60};
    const std::array<double,10> full_v{0,2.8,5.6,7,11,12.5,15.3,18,20.8,25},full_a{2.0,2.4,2.4,1.85,1.7,1.25,1.1,.95,.72,.45};
    const std::array<double,4> ret_slope{4.33,9.04,14.69,21.03};
    const std::array<double,14> ratio{20.81,16.16,12.57,9.76,7.56,5.87,4.55,3.53,2.77,2.15,1.66,1.29,1.0,.78};
    const auto lerp=[](const auto& x,const auto& y,double q) {
        q=std::clamp(q,x.front(),x.back());
        size_t i=1;while(i+1<x.size() && q>x[i]) ++i;
        return y[i-1]+(y[i]-y[i-1])*(q-x[i-1])/(x[i]-x[i-1]);
    };
    AccMpc acc;HeavyStop r;double x=0,v=v0,a=0;
    for(int k=0;k<=int(90/dt);++k) {
        const double t=k*dt;
        int gear=1;while(gear<14 && v*ratio[gear]*ratio_fd_r*60/(2*std::numbers::pi)>1000) ++gear;
        AccMpc::Input in;in.enable=true;in.set_speed_mps=v0;in.time_gap_s=1.3;in.ego_speed_mps=v;in.ego_accel_mps2=a;
        in.lead_valid=true;in.lead_gap_m=stop_line_lead(line_m-x,0,margin).gap;in.lead_speed_mps=0;in.gear=v<2?2:gear;
        in.engine_rpm=std::max(700.0,v*ratio[in.gear-1]*ratio_fd_r*60/(2*std::numbers::pi));in.mass_prior_kg=prior_kg;
        const auto& out=acc.update(in,t);
        r.emergency|=out.mode==AccMpc::Emergency;r.mass_kg=out.mass_kg;
        const std::array<double,10> row=[&] {std::array<double,10> w{};for(size_t j=0;j<w.size();++j) w[j]=lerp(brk_v,std::array<double,4>{lo[j],lo[j],hi[j],hi[j]},v);return w;}();
        const double brake=lerp(brk_b,row,out.brake)*k_brake;
        const int step=out.retarder_step;
        const double ret=step>=5?2.3*20300/m:step>=1?ret_slope[step-1]*v*ratio_fd_r*ratio_fd_r/m*(out.brake>0?.75:1):0;
        const double drive=(1-std::pow(1-std::clamp(out.throttle,0.0,1.0),1.33))*(lerp(full_v,full_a,v)+.0072*g)*20300/m;
        const double target=drive-brake-ret-(v>.05?.0072*g+3.0*v*v/m:0);
        a+=(target-a)*dt/.3;v=std::max(0.0,v+a*dt);if(v==0) a=std::max(0.0,a);
        x+=v*dt;r.peak_decel=std::max(r.peak_decel,-a);
        if((v==0 && out.mode==AccMpc::Hold) || x>line_m+10) break;
    }
    r.overshoot=x-line_m;
    return r;
}
}

// 72 km/h towards a stop line 200 m ahead, then one 35 m ahead at 36 km/h (1.5 m/s^2 to the stop point
// 2 m before it; the loaded rig brakes 2.3-3.3 m/s^2 at full input): with the job's prior the controller
// asks the brake the heavy rig needs and stops at the stop point, before the line.
/// @brief 적재 상태에서 질량 추정과 정지선 초과 거리 확인
TEST(AccMassPrior,TheLoadedRigStopsAtALine) {
    const double prior=acc_mass_prior(0,AccCargo{true,true,54000,54000}).kg;
    for(const auto& [v0,line]:{std::pair{20.0,200.0},std::pair{10.0,35.0}}) {
        const auto known=heavy_stop(prior,v0,line);
        const auto unknown=heavy_stop(0,v0,line);
        EXPECT_LT(known.overshoot,0);EXPECT_NEAR(known.overshoot,-2,1.5);EXPECT_GT(known.mass_kg,80000);
        std::printf("[ heavy    ] %.0f m/s, line %.0f m: prior %.1f t: %+.1f m, peak %.2f m/s^2%s; no prior (%.1f t at the end): %+.1f m, peak %.2f m/s^2%s\n",
                    v0,line,prior/1000,known.overshoot,known.peak_decel,known.emergency?", emergency":"",unknown.mass_kg/1000,unknown.overshoot,unknown.peak_decel,unknown.emergency?", emergency":"");
    }
}

// The heaviest rig the game builds (def files): an 80 t cargo unit (dlc_oversize czl_es1000) on the
// special transport lowbed (scs_lowbed/ch_7_3, trailer_mass 20 t) behind a truck of at most 15 t; the
// heaviest gross trailer weight of the trailer_defs is 99 t (scs.lowloader.single_4_1). The ACC holds
// its prior, and its brake scale is no stronger than the measured gain at that mass.
/// @brief 최대 적재 조합의 질량 범위와 제동 명령 확인
TEST(AccMassRange,CoversTheHeaviestRigOfTheGame) {
    EXPECT_GE(ets2::acc_mass_max_kg,15000+20000+80000.0);EXPECT_GE(ets2::acc_mass_max_kg,15000+99000.0);
    EXPECT_LE(ets2::acc_mass_min_kg,11000);   // the truck alone, as the estimator reads it (11.0-11.1 t)
    const double rig=acc_truck_alone_kg+20000+80000;
    const auto prior=acc_mass_prior(0,AccCargo{true,true,80000,80000});
    EXPECT_LT(std::abs(prior.kg-rig),prior.sigma_kg);EXPECT_LE(prior.kg,ets2::acc_mass_max_kg);
    AccMpc acc;AccMpc::Input in;in.enable=true;in.set_speed_mps=20;in.ego_speed_mps=20;in.gear=12;in.engine_rpm=1200;
    in.mass_prior_kg=prior.kg;
    for(int k=0;k<20;++k) acc.update(in,k*.05);
    EXPECT_NEAR(acc.output().mass_kg,prior.kg,.02*prior.kg);
    EXPECT_LE(acc.output().brake_scale,.257*86600/prior.kg);
}

// The learnt brake scale's floor: the smallest gain of the 86.6 t rig's braking windows (0.13, small
// inputs) at the heaviest mass the estimator takes.
/// @brief 제동 이득 하한이 측정된 제동 이득보다 낮은지 확인
TEST(AccMassRange,TheBrakeFloorIsBelowTheMeasuredGain) {
    EXPECT_LE(ets2::acc_brake_scale_min,.13*86600/ets2::acc_mass_max_kg);
}

// The red light's "can stop" at 72 km/h for the 80 t cargo rig (above), with the planner's brake factor
// for the ACC's mass (its prior) against the stack's fixed limit: the stop line at the nearest distance
// the planner stops for, then the generated ACC on the pedal plant of that rig.
/// @brief 최대 적재 상태에서 계획한 정지 위치와 실제 정지 위치 비교
TEST(RigBraking,TheHeaviestRigStopsWhereThePlannerStops) {
    const double v0=20,rig=acc_truck_alone_kg+20000+80000;
    const double prior=acc_mass_prior(0,AccCargo{true,true,80000,80000}).kg;
    const auto nearest_stop=[&](double factor) {
        planning::World w;
        std::vector<std::array<double,2>> xy;for(double x=-50;x<=600;x+=5) xy.push_back({x,0});
        w.lane=LanePath(xy,3.5);w.path_s=0;w.gap_front_m=0;w.speed=v0;w.brake_factor=factor;w.semaphores_age_s=.05;
        planning::TrafficLight l;l.prefab_uid=1;l.known=true;l.state=planning::signal_state::red;l.time_remaining_s=20;
        for(double d=20;d<=250;d+=.5) {
            l.s=d;w.lights={l};
            if(planning::signal_stop(w,planning::SignalStopSettings{},{}).stop) return d;
        }
        return double(NAN);
    };
    const double fixed=nearest_stop(1),heavy=nearest_stop(rig_brake_factor(prior));
    const auto at_fixed=heavy_stop(prior,v0,fixed,rig),at_heavy=heavy_stop(prior,v0,heavy,rig);
    std::printf("[ heaviest ] %.1f t (prior %.1f t), red at 72 km/h: fixed limit from %.1f m: %+.1f m; scaled from %.1f m: %+.1f m, peak %.2f m/s^2\n",
                rig/1000,prior/1000,fixed,at_fixed.overshoot,heavy,at_heavy.overshoot,at_heavy.peak_decel);
    EXPECT_GT(at_fixed.overshoot,0);   // the fixed limit stops it where it cannot stop
    EXPECT_LT(at_heavy.overshoot,0);
}

// drive_speed's longitudinal chain on the generated ACC and the longitudinal test plant (as
// ClosedLoopStopsBeforeTheLineAndDrivesOff; below 2 m/s and in HOLD the pedal plant of
// AccMpc.StopsAndHoldsWithoutLead), at 50 Hz: the lane end (lane_end, provider s), the planner's stop
// line (line(t), NaN none; a change of s is a new stop, NaN a cancel) and one vehicle (vehicle(t): its
// rear's s and speed, NaN none). The truck's reference point starts at s 0 with the front bumper 7.5 m
// ahead. rules: P1-12's (acc_leads.hpp); else the chain before it (the nearest lead at any distance, a
// resume only for a cancelled stop that held the truck).
namespace {
struct ChainRun {
    double x=0,v=0,peak_decel=0,min_vehicle_gap=INFINITY,overshoot=-INFINITY;
    bool emergency=false;uint8_t mode=0;std::optional<uint64_t> lead;   // the ACC's mode and lead at the end
    std::vector<std::pair<double,double>> stands;   // (t, front bumper's s) of each standstill
};
ChainRun run_chain(bool rules,double seconds,double v0,double set,double lane_end,const std::function<double(double)>& line,
                   const std::function<std::pair<double,double>(double)>& vehicle) {
    AccMpc acc;StopPointState stops;LeadTracker tracker;acc_leads::LeadChoice choice;acc_leads::HoldRelease release;
    ChainRun r;r.v=v0;
    const double dt=.02,front=7.5,margin=2,th=1.3;
    double a=0,last_line=NAN,travelled=0;bool standing=false;uint8_t mode=AccMpc::Off;
    for(int k=0;k<=int(seconds/dt);++k) {
        const double t=k*dt,x=r.x,v=r.v;
        if(k%5==0) {
            const double s=line(t);
            if(std::isfinite(s) || std::isfinite(last_line)) stops.receive({1,s,uint8_t(std::isfinite(s)?1:0),0,0},t);
            last_line=s;
        }
        const auto f=stops.update(t,1,x,travelled);
        // Virtual leads: the lane end, the stop line (the nearer).
        const auto end=lane_end_lead(lane_end-x);
        double vgap=end.gap;uint64_t vid=lane_end_lead_id;
        if(f.ahead) {const auto l=stop_line_lead(*f.ahead,front,margin);if(l.gap<vgap) {vgap=l.gap;vid=stop_point_lead_id;}}
        const auto [rear,vs]=vehicle(t);
        double cgap=std::isfinite(rear)?rear-x-front:INFINITY;
        if(std::isfinite(cgap)) r.min_vehicle_gap=std::min(r.min_vehicle_gap,cgap);
        std::optional<uint64_t> id;double gap=INFINITY,speed=0;
        if(rules) {
            if(!acc_leads::lead_given(vgap,0,v,mode,th)) vgap=INFINITY;
            if(std::isfinite(cgap) && !acc_leads::lead_given(cgap,vs,v,mode,th)) cgap=INFINITY;
            if(choice.update(cgap,vs,0,vgap,th)) {id=vid;gap=vgap;} else if(std::isfinite(cgap)) {id=7;gap=cgap;speed=vs;}
        } else {
            id=vid;gap=vgap;
            if(cgap<gap) {id=7;gap=cgap;speed=vs;}
        }
        const auto lead=tracker.update(id,gap,speed,t,{});
        AccMpc::Input in;
        in.enable=true;in.set_speed_mps=set;in.time_gap_s=th;in.ego_speed_mps=v;in.ego_accel_mps2=a;in.engine_rpm=1200;in.gear=v<2?2:12;
        in.lead_valid=lead.valid;in.lead_gap_m=lead.gap_m;in.lead_speed_mps=lead.speed_mps;in.lead_accel_mps2=lead.accel_mps2;
        const bool unplaced=stops.active() && !f.ahead;
        const bool released=rules && release.update({t,mode,lead.valid,lead.valid?lead.gap_m:INFINITY,lead.speed_mps,unplaced}).resume;
        in.resume=f.resume || released;
        const auto& out=acc.update(in,t);
        stops.holding(out.mode==AccMpc::Hold && id && *id==stop_point_lead_id);
        mode=out.mode;r.emergency|=out.mode==AccMpc::Emergency;r.mode=out.mode;r.lead=id;
        const bool low=v<2 || out.mode==AccMpc::Hold;
        const double target=low?out.throttle*1.2-out.brake*8.1+(v>.05 && out.throttle==0?14000/20300.0:0):out.a_des_mps2;
        a+=(target-a)*dt/.4;r.v=std::max(0.0,v+a*dt);if(r.v==0) a=std::max(0.0,a);
        r.x+=r.v*dt;travelled+=r.v*dt;r.peak_decel=std::max(r.peak_decel,-a);
        if(f.ahead && f.s) r.overshoot=std::max(r.overshoot,r.x+front-*f.s);   // front bumper past the line in force
        if(!standing && r.v<.01) {standing=true;r.stands.push_back({t,r.x+front});}
        if(r.v>.5) standing=false;
    }
    return r;
}
std::pair<double,double> no_vehicle(double) {return {NAN,0};}
double no_line(double) {return NAN;}
}

// A: de-start seed 3. Stopped at a red light's line, the light turns green and the nearest stop becomes a
// stop sign's line 17 m farther, later the destination 800 m ahead (the lane end 1.5 km). Before: the
// stop was not cancelled (no resume), and the GO state went back to STOP for the stop line at any gap:
// the truck stood at the light. Now: it creeps to the stop sign's line, stops there, then drives on.
TEST(AccLeads,ClosedLoopLaunchesWhenTheStopMovesFarther) {
    const auto line=[](double t) {return t<60?257.5:t<90?274.5:1000.0;};
    const auto now=run_chain(true,130,50/3.6,50/3.6,1500,line,no_vehicle);
    const auto before=run_chain(false,130,50/3.6,50/3.6,1500,line,no_vehicle);
    ASSERT_GE(now.stands.size(),2u);
    EXPECT_NEAR(now.stands[0].second,257.5-2,1.2);EXPECT_LT(now.stands[0].second,257.5-.5);EXPECT_LT(now.stands[0].first,60);
    EXPECT_NEAR(now.stands[1].second,274.5-2,1.2);EXPECT_LT(now.stands[1].second,274.5-.5);EXPECT_LT(now.stands[1].first,90);
    EXPECT_LT(now.overshoot,0);EXPECT_FALSE(now.emergency);EXPECT_LT(now.peak_decel,2.5);
    EXPECT_GT(now.x,400);EXPECT_GT(now.v,10);                          // on towards the destination
    ASSERT_GE(before.stands.size(),1u);
    EXPECT_NEAR(before.x+7.5,now.stands[0].second,.05);EXPECT_LT(before.v,.05);   // still at the light
    std::printf("[ chain    ] now: stands at %.1f m (%.1f s), %.1f m (%.1f s), at 130 s %.0f m and %.1f m/s; before: %.1f m, %.2f m/s\n",
                now.stands[0].second,now.stands[0].first,now.stands[1].second,now.stands[1].first,now.x,now.v,before.x+7.5,before.v);
}

// C: de-city seed 4. Following a vehicle at 15 m/s 25 m behind it towards the destination's line, which
// the vehicle drives past. Before: the nearest lead hid the line until the vehicle passed it; the line's
// lead appeared 25 m ahead and the truck went over the line. Now: the line goes to the ACC from where it
// asks for less than the vehicle, and the truck stops before it.
TEST(AccLeads,ClosedLoopStopsAtALineAMovingVehicleDrivesPast) {
    const auto line=[](double) {return 400.0;};
    const auto vehicle=[](double t) {return std::pair<double,double>{7.5+25+15*t,15};};
    const auto now=run_chain(true,60,15,60/3.6,1500,line,vehicle);
    const auto before=run_chain(false,60,15,60/3.6,1500,line,vehicle);
    EXPECT_LT(now.overshoot,0);EXPECT_LT(now.peak_decel,2);EXPECT_FALSE(now.emergency);
    ASSERT_FALSE(now.stands.empty());EXPECT_NEAR(now.stands[0].second,398,1.2);EXPECT_LT(now.stands[0].second,400-.5);
    EXPECT_GT(before.overshoot,0);
    std::printf("[ chain    ] now: stands at %.1f m, peak %.2f m/s^2; before: front bumper %.1f m past the line, peak %.2f m/s^2%s\n",
                now.stands[0].second,now.peak_decel,before.overshoot,before.peak_decel,before.emergency?", emergency":"");
}

// B and the queue: stopped behind a vehicle that stands for 20 s and then drives off (1 m/s^2 to 10
// m/s). The ACC's own GO is for a lead that leaves within 3 s; before, the truck stood until the
// driver's tap. Now drive_speed resumes once the vehicle moves away.
TEST(AccLeads,ClosedLoopFollowsAVehicleThatLeavesAfterALongStop) {
    const auto vehicle=[](double t) {
        const double go=t-20;
        return std::pair<double,double>{60+(go<=0?0:go<=10?.5*go*go:50+10*(go-10)),go>0?std::min(go,10.0):0};
    };
    const auto now=run_chain(true,60,10,50/3.6,1500,no_line,vehicle);
    const auto before=run_chain(false,60,10,50/3.6,1500,no_line,vehicle);
    ASSERT_FALSE(now.stands.empty());EXPECT_LT(now.stands[0].first,20);
    EXPECT_GT(now.x,250);EXPECT_GT(now.min_vehicle_gap,3.5);EXPECT_FALSE(now.emergency);
    EXPECT_LT(before.x,60);EXPECT_LT(before.v,.05);
    std::printf("[ chain    ] now: %.0f m at 60 s, closest %.1f m; before: %.1f m\n",now.x,now.min_vehicle_gap,before.x);
}

// A, a real vehicle: de-start seed 3's second stop. Stopped at a stop line with a vehicle standing 210 m
// ahead (a queue at the next light); the stop is cancelled. Before: the resume went to GO and GO back
// to STOP for the stopped vehicle 210 m away. Now: the truck drives up and stops behind it.
TEST(AccLeads,ClosedLoopLaunchesTowardsAVehicleStandingFarAhead) {
    const auto line=[](double t) {return t<30?100.0:NAN;};
    const auto vehicle=[](double) {return std::pair<double,double>{320,0};};
    const auto now=run_chain(true,120,30/3.6,50/3.6,1500,line,vehicle);
    const auto before=run_chain(false,120,30/3.6,50/3.6,1500,line,vehicle);
    ASSERT_GE(now.stands.size(),2u);
    EXPECT_NEAR(now.stands[0].second,98,1.2);EXPECT_LT(now.stands[0].second,100-.5);
    EXPECT_NEAR(now.x+7.5,320-5,1.5);EXPECT_FALSE(now.emergency);EXPECT_LT(now.peak_decel,2.5);
    EXPECT_NEAR(before.x+7.5,now.stands[0].second,.05);
    std::printf("[ chain    ] now: stands at %.1f m then %.1f m (vehicle's rear at 320); before: %.1f m\n",now.stands[0].second,now.x+7.5,before.x+7.5);
}

// The third drive's 11:11:54: following a vehicle, it leaves the lane; the nearest lead becomes the lane
// end 2.8 km ahead. Before: FOLLOW went to STOP for it (STOP has no exit for a far lead; the MPC's weak gap
// term still took the truck to its set speed). Now: beyond the follow range it is no lead, CRUISE.
TEST(AccLeads,ClosedLoopNoStopModeForAFarLaneEnd) {
    const auto vehicle=[](double t) {return t<10?std::pair<double,double>{7.5+30+15*t,15}:std::pair<double,double>{NAN,0};};
    const auto now=run_chain(true,40,15,80/3.6,3000,no_line,vehicle);
    const auto before=run_chain(false,40,15,80/3.6,3000,no_line,vehicle);
    EXPECT_EQ(now.mode,AccMpc::Cruise);EXPECT_FALSE(now.lead);EXPECT_GT(now.v,20);
    EXPECT_EQ(before.mode,AccMpc::Stop);ASSERT_TRUE(before.lead);EXPECT_EQ(*before.lead,lane_end_lead_id);
    std::printf("[ chain    ] at 40 s: now %.1f m/s, before %.1f m/s (set 22.2)\n",now.v,before.v);
}
