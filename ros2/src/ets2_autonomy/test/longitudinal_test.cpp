/// 검증 수준: 구성요소 시험
#include "control/lead_tracker.hpp"
#include <gtest/gtest.h>

/// @defgroup LeadTracker 선행차 교체 시 가속도 추정 초기화
/// 차량 ID가 바뀐 순간의 속도 차이를 한 차량의 급감속으로 해석하지 않는지 확인합니다. 선행차가 사라지는 경우도 포함합니다.
/// [종방향 제어](../src/control/lead_tracker.hpp)
TEST(LeadTracker,EstimatesAccelerationOfOneLead) {
    LeadTracker tracker;const LeadTracker::Settings s;
    LeadTracker::Lead lead;
    for(int i=0;i<=150;++i) {const double t=i*.02;lead=tracker.update(7,40-t,25-2*t,t,s);}
    EXPECT_TRUE(lead.valid);EXPECT_EQ(lead.id,7u);
    EXPECT_NEAR(lead.accel_mps2,-2,.05);EXPECT_NEAR(lead.speed_mps,19,1e-9);
}

TEST(LeadTracker,NewLeadRestartsAtZero) {
    LeadTracker tracker;const LeadTracker::Settings s;
    for(int i=0;i<=100;++i) tracker.update(1,50,20-i*.02,i*.02,s);
    // A slower car cuts in: its speed jump is not an acceleration.
    auto lead=tracker.update(2,20,15,2.02,s);
    EXPECT_EQ(lead.id,2u);EXPECT_EQ(lead.accel_mps2,0);EXPECT_EQ(lead.gap_m,20);
    lead=tracker.update(2,20,15,2.04,s);EXPECT_NEAR(lead.accel_mps2,0,1e-9);
}

TEST(LeadTracker,NoLeadClears) {
    LeadTracker tracker;const LeadTracker::Settings s;
    tracker.update(3,30,10,0,s);tracker.update(3,30,11,.1,s);
    EXPECT_FALSE(tracker.update(std::nullopt,0,0,.2,s).valid);
    EXPECT_EQ(tracker.update(3,30,11,.3,s).accel_mps2,0);
}

#include "control/acc_mpc.hpp"

// The generated MPC behind a lead braking from 80 to 40 km/h at -2 m/s^2, on a point mass
// whose acceleration follows a_des with a 0.4 s lag (the acc_smoke_main plant), called
// at the node's 50 Hz: it never closes inside 20 m and settles near the 2 s time gap.
/// @defgroup AccMpc 감속 차량 추종과 정차 유지
/// 선행차가 80에서 40 km/h로 감속하는 점질량 시험에서 간격과 최종 속도를 확인합니다.
/// [종방향 제어](../src/control/acc_mpc.hpp)

/// 앞차가 시속 80 km에서 40 km로 감속
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-follow)
TEST(AccMpc,FollowsABrakingLeadAtTheNodeRate) {
    AccMpc acc;
    double v=80/3.6,a=0,xe=0,vl=v,xl=5+2*v,min_gap=1e9;uint8_t last_mode=0;bool followed=false;
    const double dt=.02;
    for(int k=0;k<=60*50;++k) {
        const double t=k*dt,al=(t>=10 && vl>40/3.6)?-2:0;
        AccMpc::Input in;
        in.enable=true;in.set_speed_mps=90/3.6;in.time_gap_s=2;in.ego_speed_mps=v;in.ego_accel_mps2=a;
        in.lead_valid=true;in.lead_gap_m=xl-xe;in.lead_speed_mps=vl;in.lead_accel_mps2=al;
        in.engine_rpm=1200;in.gear=12;
        const auto& out=acc.update(in,t);
        a+=(out.a_des_mps2-a)*dt/.4;v=std::max(0.0,v+a*dt);xe+=v*dt;vl+=al*dt;xl+=vl*dt;
        min_gap=std::min(min_gap,xl-xe);last_mode=out.mode;followed|=out.mode==AccMpc::Follow;
        EXPECT_GE(out.throttle,0);EXPECT_LE(out.brake,1);EXPECT_GE(out.retarder_step,0);EXPECT_LE(out.retarder_step,5);
    }
    EXPECT_TRUE(followed);EXPECT_EQ(last_mode,AccMpc::Follow);
    EXPECT_GT(min_gap,20);
    EXPECT_NEAR(v,40/3.6,.5);
    EXPECT_NEAR(xl-xe,5+2*vl,6);
}

// The controller reports OFF on its first step after enable and decides on the next; a
// frame inside the 50 ms period holds the previous output.
TEST(AccMpc,StepsOnItsOwn50msSchedule) {
    AccMpc acc;AccMpc::Input in;in.enable=true;in.set_speed_mps=20;in.ego_speed_mps=20;in.gear=12;in.engine_rpm=1200;
    EXPECT_EQ(acc.update(in,0).mode,AccMpc::Off);
    EXPECT_EQ(acc.update(in,.02).mode,AccMpc::Off);
    EXPECT_EQ(acc.update(in,.04).mode,AccMpc::Off);
    EXPECT_EQ(acc.update(in,.06).mode,AccMpc::Cruise);
}

TEST(AccMpc,FoldsRetarderIntoBrake) {
    AccMpc::Output out;out.brake=.05;out.retarder_step=0;
    EXPECT_DOUBLE_EQ(AccMpc::folded_brake(out),.05);
    out.retarder_step=5;EXPECT_NEAR(AccMpc::folded_brake(out),.149,1e-12);
    out.brake=.95;EXPECT_EQ(AccMpc::folded_brake(out),1);
}

// A non-finite step output: no throttle, the last brakes held, status NonFinite (std::clamp
// would pass NaN through); a finite one is clamped as before.
TEST(AccMpc,NonFiniteOutputIsSafe) {
    AccMpc::Output last;last.throttle=.6;last.brake=.3;last.retarder_step=2;last.engine_brake=true;last.a_des_mps2=-1;last.mode=AccMpc::Follow;
    for(const auto& bad:{AccMpc::Output{NAN,0,0,false,0},AccMpc::Output{.2,NAN,0,false,0},AccMpc::Output{.2,0,0,false,INFINITY}}) {
        const auto out=AccMpc::checked(bad,last);
        EXPECT_EQ(out.status,AccMpc::NonFinite);EXPECT_EQ(out.throttle,0);
        EXPECT_EQ(out.brake,.3);EXPECT_EQ(out.retarder_step,2);EXPECT_TRUE(out.engine_brake);EXPECT_EQ(out.mode,AccMpc::Follow);
        EXPECT_TRUE(std::isfinite(out.a_des_mps2));
    }
    const auto out=AccMpc::checked({1.5,-.2,7,false,.5,AccMpc::Cruise},last);
    EXPECT_EQ(out.status,AccMpc::Ok);EXPECT_EQ(out.throttle,1);EXPECT_EQ(out.brake,0);EXPECT_EQ(out.retarder_step,5);EXPECT_EQ(out.a_des_mps2,.5);
}

/// @brief 61258에서 앞차가 5.3 m 앞에 서 있을 때 양보 상한 +0.14 m/s²는 출발 요청이 아니다.
/// [앞차 추종](../../../../docs/requirements.md#req-ets-follow)
TEST(AccMpc,PositiveYieldCapKeepsTheStoppedLeadHold) {
    AccMpc acc;
    AccMpc::Input in;
    in.enable=true;in.set_speed_mps=25;in.gear=1;in.engine_rpm=600;
    in.lead_valid=true;in.lead_gap_m=5.3;in.lead_speed_mps=0;
    for(int k=0;k<28;++k) acc.update(in,k*.05);
    const auto held=acc.output();
    ASSERT_EQ(held.mode,AccMpc::Hold);
    ASSERT_GT(held.brake,0);
    // 61258에서 관측한 첫 가속 요청과 다음 요청을 연속으로 재현한다.
    in.accel_cap_mps2=.07;
    acc.update(in,1.4);
    in.accel_cap_mps2=.14;
    const auto& out=acc.update(in,1.45);
    EXPECT_EQ(out.mode,AccMpc::Hold);
    EXPECT_EQ(out.throttle,0);
    EXPECT_EQ(out.brake,held.brake);
    EXPECT_LE(out.a_des_mps2,0);
}

// Set speed 0 without a lead (the game test that crept at 1.08 m/s): the controller stops and
// holds. Plant from the controller's own outputs at low speed: the automatic gearbox's idle
// creep (14 kN on 20.3 t while rolling without throttle, the MATLAB plant's IdleCreep) is
// balanced by brake 0.085 as in the game, so the brake decelerates 8.1 m/s^2 per unit; a
// 0.4 s lag; the retarder is left out (little effect below 2 m/s).
TEST(AccMpc,StopsAndHoldsWithoutLead) {
    AccMpc acc;double v=5,a=0;uint8_t mode=0;
    for(int k=0;k<=30*50;++k) {
        AccMpc::Input in;in.enable=true;in.set_speed_mps=0;in.ego_speed_mps=v;in.ego_accel_mps2=a;in.engine_rpm=700;in.gear=1;
        const auto& out=acc.update(in,k*.02);
        const auto creep=v>.05 && out.throttle==0?14000/20300.0:0;
        const auto target=out.throttle*1.2-out.brake*8.1+creep;
        a+=(target-a)*.02/.4;
        v=std::max(0.0,v+a*.02);if(v==0) a=std::max(0.0,a);
        mode=out.mode;
    }
    EXPECT_EQ(mode,AccMpc::Hold);EXPECT_LT(v,.05);
}

#include "control/road_grade.hpp"

/// @brief 경사 추정값이 정지 중 위치 잡음에 따라 변하지 않는지 확인
TEST(RoadGrade,RiseOverTheLast20m) {
    RoadGrade grade;
    EXPECT_TRUE(std::isnan(grade.update(0,0,0)));
    for(double s=1;s<=60;s+=1) grade.update(s*std::cos(.3),s*std::sin(.3),.02*s);
    EXPECT_NEAR(grade.grade,std::atan(.02),1e-9);
    const auto held=grade.grade;grade.update(60*std::cos(.3),60*std::sin(.3)+.1,5);   // < 0.5 m: standstill
    EXPECT_EQ(grade.grade,held);
}

// Point-mass truck behind a lead (the acc_smoke_main plant: acceleration follows a_des with a
// 0.4 s lag) at the node's 50 Hz, the node's default 1.3 s time gap and set speed 90 km/h. The
// lead's speed is a function of time; returns the trace the tests below check.
namespace {
struct ApproachTrace {
    double start_gap=-1,peak_decel=0,min_gap=1e9,settled_t=-1,final_gap=0,final_v=0,final_vl=0;
    bool emergency=false;
};
template<class LeadSpeed>
ApproachTrace drive_behind(double v,double gap,double seconds,LeadSpeed lead_speed) {
    AccMpc acc;ApproachTrace r;
    double a=0,xe=0,xl=gap,vl=lead_speed(0.0);
    const double dt=.02,th=1.3;
    for(int k=0;k<=static_cast<int>(seconds/dt);++k) {
        const double t=k*dt,vl_next=lead_speed(t+dt),al=(vl_next-vl)/dt;
        AccMpc::Input in;
        in.enable=true;in.set_speed_mps=90/3.6;in.time_gap_s=th;in.ego_speed_mps=v;in.ego_accel_mps2=a;
        in.lead_valid=true;in.lead_gap_m=xl-xe;in.lead_speed_mps=vl;in.lead_accel_mps2=al;
        in.engine_rpm=1200;in.gear=12;
        const auto& out=acc.update(in,t);
        if(r.start_gap<0 && out.a_des_mps2<=-.2 && v-vl>.3) r.start_gap=xl-xe;
        r.emergency|=out.mode==AccMpc::Emergency;
        a+=(out.a_des_mps2-a)*dt/.4;v=std::max(0.0,v+a*dt);xe+=v*dt;vl=vl_next;xl+=vl*dt;
        const double g=xl-xe,target=5+th*vl;
        r.peak_decel=std::max(r.peak_decel,-a);r.min_gap=std::min(r.min_gap,g);
        const bool settled=std::abs(g-target)<=std::max(2.0,.05*target) && std::abs(v-vl)<=.5;
        if(!settled) r.settled_t=-1; else if(r.settled_t<0) r.settled_t=t;
    }
    r.final_gap=xl-xe;r.final_v=v;r.final_vl=vl;
    return r;
}
}

// A 70 km/h lead first seen 150 m ahead at 90 km/h: the truck keeps its speed until the
// deceleration needed to reach the 1.3 s gap at the lead's speed has grown, then brakes
// gently (no service-brake-sized deceleration), never closer than the target, and settles
// at 5 + 1.3 v_lead.
TEST(AccMpc,ApproachesASlowerLeadLateAndGently) {
    const auto r=drive_behind(90/3.6,150,60,[](double){return 70/3.6;});
    EXPECT_FALSE(r.emergency);
    EXPECT_LT(r.start_gap,70);EXPECT_GT(r.start_gap,40);
    EXPECT_LT(r.peak_decel,1.2);
    EXPECT_GT(r.min_gap,5+1.3*70/3.6-2);
    EXPECT_GE(r.settled_t,0);EXPECT_LT(r.settled_t,35);
    EXPECT_NEAR(r.final_gap,5+1.3*70/3.6,1);EXPECT_NEAR(r.final_v,70/3.6,.2);
}

// The lead pulls away from 60 to 80 km/h at 1.5 m/s^2 (5.0-8.7 s): the truck catches up at up
// to 3 m/s closing and 0.6 m/s^2 and is back at the 1.3 s gap well within 15 s.
TEST(AccMpc,CatchesUpALeadThatPulledAway) {
    const auto speed=[](double t){return std::min(60/3.6+1.5*std::max(0.0,t-5),80/3.6);};
    const auto r=drive_behind(60/3.6,5+1.3*60/3.6,60,speed);
    EXPECT_FALSE(r.emergency);
    EXPECT_GE(r.settled_t,0);EXPECT_LT(r.settled_t-8.7,15);
    EXPECT_NEAR(r.final_gap,5+1.3*80/3.6,1);
}
