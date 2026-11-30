// drive_speed's stop without a vehicle to stop behind (control/stop_point.hpp): the virtual lead's
// placement at the lane end and before the planner's stop point, the stop point's life, and the
// generated ACC stopping at a stop line and driving off again on the longitudinal test plant.
#include "control/acc_mpc.hpp"
#include "control/stop_point.hpp"
#include <gtest/gtest.h>
#include <cmath>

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
