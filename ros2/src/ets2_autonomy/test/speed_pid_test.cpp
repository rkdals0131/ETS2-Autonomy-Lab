// drive_speed's PID speed controller (control/speed_pid.hpp). The reference is the node's code
// before the move (gt_drive_node.cpp, 2026-11-22); random frames must give bitwise the same effort
// and integral. Then the rules.
#include "control/speed_pid.hpp"
#include <gtest/gtest.h>
#include <random>

namespace {
struct Before {
    double speed_integral=0,previous_speed=0;
    double frame(bool acc,double speed_target,double speed,double dt,double throttle_gain,double brake_gain,double speed_integral_gain,double speed_derivative_gain) {
        if(!acc) speed_integral=0;
        const auto error=speed_target-speed;
        const auto speed_kp=(error>=0?throttle_gain:brake_gain);
        if(speed_target==0) speed_integral=0;
        const auto candidate=speed_integral+error*speed_integral_gain*dt;
        const auto derivative=dt>0?-(speed-previous_speed)/dt*speed_derivative_gain:0;
        if(speed_target>0 && (std::abs(speed_kp*error+candidate+derivative)<=1 || error*(speed_kp*error+candidate+derivative)<0)) speed_integral=candidate;
        const auto effort=std::clamp(speed_kp*error+speed_integral+derivative,-1.0,1.0);
        previous_speed=speed;
        return effort;
    }
};
} // namespace

TEST(SpeedPid,SameAsDriveSpeedsCodeOnRandomFrames) {
    std::mt19937 random(21);
    std::uniform_real_distribution<double> u(0,1);
    for(int run=0;run<200;++run) {
        const double speed0=u(random)*25;
        Before before;before.previous_speed=speed0;
        SpeedPid after;after.previous_speed=speed0;
        const SpeedPid::Gains gains{.05+u(random)*.3,.05+u(random)*.3,u(random)*.05,u(random)*.1};
        double speed=speed0,target=20;
        for(int i=0;i<500;++i) {
            if(u(random)<.05) target=u(random)<.1?0:u(random)*30;
            speed=std::max(0.0,speed+(u(random)-.5)*.4);
            const bool acc=u(random)<.97;const double dt=u(random)<.02?0:.02+u(random)*.01;
            const double want=before.frame(acc,target,speed,dt,gains.throttle,gains.brake,gains.integral,gains.derivative);
            if(!acc) after.integral=0;
            ASSERT_EQ(after.update(target,speed,dt,gains),want)<<run<<" "<<i;
            ASSERT_EQ(after.integral,before.speed_integral);
        }
    }
}

TEST(SpeedPid,AntiWindupAndZeroTarget) {
    SpeedPid pid;pid.previous_speed=10;
    const SpeedPid::Gains gains{.2,.1,.1,0};
    // 10 m/s short: saturated (2 > 1), the integral does not grow.
    EXPECT_EQ(pid.update(20,10,.02,gains),1);EXPECT_EQ(pid.integral,0);
    // 2 m/s short: 0.4 + integral within 1: it grows by 2 * 0.1 * 0.02.
    pid.update(20,18,.02,gains);EXPECT_NEAR(pid.integral,.004,1e-12);
    // Above the target the brake gain.
    pid.integral=.9;
    EXPECT_NEAR(pid.update(20,25,.02,gains),.39,1e-12);EXPECT_NEAR(pid.integral,.89,1e-12);
    // Wound up: a step that works against the saturated effort is still taken.
    pid.integral=2;
    EXPECT_EQ(pid.update(20,21,.02,gains),1);EXPECT_NEAR(pid.integral,1.998,1e-12);
    // A zero target resets it and holds it at 0.
    pid.update(0,5,.02,gains);EXPECT_EQ(pid.integral,0);
    // The derivative acts on the speed: -(d speed / dt) * gain.
    SpeedPid d;d.previous_speed=10;
    EXPECT_NEAR(d.update(10,10.1,.02,{0,0,0,.1}),-.5,1e-9);
    EXPECT_EQ(d.update(10,10.1,0,{0,0,0,.1}),0);                   // dt 0: no derivative
}
