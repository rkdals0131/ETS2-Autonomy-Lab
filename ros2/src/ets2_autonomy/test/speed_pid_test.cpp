/// 검증 수준: 단위 시험
// drive_speed's PID speed controller (control/speed_pid.hpp): its rules.
#include "control/speed_pid.hpp"
#include <gtest/gtest.h>

/// @brief PID 출력 포화 중 적분 누적 방지와 목표 속도 0 처리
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
