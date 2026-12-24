/// 검증 수준: 구성요소 시험
// The ACC's external acceleration request (acc_mpc.hpp accel_request_mps2, drive_speed's neural_drive): the
// allocator spends it in place of the MPC's own, and at standstill a request of at most 0 holds with the
// HOLD brake 0.2.
#include "control/acc_mpc.hpp"
#include <gtest/gtest.h>
#include <cmath>

namespace {
// n controller steps from step `from` on (the controller holds its output for a time it has already stepped).
AccMpc::Output steps(AccMpc& acc,AccMpc::Input in,int n,int from=0) {
    AccMpc::Output out;
    for(int k=from;k<from+n;++k) out=acc.update(in,k*AccMpc::period_s);
    return out;
}
AccMpc::Input cruising(double request) {
    AccMpc::Input in;in.enable=true;in.set_speed_mps=20;in.ego_speed_mps=20;in.gear=12;in.engine_rpm=1200;in.accel_request_mps2=request;
    return in;
}
} // namespace

/// @defgroup AccRequest 외부 가속도 요청과 정차 유지
/// 외부 요청을 제어기에 전달한 뒤 가감속 출력과 정지 상태에서의 제동 유지를 검사합니다.
/// [종방향 제어](../src/control/acc_mpc.hpp)
TEST(AccRequest,ReplacesTheMpcsAcceleration) {
    AccMpc braking,pulling,own;
    // At its set speed the MPC asks for about 0; the request -2 brakes, +0.5 pulls.
    const auto b=steps(braking,cruising(-2),20);
    EXPECT_DOUBLE_EQ(b.a_des_mps2,-2);EXPECT_EQ(b.throttle,0);EXPECT_GT(b.brake+b.retarder_step,0);
    const auto p=steps(pulling,cruising(.5),20);
    EXPECT_DOUBLE_EQ(p.a_des_mps2,.5);EXPECT_GT(p.throttle,0);EXPECT_EQ(p.brake,0);
    const auto o=steps(own,cruising(NAN),20);
    EXPECT_LT(std::abs(o.a_des_mps2),.3);
}

TEST(AccRequest,HoldsAtStandstill) {
    AccMpc acc;
    auto in=cruising(-.1);in.ego_speed_mps=0;in.set_speed_mps=0;in.gear=1;in.engine_rpm=700;
    const auto held=steps(acc,in,20);
    EXPECT_DOUBLE_EQ(held.brake,.2);EXPECT_EQ(held.throttle,0);EXPECT_DOUBLE_EQ(held.a_des_mps2,0);
    // A request to move off is spent from standstill even with the set speed 0 (the MPC's HOLD).
    in.accel_request_mps2=.5;
    const auto moving=steps(acc,in,5,20);
    EXPECT_DOUBLE_EQ(moving.a_des_mps2,.5);EXPECT_GT(moving.throttle,0);EXPECT_EQ(moving.brake,0);
}

/// 비상 진입 주기부터 외부 가속 요청보다 선행차에 대한 긴급 제동이 우선한다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-follow)
TEST(AccRequest,EmergencyOverridesPolicyOnEntry) {
    AccMpc acc,reference;
    auto in=cruising(NAN);
    steps(acc,in,20);steps(reference,in,20);
    in.lead_valid=true;in.lead_gap_m=14;in.lead_speed_mps=1;
    const auto expected=steps(reference,in,1,20);
    in.accel_request_mps2=1;
    const auto entry=steps(acc,in,1,20);
    ASSERT_EQ(entry.mode,AccMpc::Emergency);
    EXPECT_LT(entry.a_des_mps2,0);
    EXPECT_DOUBLE_EQ(entry.a_des_mps2,expected.a_des_mps2);
    EXPECT_DOUBLE_EQ(entry.brake,expected.brake);
    EXPECT_EQ(entry.retarder_step,expected.retarder_step);
    EXPECT_EQ(entry.engine_brake,expected.engine_brake);
    EXPECT_EQ(entry.throttle,0);
    const auto held=steps(acc,in,5,21);
    EXPECT_EQ(held.mode,AccMpc::Emergency);
    EXPECT_GT(held.brake,0);
    in.lead_valid=false;in.accel_request_mps2=NAN;
    EXPECT_EQ(steps(acc,in,24,26).mode,AccMpc::Cruise);
}
