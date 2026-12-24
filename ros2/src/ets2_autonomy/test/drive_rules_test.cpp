/// 검증 수준: 구성요소 시험
// drive_speed's rules outside the controllers: the command held while the game state is late
// (stale_hold.hpp) and the parameter checks (parameters.hpp).
#include "control/stale_hold.hpp"
#include "control/parameters.hpp"
#include <ets2_msgs/msg/drive_command.hpp>
#include <gtest/gtest.h>
#include <cmath>

namespace {
ets2_msgs::msg::DriveCommand last_command() {
    ets2_msgs::msg::DriveCommand c;
    c.owner="speed-1";c.epoch=3;c.sequence=41;c.sent_steady_ns=1000;c.axes=7;
    c.steering=.8f;c.throttle=.4f;c.brake=.1f;c.retarder_step=2;c.engine_brake=true;
    c.left_signal_presses=2;c.right_signal_presses=1;
    return c;
}
}

/// @brief 조향 입력 갱신이 끊긴 동안 상대 제어로 바퀴 각도 유지
TEST(StaleHold,RelativeSteeringHoldsTheWheelAngle) {
    // The relative plant d(applied)/dt = rate*u - centering*applied stands still at the hold input.
    for(const double speed:{5.0,15.0,22.0,30.0}) {
        const double applied=.02; // 0.014 rad: a curve of about 260 m radius
        const auto held=stale_hold(last_command(),.05,true,true,applied,speed);
        const auto [rate,centering]=VirtualEps::plant(speed);
        EXPECT_NEAR(rate*held.steering-centering*applied,0,1e-6)<<speed;
        EXPECT_GT(held.steering,0)<<"u = 0 would let the wheel self-centre at "<<speed;
    }
    // Beyond the input's reach (a tight angle at speed) it is the full input.
    EXPECT_FLOAT_EQ(stale_hold(last_command(),.05,true,true,.2,22).steering,1);
    EXPECT_FLOAT_EQ(stale_hold(last_command(),.05,true,true,-.2,22).steering,-1);
    // At standstill nothing centres: 0 holds. Without feedback: 0 (released).
    EXPECT_FLOAT_EQ(stale_hold(last_command(),.05,true,true,.2,0).steering,0);
    EXPECT_FLOAT_EQ(stale_hold(last_command(),.05,true,true,NAN,20).steering,0);
}

/// @brief 절대 제어에서 이전 조향각 보존과 비활성 출력 구분
TEST(StaleHold,AbsoluteSteeringKeepsTheLastAngleAndNotSteeringStaysZero) {
    EXPECT_FLOAT_EQ(stale_hold(last_command(),.05,true,false,.2,20).steering,.8f); // a position command: the last one
    auto released=last_command();released.steering=0;
    EXPECT_FLOAT_EQ(stale_hold(released,.05,false,true,.2,20).steering,0);      // LCC did not steer: still 0
    EXPECT_FLOAT_EQ(stale_hold(released,.05,false,false,.2,20).steering,0);
}

/// @brief 입력 누락 후 최초 200 ms까지만 가속 유지
TEST(StaleHold,ThrottleOnlyForTheFirst200ms) {
    const auto early=stale_hold(last_command(),.1,true,true,.2,20),edge=stale_hold(last_command(),.2,true,true,.2,20);
    const auto late=stale_hold(last_command(),.25,true,true,.2,20),end=stale_hold(last_command(),.98,true,true,.2,20);
    EXPECT_FLOAT_EQ(early.throttle,.4f);EXPECT_FLOAT_EQ(edge.throttle,.4f);
    EXPECT_FLOAT_EQ(late.throttle,0);EXPECT_FLOAT_EQ(end.throttle,0);
    for(const auto& c:{early,late,end}) {
        // Brakes, axes, identity and signal counts are the last command's; the caller stamps
        // sequence and sent_steady_ns.
        EXPECT_FLOAT_EQ(c.brake,.1f);EXPECT_EQ(c.retarder_step,2);EXPECT_TRUE(c.engine_brake);EXPECT_EQ(c.axes,7);
        EXPECT_EQ(c.owner,"speed-1");EXPECT_EQ(c.epoch,3u);EXPECT_EQ(c.sequence,41u);EXPECT_EQ(c.sent_steady_ns,1000u);
        EXPECT_EQ(c.left_signal_presses,2u);EXPECT_EQ(c.right_signal_presses,1u);
    }
}

/// @brief 게임이 한 프레임 멈춘 0.2초대 지연은 조향과 제동을 유지하고, 주변차를 0.5초 넘게 모르면 해제
TEST(StaleHold,AGameHitchHoldsAndLostTrafficEnds) {
    // 2026-12-22 18:34:16: the state just back, the traffic 233 ms old.
    EXPECT_EQ(input_state({.003,.003,.003,.233},true),InputState::Late);
    EXPECT_EQ(input_state({.202,.202,.202,.202},true),InputState::Late);
    EXPECT_EQ(input_state({.03,.03,.03,.1},true),InputState::Current);
    EXPECT_EQ(input_state({.03,.03,.03,.55},true),InputState::Lost);
    EXPECT_EQ(input_state({.03,.03,.55,.03},true),InputState::Lost);
    EXPECT_EQ(input_state({.8,.8,9,9},false),InputState::Late);
    EXPECT_EQ(input_state({1.1,.03,.03,.03},false),InputState::Lost);
}

/// @brief 게임이 멈춘 동안은 주변차를 놓친 시간으로 세지 않음
TEST(StaleHold,AFrozenGameLosesNoTraffic) {
    // 2026-12-24 23:27:54.73: no message for .62 s, the game's own clock one frame (.017 s) further.
    const double unseen=unseen_s(.62,.017);
    EXPECT_NEAR(unseen,.017,1e-9);
    EXPECT_EQ(input_state({.62,.62,unseen_s(.62,0),unseen_s(.62,0)},true),InputState::Late);
    EXPECT_EQ(input_state({.003,.003,unseen,unseen},true),InputState::Current);
    EXPECT_EQ(input_state({.01,.01,.01,unseen_s(.62,.61)},true),InputState::Lost);   // the game went on without it
    EXPECT_EQ(input_state({.01,.01,.01,unseen_s(.62,NAN)},true),InputState::Lost);
}

/// @brief 생성된 횡제어기의 내장 조향 설정과 충돌하는 옵션 거부
TEST(DrivingParameters,GeneratedLateralMpcNeedsItsBuiltInSteering) {
    DrivingParameters p;
    EXPECT_TRUE(valid_driving_parameters(p)); // defaults: lateral mpc, relative, 0.70, no rate limit
    p.relative_steering=false;EXPECT_FALSE(valid_driving_parameters(p));
    p.lateral="pp";EXPECT_TRUE(valid_driving_parameters(p)); // the pure pursuit steers absolute too
    DrivingParameters k;k.steering_angle_per_unit_rad=.72;
    EXPECT_FALSE(valid_driving_parameters(k));
    k.lateral="pp";EXPECT_TRUE(valid_driving_parameters(k));
    DrivingParameters r;r.steering_rate_limit=.5;
    EXPECT_FALSE(valid_driving_parameters(r));
    r.lateral="pp";EXPECT_TRUE(valid_driving_parameters(r));
    EXPECT_FALSE(generated_lateral_conflict(DrivingParameters{.relative_steering=false}).empty());
}

/// @brief 실행 중 매개변수 변경으로 생성 제어기 상수 변경 방지
TEST(DrivingParameters,RuntimeChangesKeepTheGeneratedControllersConstants) {
    const DrivingParameters mpc;
    DrivingParameters pp;pp.lateral="pp";
    const auto ok=[](const std::vector<rclcpp::Parameter>& changes,const DrivingParameters& current) {
        return check_driving_parameter_changes(changes,current).successful;
    };
    EXPECT_FALSE(ok({rclcpp::Parameter("steering_angle_per_unit_rad",.72)},mpc));
    EXPECT_TRUE(ok({rclcpp::Parameter("steering_angle_per_unit_rad",.70)},mpc));
    EXPECT_FALSE(ok({rclcpp::Parameter("steering_rate_limit",.5)},mpc));
    EXPECT_TRUE(ok({rclcpp::Parameter("steering_rate_limit",0.0)},mpc));
    EXPECT_TRUE(ok({rclcpp::Parameter("steering_angle_per_unit_rad",.72),rclcpp::Parameter("steering_rate_limit",.5)},pp));
    EXPECT_TRUE(ok({rclcpp::Parameter("steering_bandwidth",5.0),rclcpp::Parameter("target_speed_mps",20.0),rclcpp::Parameter("lcc_enabled",false)},mpc));
    // The existing checks stay.
    EXPECT_FALSE(ok({rclcpp::Parameter("relative_steering",false)},pp));
    EXPECT_FALSE(ok({rclcpp::Parameter("steering_target",2.0)},pp));
    EXPECT_FALSE(ok({rclcpp::Parameter("steering_rate_limit",1)},pp)); // an integer
    const auto result=check_driving_parameter_changes({rclcpp::Parameter("steering_rate_limit",.5)},mpc);
    EXPECT_NE(result.reason.find("steering_rate_limit"),std::string::npos);
}

// Autopilot mode (P1-15): engage:=autopilot is valid; the player's offset (+10 % by default) and the top
// speed are run-time doubles within their ranges; engage_buttons is a startup option.
/// @brief 자동 운전 모드별 제한속도 보정 설정 적용
TEST(DrivingParameters,AutopilotModeAndItsSpeedOffset) {
    DrivingParameters p;
    EXPECT_DOUBLE_EQ(p.speed_offset_percent,10);EXPECT_DOUBLE_EQ(p.speed_offset_kmh,0);EXPECT_DOUBLE_EQ(p.max_speed_kmh,90);
    EXPECT_EQ(p.engage_buttons,"LB+RT");
    for(const char* engage:{"start","cruise","autopilot"}) {p.engage=engage;EXPECT_TRUE(valid_driving_parameters(p))<<engage;}
    p.engage="pilot";EXPECT_FALSE(valid_driving_parameters(p));
    const DrivingParameters current;
    const auto ok=[&](const std::vector<rclcpp::Parameter>& changes) {return check_driving_parameter_changes(changes,current).successful;};
    EXPECT_TRUE(ok({rclcpp::Parameter("speed_offset_percent",15.0),rclcpp::Parameter("speed_offset_kmh",0.0)}));
    EXPECT_TRUE(ok({rclcpp::Parameter("speed_offset_percent",0.0),rclcpp::Parameter("speed_offset_kmh",10.0)}));
    EXPECT_TRUE(ok({rclcpp::Parameter("speed_offset_percent",50.0)}));
    EXPECT_FALSE(ok({rclcpp::Parameter("speed_offset_percent",51.0)}));
    EXPECT_FALSE(ok({rclcpp::Parameter("speed_offset_percent",-5.0)}));
    EXPECT_FALSE(ok({rclcpp::Parameter("speed_offset_kmh",31.0)}));
    EXPECT_FALSE(ok({rclcpp::Parameter("speed_offset_percent",10)}));    // an integer: the launcher sends 10.0
    EXPECT_TRUE(ok({rclcpp::Parameter("max_speed_kmh",80.0)}));
    EXPECT_FALSE(ok({rclcpp::Parameter("max_speed_kmh",0.0)}));
    EXPECT_FALSE(ok({rclcpp::Parameter("no_limit_speed_kmh",140.0)}));
    EXPECT_FALSE(ok({rclcpp::Parameter("engage_buttons",std::string("A+B"))}));
    DrivingParameters next=current;apply_driving_parameter_changes(next,{rclcpp::Parameter("speed_offset_kmh",5.0)});
    EXPECT_DOUBLE_EQ(next.speed_offset_kmh,5);
}
