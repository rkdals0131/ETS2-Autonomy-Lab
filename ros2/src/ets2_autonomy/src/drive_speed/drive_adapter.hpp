#pragma once
#include "control/drive_core.hpp"

namespace drive_speed {

// 소유자, 세션 번호와 발송 시각은 발행 직전에 ROS 어댑터가 채운다.
template<class Message>
control::DriveOutput drive_tick(control::DriveCore& core,const control::DriveInput& input,Message& message) {
    auto out=core.tick(input);
    const auto& u=out.command;
    message.axes=input.axes;
    message.steering=u.steering;message.throttle=u.throttle;message.brake=u.brake;
    message.retarder_step=u.retarder_step;message.engine_brake=u.engine_brake;
    message.left_signal_presses=u.left_signal_presses;message.right_signal_presses=u.right_signal_presses;
    message.activate_presses=u.activate_presses;
    message.gear_up_presses=u.gear_up_presses;message.gear_reverse_presses=u.gear_reverse_presses;
    message.engine_presses=u.engine_presses;message.parking_brake_presses=u.parking_brake_presses;
    return out;
}

} // namespace drive_speed
