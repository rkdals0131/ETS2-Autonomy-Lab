#pragma once
#include "control/drive_core.hpp"
#include "longitudinal.hpp"

namespace city {

struct PlantCommand {
    double steering=0;
    sim::Pedals pedals;
};

inline control::DriveOutput drive_tick(control::DriveCore& core,const control::DriveInput& input,PlantCommand& command) {
    auto out=core.tick(input);
    const auto& u=out.command;
    command.steering=u.steering;
    command.pedals={u.throttle,u.brake,u.retarder_step,u.engine_brake};
    return out;
}

} // namespace city
