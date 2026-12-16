#pragma once
#include "control/drive_core.hpp"
#include "planning/planner_core.hpp"

namespace city {

inline planning::PlanningOutput plan_drive(planning::PlannerCore& core,const planning::PlanningInput& input,
                                           control::DriveCore& drive,int& wanted) {
    auto out=core.tick(input);
    wanted=out.lever.command;
    drive.planner_cap.receive(input.t,std::isfinite(out.speed_cap)?out.speed_cap:NAN);
    if(const auto& s=out.stop)
        drive.stop_points.receive({s->path_id,s->s,s->reason,s->prefab_uid,s->number,s->other_path_id,s->other_s},input.t);
    return out;
}

} // namespace city
