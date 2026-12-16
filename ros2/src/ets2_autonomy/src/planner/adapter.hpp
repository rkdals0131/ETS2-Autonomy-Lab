#pragma once
#include "planning/planner_core.hpp"

namespace planning {

// 전송할 메시지에 계획 결과를 옮긴다. 헤더와 발행 주기는 노드가 관리한다.
template<class StopMessage,class SignalMessage,class CapMessage>
PlanningOutput publish_plan(PlannerCore& core,const PlanningInput& input,StopMessage& point,
                            SignalMessage& wanted,CapMessage& cap,const PlannerCore::BeforeTree& before={}) {
    auto out=core.tick(input,before);
    wanted.data=int8_t(out.lever.command);
    cap.data=std::isfinite(out.speed_cap)?out.speed_cap:NAN;
    if(const auto& stop=out.stop) {
        point.path_id=stop->path_id;point.s=stop->s;point.reason=stop->reason;
        point.prefab_uid=stop->prefab_uid;point.number=stop->number;
        point.other_path_id=stop->other_path_id;point.other_s=stop->other_s;
    }
    return out;
}

} // namespace planning
