#pragma once
#include "control/drive_core.hpp"
#include "planning/lane_files.hpp"

namespace city {

// 지도 수집과 제어기 사이의 읽기 전용 관측. 새 차로가 발행되더라도
// 이전 계획 주기에서 읽은 차로는 다음 갱신까지 살아 있다.
struct LiveMap : control::DriveMap {
    virtual std::unique_ptr<LiveMap> fork() const=0;
    virtual void update(double x,double y,double z,double yaw,double t)=0;
    virtual std::shared_ptr<const planning::LaneFiles> lanes()=0;
};

std::unique_ptr<LiveMap> native_lanes(const std::string& game,const std::string& route);

} // namespace city
