#pragma once
// 고정 물체를 보는 가상 라이다 세 대와 근거리 점유 격자.
// 격자와 막힌 거리는 실게임 점유 노드와 같은 계산(perception/occupancy.hpp)으로 만든다.
#include "city/static_world.hpp"
#include "control/lane_gap.hpp"
#include "control/rig_model.hpp"
#include "perception/local_map.hpp"
#include "perception/near_visibility.hpp"
#include "perception/occupancy.hpp"
#include <array>
#include <limits>
#include <vector>

namespace city {

class NearSensor {
public:
    // x, y, z: base_link. slope: 앞쪽 오르막이 양수인 기울기 (rad).
    struct Truck {double x,y,z,yaw,slope,trailer_yaw;control::RigModel rig;};
    static constexpr double period_s=.2;       // 게임의 라이다가 새 스캔을 내는 간격

    // path: 따라가는 차로의 중심선. 트럭 자리부터 1 m 간격.
    void update(double t,const StaticWorld& world,const Truck& truck,const std::vector<TrafficObject>& objects,
                const std::vector<std::array<double,2>>& path);

    const perception::LocalObstacleMap& map() const {return map_;}
    double age_s(double t) const {return t-stamp_;}
    // 마지막 측정에서 앞범퍼가 처음 막히는 곳까지의 차로 거리. 막힌 곳이 없으면 무한대, 측정 전이면 NaN.
    double blocked_m() const {return blocked_m_;}
    const std::vector<perception::Point>& points() const {return points_;}

private:
    void scan(const StaticWorld& world,const Truck& truck,const std::vector<TrafficObject>& objects);
    // 점유 노드는 10 Hz라 스캔 하나를 두 번 센다.
    perception::LocalObstacleMap map_{[] {perception::LocalMapSettings s;s.hit*=2;s.miss*=2;return s;}()};
    perception::NearVisibility visibility_{[] {perception::LocalMapSettings s;s.decay_s=perception::kYardDecayS;return s;}()};
    std::vector<perception::Point> points_;
    std::array<perception::Point,3> origins_{};
    std::array<std::size_t,4> ends_{};         // points_에서 라이다마다 차지하는 구간의 경계
    double stamp_=-std::numeric_limits<double>::infinity(),blocked_m_=std::numeric_limits<double>::quiet_NaN();
};

} // namespace city
