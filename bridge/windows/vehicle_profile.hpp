#pragma once
#include "geometry.hpp"
#include "../../ot/include/mount_layout.hpp"
#include <functional>
#include <vector>
#include <stdexcept>

namespace bridge {
using SensorMountMismatch=ot::MountMismatch;
struct WheelGeometry {
    uint32_t index;
    V position;
    double radius;
    bool simulated;
};
struct VehicleProfile {
    json rig;
    json configuration;
    V base;
    std::vector<WheelGeometry> wheels;
    uint64_t generation;
    json truck_attributes; // the SDK truck configuration it was resolved from
};
// The SDK gear ratios (index 0: gear 1), final drive and retarder steps; null or empty when the SDK gave none.
json powertrain_configuration(const json& truck);
// The truck configuration from read(), once the game has a truck. Until then the core answers that it has
// received none, or the SDK sent an empty attribute set (scssdk_telemetry_common_configs.h); wait() then
// runs between reads. Null when wait() returns false.
json await_truck(const std::function<json()>& read,const std::function<bool()>& wait);
VehicleProfile resolve_vehicle(json rig,const json& truck,const json& selected);
json lidar_patterns(const json& rig,const json& profile);
}
