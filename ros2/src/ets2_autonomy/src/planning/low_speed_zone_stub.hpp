#pragma once
// Stand-in for the low-speed zone test (toll plaza, checkpoint, gate, yard or port area) until the real
// one replaces this header. The zone detour reads only LowSpeedZone.
#include <cmath>

namespace planning {

struct LowSpeedZone {
    bool inside=false;
    double end_s=NAN;   // the followed lane's s where the zone ends; NaN unknown
};

// inside: the node's forced flag, or the obstacle stop holding (it brakes only in low-speed zones).
inline LowSpeedZone low_speed_zone_stub(bool forced,bool obstacle_stop_holding) {
    return {forced || obstacle_stop_holding,NAN};
}

} // namespace planning
