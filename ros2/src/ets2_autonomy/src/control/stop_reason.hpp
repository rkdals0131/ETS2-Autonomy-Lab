#pragma once
// Why the planner wants a stop (ets2_msgs/StopPoint's reason on /ets2/planning/stop): the values
// and their names for the planner, drive_speed, their records and their logs. The nodes check the
// values against the message's constants; obstacle (an obstacle the LiDAR sees on the lane that
// no GT vehicle explains) has none in the message.
#include <cstdint>

namespace stop_reason {

inline constexpr uint8_t none=0,traffic_light=1,barrier=2,destination=3,yield=4,stop_sign=5,obstacle=6;

// For records (JSON): "" for none and unknown values.
inline const char* key(int reason) {
    switch(reason) {
    case traffic_light: return "traffic_light";case barrier: return "barrier";case destination: return "destination";
    case yield: return "yield";case stop_sign: return "stop_sign";case obstacle: return "obstacle";default: return "";
    }
}
// For log lines.
inline const char* words(int reason) {
    switch(reason) {
    case traffic_light: return "traffic light";case barrier: return "barrier";case destination: return "destination";
    case yield: return "yield";case stop_sign: return "stop sign";case obstacle: return "obstacle";default: return "?";
    }
}

} // namespace stop_reason
