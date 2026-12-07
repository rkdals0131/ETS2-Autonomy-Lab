#pragma once
// drive_speed's settings and their defaults (the ROS parameters of the same names, parameters.hpp), without
// ROS, for the node and the simulators.
#include "lateral_controller.hpp"
#include "virtual_eps.hpp"
#include <cstdint>
#include <string>

struct DrivingParameters {
    bool arm=false,acc_enabled=true,lcc_enabled=true,relative_steering=true;
    std::string path_file;
    // "mpc": generated model-predictive ACC (acc_mpc.hpp) with the retarder; "pid": the
    // speed PID with a gap-to-speed lead rule.
    std::string longitudinal="mpc";
    // "mpc": generated model-predictive lane centering (lcc_mpc.hpp) with the trailer;
    // "pp": the linearized pure pursuit with curvature feedforward (lateral_controller.hpp).
    std::string lateral="mpc";
    // "start": arm at start and drive until released. "cruise": stand by; the game's cruise
    // control button engages at the speed it sets (the game's cruise is cancelled once the
    // node holds the pedals) and disengages on the next press; path_file is then the map
    // provider's --follow output, read at each engagement and extended while driving.
    // "autopilot" (autopilot.hpp): stand by as cruise; the pad's engage_buttons (XInput,
    // pad_trigger.hpp) engage also at a standstill (engine, parking brake off, drive, the ACC's
    // start) and disengage, the game's cruise control button too while moving; the target is the
    // road's limit with the offset below; at the destination it sets the parking brake and ends.
    std::string engage="start";
    // autopilot: the pad combination that engages and disengages ("LB+RT": the game's cruise button).
    std::string engage_buttons="LB+RT";
    double target_speed_mps=0,steering_target=0;
    double steering_bandwidth=6.5,steering_rate_limit=0;
    double curvature_preview_s=0,curvature_window_m=6;
    double throttle_gain=.2,brake_gain=.2,speed_integral_gain=.08,speed_derivative_gain=0;
    // Measured front wheel angle per applied steering unit: 0.698-0.700 rad at 20-80 km/h (0.7087 at standstill).
    double lookahead_m=6,lookahead_time_s=.7,steering_angle_per_unit_rad=.70;
    double lateral_acceleration_mps2=2.5,lateral_acceleration_solo_mps2=3,curve_deceleration_mps2=.45;
    double curve_braking_mps2=1,curve_early_s=2;
    double stopping_deceleration_mps2=1.5;
    double following_time_s=1.3,standstill_gap_m=5,following_gain=.5;
    double front_overhang_m=1.5;
    double lane_change_lateral_acceleration_mps2=.9,lane_change_min_s=4;
    double steering_takeover_s=3;
    // ETS2 tolerates 9% over the posted speed limit before issuing a speeding fine.
    double speed_limit_tolerance=.09,speed_limit_margin_mps=.3;
    double stop_margin_m=2;
    double speed_offset_percent=10,speed_offset_kmh=0,max_speed_kmh=90,no_limit_speed_kmh=40;
    uint8_t axes() const {return (lcc_enabled?1:0)|(acc_enabled?2:0);}
};

inline constexpr double lcc_mpc_angle_per_unit_rad=.70;
inline constexpr double lane_gap_rear_trailer_m=15,lane_gap_rear_cab_m=3;

inline double curve_lateral_acceleration(const DrivingParameters& values,bool trailer) {
    return trailer?values.lateral_acceleration_mps2:values.lateral_acceleration_solo_mps2;
}

inline VirtualEps::Settings eps_settings(const DrivingParameters& values) {
    return {values.steering_bandwidth,values.steering_rate_limit};
}
inline LateralController::Settings lateral_settings(const DrivingParameters& values) {
    return {values.lookahead_m,values.lookahead_time_s,values.curvature_preview_s,values.curvature_window_m};
}
