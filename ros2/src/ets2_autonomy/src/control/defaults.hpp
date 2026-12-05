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
    // Relative-steering inner loop (virtual_eps.hpp) and lane feedforward (lateral_controller.hpp).
    // The steering rate and self-centering are a measured speed table inside VirtualEps.
    double steering_bandwidth=6.5,steering_rate_limit=0;
    double curvature_preview_s=0,curvature_window_m=6;
    double throttle_gain=.2,brake_gain=.2,speed_integral_gain=.08,speed_derivative_gain=0;
    // Mean front wheel angle per applied steering unit, measured 2026-10-20: 0.698-0.700 rad at
    // 20-80 km/h (0.7087 at standstill, linear, residual <0.004 rad).
    double lookahead_m=6,lookahead_time_s=.7,steering_angle_per_unit_rad=.70;
    // Curve speed while LCC steers (curve_speed.hpp): lateral acceleration on the lane ahead and
    // the deceleration it is planned with (under the ACC's 0.5 m/s^2 set-speed ramp).
    double lateral_acceleration_mps2=2,curve_deceleration_mps2=.45,stopping_deceleration_mps2=1.5;
    // following_time_s: the MPC's time gap (tuned for 1.3 s, accepts 1-3); its standstill gap is 5 m bumper to bumper, built into the controller
    // (standstill_gap_m is the PID's).
    double following_time_s=1.3,standstill_gap_m=5,following_gain=.5;
    // Front axle to front bumper; not measured, Scania S cab estimate.
    double front_overhang_m=1.5;
    // Turn signal lane change: peak lateral acceleration of its path and its shortest
    // duration (one 4.5 m lane at 0.9 m/s^2: about 5.6 s at any speed).
    double lane_change_lateral_acceleration_mps2=.9,lane_change_min_s=4;
    // The driver's steering for this long ends ACC and LCC (shorter: LCC yields).
    double steering_takeover_s=3;
    // ACC keeps under the road's speed limit (SDK navigation) plus this fraction (the game
    // tolerates 9 % over), less the margin for overshoot; 0 tolerance and margin: the limit.
    double speed_limit_tolerance=.09,speed_limit_margin_mps=.3;
    // The planner's stop point (/ets2/planning/stop, stop_point.hpp): the front bumper stops this
    // far before the stop line.
    double stop_margin_m=2;
    // autopilot (autopilot.hpp): the target is the road's limit L at L (1 + speed_offset_percent / 100)
    // + speed_offset_kmh / 3.6 (the launcher sets one of the two, the other 0), at most max_speed_kmh (the truck's speed limiter), and
    // no_limit_speed_kmh where no limit is known. Instead of speed_limit_tolerance and the margin.
    double speed_offset_percent=10,speed_offset_kmh=0,max_speed_kmh=90,no_limit_speed_kmh=40;
    uint8_t axes() const {return (lcc_enabled?1:0)|(acc_enabled?2:0);}
};

// The generated lateral MPC's wheel angle per steering unit, inlined in its code
// (apps/control/matlab/lcc/lcc_controller_params.m).
inline constexpr double lcc_mpc_angle_per_unit_rad=.70;
// The lane gap's rear for a lane change (lane_gap): with a trailer, the cab alone.
inline constexpr double lane_gap_rear_trailer_m=15,lane_gap_rear_cab_m=3;

inline VirtualEps::Settings eps_settings(const DrivingParameters& values) {
    return {values.steering_bandwidth,values.steering_rate_limit};
}
inline LateralController::Settings lateral_settings(const DrivingParameters& values) {
    return {values.lookahead_m,values.lookahead_time_s,values.curvature_preview_s,values.curvature_window_m};
}
