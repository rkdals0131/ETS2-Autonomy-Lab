#pragma once

// Speeds in m/s. Each caller retains its comparison, direction and required duration.
namespace standstill {

// Road and junctions
inline constexpr double acc_hold=.1;
inline constexpr double launch_check=.2;
inline constexpr double destination_start=.5;
inline constexpr double stop_line=.1;
inline constexpr double steering_hold=.1;
inline constexpr double already_driving=1;
inline constexpr double rolling_back=-.5;
inline constexpr double stop_sign=.3;
inline constexpr double toll_payment=.3;
inline constexpr double detour=.1;
inline constexpr double make_room=.1;
inline constexpr double trail_motion=.05;
inline constexpr double crawl_hold=.3;
inline constexpr double junction_wait=.3;
inline constexpr double stop_profile=.05;

// Traffic
inline constexpr double lead_stopped=.5;
inline constexpr double lead_moving=1;
inline constexpr double other_make_room=.3;
inline constexpr double predicted_vehicle=.5;
inline constexpr double crossing_motion=.5;
inline constexpr double inside_crossing=1;
inline constexpr double yard_traffic=.3;

// Yard and coupling
inline constexpr double yard_handover=1/3.6;
inline constexpr double yard_session=.1;
inline constexpr double yard_departure=1.0;
inline constexpr double maneuver=.05;
inline constexpr double coupling=.2/3.6;
inline constexpr double yard_gear_change=.01;
inline constexpr double yard_motion=.05;
inline constexpr double yard_stall=.03;
inline constexpr double yard_alignment=.02;

} // namespace standstill
