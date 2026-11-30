#pragma once
// Where the ACC stops without a vehicle to stop behind (drive_speed): a stationary virtual lead,
// at the end of the lane reference or before the planner's stop point (/ets2/planning/stop,
// planning/signal_stop.hpp), and the stop point's life in drive_speed. No ROS here.
// The generated MPC stops 5 m (its standstill gap, built in) behind a stopped lead, bumper to
// bumper: the virtual lead's rear is placed 5 m past where the truck should stop.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

inline constexpr double acc_standstill_gap_m=5;
// The virtual leads' ids in place of a vehicle's (the lead tracker, the log, the HUD).
inline constexpr uint64_t lane_end_lead_id=std::numeric_limits<uint64_t>::max();
inline constexpr uint64_t stop_point_lead_id=std::numeric_limits<uint64_t>::max()-1;

// gap: the ACC's lead gap (MPC: bumper to bumper); ahead: the virtual lead's rear from the
// reference point (lead_selection.hpp's LeadSelection::gap and ::ahead).
struct VirtualLead {double gap,ahead;};

// The lane end, remaining m ahead of the rear point: placed so the 5 m standstill gap leaves the
// rear point 1 m short (the gap is taken from the rear point, not the front bumper).
inline VirtualLead lane_end_lead(double remaining) {return {remaining+acc_standstill_gap_m-1,remaining};}

// A stop line line_ahead m ahead of the reference point, with the front bumper front_offset m
// ahead of it: the front bumper stops margin m before the line.
inline VirtualLead stop_line_lead(double line_ahead,double front_offset,double margin) {
    const double rear=line_ahead-margin+acc_standstill_gap_m;
    return {rear-front_offset,rear};
}
// The PID's speed toward the same place at the given deceleration.
inline double stop_line_speed(double line_ahead,double front_offset,double margin,double deceleration) {
    return std::sqrt(2*deceleration*std::max(0.0,line_ahead-front_offset-margin));
}

// The planner's stop point in drive_speed. A message replaces the one before (s NaN: no stop);
// the stop stays in force until a newer message cancels it, also when the planner goes quiet
// (stale: said once). It applies only on the path it was given for.
// Leaving the stop: the generated ACC leaves HOLD by itself only when a real lead pulls away within
// 3 s of stopping; otherwise it needs its resume input (the driver taps the accelerator). A stop
// point cancelled while it held the truck at standstill gives resume for resume_s, as the driver's
// tap would.
class StopPointState {
public:
    struct Stop {uint64_t path_id=0;double s=NAN;uint8_t reason=0;uint64_t prefab_uid=0;uint32_t number=0;};
    double stale_s=1,resume_s=.3;

    // A message at time t (s, monotonic). Returns true when the stop in force changed (a new stop
    // or line, another path, or cancelled).
    bool receive(const Stop& m,double t) {
        last_message_=t;stale_said_=false;
        const bool was=active(),now=std::isfinite(m.s);
        const bool changed=was!=now || (now && (m.path_id!=stop_.path_id || m.s!=stop_.s));
        if(was && !now && held_) resume_until_=t+resume_s;
        if(!now) held_=false;
        stop_=m;
        return changed;
    }
    bool active() const {return std::isfinite(stop_.s);}
    const Stop& stop() const {return stop_;}

    struct Frame {
        std::optional<double> s;   // the stop line on the followed path, none
        bool stale_notice=false;   // in force with no message for over stale_s: say so (once)
        bool resume=false;         // the ACC's resume input this frame
    };
    // Once per control frame: t, the followed lane's path_id (none without a lane).
    Frame update(double t,std::optional<long long> path_id) {
        Frame out;
        if(active() && path_id && uint64_t(*path_id)==stop_.path_id) out.s=stop_.s;
        if(active() && t-last_message_>stale_s && !stale_said_) {stale_said_=true;out.stale_notice=true;}
        out.resume=t<resume_until_;
        return out;
    }
    // After the frame's ACC step: whether the stop point holds the truck at standstill (the ACC
    // in HOLD behind the stop point's virtual lead).
    void holding(bool held) {if(active()) held_=held;}
private:
    Stop stop_;
    double last_message_=-INFINITY,resume_until_=-INFINITY;
    bool stale_said_=false,held_=false;
};
