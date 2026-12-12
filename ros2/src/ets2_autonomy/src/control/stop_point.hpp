#pragma once
// Where the ACC stops without a vehicle to stop behind (drive_speed): a stationary virtual lead,
// at the end of the lane reference or before the planner's stop point (/ets2/planning/stop,
// planning/signal_stop.hpp), and the stop point's life in drive_speed. No ROS here.
// The generated MPC stops 5 m (its standstill gap, built in) behind a stopped lead, bumper to
// bumper: the virtual lead's rear is placed 5 m past where the truck should stop.
#include "control/stop_reason.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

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
// A lane that ends at an entry (the provider's end_reason route_end: the route's end, site_entry: a
// facility the lane does not drive into, ferry: a ferry or train terminal): the truck stops before it
// as at a stop line there, the front bumper margin m short (P1-16; with lane_end_lead the fifth drive
// stood with the rear point 2.7 m short of the route's end, the front bumper about 2 m past it, and the
// planner's destination line at the same place stopped it 4-5 m earlier). Other ends keep
// lane_end_lead (a road's end: the rear point 1 m short).
inline bool lane_end_is_entry(const std::string& end_reason) {
    return end_reason=="route_end" || end_reason=="site_entry" || end_reason=="ferry";
}

// The planner's stop point in drive_speed. A message replaces the one before (s NaN: no stop);
// the stop stays in force until a newer message cancels it, also when the planner goes quiet
// (stale: said once). It applies only on the path it was given for.
// Leaving the stop: the generated ACC leaves HOLD by itself only when a real lead pulls away within
// 3 s of stopping; otherwise it needs its resume input (the driver taps the accelerator). A stop
// point cancelled while it held the truck at standstill gives resume for resume_s, as the driver's
// tap would.
// The stop comes for the planner's followed lane file (path_id, s) and the same stop on the lane
// files beside it (other_path_id, other_s): after a lane change drive_speed follows what was a side
// lane until the provider restarts the main path, and takes the entry of the path it follows. With
// none matching (the planner has read the provider's new files, drive_speed not yet) it keeps the
// distance it last had to the line, counted down by the distance travelled, for at most hold_s
// after the last match, for the same light (prefab_uid: the junction; the number may differ between
// lanes), said once per gap.
class StopPointState {
public:
    struct Stop {
        uint64_t path_id=0;double s=NAN;uint8_t reason=0;uint64_t prefab_uid=0;uint32_t number=0;
        std::vector<uint64_t> other_path_id;std::vector<double> other_s;
    };
    double stale_s=1,resume_s=.3;
    double hold_s=3;

    // A message at time t (s, monotonic). Returns true when the stop in force changed (a new stop
    // or line, another path, other lane entries, or cancelled).
    bool receive(const Stop& m,double t) {
        last_message_=t;stale_said_=false;
        const bool was=active(),now=std::isfinite(m.s);
        const bool changed=was!=now || (now && (m.path_id!=stop_.path_id || m.s!=stop_.s || m.other_path_id!=stop_.other_path_id || m.other_s!=stop_.other_s));
        if(was && !now && held_) resume_until_=t+resume_s;
        if(!now) held_=false;
        // The distance kept for a gap belongs to that light.
        if(!now || m.prefab_uid!=last_.prefab_uid) last_.valid=false;
        stop_=m;
        return changed;
    }
    bool active() const {return std::isfinite(stop_.s);}
    const Stop& stop() const {return stop_;}
    // The stop line on path_id (the main entry, else the first other entry with it), none.
    std::optional<double> line_on(uint64_t path_id) const {
        if(!active()) return std::nullopt;
        if(path_id==stop_.path_id) return stop_.s;
        for(size_t i=0;i<stop_.other_path_id.size() && i<stop_.other_s.size();++i)
            if(stop_.other_path_id[i]==path_id && std::isfinite(stop_.other_s[i])) return stop_.other_s[i];
        return std::nullopt;
    }

    struct Frame {
        std::optional<double> s;   // the stop line on the followed path, none
        bool stale_notice=false;   // in force with no message for over stale_s: say so (once)
        bool resume=false;         // the ACC's resume input this frame
        // The stop line ahead of the reference point (m): s less path_s on a matching entry, or
        // the kept distance counted down in a gap (held); none.
        std::optional<double> ahead;
        bool held=false;           // ahead is the kept distance (no entry for the followed path)
        bool held_notice=false;    // a gap began: say so (once per gap)
    };
    // Once per control frame: t, the followed lane's path_id (none without a lane), the reference
    // point's provider arc length on it (start_s + progress) and the distance travelled so far (m,
    // any origin, not decreasing). Without path_s or travelled (NaN) there is no ahead and no hold.
    Frame update(double t,std::optional<long long> path_id,double path_s=NAN,double travelled=NAN) {
        Frame out;
        if(path_id) out.s=line_on(uint64_t(*path_id));
        if(out.s) {
            held_said_=false;
            if(std::isfinite(path_s)) {
                out.ahead=*out.s-path_s;
                if(std::isfinite(travelled)) last_={true,*out.ahead,travelled,t,stop_.prefab_uid};
            }
        } else if(active() && last_.valid && last_.prefab_uid==stop_.prefab_uid && t-last_.t<=hold_s && std::isfinite(travelled)) {
            out.ahead=last_.ahead-(travelled-last_.travelled);out.held=true;
            if(!held_said_) {held_said_=true;out.held_notice=true;}
        }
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
    // The last match: the line's distance ahead, the distance travelled and the time then, the light.
    struct Last {bool valid=false;double ahead=NAN,travelled=NAN,t=-INFINITY;uint64_t prefab_uid=0;} last_;
    bool held_said_=false;
};

// Below this speed the ACC stops within centimetres of a stop point (planning/signal_stop.hpp's stop_decel_mps2).
inline constexpr double stop_line_precise_mps=1;

// The deceleration a stop line asks for (planning/signal_stop.hpp's stop_decel_mps2 has why): v^2 / (2 room),
// room the front bumper's distance to the line less margin from stop_line_precise_mps up, to the line itself
// below; past it while moving infinite, standing (below 0.1 m/s) 0.
inline double stop_line_decel(double v,double line_m,double margin) {
    v=std::isfinite(v)?std::max(0.0,v):0.0;
    if(!std::isfinite(line_m)) return NAN;
    const double room=v<stop_line_precise_mps?line_m:line_m-margin;
    return room>0?v*v/(2*room):v<.1?0:INFINITY;
}

// The truck's reaction in the stopping distance of a stop it is told late (a junction yield, an amber or unknown
// light; planning/junction_yield.hpp, planning/signal_stop.hpp): MPPI answers a new stop 0.1-0.2 s late and the
// plant lags 0.4 s behind the request (measured).
inline constexpr double stop_reaction_s=.6;
// The distance the truck goes in reaction_s at speed v; none below stop_line_precise_mps (the ACC stops within
// centimetres there).
inline double stop_reaction_m(double v,double reaction_s) {
    return std::isfinite(v) && v>=stop_line_precise_mps?v*reaction_s:0.0;
}
// The deceleration a stop line line_m ahead of the front bumper asks for after the reaction distance: over d
// exactly when stop_reaction_m, v^2 / (2 d) and margin do not fit before the line.
inline double stop_line_decel_after_reaction(double v,double line_m,double margin,double reaction_s) {
    return stop_line_decel(v,line_m-stop_reaction_m(v,reaction_s),margin);
}

// The ACC's braking for the stop point (its virtual lead): the generated MPC's STOP profile brakes
// short of what a late stop needs (its brake path costs 20 times its drive path, acc_controller_params.m
// C.mpc.w_u). When the deceleration the line asks for (stop_line_decel, the line gap - the standstill gap
// + margin ahead of the front bumper) is above both the MPC's own request and its comfortable approach
// (C.fol.a_approach), drive_speed asks the ACC for it instead (AccMpc::Input::accel_request_mps2), at most
// limit, until that need falls below the MPC's request when it started, the speed falls below the ACC's
// stop assist (C.alc.stop_assist_v: from there its STOP brakes out the idle creep), the lead is no longer
// the stop point or the ACC is in its emergency (its own request is harder).
class StopPointBrake {
public:
    static constexpr double approach_decel_mps2=1.25,stop_assist_mps=2.0;   // C.fol.a_approach, C.alc.stop_assist_v
    // Once per control frame before the ACC step: whether the ACC's lead is the stop point and its gap, the
    // speed, the stop margin, the ACC's last output (its request, the generated ACC's a_des_mps2, which is
    // this request after a step with it; whether its mode is emergency) and the limit (m/s^2). The
    // acceleration request, NaN none.
    double update(bool stop_lead,double gap,double v,double margin,double last_a_des,bool emergency,double limit) {
        const bool own=!(std::isfinite(given_) && last_a_des==given_);
        if(!stop_lead || emergency || !(std::isfinite(v) && v>=stop_assist_mps)) {on_=false;return NAN;}
        const double need=stop_line_decel(v,gap-acc_standstill_gap_m+margin,margin);
        if(!on_ && own && last_a_des<0 && need>-last_a_des && need>approach_decel_mps2) {on_=true;own_=last_a_des;}
        if(on_ && !(need>-own_)) on_=false;
        if(!on_) return NAN;
        given_=-std::min(need,limit);
        return given_;
    }
    bool on() const {return on_;}
    double own() const {return own_;}   // the MPC's request when it started
private:
    bool on_=false;double own_=0,given_=NAN;
};

// The planner's line for a junction's plans (junction_turn.hpp's Inputs::stop_s; line: the stop in force's,
// provider s): none for an obstacle stop. The turn's Go profile ends at the line it is given and its decision
// then no longer looks at the traffic beyond it; the ACC still stops for the obstacle's line.
inline double junction_stop_line(const StopPointState& points,double line) {
    return points.active() && points.stop().reason==stop_reason::obstacle?NAN:line;
}

// The driver's throttle over the planner's obstacle stop (StopPoint reason obstacle): drive_speed drops that
// line in the frame the throttle goes past throttle_min, not a planner tick later. It stays dropped while the
// stop in force is an obstacle stop at most same_m beyond that line (the planner moves a stop's line nearer,
// never farther); any other stop, none, or an obstacle farther on ends it. The planner releases the obstacle
// itself and keeps it released (planning/obstacle_stop.hpp).
class ObstacleThrottleRelease {
public:
    double throttle_min=.2,same_m=3;
    struct Step {bool drop=false,began=false,ended=false;};
    // Once per control frame: whether the stop in force is an obstacle stop, its line (provider s), the throttle.
    Step update(bool obstacle_stop,double s,double throttle) {
        Step out;
        const bool obstacle=obstacle_stop && std::isfinite(s);
        if(released_ && !(obstacle && s<=line_+same_m)) {released_=false;out.ended=true;}
        if(!released_ && obstacle && std::isfinite(throttle) && throttle>throttle_min) {released_=true;line_=s;out.began=true;}
        out.drop=released_;
        return out;
    }
    double line() const {return line_;}
private:
    bool released_=false;double line_=NAN;
};
