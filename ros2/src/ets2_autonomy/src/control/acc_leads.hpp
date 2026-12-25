#pragma once
#include "control/standstill.hpp"
// Which lead the generated ACC gets, and when it leaves HOLD (drive_speed and the city simulator).
// No ROS here.
//
// The generated ACC (apps/control/matlab/acc, ACC_Controller.cpp's ModeLogic)
// takes a stopped lead (below 0.5 m/s) as a reason to stop wherever that lead is:
//   GO goes back to STOP while the truck is below 1 m/s, at any gap: a launch out of HOLD stops again
//     at once.
//   FOLLOW goes to STOP at any gap, and STOP has no exit for a lead that is far (the third drive,
//     11:11:54: STOP for the lane end 909 m ahead at 57 km/h once the real lead was gone; the MPC's weak
//     gap term still drives towards the set speed there, but the mode, the emergency checks and the
//     records are the far lead's).
//   CRUISE does not see a lead at all (the MPC gets a far fake gap) and enters FOLLOW within its
//     follow range: d0 + th v + vr (vr + 2c) / (2 a_approach) + 4 s vr + 20 m, vr = v - v_lead, c =
//     a_approach / k (25 m at standstill, 193 m at 50 km/h with a stopped lead).
// drive_speed gave its stopped virtual leads (stop_point.hpp: the lane end 600-1000 m ahead, every stop
// line, a destination up to 2 km ahead) at any distance, so after a full stop the truck could not start
// again (the city simulator, P1-12 A); a real vehicle standing 210 m ahead in the queue at the next
// light did the same (de-start seed 3). The rules here for any stopped lead (below 0.5 m/s, virtual or
// a vehicle; stopped_lead_given; a moving vehicle always goes to the ACC):
//   range: it goes to the ACC within its follow range at the present speed, plus its own 30 m release
//     margin while it already follows or stops (FOLLOW, STOP, EMERGENCY). Beyond it CRUISE would do
//     nothing with it (no emergency either: the follow range starts the comfortable approach).
//   launch: in HOLD or GO below 1 m/s (where GO goes back to STOP for any stopped lead) it goes to the
//     ACC only within the creep limit, d0 + 3 m (an 8 m bumper gap): the STOP mode itself applies no
//     throttle below 1 m/s within 3 m of its target gap ("creeping the last metres is not worth a
//     launch"). Farther, a resume launches the truck; from 1 m/s the range rule gives
//     the lead again, GO approaches it on its closing-speed profile (at most 3 m/s while closing) and
//     FOLLOW then STOP stop at it.
//   followed: a vehicle that was the ACC's lead in the last frame keeps the follow range plus the release
//     margin outside HOLD, also in GO below 1 m/s: a vehicle that stops while GO closes in on it stays the
//     lead, GO turns to STOP for it and STOP brings the truck to d0 behind it. In HOLD the launch rule above
//     holds.
// The vehicle lead against a virtual one (LeadChoice, P1-12 C): the ACC sees one lead. The nearest one
// hid a stop line behind a moving vehicle until that vehicle passed the line, and the stopped virtual
// lead then appeared a few metres ahead (the city simulator, de-city seed 4: a destination line 26 m
// ahead at 15 m/s, passed). Now the one that asks for the lower speed on the MPC's own comfortable
// closing-speed profile (profile_speed) goes to the ACC: the stop line from about the distance at which
// the truck would start braking for it alone. A virtual lead nearer than the vehicle goes as before.
// Switching back and forth needs hysteresis_mps (0.5 m/s) more.
// The resume out of HOLD (HoldRelease, P1-12 B): the ACC leaves HOLD by itself only when a lead pulls
// away within 3 s of the stop; otherwise drive_speed gives its resume input (as the driver's tap on the
// accelerator would) once what the truck stopped for has gone: in HOLD entered from driving (not a
// standstill engagement), when the lead the ACC gets now is none (a stop point cancelled or moved
// beyond the creep limit, a vehicle that left the lane) or moves away (more than 2 m beyond where the
// truck stopped behind it and faster than 1 m/s, or beyond the 8 m creep limit: the ACC's own automatic
// GO without its 3 s window). Not while a stop point is in force that drive_speed cannot place on its
// lane (off the lane, no entry for the followed path): that stop still holds the truck.
// The driver's explicit start (HoldRelease::start, P1-15: drive_speed's autopilot engaged at a
// standstill, autopilot.hpp): the next HOLD counts as one entered from driving, with the lead the ACC
// gets then as what the truck stopped for: no lead resumes at once, a stopped vehicle or a stop line
// within the creep limit resumes once it goes or moves away. Pending until the ACC is in HOLD; dropped
// once it drives (any mode but OFF and HOLD).
#include "control/acc_mpc.hpp"
#include "control/stop_point.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace acc_leads {
// The generated ACC's values.
inline constexpr double approach_mps2=1.25,gap_slope_per_s=.8;           // a_approach, k_gap (and k_stop)
inline constexpr double preview_s=4,range_extra_m=20,release_margin_m=30;  // follow_preview_s, follow_range_extra, follow_hyst
inline constexpr double lead_stopped_mps=standstill::lead_stopped,lead_moving_mps=standstill::lead_moving,go_gap_m=2;  // v_lead_stopped, v_lead_moving (also GO -> STOP), go_gap
inline constexpr double creep_gap_m=3;                                    // STOP: no throttle below 1 m/s within d0 + 3 m
inline constexpr double open_gain_per_s=.05,open_max_mps=.5;              // k_open, vr_open_max
inline constexpr double time_gap_min_s=1,time_gap_max_s=3,time_gap_default_s=1.3;

inline double time_gap(double th) {return std::isfinite(th) && th>0?std::clamp(th,time_gap_min_s,time_gap_max_s):time_gap_default_s;}

// The ModeLogic's follow_range() for a lead at speed v_lead.
inline double follow_range(double v,double v_lead,double th) {
    v=std::max(0.0,std::isfinite(v)?v:0.0);
    const double vr=std::max(v-std::max(0.0,v_lead),0.0),c=approach_mps2/gap_slope_per_s;
    return acc_standstill_gap_m+time_gap(th)*v+vr*(vr+2*c)/(2*approach_mps2)+preview_s*vr+range_extra_m;
}

// The bumper gap within which a stopped lead goes to the ACC this frame (the header's rules). v: the
// truck's speed; mode: the ACC's mode in the last frame (AccMpc::Mode); th: its time gap; followed: the
// lead is the vehicle the ACC got in the last frame.
inline double stopped_lead_range(double v,uint8_t mode,double th,bool followed=false) {
    if(followed && mode!=AccMpc::Hold) return follow_range(v,0,th)+release_margin_m;
    if((mode==AccMpc::Hold || mode==AccMpc::Go) && v<lead_moving_mps) return acc_standstill_gap_m+creep_gap_m;
    const bool following=mode==AccMpc::Follow || mode==AccMpc::Stop || mode==AccMpc::Emergency;
    return follow_range(v,0,th)+(following?release_margin_m:0);
}
// External acceleration bypasses the MPC's desired deceleration. A stopped
// lead uses the creep brake. For a moving lead, intervene when even braking
// at the comfort limit after the reaction time would consume the reserve.
inline double protect_vehicle(double request,double gap,double lead_speed,double ego_speed,
                              double brake_limit=AccMpc::comfort_decel_mps2) {
    const double closing=std::max(0.,ego_speed-std::max(0.,lead_speed));
    if(lead_speed<lead_stopped_mps && gap<=acc_standstill_gap_m+braking_distance_m(closing,approach_mps2))
        return std::min(request,-approach_mps2);
    if(lead_speed>=lead_stopped_mps && ego_speed>=lead_speed && brake_limit>0 &&
       gap<=acc_standstill_gap_m+closing*stop_reaction_s+braking_distance_m(closing,brake_limit))
        return std::min(request,-std::min(brake_limit,std::max(approach_mps2,closing/stop_reaction_s)));
    return request;
}

// The generated ACC reads a bumper gap of 0 or less as no lead and cruises on: a vehicle that already
// overlaps the front bumper gets protect_vehicle's braking instead. NaN: none is needed.
inline double overlap_brake(double gap,double lead_speed,double ego_speed,double brake_limit=AccMpc::comfort_decel_mps2) {
    const double brake=gap>0?INFINITY:protect_vehicle(INFINITY,gap,lead_speed,ego_speed,brake_limit);
    return std::isfinite(brake)?brake:NAN;
}

// A lead goes to the ACC if moving, or stopped within stopped_lead_range.
inline bool lead_given(double gap,double lead_speed,double v,uint8_t mode,double th,bool followed=false) {
    if(!std::isfinite(gap)) return false;
    return !(lead_speed<lead_stopped_mps) || gap<=stopped_lead_range(v,mode,th,followed);
}

// The speed the MPC's closing-speed reference asks for behind a lead at this bumper gap, on the
// comfortable profile: v_lead + sqrt(2 A e + c^2) - c, e = gap - (d0 + th v_lead) (a
// stopped lead: d0), A = a_approach, c = A / k; closer than the target, v_lead less the opening speed.
// A braking lead (lead_accel below -0.1) counts where it stops as well.
inline double profile_speed(double gap,double lead_speed,double lead_accel,double th) {
    const double c=approach_mps2/gap_slope_per_s;
    const auto at=[&](double g,double vl) {
        const double e=g-(acc_standstill_gap_m+(vl<lead_stopped_mps?0:time_gap(th)*vl));
        return e>0?vl+std::sqrt(2*approach_mps2*e+c*c)-c:vl-std::min(-e*open_gain_per_s,open_max_mps);
    };
    const double vl=std::max(0.0,lead_speed);
    double v=at(gap,vl);
    if(std::isfinite(lead_accel) && lead_accel<-.1 && vl>0) v=std::min(v,at(gap+braking_distance_m(vl,-lead_accel),0));
    return v;
}

// The vehicle lead or the (stopped) virtual lead (the header's rule), with the last choice as state.
struct LeadChoice {
    double hysteresis_mps=.5;
    bool virtual_chosen=false;
    // vehicle_gap / virtual_gap: infinite without one. Returns true when the virtual lead goes to the ACC.
    bool update(double vehicle_gap,double vehicle_speed,double vehicle_accel,double virtual_gap,double th) {
        const bool vehicle=std::isfinite(vehicle_gap),virtual_lead=std::isfinite(virtual_gap);
        if(!virtual_lead || !vehicle) return virtual_chosen=virtual_lead;
        if(virtual_gap<=vehicle_gap) return virtual_chosen=true;
        const double by_vehicle=profile_speed(vehicle_gap,vehicle_speed,vehicle_accel,th),by_line=profile_speed(virtual_gap,0,0,th);
        if(virtual_chosen) virtual_chosen=!(by_vehicle<by_line-hysteresis_mps);
        else virtual_chosen=by_line<by_vehicle-hysteresis_mps;
        return virtual_chosen;
    }
};

// The resume input out of HOLD (the header's rule), once per frame before the ACC's step.
class HoldRelease {
public:
    double resume_s=.3;
    struct Input {
        double t=0;                                    // s, monotonic
        uint8_t mode=AccMpc::Off;                      // the ACC's mode in the last frame
        bool lead=false;double gap=std::numeric_limits<double>::infinity(),speed=0;   // the lead the ACC gets this frame
        bool stop_unplaced=false;                      // a stop point in force that drive_speed does not place on its lane
    };
    struct Output {
        bool resume=false;                             // the ACC's resume input this frame
        bool released=false;                           // the resume began this frame (say why once)
        const char* why="";                            // "lead gone", "lead moving away"
        double gap_stop=NAN;                           // the gap the truck stopped at behind its lead
    };
    // The header's explicit start.
    void start() {start_=true;}
    bool start_pending() const {return start_;}
    Output update(const Input& in) {
        Output out;
        if(start_ && in.mode==AccMpc::Hold) {
            held_=true;gap_stop_=in.lead?in.gap:NAN;start_=false;
        } else if(in.mode==AccMpc::Hold && last_mode_!=AccMpc::Hold) {
            // Entered HOLD at the last step from driving (STOP or EMERGENCY at standstill; the others only
            // for a set speed below 0.5 m/s, where the chart ignores resume), with the last frame's lead
            // if any: the stop that made the truck stop may already have gone in that frame (a stop sign's
            // stop made, the next stop far ahead: de-start seed 1).
            const bool driving=last_mode_==AccMpc::Cruise || last_mode_==AccMpc::Follow || last_mode_==AccMpc::Stop ||
                               last_mode_==AccMpc::Go || last_mode_==AccMpc::Emergency;
            held_=driving;gap_stop_=last_lead_?last_gap_:NAN;
        } else if(in.mode!=AccMpc::Hold) {
            held_=false;
            if(in.mode!=AccMpc::Off) start_=false;
        }
        if(held_ && !in.stop_unplaced) {
            // Away: more than go_gap beyond where the truck stopped, and faster than 1 m/s or beyond the creep
            // limit (a vehicle 196 m ahead creeping at 0.8 m/s held the truck: de-start seed 2).
            const bool beyond=!std::isfinite(gap_stop_) || in.gap>gap_stop_+go_gap_m;
            const bool gone=!in.lead,away=in.lead && beyond && (in.speed>lead_moving_mps || in.gap>acc_standstill_gap_m+creep_gap_m);
            if(gone || away) {
                resume_until_=in.t+resume_s;held_=false;
                out.released=true;out.why=gone?"lead gone":"lead moving away";out.gap_stop=gap_stop_;
            }
        }
        last_mode_=in.mode;last_lead_=in.lead;last_gap_=in.gap;
        out.resume=in.t<resume_until_;
        return out;
    }
    bool held() const {return held_;}
private:
    uint8_t last_mode_=AccMpc::Off;
    bool last_lead_=false,held_=false,start_=false;
    double last_gap_=NAN,gap_stop_=NAN,resume_until_=-std::numeric_limits<double>::infinity();
};
} // namespace acc_leads
