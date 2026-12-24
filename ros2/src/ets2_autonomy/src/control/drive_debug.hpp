#pragma once
// drive_speed's reasons for recordings (P1-10): per control frame what set the speed target (every
// cap's value and which one won), how it steered, the lane in use against the provider's files, the
// lane change and the stop point. The node publishes one JSON object per message on /ets2/drive/debug
// (std_msgs/String): every 50 ms while a session runs, every 0.5 s in the standby, and once at each
// session end with its reason. The disengage log's samples keep the key fields (disengage_log.hpp).
// What /ets2/drive/assist (AssistState) carries already is not repeated (the offset and heading error,
// the LCC state and MPC status numbers, the steering target and input, the set and target speed, the
// ACC mode number, the lead gap and speed), except names next to numbers where a record has to read on
// its own. No ROS here.
//
// The caps, in the order drive_speed applies them (all m/s; one not applied this frame is left out):
//   set           the set speed (the game's cruise speed in cruise mode; in autopilot mode the road's
//                 limit with the player's offset, at most the top speed: autopilot.hpp; else
//                 target_speed_mps)
//   road_limit    the game's speed limit with the tolerated excess (speed_limit_tolerance, margin; not
//                 in autopilot mode, whose set speed is made from the limit)
//   curve         the curve speed from the lane ahead (curve_speed.hpp; ACC with LCC steering)
//   junction      the junction speed cap (junction_turn.hpp; junction_speed_cap)
//   limit_preview a lower speed limit ahead in the lane file (speed_limit_preview.hpp; limit_preview)
//   lane_change_gap the speed that makes a gap behind the vehicle a waiting lane change of the
//                 assistance has little room left for (lane_change_request.hpp gap_speed, S49)
//   conflict      turn_conflicts (docs/43, junction_turn.hpp): a junction turn's Slow, or its creep's speed
//   planner       the planner's speed cap (/ets2/planning/speed_cap: the junction entry's
//                 Slow, approach cap or creep with junction_c9; a value older than 0.5 s is not applied)
//   lane_end      PID: the ramp to the lane's end (the MPC: a stopped virtual car, under leads)
//   stop_line     PID: the ramp to the planner's stop point (the MPC: a virtual car, under leads), or to a
//                 junction turn's wait line where that is nearer (turn_conflicts; Frame::turn_wait)
//   lead          PID: the target lowered for vehicles ahead (lead_selection.hpp)
// The winner: with the PID the lowest cap. With the MPC the ACC's mode decides: following (Follow,
// Stop, Hold, Go) the lead it follows wins ("lead" a vehicle, "lane_end", "stop_line" the virtual
// cars), Emergency is "emergency", Cruise the lowest cap of set to planner. ACC off: "".
// The lead it follows is the one given to it (P1-12, acc_leads.hpp): a stopped one only within
// stopped_lead_range_m (the others "withheld" under leads), a virtual car instead of a nearer vehicle
// when it asks for the lower speed.
#include "acc_mpc.hpp"
#include "curve_lead.hpp"
#include "stop_point.hpp"
#include "stop_reason.hpp"
#include <nlohmann/json.hpp>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace drive_debug {

enum Cap : int {Set,RoadLimit,Curve,Junction,LimitPreview,LaneChangeGap,Conflict,Planner,LaneEnd,StopLine,Lead,cap_count};
inline constexpr std::array<const char*,cap_count> cap_names{"set","road_limit","curve","junction","limit_preview","lane_change_gap","conflict","planner","lane_end","stop_line","lead"};

struct SpeedCaps {
    std::array<double,cap_count> mps;
    SpeedCaps() {mps.fill(std::numeric_limits<double>::infinity());}
    void set(Cap c,double v) {mps[c]=v;}
    bool applied(int c) const {return c>=0 && c<cap_count && std::isfinite(mps[c]);}
    // The lowest applied cap among the first count (the first of equal ones), -1 none.
    int lowest(int count=cap_count) const {
        int best=-1;
        for(int c=0;c<count && c<cap_count;++c) if(applied(c) && (best<0 || mps[c]<mps[best])) best=c;
        return best;
    }
};

enum class LeadKind {None,Vehicle,LaneEnd,StopLine,Curve};
inline LeadKind lead_kind(const std::optional<uint64_t>& id) {
    if(!id) return LeadKind::None;
    if(*id==lane_end_lead_id) return LeadKind::LaneEnd;
    if(*id==stop_point_lead_id) return LeadKind::StopLine;
    if(*id==curve_lead_id) return LeadKind::Curve;
    return LeadKind::Vehicle;
}
inline const char* lead_name(LeadKind k) {
    return k==LeadKind::Vehicle?"lead":k==LeadKind::LaneEnd?"lane_end":k==LeadKind::StopLine?"stop_line":k==LeadKind::Curve?"curve_lead":"";
}
inline const char* acc_mode_name(uint8_t mode) {
    switch(mode) {
    case AccMpc::Off: return "off";case AccMpc::Cruise: return "cruise";case AccMpc::Follow: return "follow";
    case AccMpc::Stop: return "stop";case AccMpc::Hold: return "hold";case AccMpc::Go: return "go";
    case AccMpc::Emergency: return "emergency";default: return "?";
    }
}
inline const char* lcc_status_name(uint8_t status) {
    switch(status) {
    case 0: return "off";case 1: return "mpc";case 2: return "qp_fallback";case 3: return "low_speed";case 4: return "bad_input";default: return "?";
    }
}
inline const char* stop_reason_name(int reason) {return stop_reason::key(reason);}
inline const char* side_name(int side) {return side<0?"left":side>0?"right":"main";}

// The header's rule.
inline std::string winner(const SpeedCaps& caps,bool acc,bool mpc,uint8_t acc_mode,LeadKind lead) {
    if(!acc) return "";
    if(mpc) {
        if(acc_mode==AccMpc::Emergency) return "emergency";
        const bool following=acc_mode==AccMpc::Follow || acc_mode==AccMpc::Stop || acc_mode==AccMpc::Hold || acc_mode==AccMpc::Go;
        if(following && lead!=LeadKind::None) return lead_name(lead);
        const int c=caps.lowest(LaneEnd);
        return c<0?"":cap_names[size_t(c)];
    }
    const int c=caps.lowest();
    return c<0?"":cap_names[size_t(c)];
}

// One control frame's record. NaN, 0 and "" are "not known / none" and left out of the JSON.
struct Frame {
    double t=0;uint64_t sequence=0;int64_t stamp_ns=0;
    unsigned axes=0,taken=0;double cruise_mps=NAN;
    // Longitudinal.
    bool acc=false,mpc=false;double speed=NAN,target=NAN;
    SpeedCaps caps;std::string winner;uint8_t acc_mode=0;
    LeadKind lead=LeadKind::None;
    std::optional<uint64_t> vehicle_id;double vehicle_gap=NAN,vehicle_speed=NAN;  // the nearest vehicle ahead (lead or not)
    double zone_hold_m=NAN,previous_stop_gap=NAN;bool zone_override=false;
    double lane_end_gap=NAN,stop_line_gap=NAN,curve_lead_gap=NAN,curve_lead_speed=NAN;
    // P1-12 (acc_leads.hpp): the range a stopped lead goes to the MPC within, the leads placed but not
    // given for being stopped beyond it, and why drive_speed resumed out of HOLD this frame.
    double stopped_lead_range_m=NAN;bool lane_end_withheld=false,stop_line_withheld=false,vehicle_withheld=false;
    std::string resume;
    double speed_limit_mps=NAN;                  // the game's limit (0 none)
    std::string junction_prefab;double junction_radius_m=NAN,junction_distance_m=NAN;
    double preview_limit_mps=NAN,preview_s=NAN,preview_distance_m=NAN;bool preview_passed=false;
    // Lateral.
    bool lcc=false;std::string steer;   // "mpc" (the generated MPC's output, its status in mpc_status), "baseline", "off"
    int mpc_status=-1;double baseline_wheel_rad=NAN,wheel_rad=NAN;
    bool on_lane=false,settled=false,driver_steering=false;
    double merge_length_m=NAN,merge_left_m=NAN;
    double rig_over_m=NAN;                       // the steered path's bodies over the lane's edges at most (negative: inside)
    std::string wide_turn;bool trailer=false;double hitch_rad=NAN;
    // Turn conflicts (docs/43 C9-5, junction_turn.hpp): the decision's record (null: none), and whether the
    // stop line given is a junction turn's wait line (nearer than the planner's), from the reference point.
    nlohmann::json prediction;bool turn_wait=false;double turn_line_m=NAN;
    // The neural policy (neural_drive, control/neural_drive.hpp): why it drives or not, the answer's age and branch, the controls applied (null: off).
    nlohmann::json neural;
    // The lane change under way or asked (control/lane_change_log.hpp: side, who asked, when asked, turn signal on, lane
    // in use switched; null: none).
    nlohmann::json change_log;
    // The lane in use and the provider's files.
    bool lane=false;long long path_id=0,revision=0;int side=0;std::string end_reason;
    double start_s=NAN,progress_m=NAN,provider_s=NAN,distance_m=NAN,remaining_m=NAN,width_m=NAN;
    std::string lane_problem;   // why there is no lane (find_lane)
    std::string file_problem;   // the followed file's last read did not continue the lane (why), "" it did
    std::array<long long,3> file_path_id{0,0,0};bool files_checked=false;  // left, main, right as seen then (0 none)
    // The lane change and the planner's turn signal.
    int request=0,changing=0;std::string waiting;std::optional<int> planner_signal;
    // The planner's stop point.
    bool stop=false;int stop_reason=0;uint64_t stop_prefab=0;uint32_t stop_number=0;uint64_t stop_path_id=0;
    double stop_s=NAN,stop_ahead_m=NAN,stop_line_m=NAN;bool stop_held=false,stop_on_path=false;
    // The autopilot (autopilot.hpp, P1-15): the limit its set speed came from and where from ("game",
    // "map", "none"), whether the top speed capped it; the start's phase, what it pressed so far, whether
    // the ACC's start was given (and why it waits), the arrival's phase and what the truck stands at (P1-16:
    // the destination stop or the lane's end with its end reason), nobody steering ("coasting", "braking",
    // "stopped"; "" while someone steers).
    bool autopilot=false;double pilot_limit_mps=NAN;std::string pilot_source;bool pilot_capped=false;
    std::string pilot_start,pilot_wait,pilot_arrival,pilot_arrival_at,pilot_unsteered;std::vector<std::string> pilot_steps;bool pilot_started=false;
    // Timing (ms): the last frame's computation, its maximum over the last second, the last record's build, the
    // steered path's last solution (ten a second at most).
    double frame_ms=NAN,frame_ms_max=NAN,debug_ms=NAN,rig_path_ms=NAN;
};

namespace detail {
inline nlohmann::json num(double v,int digits) {
    if(!std::isfinite(v)) return nullptr;
    const double f=std::pow(10.0,digits);return std::round(v*f)/f;
}
inline void put(nlohmann::json& o,const char* key,double v,int digits) {if(std::isfinite(v)) o[key]=num(v,digits);}
inline void put(nlohmann::json& o,const char* key,const std::string& v) {if(!v.empty()) o[key]=v;}
inline std::string hex(uint64_t v) {char text[20];std::snprintf(text,sizeof text,"%llx",static_cast<unsigned long long>(v));return text;}
} // namespace detail

nlohmann::json to_json(const Frame& f);

// The standby's last engage attempt (autopilot mode): what asked for it ("pad LB+RT", "cruise control
// button", "resume after a pause"), the outcome ("engaged", "refused") and why it was refused.
struct EngageAttempt {std::string trigger,result,why;double ago_s=NAN;};

// The standby's record (no session): the game's cruise speed (the engage button) and the last session's
// end; in autopilot mode the pad (connected, its slot), whether the game has a destination (true, false,
// none: no route file) and the last engage attempt.
inline nlohmann::json standby_json(double cruise_mps,const std::string& last_reason,const std::string& last_detail,double since_end_s,
                                   const nlohmann::json& autopilot=nullptr) {
    nlohmann::json out={{"armed",false}};
    detail::put(out,"cruise_mps",cruise_mps,2);
    if(!last_reason.empty()) {
        nlohmann::json end={{"reason",last_reason}};detail::put(end,"detail",last_detail);detail::put(end,"ago_s",since_end_s,1);
        out["last_end"]=std::move(end);
    }
    if(!autopilot.is_null()) out["autopilot"]=autopilot;
    return out;
}
inline nlohmann::json standby_autopilot_json(bool pad_connected,int pad_slot,const std::optional<bool>& destination,const EngageAttempt& attempt) {
    nlohmann::json out={{"pad",pad_connected},{"destination",destination?nlohmann::json(*destination):nlohmann::json(nullptr)}};
    if(pad_connected) out["pad_slot"]=pad_slot;
    if(!attempt.trigger.empty()) {
        nlohmann::json last={{"trigger",attempt.trigger},{"result",attempt.result}};
        detail::put(last,"why",attempt.why);detail::put(last,"ago_s",attempt.ago_s,1);
        out["last_attempt"]=std::move(last);
    }
    return out;
}
// The record at a session end, once.
inline nlohmann::json end_json(double t,const std::string& reason,const std::string& detail) {
    nlohmann::json out={{"armed",false},{"event","disengaged"},{"reason",reason}};
    detail::put(out,"detail",detail);detail::put(out,"t",t,2);
    return out;
}

// A value said in drive.log once it has held for hold_s, so that one that wins for a moment stays in the
// debug topic only; now: say it at once (an emergency). The first value is said too. reset() per session.
struct HeldChange {
    double hold_s=1;
    std::string said,pending;double since=NAN;
    bool update(double t,const std::string& value,bool now=false) {
        if(value==said) {pending.clear();since=NAN;return false;}
        if(value!=pending || !std::isfinite(since)) {pending=value;since=t;}
        if(now || t-since>=hold_s) {said=value;pending.clear();since=NAN;return true;}
        return false;
    }
    void reset() {said.clear();pending.clear();since=NAN;}
};

// The words for the winner in drive.log: "curve 54 km/h", "lead 1234 32 m ahead at 40 km/h", "lane end in
// 25 m", "stop line (traffic light 4cd14de4:1) in 40 m", "emergency (lead 1234 12 m ahead)".
std::string winner_text(const Frame& f);

} // namespace drive_debug
