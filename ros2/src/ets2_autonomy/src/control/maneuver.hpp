#pragma once
// Executes one yard trajectory (C5, docs/42; yard_park or yard_couple): what drive_speed's maneuver mode
// does each control frame (S38, P2-11f; the node is S43's). No ROS. Tracking is control/yard_follow.hpp's
// (direction-wise LQR, steering set at a standstill, stops at segment ends, the replan signal); around
// it this header presses the game controls (DriveCommand's press counters) and decides when to stop.
//
// set(trajectory): a new plan. Empty points: cancel (as C5). While the maneuver waits for a new plan
// (ReplanWait) the next one is a replan (the replan count goes on); otherwise it starts afresh (counts
// reset). An invalid trajectory (validate()) fails the maneuver with the text.
//
// States (state(), the report's "state"):
//   Prepare     standing with the brake held: the engine (below engine_off_rpm 100: press engine, wait
//               for engine_on_rpm 300 within engine_wait_s 5 s; once more, else fail), then the parking
//               brake (on: press parkingbrake, wait for it off brake_wait_s 2 s; once more, else fail;
//               unknown for state_wait_s 1 s: fail).
//   Follow      the follower drives (its phase in the report: align_steer, drive, segment_stop).
//               Speeds (yard_follow.hpp's slow zones): at most 1.5 m/s forward, 1.0 m/s reverse, down to
//               0.3 m/s within the last 3 m of every segment, stopping at its end; no creep in the
//               reference automatic (docs/29), so the pedals hold the speed (CrawlSpeed).
//   Shift       the next segment needs the other gear: below standing_mps (0.05 m/s), brake held, press
//               gearreverse (to reverse: one press shows -1) or gearup (to forward: R -> N -> D, a press
//               per step, gear_settle_s 0.3 s between, docs/29). The displayed gear confirms; no change
//               within gear_wait_s (2 s) of a press: once more; still none: fail. The gear unknown for
//               state_wait_s: fail.
//   ReplanWait  stopped for a new plan (report.replan once standing): the follower's signal (lateral
//               0.7 m, heading 12 deg, hitch error 12 deg, or the final check failed), the hitch angle over
//               hitch_limit_rad (60 deg), or the coupling geometry off (below). At most max_replans (3);
//               the next fails. No new plan within replan_wait_s (30 s): fail.
//   Coupling (goal_kind kingpin). The game's simple coupling (S41, research/job_target 9.6): the fifth
//   wheel within 1.0 m of the kingpin horizontally, below 1 km/h at the press, articulation up to 108 deg;
//   coupled about 3 s after the press. The stack aims closer (the settings below). The last 2 m at 0.2 m/s
//   (couple_slow_m, couple_slow_mps). Within the last attach_watch_m (3 m) of the last reversing segment
//   the fifth wheel's distance ahead of the kingpin along the trailer's yaw is watched (the inputs' fifth
//   wheel and kingpin, else the model's fifth wheel and the trajectory's goal):
//   AttachStop  once that distance less the stopping distance (v attach_stop_lead_s + v^2 / 2
//               attach_decel_mps2) reaches attach_aim_m (0: under the kingpin) with the fifth wheel within
//               attach_press_m beside it, or the trajectory ended: brake to a standstill. Then: coupled
//               already: done; the horizontal distance over attach_press_m (0.5 m): AttachCreep when the
//               fifth wheel is short of the kingpin (ahead at most attach_creep_max_m 1 m, beside within
//               attach_press_m; twice at most), else ReplanWait; the yaw to the trailer over
//               attach_max_yaw_rad (108 deg): ReplanWait; else press attach once the speed stayed below
//               attach_standing_mps (0.2 km/h) for attach_standing_s (0.5 s).
//   Attach      wait attach_wait_s (4 s) for the trailer coupled (input coupled; never pressed while it is
//               coupled: a press then uncouples). Not coupled: AttachStop again (press again);
//               attach_presses (2) at most, else fail. Coupled unknown for state_wait_s: fail.
//   The game's coupling values (S48; JobTarget coupling_*, core 0.71.0, meanings from static analysis,
//   S41: 0 none, 1 uncoupling, 2 uncouple requested, 3 coupled legs down, 4 coupling, 5 coupled), used
//   when coupling_read: coupled = state 5 and trailer.0.connected; attach_disabled: no press, fail after
//   disabled_wait_s (2 s) standing with the reason; not 3, 4 or 5 attach_started_s (1 s) after the press:
//   the press did not start the coupling, approach again (AttachCreep when short, else ReplanWait); 3 or 4
//   at attach_wait_s: wait to twice that (never press while the game couples). Unread: the rules above.
//   AttachCreep reversing at attach_creep_mps (0.15 m/s), the wheel held, until the fifth wheel is within
//               attach_target_m (0.3 m) of the kingpin, under it (attach_aim_m) or attach_overshoot_m past
//               it; then AttachStop.
//   Uncouple    (uncouple(), after Done: the session found the check point in the spot) the company
//               trailer is delivered when its drop ends inside the game's check (S41 9.3): one attach press
//               once standing as above, then uncouple_wait_s (4 s; the legs take 3 s) for
//               coupled false: Done (report uncoupled); still coupled: fail. Not coupled already: Done.
//               coupling_read (S48): detach_disabled: no press, fail after disabled_wait_s; the end is
//               state 0 and connected false (1 or 2 at uncouple_wait_s: wait to twice that).
//   Ending: Stopping (brake to a standstill: stop_brake 0.4 moving, hold_brake 0.3 standing), then
//   Parking (autopilot.hpp's Arrival: standing 1 s, press parkingbrake, wait 3 s for it on, once more),
//   then the final state: Done (the trajectory's end within its tolerances, or coupled), Failed, Aborted
//   (the driver), Cancelled (an empty trajectory or cancel()). park_at_end / park_at_stop (both true):
//   whether Parking runs after Done / after the others.
//   The driver (as drive_speed: any non-zero stick, throttle or brake of the physical controls,
//   DriveState *_manual; the thresholds are settings, 0 = any): abort at once, brake, then the parking
//   brake standing. The driver's brake also makes the relay revoke the pedals (loader 0.44+), so the brake
//   and the parking brake press may not reach the game; drive_speed ends its session then.
//
// It never presses activate (Enter): within 35 m of the chosen spot that starts the game's automatic
// parking (S41 9.2, 9.5). Press counters (output and report): engine, parkingbrake, gearreverse, gearup,
// attach since this object was made; drive_speed adds them to its own counts for DriveCommand (attach_presses,
// parking_brake_presses, gear_reverse_presses, gear_up_presses, engine_presses).
#include "control/autopilot.hpp"
#include "control/rig_model.hpp"
#include "control/trajectory.hpp"
#include "control/yard_follow.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

namespace control {

enum class ManeuverState : std::uint8_t {
    Idle=0,Prepare=1,Follow=2,Shift=3,AttachStop=4,Attach=5,AttachCreep=6,ReplanWait=7,Stopping=8,Parking=9,
    Done=10,Failed=11,Aborted=12,Cancelled=13,Uncouple=14
};
inline const char* to_string(ManeuverState s) {
    switch(s) {
    case ManeuverState::Idle: return "idle";
    case ManeuverState::Prepare: return "prepare";
    case ManeuverState::Follow: return "follow";
    case ManeuverState::Shift: return "shift";
    case ManeuverState::AttachStop: return "attach_stop";
    case ManeuverState::Attach: return "attach";
    case ManeuverState::AttachCreep: return "attach_creep";
    case ManeuverState::ReplanWait: return "replan_wait";
    case ManeuverState::Stopping: return "stopping";
    case ManeuverState::Parking: return "parking";
    case ManeuverState::Done: return "done";
    case ManeuverState::Failed: return "failed";
    case ManeuverState::Aborted: return "aborted";
    case ManeuverState::Cancelled: return "cancelled";
    case ManeuverState::Uncouple: return "uncouple";
    }
    return "?";
}
inline ManeuverState maneuver_state_from(const std::string& s) {
    for(int k=0;k<=14;++k) if(s==to_string(ManeuverState(k))) return ManeuverState(k);
    return ManeuverState::Idle;
}
inline bool maneuver_final(ManeuverState s) {return s==ManeuverState::Done || s==ManeuverState::Failed || s==ManeuverState::Aborted || s==ManeuverState::Cancelled;}

inline YardFollowSettings maneuver_follow_settings() {
    YardFollowSettings f;
    f.v_forward_mps=1.5;f.v_reverse_mps=1.0;f.approach_m=3;f.approach_mps=.3;
    return f;
}

struct ManeuverSettings {
    YardFollowSettings follow=maneuver_follow_settings();
    double standing_mps=.05;
    double hold_brake=.3,stop_brake=.4;
    // Gear (docs/29: gearreverse once shows -1; gearup twice R -> N -> D).
    double gear_wait_s=2,gear_settle_s=.3;int gear_retries=1;
    double state_wait_s=1;                   // gear, parking brake or coupling unknown this long: fail
    // Engine and parking brake before driving (as autopilot.hpp's StartSequence).
    double engine_off_rpm=100,engine_on_rpm=300,engine_wait_s=5,brake_wait_s=2;int presses=2;
    // Deviations.
    int max_replans=3;double replan_wait_s=30;double hitch_limit_rad=60*std::numbers::pi/180;
    // Coupling (the header's rule; S41's proposal: aim within 0.3 m, align again over 0.5 m).
    double couple_slow_m=2,couple_slow_mps=.2,attach_watch_m=3;
    double attach_aim_m=0,attach_target_m=.3,attach_press_m=.5,attach_creep_max_m=1.0;
    double attach_max_yaw_rad=108*std::numbers::pi/180;
    double attach_standing_mps=.2/3.6,attach_standing_s=.5;
    double attach_stop_lead_s=.15,attach_decel_mps2=1.5;
    double attach_wait_s=4,attach_creep_mps=.15,attach_overshoot_m=.3;int attach_presses=2;
    double uncouple_wait_s=4;
    double attach_started_s=1.0,disabled_wait_s=2;   // the game's coupling values (S48, the header)
    // The end.
    bool park_at_end=true,park_at_stop=true;
    // The gear wanted after Done or Cancelled (+1 forward, -1 reverse, 0 as it is): shifted standing as between
    // segments, before parking; a shift that fails ends Failed.
    int end_gear=0;
    ::autopilot::ArrivalSettings parking;      // hold 1 s, wait 3 s, 2 presses
    // The driver: |stick|, throttle, brake above these abort (0: any non-zero, as drive_speed).
    double driver_stick=0,driver_throttle=0,driver_brake=0;
};

struct ManeuverInput {
    double t_s=0;                            // monotonic s
    double x_m=0,y_m=0,yaw_rad=0;            // base_link, world
    double speed_mps=0;                      // signed along the nose (reversing < 0)
    double steer_applied=0;                  // applied steering unit, left +
    bool gear_known=false;int gear_displayed=0;   // displayed gear: R < 0, N 0, D > 0
    double hitch_rad=std::numeric_limits<double>::quiet_NaN();  // tractor - trailer yaw; NaN without a trailer
    std::optional<bool> coupled;             // SDK trailer.0.connected; none unknown
    std::optional<bool> parking_brake;       // none unknown
    double engine_rpm=std::numeric_limits<double>::quiet_NaN();
    // Coupling geometry (world); NaN: the model's fifth wheel, the trajectory's goal.
    double fifth_wheel_x_m=std::numeric_limits<double>::quiet_NaN(),fifth_wheel_y_m=std::numeric_limits<double>::quiet_NaN();
    double kingpin_x_m=std::numeric_limits<double>::quiet_NaN(),kingpin_y_m=std::numeric_limits<double>::quiet_NaN(),kingpin_yaw_rad=std::numeric_limits<double>::quiet_NaN();
    // The driver's physical controls (DriveState steering_manual, throttle_manual, brake_manual).
    double driver_stick=0,driver_throttle=0,driver_brake=0;
    // The game's coupling values (JobTarget, core 0.71.0; S48, the header); coupling_read false: unread.
    bool coupling_read=false;std::uint32_t coupling_state=0xFFFFFFFFu;bool attach_disabled=false,detach_disabled=false;
};

// What the session (or another node) needs to know; to_json / from_json carry it over a string topic.
struct ManeuverReport {
    std::uint64_t plan_id=0;
    int source=0;                            // the trajectory's source (1 yard_park, 2 yard_couple)
    ManeuverState state=ManeuverState::Idle;
    std::string reason;                      // why it ended or waits
    bool replan=false;                       // standing, a new plan wanted
    int replans=0,attach_tries=0;
    bool parked=false;                       // the parking brake came on at the end
    bool uncoupled=false;                    // uncouple(): the trailer came off
    std::string phase;                       // the follower's phase
    std::size_t segment=0,segments=0;int cusps=0;
    double lateral_m=0,yaw_error_rad=0,hitch_error_rad=0,remaining_m=0;
    double end_long_m=std::numeric_limits<double>::quiet_NaN(),end_lat_m=std::numeric_limits<double>::quiet_NaN(),end_yaw_rad=std::numeric_limits<double>::quiet_NaN();
    double attach_ahead_m=std::numeric_limits<double>::quiet_NaN(),attach_lateral_m=std::numeric_limits<double>::quiet_NaN(),attach_yaw_rad=std::numeric_limits<double>::quiet_NaN();
    std::uint32_t engine_presses=0,parking_brake_presses=0,gear_reverse_presses=0,gear_up_presses=0,attach_presses=0;
};
inline nlohmann::json to_json(const ManeuverReport& r) {
    const auto num=[](double v) {return std::isfinite(v)?nlohmann::json(v):nlohmann::json(nullptr);};
    return {{"plan_id",r.plan_id},{"source",r.source},{"state",to_string(r.state)},{"reason",r.reason},{"replan",r.replan},{"replans",r.replans},
            {"attach_tries",r.attach_tries},{"parked",r.parked},{"uncoupled",r.uncoupled},{"phase",r.phase},{"segment",r.segment},{"segments",r.segments},{"cusps",r.cusps},
            {"lateral_m",num(r.lateral_m)},{"yaw_error_rad",num(r.yaw_error_rad)},{"hitch_error_rad",num(r.hitch_error_rad)},{"remaining_m",num(r.remaining_m)},
            {"end_long_m",num(r.end_long_m)},{"end_lat_m",num(r.end_lat_m)},{"end_yaw_rad",num(r.end_yaw_rad)},
            {"attach_ahead_m",num(r.attach_ahead_m)},{"attach_lateral_m",num(r.attach_lateral_m)},{"attach_yaw_rad",num(r.attach_yaw_rad)},
            {"presses",{{"engine",r.engine_presses},{"parking_brake",r.parking_brake_presses},{"gear_reverse",r.gear_reverse_presses},
                        {"gear_up",r.gear_up_presses},{"attach",r.attach_presses}}}};
}
inline ManeuverReport maneuver_report_from_json(const nlohmann::json& j) {
    ManeuverReport r;
    const auto num=[&](const char* k) {const auto it=j.find(k);return it!=j.end() && it->is_number()?it->get<double>():std::numeric_limits<double>::quiet_NaN();};
    r.plan_id=j.value("plan_id",std::uint64_t{0});r.source=j.value("source",0);r.state=maneuver_state_from(j.value("state",""));
    r.reason=j.value("reason","");r.replan=j.value("replan",false);r.replans=j.value("replans",0);r.attach_tries=j.value("attach_tries",0);
    r.parked=j.value("parked",false);r.uncoupled=j.value("uncoupled",false);r.phase=j.value("phase","");r.segment=j.value("segment",std::size_t{0});r.segments=j.value("segments",std::size_t{0});
    r.cusps=j.value("cusps",0);
    r.lateral_m=num("lateral_m");r.yaw_error_rad=num("yaw_error_rad");r.hitch_error_rad=num("hitch_error_rad");r.remaining_m=num("remaining_m");
    r.end_long_m=num("end_long_m");r.end_lat_m=num("end_lat_m");r.end_yaw_rad=num("end_yaw_rad");
    r.attach_ahead_m=num("attach_ahead_m");r.attach_lateral_m=num("attach_lateral_m");r.attach_yaw_rad=num("attach_yaw_rad");
    if(const auto p=j.find("presses");p!=j.end() && p->is_object()) {
        r.engine_presses=p->value("engine",0u);r.parking_brake_presses=p->value("parking_brake",0u);r.gear_reverse_presses=p->value("gear_reverse",0u);
        r.gear_up_presses=p->value("gear_up",0u);r.attach_presses=p->value("attach",0u);
    }
    return r;
}

struct ManeuverOutput {
    ManeuverState state=ManeuverState::Idle;
    bool active=false;                       // the maneuver controls the truck this frame (not idle, not final)
    double front_rad=0;                      // desired front angle
    double steer_unit=0;                     // front_rad / front_per_unit within the lock: VirtualEps's desired value
    double throttle=0,brake=0;
    bool replan=false;                       // standing, a new plan wanted
    YardFollowOutput follow;                 // the follower's output this frame (Follow and Shift)
    std::uint32_t engine_presses=0,parking_brake_presses=0,gear_reverse_presses=0,gear_up_presses=0,attach_presses=0;
    std::vector<std::string> log;            // what happened this frame (drive.log)
};

class Maneuver {
public:
    explicit Maneuver(const RigModel& model,const ManeuverSettings& settings={}):m_(model),s_(settings),follower_(model,settings.follow),crawl_(settings.follow.crawl) {}

    // The header's rule. Returns validate()'s text when the trajectory is refused ("" when taken).
    std::string set(const Trajectory& t) {
        if(t.points.empty()) {cancel("the trajectory was cancelled");return {};}
        if(auto problem=validate(t);!problem.empty()) {
            if(controlling()) {end_=ManeuverState::Idle;end_with(ManeuverState::Failed,"trajectory refused: "+problem);}
            else {state_=ManeuverState::Failed;reason_="trajectory refused: "+problem;log_.push_back("Maneuver: "+reason_);}
            return problem;
        }
        const bool replan=state_==ManeuverState::ReplanWait && t.source==t_.source;
        if(!replan) {replans_=0;attach_tries_=0;parked_=false;}
        auto fs=s_.follow;
        kingpin_=t.goal_kind==TrajectoryGoal::Kingpin;
        if(kingpin_) {fs.final_slow_m=s_.couple_slow_m;fs.final_slow_mps=s_.couple_slow_mps;}
        follower_=YardFollower(m_,fs);
        follower_.set(t);
        t_=t;
        reason_.clear();end_=ManeuverState::Idle;shift_={};unknown_since_=-1;prep_={};last_={};geo_={};last_creep_t_=-1;
        still_since_=-1;creeps_=0;uncoupled_=false;disabled_since_=-1;started_=false;
        state_=ManeuverState::Prepare;since_=-1;
        log_.push_back(std::string("Maneuver: plan ")+std::to_string(t.plan_id)+(replan?" (replan "+std::to_string(replans_)+")":"")+", "+
                       std::to_string(follower_.segment_count())+" segment(s)");
        return {};
    }
    // Stop, set the parking brake, end Cancelled (an empty trajectory does the same).
    void cancel(const std::string& why) {if(controlling()) end_with(ManeuverState::Cancelled,why);}
    // After Done: drop the trailer (the header's Uncouple). False (nothing done) in any other state.
    bool uncouple(const std::string& why) {
        if(state_!=ManeuverState::Done) return false;
        state_=ManeuverState::Uncouple;end_=ManeuverState::Idle;reason_=why;since_=-1;still_since_=-1;unknown_since_=-1;uncoupled_=false;disabled_since_=-1;
        log_.push_back("Maneuver: dropping the trailer ("+why+")");
        return true;
    }
    // Back to Idle (after a final state; drive_speed leaving its maneuver mode).
    void reset() {state_=ManeuverState::Idle;t_=Trajectory{};follower_.clear();reason_.clear();}

    ManeuverState state() const {return state_;}
    const std::string& reason() const {return reason_;}
    const Trajectory& trajectory() const {return t_;}
    int replans() const {return replans_;}
    bool controlling() const {return state_!=ManeuverState::Idle && !maneuver_final(state_);}

    ManeuverOutput update(const ManeuverInput& in) {
        ManeuverOutput o;
        o.log.swap(log_);
        const double t=in.t_s;
        const bool standing=std::abs(in.speed_mps)<s_.standing_mps;
        o.front_rad=in.steer_applied*m_.front_per_unit;
        last_in_=in;
        // The driver.
        if(controlling() && end_==ManeuverState::Idle) {
            std::string who;
            if(std::isfinite(in.driver_stick) && std::abs(in.driver_stick)>s_.driver_stick) who="stick";
            else if(std::isfinite(in.driver_throttle) && in.driver_throttle>s_.driver_throttle) who="throttle";
            else if(std::isfinite(in.driver_brake) && in.driver_brake>s_.driver_brake) who="brake";
            if(!who.empty()) end_with(ManeuverState::Aborted,"the driver's "+who);
        }
        switch(state_) {
        case ManeuverState::Idle:
            break;
        case ManeuverState::Done:case ManeuverState::Failed:case ManeuverState::Aborted:case ManeuverState::Cancelled:
            o.brake=s_.hold_brake;
            break;
        case ManeuverState::Prepare:
            o.brake=s_.hold_brake;
            prepare(in,standing);
            break;
        case ManeuverState::Follow:case ManeuverState::Shift:
            follow(in,standing,o);
            break;
        case ManeuverState::AttachStop:
            o.brake=standing?s_.hold_brake:s_.stop_brake;
            attach_stop(in,standing);
            break;
        case ManeuverState::Attach:
            o.brake=s_.hold_brake;
            attach(in);
            break;
        case ManeuverState::AttachCreep:
            creep(in,o);
            break;
        case ManeuverState::Uncouple:
            o.brake=s_.hold_brake;
            drop(in);
            break;
        case ManeuverState::ReplanWait:
            o.brake=standing?s_.hold_brake:s_.stop_brake;
            o.replan=standing;
            if(since_<0) since_=t;
            if(t-since_>s_.replan_wait_s) end_with(ManeuverState::Failed,"no new plan within "+std::to_string(int(s_.replan_wait_s))+" s");
            break;
        case ManeuverState::Stopping:case ManeuverState::Parking:
            o.brake=standing?s_.hold_brake:s_.stop_brake;
            ending(in,standing);
            break;
        }
        if(state_==ManeuverState::Stopping || state_==ManeuverState::Parking || maneuver_final(state_)) {o.throttle=0;o.brake=std::max(o.brake,standing?s_.hold_brake:s_.stop_brake);}
        if(state_==ManeuverState::Idle) {o.throttle=0;o.brake=0;}
        o.state=state_;o.active=controlling();
        o.steer_unit=std::clamp(o.front_rad/m_.front_per_unit,-m_.applied_max,m_.applied_max);
        o.engine_presses=engine_presses_;o.parking_brake_presses=parking_brake_presses_;o.gear_reverse_presses=gear_reverse_presses_;
        o.gear_up_presses=gear_up_presses_;o.attach_presses=attach_presses_;
        for(auto& l:log_) o.log.push_back(std::move(l));
        log_.clear();
        if(o.follow.phase!=YardPhase::Idle) last_=o.follow;
        return o;
    }

    ManeuverReport report() const {
        ManeuverReport r;
        r.plan_id=t_.plan_id;r.source=int(t_.source);r.state=state_;r.reason=reason_;
        r.replan=state_==ManeuverState::ReplanWait && std::abs(last_in_.speed_mps)<s_.standing_mps;
        r.replans=replans_;r.attach_tries=attach_tries_;r.parked=parked_;r.uncoupled=uncoupled_;
        r.phase=to_string(last_.phase);r.segment=last_.segment;r.segments=follower_.segment_count();r.cusps=last_.cusps;
        r.lateral_m=last_.lateral_m;r.yaw_error_rad=last_.yaw_error_rad;r.hitch_error_rad=last_.hitch_error_rad;r.remaining_m=last_.remaining_m;
        r.end_long_m=last_.end_long_m;r.end_lat_m=last_.end_lat_m;r.end_yaw_rad=last_.end_yaw_rad;
        r.attach_ahead_m=geo_.ahead;r.attach_lateral_m=geo_.lateral;r.attach_yaw_rad=geo_.yaw;
        r.engine_presses=engine_presses_;r.parking_brake_presses=parking_brake_presses_;r.gear_reverse_presses=gear_reverse_presses_;
        r.gear_up_presses=gear_up_presses_;r.attach_presses=attach_presses_;
        return r;
    }

    // The fifth wheel against the kingpin: ahead along the trailer's yaw (+: not yet under it), left of
    // that axis, tractor yaw - trailer yaw; distance() the horizontal distance (the game's check).
    struct CoupleGeometry {
        double ahead=std::numeric_limits<double>::quiet_NaN(),lateral=std::numeric_limits<double>::quiet_NaN(),yaw=std::numeric_limits<double>::quiet_NaN();
        double distance() const {return std::hypot(ahead,lateral);}
    };
    CoupleGeometry couple_geometry(const ManeuverInput& in) const {
        CoupleGeometry g;
        const auto& model=follower_.model();
        double fx=in.fifth_wheel_x_m,fy=in.fifth_wheel_y_m;
        if(!std::isfinite(fx) || !std::isfinite(fy)) {
            const double b=model.fifth_wheel_behind_base_m();
            fx=in.x_m-b*std::cos(in.yaw_rad);fy=in.y_m-b*std::sin(in.yaw_rad);
        }
        double kx=in.kingpin_x_m,ky=in.kingpin_y_m,kyaw=in.kingpin_yaw_rad;
        if(!std::isfinite(kx) || !std::isfinite(ky)) {kx=t_.goal_x_m;ky=t_.goal_y_m;}
        if(!std::isfinite(kyaw)) kyaw=t_.goal_yaw_rad;
        if(!std::isfinite(kx) || !std::isfinite(ky) || !std::isfinite(kyaw)) return g;
        const double ux=std::cos(kyaw),uy=std::sin(kyaw);
        g.ahead=(fx-kx)*ux+(fy-ky)*uy;g.lateral=-(fx-kx)*uy+(fy-ky)*ux;g.yaw=wrap_angle(in.yaw_rad-kyaw);
        return g;
    }

private:
    void end_with(ManeuverState final_state,const std::string& why) {
        if(end_!=ManeuverState::Idle) return;   // already ending
        end_=final_state;reason_=why;state_=ManeuverState::Stopping;since_=-1;
        log_.push_back(std::string("Maneuver ")+to_string(final_state)+": "+why);
    }
    void fail(const std::string& why) {end_with(ManeuverState::Failed,why);}
    void to_replan(const std::string& why) {
        ++replans_;
        if(replans_>s_.max_replans) {fail("still off after "+std::to_string(s_.max_replans)+" replans ("+why+")");return;}
        state_=ManeuverState::ReplanWait;since_=-1;reason_=why;
        log_.push_back("Maneuver: stop and plan again ("+why+"), replan "+std::to_string(replans_));
    }

    void prepare(const ManeuverInput& in,bool standing) {
        const double t=in.t_s;
        if(!standing) return;
        // The engine.
        if(!prep_.engine_done) {
            const bool off=std::isfinite(in.engine_rpm) && in.engine_rpm<s_.engine_off_rpm;
            if(!prep_.engine_tries) {
                if(!off) {prep_.engine_done=true;}
                else {++engine_presses_;++prep_.engine_tries;prep_.at=t;log_.push_back("Maneuver: the engine is off: pressing engine");return;}
            } else {
                if(std::isfinite(in.engine_rpm) && in.engine_rpm>=s_.engine_on_rpm) {prep_.engine_done=true;log_.push_back("Maneuver: the engine runs");}
                else if(t-prep_.at>s_.engine_wait_s) {
                    if(prep_.engine_tries>=s_.presses) {fail("the engine did not start after "+std::to_string(prep_.engine_tries)+" engine presses");return;}
                    ++engine_presses_;++prep_.engine_tries;prep_.at=t;log_.push_back("Maneuver: the engine did not start: pressing engine again");return;
                } else return;
            }
        }
        // The parking brake.
        if(!in.parking_brake) {
            if(unknown_since_<0) unknown_since_=t;
            if(t-unknown_since_>s_.state_wait_s) fail("the parking brake's state is unknown");
            return;
        }
        unknown_since_=-1;
        if(*in.parking_brake) {
            if(!prep_.brake_tries || t-prep_.at>s_.brake_wait_s) {
                if(prep_.brake_tries>=s_.presses) {fail("the parking brake is still on after "+std::to_string(prep_.brake_tries)+" parkingbrake presses");return;}
                ++parking_brake_presses_;++prep_.brake_tries;prep_.at=t;
                log_.push_back(prep_.brake_tries==1?"Maneuver: releasing the parking brake":"Maneuver: the parking brake is still on: pressing parkingbrake again");
            }
            return;
        }
        state_=ManeuverState::Follow;
    }

    void follow(const ManeuverInput& in,bool standing,ManeuverOutput& o) {
        YardFollowInput fi;
        fi.t_s=in.t_s;fi.x_m=in.x_m;fi.y_m=in.y_m;fi.yaw_rad=in.yaw_rad;fi.hitch_rad=in.hitch_rad;fi.speed_mps=in.speed_mps;fi.steer_applied=in.steer_applied;
        fi.gear=in.gear_known?(in.gear_displayed>0?1:in.gear_displayed<0?-1:0):0;
        const auto f=follower_.update(fi);
        o.follow=f;o.front_rad=f.front_rad;o.throttle=f.throttle;o.brake=f.brake;
        state_=ManeuverState::Follow;
        switch(f.phase) {
        case YardPhase::ChangeGear:
            state_=ManeuverState::Shift;
            o.throttle=0;o.brake=std::max(o.brake,s_.hold_brake);
            shift(in,f.direction,standing);
            return;
        case YardPhase::Replan:
            o.throttle=0;o.brake=standing?s_.hold_brake:s_.stop_brake;
            // Coupling: the trajectory's end missed the fifth-wheel-on-kingpin check; the attach window decides.
            if(kingpin_ && f.reason==YardReplanReason::FinalError) {state_=ManeuverState::AttachStop;return;}
            if(f.standing || standing) to_replan(std::string("the follower: ")+to_string(f.reason));
            return;
        case YardPhase::Done:
            if(kingpin_) {state_=ManeuverState::AttachStop;return;}
            end_with(ManeuverState::Done,"at the goal");
            return;
        default:
            break;
        }
        shift_={};unknown_since_=-1;
        if(f.phase==YardPhase::Drive && std::isfinite(in.hitch_rad) && std::isfinite(t_.points.front().hitch_rad) && std::abs(in.hitch_rad)>s_.hitch_limit_rad) {
            o.throttle=0;o.brake=s_.stop_brake;
            to_replan("hitch angle "+std::to_string(int(std::lround(std::abs(in.hitch_rad)*180/std::numbers::pi)))+" deg");
            return;
        }
        // Coupling: the fifth wheel near the kingpin at the end of the last reversing segment.
        if(kingpin_ && f.direction<0 && f.segment+1==follower_.segment_count() && (f.phase==YardPhase::Drive || f.phase==YardPhase::SegmentStop) &&
           f.remaining_m<=s_.attach_watch_m) {
            geo_=couple_geometry(in);
            const double v=std::abs(in.speed_mps);
            if(std::isfinite(geo_.ahead) && std::abs(geo_.lateral)<=s_.attach_press_m && geo_.ahead-v*s_.attach_stop_lead_s-v*v/(2*s_.attach_decel_mps2)<=s_.attach_aim_m) {
                state_=ManeuverState::AttachStop;o.throttle=0;o.brake=s_.stop_brake;
                log_.push_back("Maneuver: fifth wheel "+fmt(geo_.ahead)+" m ahead of the kingpin: stopping to couple");
            }
        }
    }

    void shift(const ManeuverInput& in,int need,bool standing) {
        const double t=in.t_s;
        if(!in.gear_known) {
            if(unknown_since_<0) unknown_since_=t;
            if(t-unknown_since_>s_.state_wait_s) fail("the gear is unknown");
            return;
        }
        unknown_since_=-1;
        const int cur=in.gear_displayed>0?1:in.gear_displayed<0?-1:0;
        if(cur==need) {shift_={};return;}
        if(!standing) return;
        const auto press=[&] {
            if(need<0) ++gear_reverse_presses_;else ++gear_up_presses_;
            log_.push_back(std::string("Maneuver: gear ")+std::to_string(in.gear_displayed)+": pressing "+(need<0?"gearreverse":"gearup"));
        };
        if(!shift_.pressed) {press();shift_={true,t,cur,1,std::numeric_limits<double>::quiet_NaN()};return;}
        if(cur!=shift_.from) {                          // a step on the way (R -> N): settle, then the next press
            if(!std::isfinite(shift_.changed_at)) shift_.changed_at=t;
            if(t-shift_.changed_at<s_.gear_settle_s) return;
            press();shift_={true,t,cur,1,std::numeric_limits<double>::quiet_NaN()};return;
        }
        if(t-shift_.at<s_.gear_wait_s) return;
        if(shift_.tries>s_.gear_retries) {
            fail(std::string("the gear stays ")+std::to_string(in.gear_displayed)+" after "+std::to_string(shift_.tries)+" "+(need<0?"gearreverse":"gearup")+" presses");
            return;
        }
        press();++shift_.tries;shift_.at=t;
    }

    // The speed below attach_standing_mps for attach_standing_s (the press's condition).
    bool slow_enough(const ManeuverInput& in) {
        if(!(std::abs(in.speed_mps)<s_.attach_standing_mps)) {still_since_=-1;return false;}
        if(still_since_<0) still_since_=in.t_s;
        return in.t_s-still_since_>=s_.attach_standing_s;
    }
    static const char* coupling_text(std::uint32_t c) {
        switch(c) {case 0: return "none";case 1: return "uncoupling";case 2: return "uncouple requested";case 3: return "coupled, legs down";
                   case 4: return "coupling";case 5: return "coupled";}
        return "unknown";
    }
    // Coupled (the header): with the game's values state 5 and trailer.0.connected, else connected.
    static bool fully_coupled(const ManeuverInput& in) {
        if(in.coupling_read) return in.coupling_state==5 && in.coupled && *in.coupled;
        return in.coupled && *in.coupled;
    }
    // The game couples or uncouples now (never press then).
    static bool coupling_busy(const ManeuverInput& in) {
        return in.coupling_read && in.coupling_state>=1 && in.coupling_state<=4;
    }
    // A press the game disables: wait disabled_wait_s standing, then fail with the reason. True: do not press.
    bool disabled(const ManeuverInput& in,bool is_disabled,const char* what) {
        if(!in.coupling_read || !is_disabled) {disabled_since_=-1;return false;}
        if(disabled_since_<0) {disabled_since_=in.t_s;log_.push_back(std::string("Maneuver: the game disables ")+what+" (JobTarget "+what+"_disabled): not pressing");}
        if(in.t_s-disabled_since_>s_.disabled_wait_s) fail(std::string("the game disables ")+what+" ("+what+"_disabled for "+fmt(s_.disabled_wait_s)+" s)");
        return true;
    }
    bool coupled_known(const ManeuverInput& in) {
        if(in.coupled) {unknown_since_=-1;return true;}
        if(unknown_since_<0) unknown_since_=in.t_s;
        if(in.t_s-unknown_since_>s_.state_wait_s) fail("the coupling state is unknown");
        return false;
    }
    std::string where() const {
        return fmt(geo_.distance())+" m from the kingpin ("+fmt(geo_.ahead)+" m ahead, "+fmt(geo_.lateral)+" m beside, "+fmt(geo_.yaw*180/std::numbers::pi)+" deg)";
    }

    void attach_stop(const ManeuverInput& in,bool standing) {
        geo_=couple_geometry(in);
        if(!standing) {still_since_=-1;return;}
        if(fully_coupled(in)) {end_with(ManeuverState::Done,in.coupling_read?"coupled (coupling state 5, connected)":"coupled");return;}
        if(!std::isfinite(geo_.ahead)) {fail("no kingpin to couple to");return;}
        if(geo_.distance()>s_.attach_press_m) {
            if(geo_.ahead>s_.attach_aim_m && geo_.ahead<=s_.attach_creep_max_m && std::abs(geo_.lateral)<=s_.attach_press_m && creeps_<2) {
                ++creeps_;state_=ManeuverState::AttachCreep;crawl_.reset();last_creep_t_=-1;
                log_.push_back("Maneuver: fifth wheel "+where()+": reversing closer");
                return;
            }
            to_replan("fifth wheel "+where());
            return;
        }
        if(std::abs(geo_.yaw)>s_.attach_max_yaw_rad) {to_replan("fifth wheel "+where());return;}
        if(!coupled_known(in) || !slow_enough(in)) return;
        if(disabled(in,in.attach_disabled,"attach")) return;
        if(coupling_busy(in) || (in.coupled && *in.coupled)) {   // the game couples (or connected without state 5): wait, no press
            if(in.t_s-still_since_>2*s_.attach_wait_s) fail("coupling state "+std::string(coupling_text(in.coupling_state))+", connected "+(in.coupled && *in.coupled?"true":"false")+
                                                           " for "+fmt(2*s_.attach_wait_s)+" s before the press");
            return;
        }
        ++attach_presses_;++attach_tries_;since_=in.t_s;started_=false;state_=ManeuverState::Attach;
        log_.push_back("Maneuver: pressing attach ("+std::to_string(attach_tries_)+"), fifth wheel "+where()+
                       (in.coupling_read?std::string(", coupling state ")+coupling_text(in.coupling_state):std::string()));
    }

    void attach(const ManeuverInput& in) {
        geo_=couple_geometry(in);
        if(fully_coupled(in)) {
            log_.push_back(in.coupling_read?"Maneuver: coupled (coupling state 5, connected)":"Maneuver: coupled");
            end_with(ManeuverState::Done,in.coupling_read?"coupled (coupling state 5, connected)":"coupled");return;
        }
        if(in.coupling_read) {
            const bool going=in.coupling_state==3 || in.coupling_state==4;
            if(going && !started_) {started_=true;log_.push_back(std::string("Maneuver: the game couples (")+coupling_text(in.coupling_state)+")");}
            if(!started_ && in.t_s-since_>=s_.attach_started_s) {
                // The press started nothing: approach again (closer when short of the kingpin, else a new plan).
                const std::string why="coupling state "+std::string(coupling_text(in.coupling_state))+" "+fmt(s_.attach_started_s)+" s after the attach press, fifth wheel "+where();
                if(attach_tries_>=s_.attach_presses) {fail("not coupling after "+std::to_string(attach_tries_)+" attach presses ("+why+")");return;}
                if(geo_.ahead>s_.attach_target_m && geo_.ahead<=s_.attach_creep_max_m && std::abs(geo_.lateral)<=s_.attach_press_m && creeps_<2) {
                    ++creeps_;state_=ManeuverState::AttachCreep;crawl_.reset();last_creep_t_=-1;still_since_=-1;
                    log_.push_back("Maneuver: "+why+": reversing closer");
                    return;
                }
                to_replan(why);
                return;
            }
            if(going && in.t_s-since_<2*s_.attach_wait_s) return;   // the game still couples: no press now
        }
        if(in.t_s-since_<s_.attach_wait_s) return;
        if(attach_tries_>=s_.attach_presses) {fail("not coupled after "+std::to_string(attach_tries_)+" attach presses (fifth wheel "+where()+")");return;}
        state_=ManeuverState::AttachStop;still_since_=-1;
        log_.push_back("Maneuver: not coupled "+fmt(in.t_s-since_)+" s after the press"+(in.coupling_read?std::string(" (coupling state ")+coupling_text(in.coupling_state)+")":std::string())+": pressing again");
    }

    void drop(const ManeuverInput& in) {
        if(!coupled_known(in)) return;
        const bool off=!*in.coupled && (!in.coupling_read || in.coupling_state==0);   // the header: state 0 and connected false
        if(since_<0) {
            if(off) {uncoupled_=true;end_=ManeuverState::Done;reason_="not coupled: nothing to drop";finish();return;}
            if(!slow_enough(in)) return;
            if(disabled(in,in.detach_disabled,"detach")) return;
            if(coupling_busy(in)) {   // the game couples or uncouples: wait, no press
                if(in.t_s-still_since_>2*s_.uncouple_wait_s) fail("coupling state "+std::string(coupling_text(in.coupling_state))+" for "+fmt(2*s_.uncouple_wait_s)+" s before the drop's press");
                return;
            }
            ++attach_presses_;since_=in.t_s;
            log_.push_back("Maneuver: pressing attach to drop the trailer"+(in.coupling_read?std::string(" (coupling state ")+coupling_text(in.coupling_state)+")":std::string()));
            return;
        }
        if(off) {uncoupled_=true;end_=ManeuverState::Done;reason_=in.coupling_read?"uncoupled (coupling state none, connected false)":"uncoupled";finish();return;}
        const bool going=in.coupling_read && (in.coupling_state==1 || in.coupling_state==2 || !*in.coupled);
        if(in.t_s-since_>(going?2:1)*s_.uncouple_wait_s)
            fail("still coupled "+fmt(in.t_s-since_)+" s after the attach press"+(in.coupling_read?std::string(" (coupling state ")+coupling_text(in.coupling_state)+", connected "+(*in.coupled?"true":"false")+")":std::string()));
    }

    void creep(const ManeuverInput& in,ManeuverOutput& o) {
        geo_=couple_geometry(in);
        o.front_rad=in.steer_applied*m_.front_per_unit;   // the wheel held
        if(!in.gear_known || in.gear_displayed>=0) {o.brake=s_.stop_brake;fail("not in reverse while creeping to the kingpin");return;}
        const double v=std::abs(in.speed_mps);
        if(!std::isfinite(geo_.ahead) || geo_.ahead-v*s_.attach_stop_lead_s-v*v/(2*s_.attach_decel_mps2)<=s_.attach_aim_m ||
           geo_.distance()-v*s_.attach_stop_lead_s<=s_.attach_target_m || geo_.ahead<-s_.attach_overshoot_m) {
            state_=ManeuverState::AttachStop;o.throttle=0;o.brake=s_.stop_brake;return;
        }
        const double dt=last_creep_t_<0?.02:std::clamp(in.t_s-last_creep_t_,0.0,.1);
        last_creep_t_=in.t_s;
        const auto p=crawl_.update(s_.attach_creep_mps,0,-in.speed_mps,dt);
        o.throttle=p.throttle;o.brake=p.brake;
    }

    void ending(const ManeuverInput& in,bool standing) {
        const bool park=end_==ManeuverState::Done?s_.park_at_end:s_.park_at_stop;
        if(state_==ManeuverState::Stopping) {
            if(!standing) return;
            if(s_.end_gear!=0 && (end_==ManeuverState::Done || end_==ManeuverState::Cancelled)) {
                const int cur=in.gear_displayed>0?1:in.gear_displayed<0?-1:0;
                if(!in.gear_known || cur!=s_.end_gear) {
                    const auto ending_as=end_;
                    end_=ManeuverState::Idle;
                    shift(in,s_.end_gear,standing);
                    if(end_==ManeuverState::Idle) end_=ending_as;
                    return;
                }
            }
            if(!park) {finish();return;}
            state_=ManeuverState::Parking;arrival_=::autopilot::Arrival{};arrival_.settings=s_.parking;arrival_base_=0;
        }
        const auto lines=arrival_.update(in.t_s,standing,in.parking_brake,"the maneuver's end");
        for(const auto& l:lines) log_.push_back("Maneuver: "+l.substr(l.find(':')==std::string::npos?0:l.find(':')+2));
        parking_brake_presses_+=arrival_.parking_brake_presses-arrival_base_;arrival_base_=arrival_.parking_brake_presses;
        if(arrival_.done()) {parked_=arrival_.parked();finish();}
    }
    void finish() {
        state_=end_;
        log_.push_back(std::string("Maneuver ")+to_string(state_)+(reason_.empty()?"":": "+reason_)+(parked_?" (parking brake on)":""));
    }

    static std::string fmt(double v) {
        char b[32];std::snprintf(b,sizeof b,"%.2f",v);return b;
    }

    struct Shift {bool pressed=false;double at=0;int from=0,tries=0;double changed_at=std::numeric_limits<double>::quiet_NaN();};
    struct Prep {bool engine_done=false;int engine_tries=0,brake_tries=0;double at=0;};

    RigModel m_;ManeuverSettings s_;YardFollower follower_;CrawlSpeed crawl_;
    Trajectory t_;bool kingpin_=false;
    ManeuverState state_=ManeuverState::Idle,end_=ManeuverState::Idle;std::string reason_;
    double since_=-1,unknown_since_=-1,last_creep_t_=-1,still_since_=-1,disabled_since_=-1;int creeps_=0;bool uncoupled_=false,started_=false;
    Shift shift_;Prep prep_;CoupleGeometry geo_;
    int replans_=0,attach_tries_=0;bool parked_=false;
    ::autopilot::Arrival arrival_;std::uint32_t arrival_base_=0;
    std::uint32_t engine_presses_=0,parking_brake_presses_=0,gear_reverse_presses_=0,gear_up_presses_=0,attach_presses_=0;
    std::vector<std::string> log_;
    YardFollowOutput last_;ManeuverInput last_in_;
};

} // namespace control
