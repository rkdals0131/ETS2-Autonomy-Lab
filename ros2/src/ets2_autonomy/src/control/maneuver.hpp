#pragma once
#include "control/standstill.hpp"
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
//               hitch_limit_rad (kReverseHitchLimitRad, 60 deg) while reversing or, driving forward, over
//               the larger of that and the plan's first hitch angle plus forward_hitch_extra_rad (10 deg),
//               or the coupling geometry off (below). At most max_replans (3); the next fails. No new plan
//               within replan_wait_s (30 s): fail. replan(why) (the plan's rig model no longer the truck's)
//               stops for a new plan the same way without counting toward max_replans.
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
// The rig model: the trajectory's own (Trajectory::model) when it has one, else the one given at construction.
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
    double standing_mps=standstill::maneuver;
    double hold_brake=.3,stop_brake=.4;
    // Gear (docs/29: gearreverse once shows -1; gearup twice R -> N -> D).
    double gear_wait_s=2,gear_settle_s=.3;int gear_retries=1;
    double state_wait_s=1;                   // gear, parking brake or coupling unknown this long: fail
    // Engine and parking brake before driving (as autopilot.hpp's StartSequence).
    double engine_off_rpm=100,engine_on_rpm=300,engine_wait_s=5,brake_wait_s=2;int presses=2;
    // Deviations.
    int max_replans=3;double replan_wait_s=30;double hitch_limit_rad=kReverseHitchLimitRad,forward_hitch_extra_rad=10*std::numbers::pi/180;
    // Coupling (the header's rule; S41's proposal: aim within 0.3 m, align again over 0.5 m).
    double couple_slow_m=2,couple_slow_mps=.2,attach_watch_m=3;
    double attach_aim_m=0,attach_target_m=.3,attach_press_m=.5,attach_creep_max_m=1.0;
    double attach_max_yaw_rad=108*std::numbers::pi/180;
    double attach_standing_mps=standstill::coupling,attach_standing_s=.5;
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
    FollowingHitches following_hitches{};
    std::optional<RigPose> park_point;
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
    std::size_t segment=0,segments=0,point=0;int cusps=0;
    double lateral_m=0,yaw_error_rad=0,hitch_error_rad=0,remaining_m=0;
    double end_long_m=std::numeric_limits<double>::quiet_NaN(),end_lat_m=std::numeric_limits<double>::quiet_NaN(),end_yaw_rad=std::numeric_limits<double>::quiet_NaN();
    double attach_ahead_m=std::numeric_limits<double>::quiet_NaN(),attach_lateral_m=std::numeric_limits<double>::quiet_NaN(),attach_yaw_rad=std::numeric_limits<double>::quiet_NaN();
    std::uint32_t engine_presses=0,parking_brake_presses=0,gear_reverse_presses=0,gear_up_presses=0,attach_presses=0;
};
nlohmann::json to_json(const ManeuverReport& r);
ManeuverReport maneuver_report_from_json(const nlohmann::json& j);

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
    explicit Maneuver(const RigModel& model,const ManeuverSettings& settings={}):base_(model),m_(model),s_(settings),follower_(model,settings.follow),crawl_(settings.follow.crawl) {}

    // The header's rule. Returns validate()'s text when the trajectory is refused ("" when taken).
    std::string set(const Trajectory& t);
    // A trajectory joined to the one being driven (control::join): driven on without a stop; otherwise as set().
    std::string take_over(const Trajectory& t);
    // Stand at a point of plan plan_id; none lifts it.
    void stop_at(std::uint64_t plan_id,std::optional<std::size_t> point) {if(plan_id==t_.plan_id) stop_point_=point;}
    // Stop, set the parking brake, end Cancelled (an empty trajectory does the same).
    void cancel(const std::string& why) {if(controlling()) end_with(ManeuverState::Cancelled,why);}
    // After Done: drop the trailer (the header's Uncouple). False (nothing done) in any other state.
    bool uncouple(const std::string& why);
    // Prepare, Follow or Shift: stop for a new plan (the header's ReplanWait, not counted). False in any other state.
    bool replan(const std::string& why);
    // Back to Idle (after a final state; drive_speed leaving its maneuver mode).
    void reset() {state_=ManeuverState::Idle;t_=Trajectory{};follower_.clear();reason_.clear();}

    ManeuverState state() const {return state_;}
    const std::string& reason() const {return reason_;}
    const Trajectory& trajectory() const {return t_;}
    const RigModel& model() const {return m_;}
    int replans() const {return replans_;}
    bool controlling() const {return state_!=ManeuverState::Idle && !maneuver_final(state_);}

    ManeuverOutput update(const ManeuverInput& in);

    ManeuverReport report() const;

    // The fifth wheel against the kingpin: ahead along the trailer's yaw (+: not yet under it), left of
    // that axis, tractor yaw - trailer yaw; distance() the horizontal distance (the game's check).
    struct CoupleGeometry {
        double ahead=std::numeric_limits<double>::quiet_NaN(),lateral=std::numeric_limits<double>::quiet_NaN(),yaw=std::numeric_limits<double>::quiet_NaN();
        double distance() const {return std::hypot(ahead,lateral);}
    };
    CoupleGeometry couple_geometry(const ManeuverInput& in) const;

private:
    void end_with(ManeuverState final_state,const std::string& why);
    void fail(const std::string& why) {end_with(ManeuverState::Failed,why);}
    void to_replan(const std::string& why,bool counted=true);

    void prepare(const ManeuverInput& in,bool standing);

    void follow(const ManeuverInput& in,bool standing,ManeuverOutput& o);

    void shift(const ManeuverInput& in,int need,bool standing);

    // The speed below attach_standing_mps for attach_standing_s (the press's condition).
    bool slow_enough(const ManeuverInput& in);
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
    bool disabled(const ManeuverInput& in,bool is_disabled,const char* what);
    bool coupled_known(const ManeuverInput& in);
    std::string where() const {
        return fmt(geo_.distance())+" m from the kingpin ("+fmt(geo_.ahead)+" m ahead, "+fmt(geo_.lateral)+" m beside, "+fmt(geo_.yaw*180/std::numbers::pi)+" deg)";
    }

    void attach_stop(const ManeuverInput& in,bool standing);

    void attach(const ManeuverInput& in);

    void drop(const ManeuverInput& in);

    void creep(const ManeuverInput& in,ManeuverOutput& o);

    void ending(const ManeuverInput& in,bool standing);
    void finish() {
        state_=end_;
        log_.push_back(std::string("Maneuver ")+to_string(state_)+(reason_.empty()?"":": "+reason_)+(parked_?" (parking brake on)":""));
    }

    static std::string fmt(double v) {
        char b[32];std::snprintf(b,sizeof b,"%.2f",v);return b;
    }

    struct Shift {bool pressed=false;double at=0;int from=0,tries=0;double changed_at=std::numeric_limits<double>::quiet_NaN();};
    struct Prep {bool engine_done=false;int engine_tries=0,brake_tries=0;double at=0;};

    RigModel base_,m_;ManeuverSettings s_;YardFollower follower_;CrawlSpeed crawl_;
    Trajectory t_;bool kingpin_=false;std::optional<std::size_t> stop_point_;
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
