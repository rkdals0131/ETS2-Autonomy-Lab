#pragma once
#include "control/standstill.hpp"
// Follows a yard trajectory (C5, control/trajectory.hpp; planning/yard_planner.hpp makes it): path
// tracking, stops at the ends of direction segments, steering set at a standstill, and the signal to
// stop and plan again. No ROS: drive_speed's
// maneuver mode calls update() at its control rate (50 Hz) and turns the output into its command.
//
// Tracking (Ljungqvist et al. 2019): one discrete LQR per direction (control/rig_model.hpp rig_gains).
// With a trailer (the trajectory's hitch_rad finite) the controlled point is the trailer's no-slip point,
// computed from the measured base_link pose and hitch angle with the trajectory's c and L2 (the model's
// when NaN); its errors [lateral, trailer yaw, hitch - planned hitch] against the same point of the
// trajectory. Without one, P's [lateral, yaw]. Front angle = the trajectory's steer_wheel_rad (from its
// curvature when NaN) - K z, clamped to the model's full lock. The projection searches the reference
// polyline from 3 points behind to 60 ahead of the last one.
//
// Phases (output.phase):
//   ChangeGear  standing, the segment needs the other gear: hold the brake; the maneuver mode shifts
//               (standstill, brake, gearreverse or gearup twice, then the shown gear; docs/29) and the
//               input's gear changes. The steering is set meanwhile.
//   AlignSteer  standing, setting the front angle to the segment's first steer_wheel_rad (within
//               align_tol_rad, 0.04 rad; after align_timeout_s, 4 s, it goes anyway).
//   Drive       tracking; speed: the segment's cruise speed (v_forward/v_reverse, capped by the
//               trajectory's largest v_mps of the segment), braking at a_stop toward the segment's end
//               measured along the controlled point's reference, never below creep_mps (0.15 m/s) before it.
//   SegmentStop the end of a segment reached (within end_m, 2 cm): brake until standing, then the next
//               segment (ChangeGear / AlignSteer) or the final check.
//   Done        the last segment ended within the trajectory's goal tolerances (TrailerSpot: the
//               trailer's parking reference point park_ref_behind_kingpin_m behind the kingpin against the
//               goal point and yaw; Kingpin: the fifth wheel against the kingpin; None: always).
//   Replan      stop and plan again from where the truck stands (reason): lateral error over 0.7 m,
//               yaw over 12 deg, hitch error over 12 deg, the final check failed, or no hitch angle for a
//               trailer trajectory. `standing` says when to plan; set() with the new plan continues.
//
// Speed to pedals (CrawlSpeed): the reference automatic has no creep (docs/29, 2026-12-01: D and R stay
// at 0 km/h without the pedal), so the throttle holds the crawl and the brake stops the truck. Measured:
// about 3.4 m/s^2 per throttle unit above a 0.02 threshold, D and R alike; the truck moves 0.43-0.53 s
// after a step; released pedals slow it by only ~0.02 m/s^2; brake 0.1 / 0.2 / 0.3 gives 0.85 / 2.2 /
// 3.2 m/s^2 at 3 km/h after 0.06-0.11 s. Hence: a breakaway ramp from standstill, then acceleration
// feed-forward + PI on speed mapped through those tables, the brake below 1 km/h targets and for every
// stop (hold_brake 0.3 standing). Outputs are pedal values; a plant that takes speed directly can use
// speed_mps instead.
#include "control/rig_model.hpp"
#include "control/trajectory.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <string>
#include <vector>

namespace control {

struct CrawlSettings {
    double throttle_gain_mps2=3.4;         // per throttle unit above the threshold
    double throttle_threshold=.02;
    double coast_decel_mps2=.02;
    std::array<std::array<double,2>,5> brake_table{{{0,0},{.1,.85},{.2,2.2},{.3,3.2},{1.0,9.0}}}; // brake -> m/s^2 (3 km/h; 1.0 from the 80 km/h runs)
    double kp_per_s=1.0;                    // speed error -> acceleration
    double ki_per_s2=.3,integral_max_mps2=.3,integral_band_mps=.15; // the integral only learns near the target (no wind-up while accelerating)
    double start_throttle=.1,start_rate_per_s=.1,start_max=.3;  // breakaway ramp while standing
    double moving_mps=standstill::yard_motion,stall_s=.8;       // moving above this; standing this long under the PI starts the ramp again
    double throttle_max=.3,throttle_slew_per_s=.5;
    double brake_max=.4,hold_brake=.3;
    double deadband_mps2=.03;               // between throttle and brake
};
struct Pedals {double throttle=0,brake=0;};

class CrawlSpeed {
public:
    explicit CrawlSpeed(const CrawlSettings& s={}):s_(s) {}
    void reset() {starting_=true;ramp_=0;integral_=0;still_=0;last_throttle_=0;}
    // target_mps >= 0 along the engaged gear; accel_ff_mps2 the target's change along the travel; speed_mps
    // measured along the gear (negative: rolling against it); dt s.
    Pedals update(double target_mps,double accel_ff_mps2,double speed_mps,double dt);
    double brake_for(double decel) const;
    const CrawlSettings& settings() const {return s_;}
private:
    CrawlSettings s_;
    bool starting_=true;double ramp_=0,integral_=0,still_=0,last_throttle_=0;
};

enum class YardPhase : std::uint8_t {Idle=0,ChangeGear=1,AlignSteer=2,Drive=3,SegmentStop=4,Done=5,Replan=6};
enum class YardReplanReason : std::uint8_t {None=0,Lateral=1,Heading=2,Hitch=3,FinalError=4,NoHitch=5};

inline const char* to_string(YardPhase p) {
    switch(p) {
    case YardPhase::Idle: return "idle";
    case YardPhase::ChangeGear: return "change_gear";
    case YardPhase::AlignSteer: return "align_steer";
    case YardPhase::Drive: return "drive";
    case YardPhase::SegmentStop: return "segment_stop";
    case YardPhase::Done: return "done";
    case YardPhase::Replan: return "replan";
    }
    return "?";
}
inline const char* to_string(YardReplanReason r) {
    switch(r) {
    case YardReplanReason::None: return "";
    case YardReplanReason::Lateral: return "lateral error";
    case YardReplanReason::Heading: return "heading error";
    case YardReplanReason::Hitch: return "hitch error";
    case YardReplanReason::FinalError: return "final error";
    case YardReplanReason::NoHitch: return "no hitch angle";
    }
    return "?";
}

struct YardFollowSettings {
    double v_forward_mps=1.5,v_reverse_mps=1.0,a_stop_mps2=.4,creep_mps=.15;
    double stop_lead_s=.3;                  // the braking curve starts this much travel time early (pedal and brake lag)
    // Slow zones (S38; 0 m: off, as S34): within approach_m of every segment's end at most approach_mps,
    // within final_slow_m of the last segment's end at most final_slow_mps (coupling's last metres); each
    // reached on the a_stop braking curve. control/maneuver.hpp sets 3 m at 0.3 m/s and 2 m at 0.2 m/s.
    double approach_m=0,approach_mps=.3,final_slow_m=0,final_slow_mps=.2;
    double end_m=.02,standing_mps=standstill::yard_gear_change;
    double align_tol_rad=.04,align_timeout_s=4;
    double replan_lateral_m=.7,replan_yaw_rad=12*std::numbers::pi/180,replan_hitch_rad=12*std::numbers::pi/180;
    std::size_t search_back=3,search_ahead=60;
    CrawlSettings crawl;
    RigGainWeights gains;
};

struct YardFollowInput {
    double t_s=0;                           // monotonic, s
    double x_m=0,y_m=0,yaw_rad=0;           // base_link, world
    double hitch_rad=std::numeric_limits<double>::quiet_NaN(); // tractor yaw - trailer yaw; NaN without a trailer
    double speed_mps=0;                     // signed along the tractor's nose (reversing < 0)
    double steer_applied=0;                 // applied steering unit, left +
    int gear=0;                             // shown gear's sign: +1 forward, -1 reverse, 0 neutral or unknown
    FollowingHitches following_hitches{};
    std::optional<RigPose> park_point;
    std::optional<std::size_t> stop_point;  // stand at this trajectory point until it is lifted
};

struct YardFollowOutput {
    YardPhase phase=YardPhase::Idle;
    YardReplanReason reason=YardReplanReason::None;
    int direction=0;                        // gear the segment needs (+1, -1); 0 without a trajectory
    double front_rad=0;                     // desired front angle
    double steer_unit=0;                    // front_rad / front_per_unit, within +-applied_max: VirtualEps's desired value
    double speed_mps=0;                     // desired signed speed
    double throttle=0,brake=0;              // CrawlSpeed's pedals for that speed
    bool standing=false;
    std::size_t segment=0,point=0;          // segment number and trajectory point index of the projection
    int cusps=0;                            // changes of direction started so far
    double lateral_m=0,yaw_error_rad=0,hitch_error_rad=0,remaining_m=0;
    double end_long_m=std::numeric_limits<double>::quiet_NaN(),end_lat_m=std::numeric_limits<double>::quiet_NaN(),end_yaw_rad=std::numeric_limits<double>::quiet_NaN();
};

class YardFollower {
public:
    explicit YardFollower(const RigModel& model,const YardFollowSettings& settings={}):m_(model),s_(settings),crawl_(settings.crawl) {}

    // Takes a trajectory (a new plan, also after Replan) and starts at its first segment. An invalid one
    // (validate() not empty) is refused and the follower goes idle; the text is returned. Empty: clears.
    std::string set(const Trajectory& t);
    // A trajectory that begins on the segment being driven: the speed control, gear and segment count go on.
    // False (nothing changed) when it cannot be driven on from here.
    bool take_over(const Trajectory& t);
    void clear() {t_=Trajectory{};segs_.clear();mode_=Mode::Idle;replan_=YardReplanReason::None;cusps_=0;last_dir_=0;align_since_=-1;last_t_=-1;crawl_.reset();}
    bool active() const {return mode_!=Mode::Idle;}
    const Trajectory& trajectory() const {return t_;}
    const RigGains& gains() const {return gains_;}
    std::size_t segment_count() const {return segs_.size();}
    const RigModel& model() const {return model_;}       // the trajectory's c and L2 in place
    const YardFollowSettings& settings() const {return s_;}

    YardFollowOutput update(const YardFollowInput& in);

    // The goal errors of a state (base_link pose, hitch): along the goal yaw, left of it, yaw; and whether
    // they are within the trajectory's tolerances.
    bool goal_errors(double x,double y,double yaw,double hitch,std::array<double,3>& e) const {
        return goal_errors(state_from_base(x,y,yaw,std::isfinite(hitch)?hitch:0.0,model_),std::nullopt,e);
    }
    bool goal_errors(const RigState& st,std::optional<RigPose> park_point,std::array<double,3>& e) const;

private:
    enum class Mode {Idle,Align,Drive,Stop,Done};
    struct Seg {std::size_t begin=0,end=0;int dir=1;std::vector<RigPose> ref;std::vector<double> cum;double cruise=1;};

    RigModel m_,model_;YardFollowSettings s_;CrawlSpeed crawl_;RigGains gains_;
    Trajectory t_;std::vector<Seg> segs_;bool trailer_=false;
    Mode mode_=Mode::Idle;std::size_t seg_=0,idx_=0;
    YardReplanReason replan_=YardReplanReason::None;
    int cusps_=0,last_dir_=0;double align_since_=-1,last_t_=-1;
    std::array<double,3> end_{};bool end_ok_=false;
};

} // namespace control
