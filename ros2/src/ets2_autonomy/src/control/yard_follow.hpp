#pragma once
// Follows a yard trajectory (C5, control/trajectory.hpp; planning/yard_planner.hpp makes it): path
// tracking, stops at the ends of direction segments, steering set at a standstill, and the signal to
// stop and plan again (P2-11; the follower of research/yard_parking yard_sim.cpp). No ROS: drive_speed's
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
    double moving_mps=.05,stall_s=.8;       // moving above this; standing this long under the PI starts the ramp again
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
    Pedals update(double target_mps,double accel_ff_mps2,double speed_mps,double dt) {
        dt=std::clamp(std::isfinite(dt)?dt:0.0,0.0,.1);
        if(!(target_mps>.01) || speed_mps<-s_.moving_mps) {reset();return {0,s_.hold_brake};}
        still_=speed_mps<.03?still_+dt:0;
        if(!starting_ && still_>s_.stall_s) {starting_=true;ramp_=0;}
        if(starting_) {
            if(speed_mps<s_.moving_mps) {
                ramp_=ramp_<=0?s_.start_throttle:std::min(s_.start_max,ramp_+s_.start_rate_per_s*dt);
                last_throttle_=ramp_;
                return {ramp_,0};
            }
            starting_=false;integral_=0;
        }
        const double e=target_mps-speed_mps;
        const double a=accel_ff_mps2+s_.kp_per_s*e+integral_;
        Pedals out;
        if(a>=-s_.coast_decel_mps2-s_.deadband_mps2) {
            const double need=a+s_.coast_decel_mps2;
            double u=need>0?s_.throttle_threshold+need/s_.throttle_gain_mps2:0.0;
            u=std::clamp(u,0.0,std::min(s_.throttle_max,last_throttle_+s_.throttle_slew_per_s*dt));
            out.throttle=u;
            if(u>0 && u<s_.throttle_max && std::abs(e)<s_.integral_band_mps) integral_=std::clamp(integral_+s_.ki_per_s2*e*dt,-s_.integral_max_mps2,s_.integral_max_mps2);
        } else {
            out.brake=std::min(s_.brake_max,brake_for(-a-s_.coast_decel_mps2));
            if(e>0 && e<s_.integral_band_mps) integral_=std::clamp(integral_+s_.ki_per_s2*e*dt,-s_.integral_max_mps2,s_.integral_max_mps2);
            else integral_=std::max(0.0,integral_);   // braking: no wind-down below zero
        }
        last_throttle_=out.throttle;
        return out;
    }
    double brake_for(double decel) const {
        const auto& t=s_.brake_table;
        if(!(decel>0)) return 0;
        for(std::size_t i=1;i<t.size();++i) if(decel<=t[i][1]) return t[i-1][0]+(t[i][0]-t[i-1][0])*(decel-t[i-1][1])/(t[i][1]-t[i-1][1]);
        return t.back()[0];
    }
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
    double end_m=.02,standing_mps=.01;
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
    std::string set(const Trajectory& t) {
        clear();
        auto problem=validate(t);
        if(!problem.empty() || t.points.empty()) return problem;
        t_=t;
        model_=m_;
        if(std::isfinite(t.hitch_offset_m)) model_.hitch_offset_m=t.hitch_offset_m;
        if(std::isfinite(t.trailer_wheelbase_m)) model_.trailer_wheelbase_m=t.trailer_wheelbase_m;
        gains_=rig_gains(model_,s_.gains);
        trailer_=std::isfinite(t.points.front().hitch_rad);
        std::size_t begin=0;
        for(const auto& span:segments(t_)) {
            Seg g;g.begin=begin;g.end=begin+span.size();g.dir=span.front().direction;begin=g.end;
            double vmax=0;
            for(std::size_t k=g.begin;k<g.end;++k) {
                const auto& p=t_.points[k];
                vmax=std::max(vmax,p.v_mps);
                const auto st=state_from_base(p.x_m,p.y_m,p.yaw_rad,trailer_?p.hitch_rad:0.0,model_);
                const auto r=trailer_?trailer_axle_pose(st,model_):RigPose{st.x,st.y,st.yaw};
                if(!g.ref.empty()) g.cum.push_back(g.cum.back()+std::hypot(r.x-g.ref.back().x,r.y-g.ref.back().y));
                else g.cum.push_back(0);
                g.ref.push_back(r);
            }
            const double cruise=g.dir>0?s_.v_forward_mps:s_.v_reverse_mps;
            g.cruise=vmax>0?std::min(cruise,vmax):cruise;
            segs_.push_back(std::move(g));
        }
        mode_=Mode::Align;seg_=0;idx_=0;
        return {};
    }
    void clear() {t_=Trajectory{};segs_.clear();mode_=Mode::Idle;replan_=YardReplanReason::None;cusps_=0;last_dir_=0;align_since_=-1;last_t_=-1;crawl_.reset();}
    bool active() const {return mode_!=Mode::Idle;}
    const Trajectory& trajectory() const {return t_;}
    const RigGains& gains() const {return gains_;}
    std::size_t segment_count() const {return segs_.size();}
    const RigModel& model() const {return model_;}       // the trajectory's c and L2 in place
    const YardFollowSettings& settings() const {return s_;}

    YardFollowOutput update(const YardFollowInput& in) {
        YardFollowOutput o;
        const double dt=last_t_<0?0.02:std::clamp(in.t_s-last_t_,0.0,.1);
        last_t_=in.t_s;
        o.standing=std::abs(in.speed_mps)<s_.standing_mps;
        o.front_rad=in.steer_applied*model_.front_per_unit;   // hold the wheel unless set below
        const auto finish=[&](YardFollowOutput& r) {
            r.steer_unit=std::clamp(r.front_rad/model_.front_per_unit,-model_.applied_max,model_.applied_max);
            r.cusps=cusps_;
            if(r.phase!=YardPhase::Drive) {crawl_.reset();r.throttle=0;r.brake=s_.crawl.hold_brake;r.speed_mps=0;}
            return r;
        };
        if(mode_==Mode::Idle) {o.front_rad=in.steer_applied*m_.front_per_unit;return finish(o);}
        o.segment=seg_;
        const auto& g=segs_[seg_];
        o.direction=g.dir;
        if(replan_!=YardReplanReason::None) {o.phase=YardPhase::Replan;o.reason=replan_;return finish(o);}
        if(mode_==Mode::Done) {o.phase=YardPhase::Done;o.end_long_m=end_[0];o.end_lat_m=end_[1];o.end_yaw_rad=end_[2];return finish(o);}
        if(trailer_ && !std::isfinite(in.hitch_rad)) {replan_=YardReplanReason::NoHitch;o.phase=YardPhase::Replan;o.reason=replan_;return finish(o);}
        const auto st=state_from_base(in.x_m,in.y_m,in.yaw_rad,trailer_?in.hitch_rad:0.0,model_);
        if(mode_==Mode::Align) {
            const auto& first=t_.points[g.begin];
            const double want=std::isfinite(first.steer_wheel_rad)?first.steer_wheel_rad:model_.front_for_curvature(model_.p_curvature(first.curvature_per_m));
            o.front_rad=want;
            if(align_since_<0) align_since_=in.t_s;
            o.point=g.begin;
            if(in.gear!=g.dir) {o.phase=YardPhase::ChangeGear;return finish(o);}
            const bool set_ok=std::abs(in.steer_applied*model_.front_per_unit-want)<=s_.align_tol_rad || in.t_s-align_since_>s_.align_timeout_s;
            if(!(set_ok && std::abs(in.speed_mps)<.02)) {o.phase=YardPhase::AlignSteer;return finish(o);}
            align_since_=-1;mode_=Mode::Drive;idx_=0;
            if(last_dir_!=0 && g.dir!=last_dir_) ++cusps_;
            last_dir_=g.dir;
            crawl_.reset();
        }
        if(mode_==Mode::Drive) {
            const auto p=trailer_?trailer_axle_pose(st,model_):RigPose{st.x,st.y,st.yaw};
            std::size_t bi=idx_;double bd=1e300,bt=0;
            for(std::size_t k=idx_>s_.search_back?idx_-s_.search_back:0;k+1<g.ref.size() && k<idx_+s_.search_ahead;++k) {
                const double ax=g.ref[k].x,ay=g.ref[k].y,dx=g.ref[k+1].x-ax,dy=g.ref[k+1].y-ay,l2=dx*dx+dy*dy;
                const double tt=l2>0?std::clamp(((p.x-ax)*dx+(p.y-ay)*dy)/l2,0.0,1.0):0.0;
                const double dd=std::hypot(p.x-ax-tt*dx,p.y-ay-tt*dy);
                if(dd<bd) {bd=dd;bi=k;bt=tt;}
            }
            idx_=bi;
            const std::size_t at=std::min(idx_+(bt>.5?1:0),g.ref.size()-1);
            const auto& q=t_.points[g.begin+at];
            const auto& rp=g.ref[at];
            o.point=g.begin+at;
            o.lateral_m=-(p.x-rp.x)*std::sin(rp.yaw)+(p.y-rp.y)*std::cos(rp.yaw);
            o.yaw_error_rad=wrap_angle(p.yaw-rp.yaw);
            o.hitch_error_rad=trailer_?wrap_angle(st.hitch-q.hitch_rad):0.0;
            const auto& K=trailer_?(g.dir>0?gains_.trailer_forward:gains_.trailer_reverse):(g.dir>0?gains_.tractor_forward:gains_.tractor_reverse);
            const double ff=std::isfinite(q.steer_wheel_rad)?q.steer_wheel_rad:model_.front_for_curvature(model_.p_curvature(q.curvature_per_m));
            o.front_rad=std::clamp(ff-(K.k[0]*o.lateral_m+K.k[1]*o.yaw_error_rad+K.k[2]*o.hitch_error_rad),-model_.front_max(),model_.front_max());
            const double s_now=g.cum[idx_]+bt*(idx_+1<g.cum.size()?g.cum[idx_+1]-g.cum[idx_]:0.0);
            o.remaining_m=g.cum.back()-s_now;
            const double v=std::abs(in.speed_mps);
            const double vs=std::sqrt(2*s_.a_stop_mps2*std::max(0.0,o.remaining_m-s_.end_m-s_.stop_lead_s*v));
            // Slow zones: the cap on the braking curve down to the zone's speed at its start.
            double cap=g.cruise;bool zone_braking=false;
            const auto zone=[&](double zone_m,double zone_mps) {
                if(!(zone_m>0) || !(zone_mps>0)) return;
                const double over=o.remaining_m-zone_m-s_.stop_lead_s*v;
                const double z=over>0?std::sqrt(zone_mps*zone_mps+2*s_.a_stop_mps2*over):zone_mps;
                if(z<cap) {cap=z;zone_braking=over>0;}
            };
            zone(s_.approach_m,s_.approach_mps);
            if(seg_+1==segs_.size()) zone(s_.final_slow_m,s_.final_slow_mps);
            const double target=std::max(std::min(cap,vs),o.remaining_m>s_.end_m?s_.creep_mps:0.0);
            o.speed_mps=g.dir*target;
            o.phase=YardPhase::Drive;
            if(std::abs(o.lateral_m)>s_.replan_lateral_m) replan_=YardReplanReason::Lateral;
            else if(std::abs(o.yaw_error_rad)>s_.replan_yaw_rad) replan_=YardReplanReason::Heading;
            else if(std::abs(o.hitch_error_rad)>s_.replan_hitch_rad) replan_=YardReplanReason::Hitch;
            if(replan_!=YardReplanReason::None) {o.phase=YardPhase::Replan;o.reason=replan_;return finish(o);}
            if(o.remaining_m<=s_.end_m || (idx_+2>=g.ref.size() && bt>=1)) {mode_=Mode::Stop;o.phase=YardPhase::SegmentStop;return finish(o);}
            const auto pedals=crawl_.update(target,vs<cap || zone_braking?-s_.a_stop_mps2:0.0,g.dir*in.speed_mps,dt);
            o.throttle=pedals.throttle;o.brake=pedals.brake;
            return finish(o);
        }
        // Stop at the segment's end.
        o.phase=YardPhase::SegmentStop;o.point=g.end-1;
        if(!o.standing) return finish(o);
        if(seg_+1<segs_.size()) {++seg_;mode_=Mode::Align;idx_=0;return finish(o);}
        end_check(st);
        o.end_long_m=end_[0];o.end_lat_m=end_[1];o.end_yaw_rad=end_[2];
        if(end_ok_) {mode_=Mode::Done;o.phase=YardPhase::Done;}
        else {replan_=YardReplanReason::FinalError;o.phase=YardPhase::Replan;o.reason=replan_;}
        return finish(o);
    }

    // The goal errors of a state (base_link pose, hitch): along the goal yaw, left of it, yaw; and whether
    // they are within the trajectory's tolerances.
    bool goal_errors(double x,double y,double yaw,double hitch,std::array<double,3>& e) const {
        const auto st=state_from_base(x,y,yaw,std::isfinite(hitch)?hitch:0.0,model_);
        const double ux=std::cos(t_.goal_yaw_rad),uy=std::sin(t_.goal_yaw_rad);
        RigPose p;
        switch(t_.goal_kind) {
        case TrajectoryGoal::TrailerSpot: p=park_point_pose(st,model_);break;
        case TrajectoryGoal::Kingpin: {const auto f=kingpin_pose(st,model_);p={f.x,f.y,st.yaw};break;}
        case TrajectoryGoal::None: e={0,0,0};return true;
        }
        e={(p.x-t_.goal_x_m)*ux+(p.y-t_.goal_y_m)*uy,-(p.x-t_.goal_x_m)*uy+(p.y-t_.goal_y_m)*ux,wrap_angle(p.yaw-t_.goal_yaw_rad)};
        return std::abs(e[0])<=t_.tol_long_m && std::abs(e[1])<=t_.tol_lat_m && std::abs(e[2])<=t_.tol_yaw_rad;
    }

private:
    enum class Mode {Idle,Align,Drive,Stop,Done};
    struct Seg {std::size_t begin=0,end=0;int dir=1;std::vector<RigPose> ref;std::vector<double> cum;double cruise=1;};

    void end_check(const RigState& st) {
        const auto b=base_pose(st,model_);
        end_ok_=goal_errors(b.x,b.y,b.yaw,trailer_?st.hitch:std::numeric_limits<double>::quiet_NaN(),end_);
    }

    RigModel m_,model_;YardFollowSettings s_;CrawlSpeed crawl_;RigGains gains_;
    Trajectory t_;std::vector<Seg> segs_;bool trailer_=false;
    Mode mode_=Mode::Idle;std::size_t seg_=0,idx_=0;
    YardReplanReason replan_=YardReplanReason::None;
    int cusps_=0,last_dir_=0;double align_since_=-1,last_t_=-1;
    std::array<double,3> end_{};bool end_ok_=false;
};

} // namespace control
