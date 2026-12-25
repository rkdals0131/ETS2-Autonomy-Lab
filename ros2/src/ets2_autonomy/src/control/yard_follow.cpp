#include "control/yard_follow.hpp"
#include "control/standstill.hpp"

namespace control {

Pedals CrawlSpeed::update(double target_mps,double accel_ff_mps2,double speed_mps,double dt) {
    dt=std::clamp(std::isfinite(dt)?dt:0.0,0.0,.1);
    if(!(target_mps>.01) || speed_mps<-s_.moving_mps) {reset();return {0,s_.hold_brake};}
    still_=speed_mps<standstill::yard_stall?still_+dt:0;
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

double CrawlSpeed::brake_for(double decel) const {
    const auto& t=s_.brake_table;
    if(!(decel>0)) return 0;
    for(std::size_t i=1;i<t.size();++i) if(decel<=t[i][1]) return t[i-1][0]+(t[i][0]-t[i-1][0])*(decel-t[i-1][1])/(t[i][1]-t[i-1][1]);
    return t.back()[0];
}

std::string YardFollower::set(const Trajectory& t) {
    clear();
    auto problem=validate(t);
    if(!problem.empty() || t.points.empty()) return problem;
    t_=t;
    model_=t.model.value_or(m_);
    if(!t.model && std::isfinite(t.hitch_offset_m)) model_.hitch_offset_m=t.hitch_offset_m;
    if(!t.model && std::isfinite(t.trailer_wheelbase_m)) model_.trailer_wheelbase_m=t.trailer_wheelbase_m;
    gains_=rig_gains(model_,s_.gains);
    trailer_=std::isfinite(t.points.front().hitch_rad);
    std::size_t begin=0;
    for(const auto& span:segments(t_)) {
        Seg g;g.begin=begin;g.end=begin+span.size();g.dir=span.front().direction;begin=g.end;
        double vmax=0;
        for(std::size_t k=g.begin;k<g.end;++k) {
            const auto& p=t_.points[k];
            vmax=std::max(vmax,p.v_mps);
            const auto st=state_from_base(p.x_m,p.y_m,p.yaw_rad,trailer_?p.hitch_rad:0.0,model_,p.following_hitches);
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

bool YardFollower::take_over(const Trajectory& t) {
    if((mode_!=Mode::Align && mode_!=Mode::Drive && mode_!=Mode::Stop) || replan_!=YardReplanReason::None) return false;
    YardFollower next=*this;
    if(!next.set(t).empty() || !next.active() || !(next.model_==model_) || next.trailer_!=trailer_ || next.segs_.front().dir!=segs_[seg_].dir) return false;
    next.cusps_=cusps_;next.last_dir_=last_dir_;next.last_t_=last_t_;next.align_since_=align_since_;
    if(mode_!=Mode::Align) {next.mode_=Mode::Drive;next.crawl_=crawl_;}
    *this=std::move(next);
    return true;
}

YardFollowOutput YardFollower::update(const YardFollowInput& in) {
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
    if(trailer_ && (!std::isfinite(in.hitch_rad) ||
        !std::all_of(in.following_hitches.begin(),in.following_hitches.begin()+model_.following_trailers.size(),[](double b) {return std::isfinite(b);}))) {
        replan_=YardReplanReason::NoHitch;o.phase=YardPhase::Replan;o.reason=replan_;return finish(o);
    }
    const auto st=state_from_base(in.x_m,in.y_m,in.yaw_rad,trailer_?in.hitch_rad:0.0,model_,in.following_hitches);
    if(mode_==Mode::Align) {
        const auto& first=t_.points[g.begin];
        const double want=std::isfinite(first.steer_wheel_rad)?first.steer_wheel_rad:model_.front_for_curvature(model_.p_curvature(first.curvature_per_m));
        o.front_rad=want;
        if(align_since_<0) align_since_=in.t_s;
        o.point=g.begin;
        if(in.gear!=g.dir) {o.phase=YardPhase::ChangeGear;return finish(o);}
        const bool set_ok=std::abs(in.steer_applied*model_.front_per_unit-want)<=s_.align_tol_rad || in.t_s-align_since_>s_.align_timeout_s;
        if(!(set_ok && std::abs(in.speed_mps)<standstill::yard_alignment)) {o.phase=YardPhase::AlignSteer;return finish(o);}
        align_since_=-1;mode_=Mode::Drive;idx_=0;
        if(last_dir_!=0 && g.dir!=last_dir_) ++cusps_;
        last_dir_=g.dir;
        crawl_.reset();
    }
    if(mode_==Mode::Drive) {
        auto p=trailer_?trailer_axle_pose(st,model_):RigPose{st.x,st.y,st.yaw};
        if(trailer_ && in.park_point)
            p=behind(*in.park_point,model_.trailer_link(model_.trailer_count()-1).wheelbase_m-model_.park_ref_behind_kingpin_m);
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
        const RigState reference{0,0,0,trailer_?q.hitch_rad:0.0,q.following_hitches};
        o.hitch_error_rad=trailer_?max_articulation_error(st,reference,model_):0.0;
        const auto& K=trailer_?(g.dir>0?gains_.trailer_forward:gains_.trailer_reverse):(g.dir>0?gains_.tractor_forward:gains_.tractor_reverse);
        const double ff=std::isfinite(q.steer_wheel_rad)?q.steer_wheel_rad:model_.front_for_curvature(model_.p_curvature(q.curvature_per_m));
        o.front_rad=std::clamp(ff-K.feedback(o.lateral_m,o.yaw_error_rad,st,reference),-model_.front_max(),model_.front_max());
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
        double target=std::max(std::min(cap,vs),o.remaining_m>s_.end_m?s_.creep_mps:0.0);
        bool held=false;
        if(in.stop_point && *in.stop_point<g.end) {
            const double left=*in.stop_point<=g.begin?0.0:g.cum[*in.stop_point-g.begin]-s_now;
            double limit=std::sqrt(2*s_.a_stop_mps2*std::max(0.0,left-s_.stop_lead_s*v));
            if(limit<s_.creep_mps) limit=0;
            if(limit<target) {target=limit;held=true;}
        }
        o.speed_mps=g.dir*target;
        o.phase=YardPhase::Drive;
        if(std::abs(o.lateral_m)>s_.replan_lateral_m) replan_=YardReplanReason::Lateral;
        else if(std::abs(o.yaw_error_rad)>s_.replan_yaw_rad) replan_=YardReplanReason::Heading;
        else if(std::abs(o.hitch_error_rad)>s_.replan_hitch_rad) replan_=YardReplanReason::Hitch;
        if(replan_!=YardReplanReason::None) {o.phase=YardPhase::Replan;o.reason=replan_;return finish(o);}
        if(o.remaining_m<=s_.end_m || (idx_+2>=g.ref.size() && bt>=1)) {mode_=Mode::Stop;o.phase=YardPhase::SegmentStop;return finish(o);}
        const auto pedals=crawl_.update(target,vs<cap || zone_braking || held?-s_.a_stop_mps2:0.0,g.dir*in.speed_mps,dt);
        o.throttle=pedals.throttle;o.brake=pedals.brake;
        return finish(o);
    }
    // Stop at the segment's end.
    o.phase=YardPhase::SegmentStop;o.point=g.end-1;
    if(!o.standing) return finish(o);
    if(seg_+1<segs_.size()) {++seg_;mode_=Mode::Align;idx_=0;return finish(o);}
    end_ok_=goal_errors(st,in.park_point,end_);
    o.end_long_m=end_[0];o.end_lat_m=end_[1];o.end_yaw_rad=end_[2];
    if(end_ok_) {mode_=Mode::Done;o.phase=YardPhase::Done;}
    else {replan_=YardReplanReason::FinalError;o.phase=YardPhase::Replan;o.reason=replan_;}
    return finish(o);
}

bool YardFollower::goal_errors(const RigState& st,std::optional<RigPose> park_point,std::array<double,3>& e) const {
    const double ux=std::cos(t_.goal_yaw_rad),uy=std::sin(t_.goal_yaw_rad);
    RigPose p;
    switch(t_.goal_kind) {
    case TrajectoryGoal::TrailerSpot: p=park_point?*park_point:park_point_pose(st,model_);break;
    case TrajectoryGoal::Kingpin: {const auto f=kingpin_pose(st,model_);p={f.x,f.y,st.yaw};break;}
    case TrajectoryGoal::None: e={0,0,0};return true;
    }
    e={(p.x-t_.goal_x_m)*ux+(p.y-t_.goal_y_m)*uy,-(p.x-t_.goal_x_m)*uy+(p.y-t_.goal_y_m)*ux,wrap_angle(p.yaw-t_.goal_yaw_rad)};
    if(t_.goal_kind==TrajectoryGoal::TrailerSpot) e[2]=trailer_yaw_error(st,model_,t_.goal_yaw_rad);
    return std::abs(e[0])<=t_.tol_long_m && std::abs(e[1])<=t_.tol_lat_m && std::abs(e[2])<=t_.tol_yaw_rad;
}

}  // namespace control
