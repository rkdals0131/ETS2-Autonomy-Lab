#include "control/maneuver.hpp"
#include "control/stop_point.hpp"

namespace control {

nlohmann::json to_json(const ManeuverReport& r) {
    const auto num=[](double v) {return std::isfinite(v)?nlohmann::json(v):nlohmann::json(nullptr);};
    return {{"plan_id",r.plan_id},{"source",r.source},{"state",to_string(r.state)},{"reason",r.reason},{"replan",r.replan},{"replans",r.replans},
            {"attach_tries",r.attach_tries},{"parked",r.parked},{"uncoupled",r.uncoupled},{"phase",r.phase},{"segment",r.segment},{"segments",r.segments},{"point",r.point},{"cusps",r.cusps},
            {"lateral_m",num(r.lateral_m)},{"yaw_error_rad",num(r.yaw_error_rad)},{"hitch_error_rad",num(r.hitch_error_rad)},{"remaining_m",num(r.remaining_m)},
            {"end_long_m",num(r.end_long_m)},{"end_lat_m",num(r.end_lat_m)},{"end_yaw_rad",num(r.end_yaw_rad)},
            {"attach_ahead_m",num(r.attach_ahead_m)},{"attach_lateral_m",num(r.attach_lateral_m)},{"attach_yaw_rad",num(r.attach_yaw_rad)},
            {"presses",{{"engine",r.engine_presses},{"parking_brake",r.parking_brake_presses},{"gear_reverse",r.gear_reverse_presses},
                        {"gear_up",r.gear_up_presses},{"attach",r.attach_presses}}}};
}

ManeuverReport maneuver_report_from_json(const nlohmann::json& j) {
    ManeuverReport r;
    const auto num=[&](const char* k) {const auto it=j.find(k);return it!=j.end() && it->is_number()?it->get<double>():std::numeric_limits<double>::quiet_NaN();};
    r.plan_id=j.value("plan_id",std::uint64_t{0});r.source=j.value("source",0);r.state=maneuver_state_from(j.value("state",""));
    r.reason=j.value("reason","");r.replan=j.value("replan",false);r.replans=j.value("replans",0);r.attach_tries=j.value("attach_tries",0);
    r.parked=j.value("parked",false);r.uncoupled=j.value("uncoupled",false);r.phase=j.value("phase","");r.segment=j.value("segment",std::size_t{0});r.segments=j.value("segments",std::size_t{0});r.point=j.value("point",std::size_t{0});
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

std::string Maneuver::set(const Trajectory& t) {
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
    m_=t.model.value_or(base_);
    follower_=YardFollower(m_,fs);
    follower_.set(t);
    t_=t;stop_point_.reset();
    reason_.clear();end_=ManeuverState::Idle;shift_={};unknown_since_=-1;prep_={};last_={};geo_={};last_creep_t_=-1;
    still_since_=-1;creeps_=0;uncoupled_=false;disabled_since_=-1;started_=false;
    state_=ManeuverState::Prepare;since_=-1;
    log_.push_back(std::string("Maneuver: plan ")+std::to_string(t.plan_id)+(replan?" (replan "+std::to_string(replans_)+")":"")+", "+
                   std::to_string(follower_.segment_count())+" segment(s)");
    return {};
}

std::string Maneuver::take_over(const Trajectory& t) {
    const bool driving=end_==ManeuverState::Idle && (state_==ManeuverState::Prepare || state_==ManeuverState::Follow || state_==ManeuverState::Shift);
    if(t.points.empty() || t.source!=t_.source || !driving || !follower_.take_over(t)) return set(t);
    t_=t;stop_point_.reset();last_.segment=0;last_.point=0;
    log_.push_back("Maneuver: plan "+std::to_string(t.plan_id)+" goes on from the one driven, "+std::to_string(follower_.segment_count())+" segment(s)");
    return {};
}

bool Maneuver::uncouple(const std::string& why) {
    if(state_!=ManeuverState::Done) return false;
    state_=ManeuverState::Uncouple;end_=ManeuverState::Idle;reason_=why;since_=-1;still_since_=-1;unknown_since_=-1;uncoupled_=false;disabled_since_=-1;
    log_.push_back("Maneuver: dropping the trailer ("+why+")");
    return true;
}

ManeuverOutput Maneuver::update(const ManeuverInput& in) {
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

ManeuverReport Maneuver::report() const {
    ManeuverReport r;
    r.plan_id=t_.plan_id;r.source=int(t_.source);r.state=state_;r.reason=reason_;
    r.replan=state_==ManeuverState::ReplanWait && std::abs(last_in_.speed_mps)<s_.standing_mps;
    r.replans=replans_;r.attach_tries=attach_tries_;r.parked=parked_;r.uncoupled=uncoupled_;
    r.phase=to_string(last_.phase);r.segment=last_.segment;r.segments=follower_.segment_count();r.point=last_.point;r.cusps=last_.cusps;
    r.lateral_m=last_.lateral_m;r.yaw_error_rad=last_.yaw_error_rad;r.hitch_error_rad=last_.hitch_error_rad;r.remaining_m=last_.remaining_m;
    r.end_long_m=last_.end_long_m;r.end_lat_m=last_.end_lat_m;r.end_yaw_rad=last_.end_yaw_rad;
    r.attach_ahead_m=geo_.ahead;r.attach_lateral_m=geo_.lateral;r.attach_yaw_rad=geo_.yaw;
    r.engine_presses=engine_presses_;r.parking_brake_presses=parking_brake_presses_;r.gear_reverse_presses=gear_reverse_presses_;
    r.gear_up_presses=gear_up_presses_;r.attach_presses=attach_presses_;
    return r;
}

auto Maneuver::couple_geometry(const ManeuverInput& in) const -> CoupleGeometry {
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

void Maneuver::end_with(ManeuverState final_state,const std::string& why) {
    if(end_!=ManeuverState::Idle) return;   // already ending
    end_=final_state;reason_=why;state_=ManeuverState::Stopping;since_=-1;
    log_.push_back(std::string("Maneuver ")+to_string(final_state)+": "+why);
}

bool Maneuver::replan(const std::string& why) {
    if(state_!=ManeuverState::Prepare && state_!=ManeuverState::Follow && state_!=ManeuverState::Shift) return false;
    if(end_!=ManeuverState::Idle) return false;
    to_replan(why,false);
    return true;
}

void Maneuver::to_replan(const std::string& why,bool counted) {
    if(counted) ++replans_;
    if(counted && replans_>s_.max_replans) {fail("still off after "+std::to_string(s_.max_replans)+" replans ("+why+")");return;}
    state_=ManeuverState::ReplanWait;since_=-1;reason_=why;
    log_.push_back("Maneuver: stop and plan again ("+why+"), replan "+std::to_string(replans_));
}

void Maneuver::prepare(const ManeuverInput& in,bool standing) {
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

void Maneuver::follow(const ManeuverInput& in,bool standing,ManeuverOutput& o) {
    YardFollowInput fi;
    fi.t_s=in.t_s;fi.x_m=in.x_m;fi.y_m=in.y_m;fi.yaw_rad=in.yaw_rad;fi.hitch_rad=in.hitch_rad;fi.speed_mps=in.speed_mps;fi.steer_applied=in.steer_applied;
    fi.following_hitches=in.following_hitches;fi.park_point=in.park_point;fi.stop_point=stop_point_;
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
    const auto& first=t_.points.front();
    const RigState start{0,0,0,first.hitch_rad,first.following_hitches},actual{0,0,0,in.hitch_rad,in.following_hitches};
    const double angle=actual.max_articulation(follower_.model());
    const double hitch_limit=f.direction<0?s_.hitch_limit_rad:std::max(s_.hitch_limit_rad,start.max_articulation(follower_.model())+s_.forward_hitch_extra_rad);
    if(f.phase==YardPhase::Drive && std::isfinite(first.hitch_rad) && angle>hitch_limit) {
        o.throttle=0;o.brake=s_.stop_brake;
        to_replan("hitch angle "+std::to_string(int(std::lround(angle*180/std::numbers::pi)))+" deg");
        return;
    }
    // Coupling: the fifth wheel near the kingpin at the end of the last reversing segment.
    if(kingpin_ && f.direction<0 && f.segment+1==follower_.segment_count() && (f.phase==YardPhase::Drive || f.phase==YardPhase::SegmentStop) &&
       f.remaining_m<=s_.attach_watch_m) {
        geo_=couple_geometry(in);
        const double v=std::abs(in.speed_mps);
        if(std::isfinite(geo_.ahead) && std::abs(geo_.lateral)<=s_.attach_press_m && geo_.ahead-v*s_.attach_stop_lead_s-braking_distance_m(v,s_.attach_decel_mps2)<=s_.attach_aim_m) {
            state_=ManeuverState::AttachStop;o.throttle=0;o.brake=s_.stop_brake;
            log_.push_back("Maneuver: fifth wheel "+fmt(geo_.ahead)+" m ahead of the kingpin: stopping to couple");
        }
    }
}

void Maneuver::shift(const ManeuverInput& in,int need,bool standing) {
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

bool Maneuver::slow_enough(const ManeuverInput& in) {
    if(!(std::abs(in.speed_mps)<s_.attach_standing_mps)) {still_since_=-1;return false;}
    if(still_since_<0) still_since_=in.t_s;
    return in.t_s-still_since_>=s_.attach_standing_s;
}

bool Maneuver::disabled(const ManeuverInput& in,bool is_disabled,const char* what) {
    if(!in.coupling_read || !is_disabled) {disabled_since_=-1;return false;}
    if(disabled_since_<0) {disabled_since_=in.t_s;log_.push_back(std::string("Maneuver: the game disables ")+what+" (JobTarget "+what+"_disabled): not pressing");}
    if(in.t_s-disabled_since_>s_.disabled_wait_s) fail(std::string("the game disables ")+what+" ("+what+"_disabled for "+fmt(s_.disabled_wait_s)+" s)");
    return true;
}

bool Maneuver::coupled_known(const ManeuverInput& in) {
    if(in.coupled) {unknown_since_=-1;return true;}
    if(unknown_since_<0) unknown_since_=in.t_s;
    if(in.t_s-unknown_since_>s_.state_wait_s) fail("the coupling state is unknown");
    return false;
}

void Maneuver::attach_stop(const ManeuverInput& in,bool standing) {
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

void Maneuver::attach(const ManeuverInput& in) {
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

void Maneuver::drop(const ManeuverInput& in) {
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

void Maneuver::creep(const ManeuverInput& in,ManeuverOutput& o) {
    geo_=couple_geometry(in);
    o.front_rad=in.steer_applied*m_.front_per_unit;   // the wheel held
    if(!in.gear_known || in.gear_displayed>=0) {o.brake=s_.stop_brake;fail("not in reverse while creeping to the kingpin");return;}
    const double v=std::abs(in.speed_mps);
    if(!std::isfinite(geo_.ahead) || geo_.ahead-v*s_.attach_stop_lead_s-braking_distance_m(v,s_.attach_decel_mps2)<=s_.attach_aim_m ||
       geo_.distance()-v*s_.attach_stop_lead_s<=s_.attach_target_m || geo_.ahead<-s_.attach_overshoot_m) {
        state_=ManeuverState::AttachStop;o.throttle=0;o.brake=s_.stop_brake;return;
    }
    const double dt=last_creep_t_<0?.02:std::clamp(in.t_s-last_creep_t_,0.0,.1);
    last_creep_t_=in.t_s;
    const auto p=crawl_.update(s_.attach_creep_mps,0,-in.speed_mps,dt);
    o.throttle=p.throttle;o.brake=p.brake;
}

void Maneuver::ending(const ManeuverInput& in,bool standing) {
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

}  // namespace control
