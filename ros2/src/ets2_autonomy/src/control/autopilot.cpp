#include "control/autopilot.hpp"

namespace autopilot {

std::vector<std::string> StartSequence::update(const StartInputs& in) {
    std::vector<std::string> lines;
    const auto fail=[&](std::string why) {fail_(in,std::move(why),lines);};
    const auto enter=[&](Phase p) {phase_=p;since_=in.t;tries_=0;changed_at_=NAN;};
    const auto rpm=[&] {return std::to_string(std::lround(in.engine_rpm));};
    for(int pass=0;pass<4;++pass) switch(phase_) {
    case Phase::Done:case Phase::Failed:
        return lines;
    case Phase::Restore:
        if((in.parking_brake && *in.parking_brake) || in.t-since_>settings.brake_wait_s) {
            phase_=Phase::Failed;
            lines.push_back(in.parking_brake && *in.parking_brake?"Autopilot: the parking brake is on again":"Autopilot: the parking brake did not come on again");
        }
        return lines;
    case Phase::Wait:
        // What needs no press is decided at once (engaged while driving: no brake held at all).
        if(in.at_destination) {fail("already at the destination");return lines;}
        if(in.speed<settings.backwards_mps) {fail("rolling backwards at "+std::to_string(std::lround(-in.speed*3.6))+" km/h");return lines;}
        if(in.speed>settings.moving_mps && in.gear!=Gear::Reverse) {
            phase_=Phase::Done;standing_=false;lines.push_back("Autopilot: already driving, no start needed");return lines;
        }
        if(in.t<settings.first_press_s) return lines;
        // Standing: nothing is pressed before LCC steers.
        if(!in.lane) {
            if(!lane_said_) {lane_said_=true;lines.push_back("Autopilot: waiting for LCC to take the lane ("+in.no_lane+")");}
            if(in.t>=settings.lane_wait_s) fail("not on a lane ("+in.no_lane+"): drive onto the lane, then engage");
            return lines;
        }
        enter(Phase::Engine);continue;
    case Phase::Engine: {
        const bool off=std::isfinite(in.engine_rpm) && in.engine_rpm<settings.engine_off_rpm;
        if(!tries_) {
            if(!off) {enter(Phase::ParkingBrake);continue;}
            ++engine_presses;++tries_;since_=in.t;done_.push_back("engine");
            lines.push_back("Autopilot: the engine is off ("+rpm()+" rpm): pressing engine");
            return lines;
        }
        if(std::isfinite(in.engine_rpm) && in.engine_rpm>=settings.engine_on_rpm) {
            lines.push_back("Autopilot: the engine runs ("+rpm()+" rpm)");enter(Phase::ParkingBrake);continue;
        }
        if(in.t-since_>settings.engine_wait_s) {
            if(tries_>=settings.presses) {fail("the engine did not start ("+rpm()+" rpm after "+std::to_string(tries_)+" engine presses; the game window in front?)");return lines;}
            ++engine_presses;++tries_;since_=in.t;lines.push_back("Autopilot: the engine did not start: pressing engine again");
        }
        return lines;
    }
    case Phase::ParkingBrake:
        if(!in.parking_brake) {
            if(in.t-since_>settings.state_wait_s) fail("the parking brake's state is unknown (no powertrain state)");
            return lines;
        }
        if(!*in.parking_brake) {
            if(tries_) {lines.push_back("Autopilot: the parking brake is off");released_parking_=true;}
            enter(Phase::Gear);continue;
        }
        if(!tries_ || in.t-since_>settings.brake_wait_s) {
            if(tries_>=settings.presses) {fail("the parking brake is still on after "+std::to_string(tries_)+" parkingbrake presses (the game window in front?)");return lines;}
            ++parking_brake_presses;++tries_;since_=in.t;
            if(tries_==1) done_.push_back("parking brake");
            lines.push_back(tries_==1?"Autopilot: the parking brake is on: pressing parkingbrake":"Autopilot: the parking brake is still on: pressing parkingbrake again");
        }
        return lines;
    case Phase::Gear:
        if(in.gear==Gear::Forward) {
            if(tries_) lines.push_back("Autopilot: drive engaged after "+std::to_string(tries_)+" gearup press"+(tries_>1?"es":""));
            phase_=Phase::Done;return lines;
        }
        if(in.gear==Gear::Unknown) {
            if(in.t-since_>settings.state_wait_s) fail("the gear is unknown (no actuation state)");
            return lines;
        }
        if(tries_) {
            if(in.gear!=pressed_gear_) {           // a step on the way (R -> N): let it settle, then press again
                if(!std::isfinite(changed_at_)) changed_at_=in.t;
                if(in.t-changed_at_<settings.gear_settle_s) return lines;
            } else if(in.t-since_<settings.gear_wait_s) return lines;
            if(tries_>=settings.gear_presses) {
                fail("drive not engaged after "+std::to_string(tries_)+" gearup presses (gear "+gear_name(in.gear)+"; the game window in front?)");return lines;
            }
        }
        if(!tries_) done_.push_back("gear");
        ++gear_up_presses;++tries_;since_=in.t;pressed_gear_=in.gear;changed_at_=NAN;
        lines.push_back(std::string("Autopilot: gear ")+gear_name(in.gear)+": pressing gearup");
        return lines;
    }
    return lines;
}

const char* StartSequence::phase_name(Phase p) {
    switch(p) {
    case Phase::Wait: return "wait";case Phase::Engine: return "engine";case Phase::ParkingBrake: return "parking_brake";
    case Phase::Gear: return "gear";case Phase::Done: return "done";case Phase::Restore: return "restore";case Phase::Failed: return "failed";
    }
    return "?";
}

void StartSequence::fail_(const StartInputs& in,std::string why,std::vector<std::string>& lines) {
    failure_=std::move(why);
    if(released_parking_ && in.parking_brake && !*in.parking_brake) {
        phase_=Phase::Restore;since_=in.t;++parking_brake_presses;
        lines.push_back("Autopilot start failed: "+failure_+"; setting the parking brake again");
        return;
    }
    phase_=Phase::Failed;lines.push_back("Autopilot start failed: "+failure_);
}

auto SteerWatch::update(double t,bool steered,double speed,const std::string& why,std::vector<std::string>& lines) -> Output {
    Output out;
    const auto kmh=[&] {return std::to_string(std::lround(std::abs(speed)*3.6))+" km/h";};
    if(state_==State::Stopped) {out.throttle_off=out.acc_off=out.hold_wheel=true;out.brake=float(settings.hold_brake);return out;}
    if(steered) {
        if(state_==State::Braking) {out.resumed=true;lines.push_back("Autopilot: steered again at "+kmh()+": the ACC drives on");}
        state_=State::Steered;why_.clear();return out;
    }
    if(state_==State::Steered) {state_=State::Coasting;since_=t;why_=why;lines.push_back("Autopilot: nobody steers ("+why+") at "+kmh()+": holding the wheel, no throttle");}
    out.throttle_off=out.hold_wheel=true;
    if(state_==State::Coasting && t-since_>=settings.grace_s) {
        char grace[16];std::snprintf(grace,sizeof grace,"%.1f",settings.grace_s);
        state_=State::Braking;since_=t;lines.push_back(std::string("Autopilot: nobody steers for ")+grace+" s ("+why+"): braking to a stop from "+kmh());
    }
    if(state_!=State::Braking) return out;
    out.acc_off=true;
    if(std::abs(speed)<settings.standing_mps) {
        state_=State::Stopped;out.brake=float(settings.hold_brake);
        lines.push_back("Autopilot: stopped without steering ("+why_+")");
        return out;
    }
    out.brake=float(settings.brake*std::clamp((t-since_)/settings.ramp_s,0.0,1.0));
    return out;
}

std::vector<std::string> Arrival::update(double t,bool holding,std::optional<bool> parking_brake,const std::string& where) {
    std::vector<std::string> lines;
    switch(phase_) {
    case Phase::Driving:
        if(holding) {phase_=Phase::Standing;since_=t;lines.push_back("Autopilot: stopped at "+where);}
        break;
    case Phase::Standing:
        if(!holding) {phase_=Phase::Driving;break;}
        if(t-since_<settings.hold_s) break;
        if(parking_brake && *parking_brake) {phase_=Phase::Done;parked_=true;lines.push_back("Autopilot: the parking brake is on");break;}
        if(!parking_brake) {                   // unknown: a press could release it; wait, then hand over
            if(t-since_>=settings.hold_s+settings.brake_wait_s) {phase_=Phase::Done;lines.push_back("Autopilot: the parking brake's state is unknown; not pressed");}
            break;
        }
        ++parking_brake_presses;++tries_;phase_=Phase::Parking;since_=t;
        lines.push_back("Autopilot: setting the parking brake");
        break;
    case Phase::Parking:
        if(parking_brake && *parking_brake) {phase_=Phase::Done;parked_=true;lines.push_back("Autopilot: the parking brake is on");break;}
        if(t-since_<=settings.brake_wait_s) break;
        if(tries_<settings.presses && parking_brake) {++parking_brake_presses;++tries_;since_=t;lines.push_back("Autopilot: the parking brake is not on: pressing parkingbrake again");break;}
        phase_=Phase::Done;lines.push_back("Autopilot: the parking brake did not come on");
        break;
    case Phase::Done:
        break;
    }
    return lines;
}

}  // namespace autopilot
