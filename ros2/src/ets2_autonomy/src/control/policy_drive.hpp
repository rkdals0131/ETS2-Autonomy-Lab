#pragma once
#include "control/neural_drive.hpp"
#include "control/curve_lead.hpp"
#include "control/lcc_state.hpp"
#include "control/traj_reference.hpp"

namespace neural {

// Both adapters timestamp the observation, not the completion of inference.
inline void receive_policy(State& state,nlohmann::json& reply,const nlohmann::json& pose,int64_t stamp_ns) {
    reply["kind"]="answer";
    reply["mode"]="drive";
    reply["stamp_ns"]=stamp_ns;
    reply["pose"]=pose;
    state.receive(reply);
}

inline double age(const State& state,int64_t now_ns) {
    return state.answer?double(now_ns-state.answer->stamp_ns)/1e9:INFINITY;
}

// The lever can turn off after the reference switches to the new lane.
// Require a live policy at both acceptance and completion of a change.
inline bool lane_control(const State& state,double age_s,const Settings& settings,bool driving,bool driver_steering) {
    const auto& a=state.answer;
    return driving && !driver_steering && a && a->mode=="drive" &&
           !state.invalid && state.child_alive && (a->branch=="v3-hybrid" || a->branch=="v3-raw") &&
           age_s>=0 && age_s<=settings.max_age_s;
}

// Stay on the lane beside its middle or while following the previous policy reference.
inline bool keep_lane(const LanePath& lane,bool moved,int side,bool driver_steering,bool policy_reference,
                      double x,double y) {
    if(driver_steering) return false;
    if(policy_reference) return true;
    return !moved && side==0 && lane.remaining()>50 &&
           lane.project(x,y,lane.progress,lane.progress+LanePath::track_window_m).d<=.75*lane.width+1.5;
}

// The policy reference can follow the truck even after the truck has left
// the selected road. Test physical overlap against the original lane instead.
inline bool diverged(double offset,double heading_error,double width,bool changing) {
    return !changing && std::abs(offset)>width/2+truck_half_width_m &&
           offset*std::sin(heading_error)>0 && std::cos(heading_error)<std::cos(std::numbers::pi/6);
}

inline bool lane_frame(bool lane,const LaneFit& fit,bool steering) {return lane && (fit.on_lane || steering);}

template<class LaneS>
bool refind(const LanePath& lane,double rear_s,double front_m,int side,bool driver_steering,LaneS lane_s) {
    return driver_steering || lane_ends_under(lane,rear_s,rear_s+front_m,side,lane_s);
}

inline bool handback(bool was_on,bool on,Lcc lcc,std::optional<LaneMerge>& merge,
                     double s,double offset,double heading,double speed) {
    if(!was_on || on || lcc!=Lcc::Active) return false;
    merge=LaneMerge::start(s,offset,heading,speed);
    return true;
}

struct DirectDrive {
    DirectHold hold;
    SteerJoin join;
    int64_t last_stamp=0;
    bool was_held=false;
    std::optional<DirectControl::Now> now;
    Why why=Why::Off;

    Why select(Frame& f,const State& state,int64_t time_ns,const Settings& settings,bool zone_hold=false) {
        f.answer=state.answer.has_value();
        f.invalid=state.invalid;
        f.child_alive=state.child_alive;
        f.planner_drive=f.answer && state.answer->mode=="drive";
        f.answer_age_s=age(state,time_ns);
        why=gate(f,settings,zone_hold);
        now.reset();
        if(why==Why::Drives) now=state.answer->controls.smooth_at(f.answer_age_s);
        return why;
    }

    std::optional<float> step(SteerCycle& cycle,VirtualEps& eps,double applied,double speed,double dt,
                              const VirtualEps::Settings& settings) {
        const auto input=cycle.step(eps,join,applied,speed,dt,settings);
        if(!input) return {};
        return float(*input);
    }

    void release() {hold.reset();was_held=false;}

    std::optional<double> steer(SteerCycle& cycle,const State& state,double speed,double applied,double max_accel) {
        if(!now) {release();return {};}
        const auto held=hold.update(speed,direct_accel(*now,direct_brake_max_mps2,max_accel),applied,AccMpc::standstill_mps);
        const bool restart=state.answer->stamp_ns!=last_stamp || held.has_value()!=was_held;
        last_stamp=state.answer->stamp_ns;
        was_held=held.has_value();
        cycle.want(SteerSource::Direct,held?*held:direct_steer(*now),held?0:now->rate,restart);
        return held;
    }
};

// The actuator channels available to the game relay. Keep the same precision in SIL.
inline AccMpc::Output actuators(AccMpc::Output out,bool enabled,bool auxiliary) {
    out.throttle=enabled?float(out.throttle):0.f;
    out.brake=enabled?float(auxiliary?out.brake:AccMpc::folded_brake(out)):0.f;
    if(!enabled || !auxiliary) {out.retarder_step=0;out.engine_brake=false;}
    return out;
}

// The deceleration the ACC's lead (a vehicle or a stop line) requires, after the reaction distance.
inline double lead_need(const AccMpc::Input& in) {
    if(!in.lead_valid) return 0;
    const double closing=std::max(0.,in.ego_speed_mps-std::max(0.,in.lead_speed_mps));
    const double braking=in.lead_accel_mps2<-acc_leads::approach_mps2?-in.lead_accel_mps2:0;
    return std::max(braking,stop_line_decel_after_reaction(closing,in.lead_gap_m-acc_standstill_gap_m,0,stop_reaction_s));
}

// ISO 15622 keeps an ACC's jerk to 5 m/s^3 up to 5 m/s and 2.5 m/s^3 from 20 m/s: the limit of the rise.
// Ordinary braking builds up at 4 m/s^3. A firm request or one a safeguard or the lead needs passes at once.
class RequestJerk {
public:
    static constexpr double fall_mps3=4,firm_mps2=2.5;
    static double rise_mps3(double speed) {return 5-2.5*std::clamp((std::abs(speed)-5)/15,0.,1.);}
    double update(double request,double speed,double dt,bool urgent) {
        if(!std::isfinite(request)) {reset();return request;}
        const bool standing=std::abs(speed)<AccMpc::standstill_mps;
        // From a standstill the brake hold ends at once.
        if(standing && last_<0) last_=0;
        if(std::isfinite(last_) && std::isfinite(dt)) {
            const double step=std::max(0.,dt);
            request=std::min(request,last_+rise_mps3(speed)*step);
            if(!urgent && !standing && request>-firm_mps2) request=std::max(request,last_-fall_mps3*step);
        }
        return last_=request;
    }
    void reset() {last_=NAN;}
private:
    double last_=NAN;
};

struct Adjustments {
    bool vehicle_brake=false,arrival_hold=false,curve_floor=false;
};

inline Adjustments request(AccMpc::Input& in,const DirectControl::Now& now,uint8_t mode,
                           double vehicle_gap,double vehicle_speed,bool arrival,
                           const curve_lead::Lead* curve,double early_s,double brake_limit,double turn_margin=NAN) {
    const double raw=direct_accel(now,direct_brake_max_mps2,in.accel_max_mps2);
    double& a=in.accel_request_mps2;
    a=acc_leads::protect_vehicle(raw,vehicle_gap,vehicle_speed,in.ego_speed_mps,brake_limit);
    const bool guarded=a<raw;
    const bool hold=arrival && mode==AccMpc::Hold && std::abs(in.ego_speed_mps)<AccMpc::standstill_mps && a>0;
    if(hold) a=0;
    const double floor=curve?curve_lead::request_floor(*curve,in.ego_speed_mps,early_s,brake_limit):NAN;
    const bool floored=floor<a;
    if(floored) a=floor;
    // A turn wait is local to DriveCore. The policy scene can still show a
    // distant destination while the ACC already sees the much nearer line.
    if(std::isfinite(turn_margin) && in.lead_valid) {
        const double line=in.lead_gap_m-acc_standstill_gap_m+turn_margin;
        const double need=stop_line_decel(in.ego_speed_mps,line,turn_margin);
        a=std::min(a,-std::min(need,brake_limit));
    }
    if(a>0 && mode==AccMpc::Hold) in.resume=true;
    return {guarded,hold,floored};
}
} // namespace neural
