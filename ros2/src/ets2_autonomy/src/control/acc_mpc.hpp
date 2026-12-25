#pragma once
#include "control/standstill.hpp"
// The upper MPC asks for acceleration. The allocator uses coasting, retarder
// steps 1-4, the service brake and, for sustained deceleration, retarder 5. The generated
// step is fixed at 50 ms, so the 50 Hz node calls update() every frame and the controller
// steps on its own 50 ms schedule, holding its outputs in between.
// Mass: an RLS estimator inside the controller learns 20.3 t / m from throttle windows (the
// throttle map the allocator inverts, road grade from pitch_rad) and scales the allocator
// maps and the MPC's acceleration limits; the brake efficiency is learnt from braking. With
// the applied pedals and retarder (actuation_valid) it also learns while the driver drives.
// A non-finite throttle, brake or acceleration request (the controller's state is lost) gives
// status NonFinite: no throttle, and the last finite brake, retarder and engine brake held (a
// braking ACC keeps braking, a coasting one does not brake suddenly); drive_speed then ends the
// session (acc_fault).
#include "ACC_Controller.h"
#include "control/rig_braking.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <memory>
#include <optional>

static_assert(rig_reference_mass_kg==ets2::acc_mass_ref_kg);

class AccMpc {
public:
    static constexpr double period_s=.05;
    // The generated controller's standstill: below it a request of at most 0 gets the HOLD brake.
    static constexpr double standstill_mps=standstill::acc_hold;
    // The generated MPC's lowest a_des outside EMERGENCY, m/s^2.
    static constexpr double comfort_decel_mps2=3.0;
    enum Mode : uint8_t {Off,Cruise,Follow,Stop,Hold,Go,Emergency};
    enum Status : uint8_t {Ok,NonFinite};
    struct Input {
        bool enable=false;double set_speed_mps=0,time_gap_s=2,ego_speed_mps=0,ego_accel_mps2=0;
        bool lead_valid=false;double lead_gap_m=0,lead_speed_mps=0,lead_accel_mps2=0; // gap bumper to bumper
        bool resume=false;double engine_rpm=0;int32_t gear=0; // SDK engine gear, 0 neutral
        double pitch_rad=0;       // road grade, uphill positive; 0/NaN unknown
        double mass_prior_kg=0;   // truck + trailer + cargo; 0/NaN unknown (starts at 20.3 t)
        double engine_torque_nm=NAN,output_torque_nm=NAN; // measured (PowertrainState); NaN: the engine model
        std::optional<ets2::AccPowertrain> powertrain;    // the truck's; none: the one in use stays
        bool actuation_valid=false;double throttle_applied=0,brake_applied=0;int32_t retarder_applied=-1; // NaN/-1: own command
        // The acceleration ceiling and the ramp to a lower set speed (driving_style.hpp); NaN: the controller's own.
        // set_speed_brakes: that ramp may take the service brake, not the auxiliary brakes alone.
        double accel_max_mps2=NAN,set_speed_down_mps2=NAN;bool set_speed_brakes=false;
        // An acceleration request in place of the MPC's (drive_speed's neural_drive), NaN none: the allocator
        // spends it as the MPC's own. At standstill a request of at most 0 gets the HOLD brake (0.2) instead:
        // the game's automatic gearbox creeps at idle.
        double accel_request_mps2=NAN;
    };
    struct Output {
        double throttle=0,brake=0;int32_t retarder_step=0;bool engine_brake=false;
        double a_des_mps2=0;uint8_t mode=Off;
        double mass_kg=0,mass_sigma_kg=0;bool mass_valid=false;
        double brake_scale=1;     // service brake deceleration per unit input against the 20.3 t table (learnt or from the mass)
        uint8_t status=Ok;
    };
    // The generated step's output (unclamped) against the last output: clamped, or the safe
    // output (header) when it is not finite.
    static Output checked(const Output& raw,const Output& last) {
        if(!std::isfinite(raw.throttle) || !std::isfinite(raw.brake) || !std::isfinite(raw.a_des_mps2)) {
            auto safe=last;safe.throttle=0;safe.status=NonFinite;return safe;
        }
        auto out=raw;out.throttle=std::clamp(raw.throttle,0.0,1.0);out.brake=std::clamp(raw.brake,0.0,1.0);out.retarder_step=std::clamp(raw.retarder_step,0,5);out.status=Ok;
        return out;
    }
    AccMpc():controller_(std::make_unique<ets2::AccController>()) {controller_->initialize();}
    AccMpc(const AccMpc& src):controller_(std::make_unique<ets2::AccController>(*src.controller_)),output_(src.output_),next_(src.next_),stepped_(src.stepped_),truck_(src.truck_),learnt_(src.learnt_) {}
    // What a new session keeps of the last one: the torque, the retarder and the mass learnt.
    void keep_learnt(const AccMpc& last) {
        truck_=last.truck_;controller_->set_powertrain(last.controller_->powertrain());
        learnt_=last.output_.mass_valid?Learnt{last.output_.mass_kg,last.prior_kg_}:last.learnt_;
    }
    const ets2::AccPowertrain& powertrain() const {return controller_->powertrain();}
    AccMpc(AccMpc&&) noexcept=default;
    AccMpc& operator=(AccMpc&&) noexcept=default;
    // t: monotonic seconds. Steps once per 50 ms; after a stall it steps once and restarts
    // the schedule rather than catching up.
    const Output& update(const Input& in,double t) {
        if(stepped_ && t<next_) return output_;
        ets2::AccController::ExtU_ACC_Controller_T u{};
        u.enable=in.enable;u.set_speed_mps=finite(in.set_speed_mps);u.time_gap_s=finite(in.time_gap_s);
        u.ego_speed_mps=finite(in.ego_speed_mps);
        u.ego_accel_mps2=std::abs(in.ego_speed_mps)<standstill_mps?0:finite(in.ego_accel_mps2); // contract: 0 at standstill
        u.lead_valid=in.lead_valid && std::isfinite(in.lead_gap_m) && std::isfinite(in.lead_speed_mps);
        u.lead_gap_m=u.lead_valid?in.lead_gap_m:0;u.lead_speed_mps=u.lead_valid?in.lead_speed_mps:0;
        u.lead_accel_mps2=u.lead_valid?finite(in.lead_accel_mps2):0;
        u.resume=in.resume;u.engine_rpm=finite(in.engine_rpm);u.gear=in.gear;
        u.pitch_rad=in.pitch_rad; // NaN means unknown in the contract
        prior_kg_=in.mass_prior_kg;
        u.mass_prior_kg=learnt_ && std::abs(learnt_->prior_kg-in.mass_prior_kg)<1000?learnt_->mass_kg:in.mass_prior_kg;
        u.engine_torque_nm=in.engine_torque_nm;u.output_torque_nm=in.output_torque_nm;
        if(in.powertrain && !same_truck(*in.powertrain,truck_)) {truck_=*in.powertrain;controller_->set_powertrain(truck_);learnt_.reset();}
        u.actuation_valid=in.actuation_valid;u.throttle_applied=in.throttle_applied;u.brake_applied=in.brake_applied;u.retarder_applied=in.retarder_applied;
        u.accel_max_mps2=in.accel_max_mps2;u.set_speed_down_mps2=in.set_speed_down_mps2;u.set_speed_brakes=in.set_speed_brakes;
        // ACC가 정지한 선행차나 정지선 때문에 HOLD에 들어가도 배분기는 속도 0.1 m/s 이상에서
        // 외부 요청을 그대로 쓴다. 출발 조건이 성립하기 전에는 미세 감속으로 정지 제동을 풀지 않는다.
        const bool keep_hold=output_.mode==Hold && !in.resume && u.lead_valid && u.lead_speed_mps<=0 && in.accel_request_mps2<=0;
        u.accel_request=std::isfinite(in.accel_request_mps2) && !keep_hold;
        u.accel_request_mps2=in.accel_request_mps2;
        controller_->setExternalInputs(&u);controller_->step();
        const auto& y=controller_->getExternalOutputs();
        output_=checked({y.throttle,y.brake,y.retarder_step,y.engine_brake,y.a_des_mps2,y.mode,y.mass_est_kg,y.mass_sigma_kg,y.mass_valid,y.brake_scale},output_);
        next_=stepped_ && t-next_<period_s?next_+period_s:t+period_s;stepped_=true;
        return output_;
    }
    const Output& output() const {return output_;}
    // Without the auxiliary-brake axis (loader < 0.42) the retarder step is folded into the
    // service brake: brake input with the same added deceleration at 70 km/h, measured on
    // the automatic gearbox with the trailer (docs/31, acc-20261020-192243): steps 1-4 add
    // 0.05/0.21/0.31/0.39 m/s^2 over coasting, step 5 2.25; brake adds ~22.7 m/s^2 per unit.
    static double folded_brake(const Output& out) {
        static constexpr std::array<double,6> equivalent{0,.002,.009,.014,.017,.099};
        return std::clamp(out.brake+equivalent[std::clamp(out.retarder_step,0,5)],0.0,1.0);
    }
private:
    static double finite(double x) {return std::isfinite(x)?x:0;}
    std::unique_ptr<ets2::AccController> controller_; // ~250 kB of MPC state: on the heap
    Output output_;
    double next_=0;bool stepped_=false;
    static bool same_truck(const ets2::AccPowertrain& a,const ets2::AccPowertrain& b) {
        const auto near_to=[](double x,double y) {return std::abs(x-y)<1e-3;};
        return a.gears==b.gears && a.retarder_steps==b.retarder_steps && near_to(a.differential,b.differential) && near_to(a.wheel_radius_m,b.wheel_radius_m)
            && std::equal(std::begin(a.ratio),std::end(a.ratio),std::begin(b.ratio),near_to);
    }
    struct Learnt {double mass_kg=0,prior_kg=0;};
    ets2::AccPowertrain truck_;std::optional<Learnt> learnt_;double prior_kg_=NAN;
};
