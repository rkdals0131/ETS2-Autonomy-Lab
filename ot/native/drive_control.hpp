#pragma once
#include "drive_api.hpp"
#include <algorithm>
#include <array>
#include <cstring>
#include <mutex>

namespace ot {
// What the game reads from the semantical device besides the three axes: one
// retarderN pulse (-1 none), the engine brake held, a turn signal press (-1 left,
// 1 right, 0 none), an activate press and a press of one game control (OtDriveControl, -1 none).
struct DriveAuxFrame {
    int32_t retarder_pulse=-1;
    bool engine_brake=false;
    int32_t signal_pulse=0;
    bool activate=false;
    int32_t control=-1;
    bool operator==(const DriveAuxFrame&) const=default;
};
// Presses of one game input (or of several, by value), sent one at a time: each holds the input
// for press_ms (several game frames), then leaves gap_ms before the next, so each press reads as
// one. Up to Capacity wait; drop() discards them (a press in progress completes).
template<uint32_t Capacity=ot_drive_signal_queue>
class PressQueue {
public:
    bool push(int32_t value) {
        if(count_>=Capacity) return false;
        queue_[(head_+count_++)%Capacity]=value;return true;
    }
    void drop() {count_=0;}
    // The value held in this frame, 0 between presses.
    int32_t frame(uint64_t now,uint64_t press_ms,uint64_t gap_ms) {
        if(count_ && now>=ready_) {
            value_=queue_[head_];head_=(head_+1)%Capacity;--count_;
            until_=now+press_ms;ready_=until_+gap_ms;
        }
        return now<until_?value_:0;
    }
private:
    std::array<int32_t,Capacity> queue_{};
    uint32_t head_=0,count_=0;
    int32_t value_=0;
    uint64_t until_=0,ready_=0;
};
// The resident input callback and command worker share only this small state.
// Values are supplied by the native boundary after decoding and range checks.
//
// Driver takeover (manual activity bits ot_manual_*), per owned axis:
// - steering: the driver steers alone while active (the command is not added); the
//   session stays armed, so the controller decides whether to resume.
// - throttle: the driver overrides upward. The game sums both inputs, so the command adds
//   only what exceeds the driver's pedal (max of the two); brake 0 and the auxiliary
//   brakes are handed back while the pedal is pressed.
// - brake: ends the longitudinal assistance for this epoch: pedals and auxiliary brakes
//   are revoked, later commands keep only the other axes, and with none left the session
//   is released as manual.
// Arming is refused while the driver is active on a requested axis.
class DriveControl {
public:
    // A retarderN input selects step N while it is held. The step is pulsed when the
    // command changes and again every kRetarderRefreshMs, so a step changed by hand
    // returns to the command; after the controller lets go, step 0 is pulsed once.
    static constexpr uint64_t kRetarderPulseMs=50,kRetarderRefreshMs=500;
    // A turn signal press holds the lever input for kSignalPulseMs (several game frames),
    // then leaves kSignalGapMs before the next, so each press reads as one toggle. An
    // activate press is timed the same, in its own queue.
    static constexpr uint64_t kSignalPulseMs=100,kSignalGapMs=100;
    void configure(bool available,bool permitted,bool supported,const char* error="") {
        std::lock_guard lock(mutex_);release_locked(OtDriveReason::disabled);
        status_.available=available;status_.permitted=permitted;status_.profile_supported=supported;
        copy(status_.error,error);
    }
    bool request(const OtDriveRequest& request,uint64_t now,OtDriveStatus& result,uint32_t axes=ot_drive_all,uint32_t* actual_axes=nullptr,
                 const OtDriveAux* aux=nullptr,OtDriveAux* actual_aux=nullptr,uint32_t allowed_axes=ot_drive_all) {
        std::lock_guard lock(mutex_);expire(now);
        bool accepted=true;
        // The auxiliary brakes go with the pedals: whoever owns them owns the deceleration.
        const bool axes_ok=axes && axes<=allowed_axes && (!(axes&ot_drive_auxiliary) || (axes&ot_drive_pedals));
        if(request.action==OtDriveAction::arm) {
            if(!status_.available || !status_.permitted || !status_.profile_supported || !source_available_ || paused_ || status_.armed ||
               !axes_ok || (manual_owned(manual_axes_)&axes)) accepted=false;
            else {axes_=axes;revoked_=0;++status_.epoch;copy(status_.owner,request.owner);status_.armed=1;status_.reason=OtDriveReason::armed;status_.deadline_ms=now+200;status_.sequence=0;}
        } else if(request.action==OtDriveAction::command || request.action==OtDriveAction::disarm) {
            if(!status_.armed || request.epoch!=status_.epoch || std::strcmp(status_.owner,request.owner)) accepted=false;
            else if(request.action==OtDriveAction::disarm) release_locked(OtDriveReason::disarmed);
            else if(request.sequence<=status_.sequence || request.deadline_ms<=now || request.deadline_ms>now+200 || !axes_ok ||
                    ((axes&ot_drive_auxiliary) && (!aux || aux->retarder<0 || aux->retarder>ot_drive_retarder_steps))) accepted=false;
            else if(!(axes&~revoked_)) {release_locked(OtDriveReason::manual);accepted=false;}
            else {
                const auto granted=axes&~revoked_;
                axes_=granted;status_.sequence=request.sequence;status_.deadline_ms=request.deadline_ms;status_.steering=(granted&ot_drive_steering)?request.steering:0;status_.throttle=(granted&ot_drive_pedals)?request.throttle:0;status_.brake=(granted&ot_drive_pedals)?request.brake:0;status_.active=1;status_.reason=OtDriveReason::command;
                if(granted&ot_drive_auxiliary) {aux_=*aux;aux_.engine_brake=aux->engine_brake!=0;aux_active_=true;}
                else if(aux_active_) end_aux_locked();
            }
        }
        result=snapshot_locked(now);if(actual_axes) *actual_axes=axes_;
        if(actual_aux) *actual_aux=aux_active_?aux_:OtDriveAux{-1,0};
        return accepted;
    }
    // One turn signal press (-1 left, 1 right) by the armed owner and epoch.
    bool signal(const OtDriveRequest& request,uint64_t now,int32_t side,OtDriveStatus& result) {
        std::lock_guard lock(mutex_);expire(now);
        const bool accepted=owned_locked(request) && (side==-1 || side==1) && signals_.push(side);
        result=snapshot_locked(now);
        return accepted;
    }
    // One press of the game's activate input by the armed owner and epoch.
    bool activate(const OtDriveRequest& request,uint64_t now,OtDriveStatus& result) {
        std::lock_guard lock(mutex_);expire(now);
        const bool accepted=owned_locked(request) && activations_.push(1);
        result=snapshot_locked(now);
        return accepted;
    }
    // One press of a game control (OtDriveControl) by the armed owner and epoch; the controls in
    // ot_drive_pedal_controls only while this epoch holds the pedals. One queue for all controls,
    // so they reach the game in the order pressed.
    bool press(const OtDriveRequest& request,uint64_t now,uint32_t control,OtDriveStatus& result) {
        std::lock_guard lock(mutex_);expire(now);
        const bool known=control<static_cast<uint32_t>(OtDriveControl::count);
        const bool pedals=known && (!(ot_drive_pedal_controls&(uint64_t{1}<<control)) || (axes_&ot_drive_pedals));
        const bool accepted=owned_locked(request) && known && pedals && presses_.push(static_cast<int32_t>(control)+1);
        result=snapshot_locked(now);
        return accepted;
    }
    std::array<float,3> frame(uint64_t now,bool source_available,const std::array<float,3>& manual,uint32_t manual_axes) {
        std::lock_guard lock(mutex_);expire(now);
        source_available_=source_available;
        manual_axes_=manual_axes;
        status_.manual_steering=manual[0];status_.manual_throttle=manual[1];status_.manual_brake=manual[2];
        if(status_.armed && !source_available) release_locked(OtDriveReason::input_unavailable);
        if(status_.armed && (manual_axes_&ot_manual_brake) && (axes_&ot_drive_pedals)) {
            revoked_|=ot_drive_pedals|ot_drive_auxiliary;axes_&=~revoked_;
            status_.throttle=status_.brake=0;end_aux_locked();
            if(!axes_) release_locked(OtDriveReason::manual);
        }
        const bool throttle_override=status_.armed && (manual_axes_&ot_manual_throttle) && (axes_&ot_drive_pedals);
        aux_frame_=aux_locked(now,throttle_override);
        if(!status_.active) return {};
        std::array<float,3> result{(manual_axes_&ot_manual_steering)?0.f:-status_.steering,status_.throttle,status_.brake};
        if(throttle_override) {result[1]=std::max(0.f,status_.throttle-manual[1]);result[2]=0;}
        return result;
    }
    // The auxiliary inputs for the frame that the last frame() call computed.
    DriveAuxFrame aux_frame() {std::lock_guard lock(mutex_);return aux_frame_;}
    void release(OtDriveReason reason) {std::lock_guard lock(mutex_);release_locked(reason);}
    void paused(bool value) {std::lock_guard lock(mutex_);paused_=value;if(value) release_locked(OtDriveReason::paused);}
private:
    template<size_t N> static void copy(char(&target)[N],const char* source) {
        const auto count=std::min(std::strlen(source),N-1);std::memcpy(target,source,count);target[count]=0;
    }
    // Owned axes that driver activity touches.
    static uint32_t manual_owned(uint32_t manual) {
        return ((manual&ot_manual_steering)?ot_drive_steering:0u)|((manual&(ot_manual_throttle|ot_manual_brake))?ot_drive_pedals:0u);
    }
    void expire(uint64_t now) {if(status_.armed && now>=status_.deadline_ms) release_locked(OtDriveReason::expired);}
    bool owned_locked(const OtDriveRequest& request) const {
        return status_.armed && request.epoch==status_.epoch && request.owner && !std::strcmp(status_.owner,request.owner);
    }
    void end_aux_locked() {
        // Hand the retarder back off: a step left on would brake against the driver.
        if(aux_active_ && (aux_.retarder>0 || pulse_step_>0)) release_pulse_=true;
        aux_active_=false;aux_={};
    }
    void release_locked(OtDriveReason reason) {
        status_.armed=status_.active=0;status_.deadline_ms=0;status_.steering=status_.throttle=status_.brake=0;
        axes_=revoked_=0;end_aux_locked();
        signals_.drop();activations_.drop();presses_.drop(); // a press in progress completes; queued ones are dropped
        status_.reason=reason;status_.owner[0]=0;
    }
    // suspended: the driver's throttle override hands the retarder (step 0 once) and the
    // engine brake back; the commanded step is pulsed again when it ends.
    DriveAuxFrame aux_locked(uint64_t now,bool suspended) {
        const bool on=aux_active_ && !suspended;
        if(release_pulse_ || (aux_active_ && suspended && pulse_step_>0)) {release_pulse_=false;pulse_step_=0;pulse_until_=now+kRetarderPulseMs;last_pulse_=now;}
        else if(on && (aux_.retarder!=pulse_step_ || now-last_pulse_>=kRetarderRefreshMs)) {
            pulse_step_=aux_.retarder;pulse_until_=now+kRetarderPulseMs;last_pulse_=now;
        }
        DriveAuxFrame result;
        if(now<pulse_until_) result.retarder_pulse=pulse_step_;
        result.engine_brake=on && aux_.engine_brake;
        result.signal_pulse=signals_.frame(now,kSignalPulseMs,kSignalGapMs);
        result.activate=activations_.frame(now,kSignalPulseMs,kSignalGapMs)!=0;
        result.control=presses_.frame(now,kSignalPulseMs,kSignalGapMs)-1;
        return result;
    }
    OtDriveStatus snapshot_locked(uint64_t now) const {auto result=status_;result.command_window_ms=status_.armed?now+200:0;return result;}
    std::mutex mutex_;
    OtDriveStatus status_;
    bool source_available_=false,paused_=true;
    uint32_t axes_=0,manual_axes_=0,revoked_=0; // revoked_: axes the driver's brake took back this epoch
    OtDriveAux aux_{};
    bool aux_active_=false,release_pulse_=false;
    int32_t pulse_step_=-1;
    uint64_t pulse_until_=0,last_pulse_=0;
    PressQueue<> signals_,activations_; // turn signal sides (-1, 1); activate presses (1)
    PressQueue<ot_drive_press_queue> presses_; // game controls, OtDriveControl+1
    DriveAuxFrame aux_frame_{};
};
// SDK asks for each input separately. Only first_in_frame replaces this snapshot.
// Inputs 0..2 are the float axes, 3..8 the retarder0..5 buttons, 9 motorbrake, 10 and 11
// the left and right turn signal lever, 12 activate (loader 0.49.0), 13.. the game controls in
// OtDriveControl order (loader 0.50.0).
class DriveFrame {
public:
    static constexpr uint32_t kRetarderFirst=3,kMotorbrake=9,kLeftSignal=10,kRightSignal=11,kActivate=12,kControlFirst=13;
    static constexpr uint32_t kInputs=kControlFirst+static_cast<uint32_t>(OtDriveControl::count);
    void begin(std::array<float,3> values,DriveAuxFrame aux={}) {
        for(size_t i=0;i<3;++i) values_[i]=values[i];
        for(uint32_t i=kRetarderFirst;i<kInputs;++i) values_[i]=0;
        if(aux.retarder_pulse>=0 && aux.retarder_pulse<=ot_drive_retarder_steps) values_[kRetarderFirst+aux.retarder_pulse]=1;
        values_[kMotorbrake]=aux.engine_brake?1.f:0.f;
        values_[kLeftSignal]=aux.signal_pulse<0?1.f:0.f;values_[kRightSignal]=aux.signal_pulse>0?1.f:0.f;
        values_[kActivate]=aux.activate?1.f:0.f;
        if(aux.control>=0 && aux.control<static_cast<int32_t>(OtDriveControl::count)) values_[kControlFirst+aux.control]=1;
        next_=0;
    }
    bool next(uint32_t& index,float& value) {if(next_==kInputs) return false;index=next_;value=values_[next_++];return true;}
    static bool is_button(uint32_t index) {return index>=kRetarderFirst;}
private:
    std::array<float,kInputs> values_{};uint32_t next_=kInputs;
};
}
