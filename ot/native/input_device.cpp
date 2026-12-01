#include "input_device.hpp"
#include "drive_control.hpp"
#include "manual_input.hpp"
#include <windows.h>
#include <Xinput.h>
#include <mutex>

namespace ot {
namespace {
class InputDevice {
public:
    void configure(bool permitted,const char* path) noexcept {
        std::lock_guard lock(mutex_);profile_.reset();error_.clear();
        try {if(permitted) profile_=std::make_unique<ManualInput>(std::filesystem::path(std::u8string(reinterpret_cast<const char8_t*>(path))));}
        catch(const std::exception& e) {error_=e.what();}
        permitted_=permitted;control_.configure(available_,permitted_,bool(profile_),error_.c_str());
        sample();
    }
    bool request(const OtDriveRequest& request,OtDriveStatus& result,uint32_t axes=ot_drive_all,uint32_t* actual_axes=nullptr,
                 const OtDriveAux* aux=nullptr,OtDriveAux* actual_aux=nullptr,uint32_t allowed_axes=ot_drive_all) noexcept {
        std::lock_guard lock(mutex_);
        if(request.action==OtDriveAction::arm) sample();
        return control_.request(request,GetTickCount64(),result,axes,actual_axes,aux,actual_aux,allowed_axes);
    }
    bool signal(const OtDriveRequest& request,int32_t side,OtDriveStatus& result) noexcept {
        std::lock_guard lock(mutex_);
        return control_.signal(request,GetTickCount64(),side,result);
    }
    bool activate(const OtDriveRequest& request,OtDriveStatus& result) noexcept {
        std::lock_guard lock(mutex_);
        return control_.activate(request,GetTickCount64(),result);
    }
    bool press(const OtDriveRequest& request,uint32_t control,OtDriveStatus& result) noexcept {
        std::lock_guard lock(mutex_);
        return control_.press(request,GetTickCount64(),control,result);
    }
    void release(OtDriveReason reason) {std::lock_guard lock(mutex_);control_.release(reason);}
    void pause(bool paused) {std::lock_guard lock(mutex_);control_.paused(paused);}
    void available(bool value) {std::lock_guard lock(mutex_);available_=value;if(!value) active_=false;control_.configure(available_,permitted_,bool(profile_),error_.c_str());}
    static scs_result_t SCSAPIFUNC event(scs_input_event_t* event,scs_u32_t flags,scs_context_t context) noexcept {
        auto& self=*static_cast<InputDevice*>(context);std::lock_guard lock(self.mutex_);
        if(flags&SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame) {const auto axes=self.sample();self.frame_.begin(axes,self.control_.aux_frame());}
        float value{};
        if(!self.frame_.next(event->input_index,value)) return SCS_RESULT_not_found;
        if(DriveFrame::is_button(event->input_index)) event->value_bool.value=value!=0;
        else event->value_float.value=value;
        return SCS_RESULT_ok;
    }
    static void SCSAPIFUNC active(scs_u8_t active,scs_context_t context) noexcept {
        auto& self=*static_cast<InputDevice*>(context);std::lock_guard lock(self.mutex_);self.active_=active!=0;
        if(!active) self.control_.release(OtDriveReason::input_unavailable);
    }
private:
    std::array<float,3> sample() noexcept {
        PhysicalInput input;
        // SCS's first XInput gamepad is provisionally mapped to index 0. Verify
        // this mapping against disarmed game input before the first arm test.
        XINPUT_STATE state{};const auto pad_result=XInputGetState(0,&state);input.connected=pad_result==ERROR_SUCCESS;
        const bool source_known=pad_result==ERROR_SUCCESS || pad_result==ERROR_DEVICE_NOT_CONNECTED;
        if(connection_sampled_ && connected_!=input.connected) control_.release(OtDriveReason::input_unavailable);
        connected_=input.connected;connection_sampled_=true;
        if(input.connected) {const auto& pad=state.Gamepad;input.x=pad.sThumbLX/(pad.sThumbLX<0?32768.f:32767.f);input.right_trigger=pad.bRightTrigger/255.f;input.left_trigger=pad.bLeftTrigger/255.f;input.buttons=pad.wButtons;}
        constexpr int keys[]={'A',VK_LEFT,'D',VK_RIGHT,'W',VK_UP,'S',VK_DOWN};
        DWORD foreground{};GetWindowThreadProcessId(GetForegroundWindow(),&foreground);
        const bool in_game=foreground==GetCurrentProcessId();
        for(size_t i=0;i<8;++i) input.keys[i]=(GetAsyncKeyState(keys[i])&0x8000)!=0;
        const bool panic_down=in_game && (GetAsyncKeyState(VK_F11)&0x8000);
        std::array<float,3> result{};
        try {const auto manual=profile_?profile_->evaluate(input):ManualInput::Sample{};result=control_.frame(GetTickCount64(),active_ && source_known && bool(profile_) && !panic_down,manual.values,manual.active_axes);}
        catch(...) {control_.release(OtDriveReason::profile_unsupported);}
        if(panic_down) {result={};control_.release(OtDriveReason::panic);}
        return result;
    }
    std::mutex mutex_;
    DriveControl control_;
    std::unique_ptr<ManualInput> profile_;
    std::string error_;
    bool available_=false,permitted_=false,active_=false;
    bool connected_=false,connection_sampled_=false;
    DriveFrame frame_;
};
InputDevice device;
const OtDriveHost host{1,sizeof(OtDriveHost),&device,
    [](void* context,bool allowed,const char* path){static_cast<InputDevice*>(context)->configure(allowed,path);},
    [](void* context,const OtDriveRequest* request,OtDriveStatus* result){return static_cast<InputDevice*>(context)->request(*request,*result);},
    [](void* context,OtDriveReason reason){static_cast<InputDevice*>(context)->release(reason);},
    [](void* context,const OtDriveRequest* request,uint32_t axes,OtDriveStatus* result,uint32_t* actual){return static_cast<InputDevice*>(context)->request(*request,*result,axes,actual);},
    [](void* context,const OtDriveRequest* request,uint32_t axes,const OtDriveAux* aux,OtDriveStatus* result,uint32_t* actual,OtDriveAux* actual_aux){
        return static_cast<InputDevice*>(context)->request(*request,*result,axes,actual,aux,actual_aux,ot_drive_all_aux);},
    [](void* context,const OtDriveRequest* request,int32_t side,OtDriveStatus* result){return static_cast<InputDevice*>(context)->signal(*request,side,*result);},
    [](void* context,const OtDriveRequest* request,OtDriveStatus* result){return static_cast<InputDevice*>(context)->activate(*request,*result);},
    [](void* context,const OtDriveRequest* request,uint32_t control,OtDriveStatus* result){return static_cast<InputDevice*>(context)->press(*request,control,*result);},
    ot_drive_all_controls};
}
const OtDriveHost* drive_host() {return &host;}
void input_release(OtDriveReason reason) {device.release(reason);}
void input_pause(bool value) {device.pause(value);}
void input_shutdown() {device.available(false);device.release(OtDriveReason::input_unavailable);}
scs_result_t input_initialize(scs_u32_t version,const scs_input_init_params_t* params) {
    if(version!=SCS_INPUT_VERSION_1_00) return SCS_RESULT_unsupported;
    if(!params) return SCS_RESULT_invalid_parameter;
    const auto& sdk=*static_cast<const scs_input_init_params_v100_t*>(params);
    if(!sdk.common.game_id || std::strcmp(sdk.common.game_id,"eut2")) return SCS_RESULT_unsupported;
    // Order matches DriveFrame. Semantical inputs feed the mixes of the same name
    // (controls.sii "semantical.retarder3?0"), so no binding is needed. activate: the profiles'
    // "mix activate `keyboard.enter?0 | joy.b1?0 | semantical.activate?0`" (1.62.3.3 controls.sii).
    // The game controls from 13 on (loader 0.50.0) in OtDriveControl order: both profiles' mixes of
    // these names end in "| semantical.<name>?0" (e.g. "mix attach `keyboard.t?0 || ... |
    // semantical.attach?0`", "mix drive `semantical.drive?0`"; 1.62.3.3, read only).
    static constexpr scs_input_device_input_t inputs[]={{"steering","Steering",SCS_VALUE_TYPE_float},{"aforward","Throttle",SCS_VALUE_TYPE_float},{"abackward","Brake",SCS_VALUE_TYPE_float},
        {"retarder0","Retarder off",SCS_VALUE_TYPE_bool},{"retarder1","Retarder 1",SCS_VALUE_TYPE_bool},{"retarder2","Retarder 2",SCS_VALUE_TYPE_bool},
        {"retarder3","Retarder 3",SCS_VALUE_TYPE_bool},{"retarder4","Retarder 4",SCS_VALUE_TYPE_bool},{"retarder5","Retarder 5",SCS_VALUE_TYPE_bool},
        {"motorbrake","Engine brake",SCS_VALUE_TYPE_bool},{"lblinker","Left turn signal",SCS_VALUE_TYPE_bool},{"rblinker","Right turn signal",SCS_VALUE_TYPE_bool},
        {"activate","Activate",SCS_VALUE_TYPE_bool},
        {"attach","Attach or detach trailer",SCS_VALUE_TYPE_bool},{"parkingbrake","Parking brake",SCS_VALUE_TYPE_bool},
        {"gearup","Shift up",SCS_VALUE_TYPE_bool},{"geardown","Shift down",SCS_VALUE_TYPE_bool},{"gear0","Neutral",SCS_VALUE_TYPE_bool},
        {"geardrive","Gear drive",SCS_VALUE_TYPE_bool},{"gearreverse","Gear reverse",SCS_VALUE_TYPE_bool},
        {"drive","Drive",SCS_VALUE_TYPE_bool},{"reverse","Reverse",SCS_VALUE_TYPE_bool},
        {"light","Light modes",SCS_VALUE_TYPE_bool},{"hblight","High beam",SCS_VALUE_TYPE_bool},{"flasher4way","Hazard warning",SCS_VALUE_TYPE_bool},
        {"horn","Horn",SCS_VALUE_TYPE_bool},{"liftaxle","Lift axle",SCS_VALUE_TYPE_bool},{"liftaxlet","Trailer lift axle",SCS_VALUE_TYPE_bool},
        {"engine","Engine start stop",SCS_VALUE_TYPE_bool},{"cruiectrl","Cruise control",SCS_VALUE_TYPE_bool},
        {"cruiectrlinc","Cruise control speed up",SCS_VALUE_TYPE_bool},{"cruiectrldec","Cruise control speed down",SCS_VALUE_TYPE_bool},
        {"cruiectrlres","Cruise control resume",SCS_VALUE_TYPE_bool}};
    static_assert(std::size(inputs)==DriveFrame::kInputs);
    // Display names: letters, digits and spaces only. Game 1.62.3.3 refused the whole device for
    // "Engine start/stop" (game.log: "input_register_device: invalid display_name of input 28",
    // loader 0.50.0), which left steering and pedals unavailable too.
    static_assert([]{
        for(const auto& input:inputs)
            for(const char* c=input.display_name;*c;++c)
                if(!((*c>='a' && *c<='z') || (*c>='A' && *c<='Z') || (*c>='0' && *c<='9') || *c==' ')) return false;
        return true;
    }());
    static_assert([]{
        // The device's control inputs carry the press tail's names, in its order.
        const auto same=[](const char* a,const char* b) {while(*a && *a==*b) {++a;++b;} return *a==*b;};
        for(uint32_t i=0;i<static_cast<uint32_t>(OtDriveControl::count);++i)
            if(!same(inputs[DriveFrame::kControlFirst+i].name,ot_drive_control_names[i])) return false;
        return true;
    }());
    scs_input_device_t description{};description.name="ot_drive";description.display_name="OT Driving Commands";
    description.type=SCS_INPUT_DEVICE_TYPE_semantical;description.input_count=DriveFrame::kInputs;description.inputs=inputs;
    description.callback_context=&device;description.input_event_callback=InputDevice::event;description.input_active_callback=InputDevice::active;
    const auto result=sdk.register_device(&description);device.available(result==SCS_RESULT_ok);return result;
}
}
