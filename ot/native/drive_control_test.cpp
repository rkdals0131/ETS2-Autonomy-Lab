/// 검증 수준: 구성요소 시험
/// @covers drive_control.hpp
/// @covers manual_input.hpp
#include "drive_control.hpp"
#include "manual_input.hpp"
#include <cmath>
#include <fstream>
#include <iostream>
#include <source_location>
#include <stdexcept>
#include <string>

static void check(bool value,std::source_location at=std::source_location::current()) {
    if(!value) throw std::runtime_error("Driving contract failed at line "+std::to_string(at.line()));
}
static bool near(const std::array<float,3>& a,const std::array<float,3>& b) {
    for(size_t i=0;i<3;++i) if(std::abs(a[i]-b[i])>1e-6f) return false;
    return true;
}
int main(int argc,char** argv) try {
    using namespace ot;
    DriveControl control;OtDriveStatus state;
    OtDriveRequest arm;arm.action=OtDriveAction::arm;arm.owner="controller_a";
    check(!control.request(arm,1000,state));
    control.configure(true,true,true);control.paused(false);control.frame(1000,true,{},false);
    check(control.request(arm,1000,state));const auto first_epoch=state.epoch;
    auto other=arm;other.owner="controller_b";check(!control.request(other,1001,state));
    OtDriveRequest command;command.action=OtDriveAction::command;command.owner=arm.owner;
    command.epoch=first_epoch;command.sequence=1;command.deadline_ms=1190;
    command.steering=.4f;command.throttle=.3f;command.brake=.2f;
    check(control.request(command,1010,state));
    const auto values=control.frame(1010,true,{},false);check(values==std::array<float,3>{-.4f,.3f,.2f});
    DriveFrame frame;frame.begin(values);uint32_t index;float value;
    check(frame.next(index,value) && index==0 && value==-.4f);
    command.sequence=2;command.throttle=.9f;check(control.request(command,1020,state));
    check(!control.request(arm,1021,state));control.release(OtDriveReason::panic);
    check(frame.next(index,value) && index==1 && value==.3f);
    check(frame.next(index,value) && index==2 && value==.2f);
    for(uint32_t i=3;i<DriveFrame::kInputs;++i) check(frame.next(index,value) && index==i && value==0 && DriveFrame::is_button(i));
    check(!frame.next(index,value));
    frame.begin(control.frame(1022,true,{},false));check(frame.next(index,value) && value==0);
    check(!control.request(command,1022,state));check(!state.armed);
    check(control.request(arm,1023,state));check(state.epoch>first_epoch);
    command.epoch=first_epoch;command.sequence=3;check(!control.request(command,1024,state));
    command.epoch=state.epoch;command.deadline_ms=1200;command.sequence=1;check(control.request(command,1030,state));
    check(!control.request(command,1040,state)); // Replay does not refresh expiry.
    command.sequence=2;command.deadline_ms=1300;check(!control.request(command,1050,state)); // Cannot extend beyond the issued 200 ms window.
    command.deadline_ms=1050;check(!control.request(command,1050,state));
    control.frame(1200,true,{},false);check(!control.request(command,1200,state));check(state.reason==OtDriveReason::expired);
    // Combined manual values may cancel; activity still counts. The driver's brake takes the
    // pedals back for the epoch and leaves steering; with nothing left the session ends.
    control.frame(1201,true,{},false);check(control.request(arm,1201,state));
    command.epoch=state.epoch;command.sequence=1;command.deadline_ms=1390;uint32_t granted=0;
    control.frame(1202,true,{},ot_manual_brake);check(control.request(command,1202,state,ot_drive_all,&granted));
    check(granted==ot_drive_steering && state.armed);check(control.frame(1203,true,{},0)==std::array<float,3>{-.4f,0,0});
    command.sequence=2;check(!control.request(command,1204,state,ot_drive_pedals));check(state.reason==OtDriveReason::manual && !state.armed);
    control.frame(1205,true,{},ot_manual_throttle);check(!control.request(arm,1205,state));control.frame(1206,true,{},0);check(control.request(arm,1206,state));
    control.paused(true);control.paused(false);check(!control.request(command,1207,state));check(!state.armed);
    check(control.request(arm,1208,state));control.frame(1209,false,{},false);check(!control.request(command,1209,state));
    check(state.reason==OtDriveReason::input_unavailable);
    // ACC leaves human steering untouched; LCC leaves human pedals untouched.
    control.frame(1300,true,{.5f,0,0},ot_manual_steering);
    check(control.request(arm,1300,state,ot_drive_pedals));
    command.epoch=state.epoch;command.sequence=1;command.deadline_ms=1490;
    uint32_t owned=0;check(control.request(command,1310,state,ot_drive_pedals,&owned));check(owned==ot_drive_pedals);
    check(control.frame(1311,true,{.5f,0,0},ot_manual_steering)==std::array<float,3>{0,.9f,.2f});
    // The driver's throttle overrides upward (the game sums both): max of the two, no brake.
    check(near(control.frame(1312,true,{0,.5f,0},ot_manual_throttle),{0,.4f,0}));
    check(control.frame(1313,true,{0,.95f,0},ot_manual_throttle)==std::array<float,3>{0,0,0});
    check(control.frame(1314,true,{},0)==std::array<float,3>{0,.9f,.2f});
    control.frame(1315,true,{0,0,.3f},ot_manual_brake);check(!control.request(command,1316,state));check(state.reason==OtDriveReason::manual);
    control.frame(1400,true,{0,.5f,0},ot_manual_throttle);check(control.request(arm,1400,state,ot_drive_steering));
    command.epoch=state.epoch;command.sequence=1;command.deadline_ms=1590;
    check(control.request(command,1410,state,ot_drive_steering));
    check(control.frame(1411,true,{0,.5f,0},ot_manual_throttle)==std::array<float,3>{-.4f,0,0});
    // Steering activity under LCC: the driver steers alone and the session stays armed.
    check(control.frame(1412,true,{.3f,0,0},ot_manual_steering)==std::array<float,3>{0,0,0});
    check(control.request(OtDriveRequest{},1413,state,ot_drive_all,&owned));check(state.armed && owned==ot_drive_steering);
    check(control.frame(1414,true,{},0)==std::array<float,3>{-.4f,0,0});
    // Adding the pedals under the driver's throttle is an override, not a release.
    command.sequence=2;check(control.request(command,1415,state,ot_drive_all,&owned));check(owned==ot_drive_all);
    check(near(control.frame(1416,true,{0,.5f,0},ot_manual_throttle),{-.4f,.4f,0}));
    // After the driver's brake the pedals stay revoked for the epoch; steering continues.
    control.frame(1417,true,{0,0,.2f},ot_manual_brake);check(control.request(OtDriveRequest{},1418,state,ot_drive_all,&owned));
    check(state.armed && owned==ot_drive_steering);
    command.sequence=3;check(control.request(command,1419,state,ot_drive_all,&owned));check(owned==ot_drive_steering);
    check(control.frame(1420,true,{},0)==std::array<float,3>{-.4f,0,0});
    control.release(OtDriveReason::disarmed);
    control.frame(1500,true,{},0);check(control.request(arm,1500,state,ot_drive_pedals));
    command.epoch=state.epoch;command.sequence=1;command.deadline_ms=1690;
    check(control.request(command,1510,state,ot_drive_all));check(control.request(OtDriveRequest{},1511,state,ot_drive_all,&owned));check(owned==ot_drive_all);
    control.release(OtDriveReason::panic);check(control.request(OtDriveRequest{},1512,state,ot_drive_all,&owned));check(owned==0 && !state.armed);
    // Auxiliary brakes: only with the pedals and the extended host; the retarder step is
    // pulsed on change and refreshed, the engine brake held, and step 0 pulsed on release.
    {
        DriveControl aux;aux.configure(true,true,true);aux.paused(false);aux.frame(2000,true,{},0);
        check(!aux.request(arm,2000,state,ot_drive_auxiliary|ot_drive_steering,nullptr,nullptr,nullptr,ot_drive_all_aux));
        check(!aux.request(arm,2000,state,ot_drive_all_aux));  // old hosts allow axes up to 3 only
        check(aux.request(arm,2000,state,ot_drive_pedals|ot_drive_auxiliary,nullptr,nullptr,nullptr,ot_drive_all_aux));
        OtDriveRequest c;c.action=OtDriveAction::command;c.owner=arm.owner;c.epoch=state.epoch;c.sequence=1;c.deadline_ms=2190;c.throttle=0;c.brake=.05f;
        const uint32_t acc=ot_drive_pedals|ot_drive_auxiliary;
        check(!aux.request(c,2010,state,acc,nullptr,nullptr,nullptr,ot_drive_all_aux));  // aux owned but no aux values
        OtDriveAux bad{6,0};check(!aux.request(c,2010,state,acc,nullptr,&bad,nullptr,ot_drive_all_aux));
        OtDriveAux want{3,1},got{};uint32_t aux_owned=0;
        check(aux.request(c,2010,state,acc,&aux_owned,&want,&got,ot_drive_all_aux));check(aux_owned==acc && got.retarder==3 && got.engine_brake==1);
        check(aux.frame(2011,true,{},0)==std::array<float,3>{0,0,.05f});check((aux.aux_frame()==DriveAuxFrame{3,true}));
        aux.frame(2011+DriveControl::kRetarderPulseMs,true,{},0);check((aux.aux_frame()==DriveAuxFrame{-1,true}));
        DriveFrame f;f.begin({0,0,.05f},DriveAuxFrame{3,true});
        for(uint32_t i=0;i<DriveFrame::kInputs;++i) {check(f.next(index,value) && index==i);check(value==(i==2?.05f:(i==3+3 || i==DriveFrame::kMotorbrake)?1.f:0.f));}
        c.sequence=2;c.deadline_ms=2340;check(aux.request(c,2150,state,acc,nullptr,&want,nullptr,ot_drive_all_aux));
        c.sequence=3;c.deadline_ms=2520;check(aux.request(c,2330,state,acc,nullptr,&want,nullptr,ot_drive_all_aux));
        aux.frame(2400,true,{},0);check(aux.aux_frame().retarder_pulse==-1);  // same step: no new pulse yet
        aux.frame(2011+DriveControl::kRetarderRefreshMs,true,{},0);check(aux.aux_frame().retarder_pulse==3);  // refreshed
        want={1,0};c.sequence=4;c.deadline_ms=2600;check(aux.request(c,2512,state,acc,nullptr,&want,nullptr,ot_drive_all_aux));
        aux.frame(2513,true,{},0);check((aux.aux_frame()==DriveAuxFrame{1,false}));
        // The driver's throttle hands the retarder back (step 0 once) and resumes it after.
        aux.frame(2520,true,{0,.3f,0},ot_manual_throttle);check((aux.aux_frame()==DriveAuxFrame{0,false}));
        aux.frame(2575,true,{0,.3f,0},ot_manual_throttle);check(aux.aux_frame().retarder_pulse==-1);
        aux.frame(2576,true,{},0);check((aux.aux_frame()==DriveAuxFrame{1,false}));
        aux.frame(2590,true,{},ot_manual_brake);  // the driver's brake ends the pedal session
        check((aux.aux_frame()==DriveAuxFrame{0,false}));  // step 0 pulsed once
        aux.frame(2590+DriveControl::kRetarderPulseMs,true,{},0);check((aux.aux_frame()==DriveAuxFrame{-1,false}));
        uint32_t after=9;OtDriveAux echo{};check(aux.request(OtDriveRequest{},2800,state,ot_drive_all,&after,nullptr,&echo,ot_drive_all_aux));
        check(after==0 && echo.retarder==-1 && state.reason==OtDriveReason::manual);
    }
    if(argc>1) {
        ManualInput profile{std::filesystem::path(argv[1])};PhysicalInput input{true};
        check(!profile.evaluate(input).active);
        input.keys[0]=input.keys[2]=true;auto sample=profile.evaluate(input);check(sample.values[0]==0 && sample.active);
        input.keys[2]=false;input.x=1;sample=profile.evaluate(input);check(sample.values[0]==0 && sample.active);
        input={true};input.x=.16f;input.right_trigger=.03f;input.left_trigger=.04f;check(!profile.evaluate(input).active);
        input.x=.16001f;check(profile.evaluate(input).active);input.x=0;input.right_trigger=.03001f;check(profile.evaluate(input).active);
        input.right_trigger=0;input.left_trigger=.04001f;check(profile.evaluate(input).active);
        input={false};input.keys[4]=true;sample=profile.evaluate(input);check(sample.active && sample.values[1]==1);
    }
    { // Turn signal presses: owner and epoch, a 100 ms press per toggle with 100 ms between,
      // queued up to four, dropped on release; the lever inputs are the last two buttons.
        DriveControl signals;signals.configure(true,true,true);signals.paused(false);signals.frame(2000,true,{},0);OtDriveStatus s;
        OtDriveRequest a;a.action=OtDriveAction::arm;a.owner="controller";check(signals.request(a,2000,s,ot_drive_steering));
        OtDriveRequest press=a;press.action=OtDriveAction::command;press.epoch=s.epoch;
        // Steering commands keep the session within its 200 ms windows meanwhile.
        auto keep=press;keep.sequence=0;
        const auto pulse=[&](uint64_t t) {keep.sequence++;keep.deadline_ms=t+190;check(signals.request(keep,t,s,ot_drive_steering));
                                          signals.frame(t,true,{},0);return signals.aux_frame().signal_pulse;};
        auto stranger=press;stranger.owner="someone";check(!signals.signal(stranger,2001,-1,s));
        auto stale=press;stale.epoch=s.epoch+1;check(!signals.signal(stale,2001,-1,s));
        check(!signals.signal(press,2001,0,s));
        check(signals.signal(press,2001,-1,s) && signals.signal(press,2001,1,s));
        check(pulse(2002)==-1 && pulse(2101)==-1 && pulse(2102)==0 && pulse(2201)==0 && pulse(2202)==1 && pulse(2301)==1 && pulse(2302)==0);
        DriveFrame lever;lever.begin({},DriveAuxFrame{-1,false,1});uint32_t i;float v;
        for(uint32_t k=0;k<DriveFrame::kInputs;++k) check(lever.next(i,v) && v==(i==DriveFrame::kRightSignal?1.f:0.f));
        for(int k=0;k<4;++k) check(signals.signal(press,2400,-1,s));
        check(!signals.signal(press,2400,-1,s)); // queue full
        check(pulse(2401)==0 && pulse(2402)==-1); // 100 ms after the last press ended
        signals.release(OtDriveReason::disarmed);signals.frame(2700,true,{},0);check(signals.aux_frame().signal_pulse==0);
    }
    { // Activate presses (loader 0.49.0, the game's activate mix): owner and epoch, timed like the
      // turn signal presses in a queue of their own (a lever press runs alongside), up to four
      // queued, dropped on release while a press in progress completes; the last device input.
        DriveControl c;c.configure(true,true,true);c.paused(false);c.frame(3000,true,{},0);OtDriveStatus s;
        OtDriveRequest a;a.action=OtDriveAction::arm;a.owner="controller";
        OtDriveRequest early=a;early.action=OtDriveAction::command;check(!c.activate(early,3000,s)); // not armed
        check(c.request(a,3000,s,ot_drive_steering));
        OtDriveRequest press=a;press.action=OtDriveAction::command;press.epoch=s.epoch;
        auto keep=press;keep.sequence=0;
        const auto at=[&](uint64_t t) {keep.sequence++;keep.deadline_ms=t+190;check(c.request(keep,t,s,ot_drive_steering));
                                       c.frame(t,true,{},0);return c.aux_frame();};
        auto stranger=press;stranger.owner="someone";check(!c.activate(stranger,3001,s));
        auto stale=press;stale.epoch=s.epoch+1;check(!c.activate(stale,3001,s));
        check(c.activate(press,3001,s) && c.activate(press,3001,s) && c.signal(press,3001,-1,s));
        const auto first=at(3002);check(first.activate && first.signal_pulse==-1);
        check(at(3101).activate && !at(3102).activate && !at(3201).activate && at(3202).activate && !at(3302).activate);
        DriveFrame device;device.begin({},DriveAuxFrame{-1,false,0,true});uint32_t i;float v;
        for(uint32_t k=0;k<DriveFrame::kInputs;++k) check(device.next(i,v) && i==k && v==(i==DriveFrame::kActivate?1.f:0.f) && (i<3 || DriveFrame::is_button(i)));
        check(DriveFrame::kActivate==12 && DriveFrame::kActivate==DriveFrame::kControlFirst-1); // 0.49.0's last input, the game controls after it
        for(int k=0;k<4;++k) check(c.activate(press,3400,s));
        check(!c.activate(press,3400,s)); // queue full
        check(!at(3401).activate && at(3402).activate); // 100 ms after the last press ended
        c.release(OtDriveReason::disarmed);
        c.frame(3450,true,{},0);check(c.aux_frame().activate);  // the press in progress completes
        c.frame(3502,true,{},0);check(!c.aux_frame().activate);
        c.frame(3700,true,{},0);check(!c.aux_frame().activate); // the three queued ones were dropped
        check(!c.activate(press,3701,s));
    }
    { // Game control presses (loader 0.50.0): owner and epoch like activate; one queue of
      // ot_drive_press_queue for all controls, sent in order; the pedal controls (parking brake,
      // gears, engine, cruise control) need the pedals in this epoch; the device inputs follow
      // OtDriveControl after activate.
        DriveControl c;c.configure(true,true,true);c.paused(false);c.frame(4000,true,{},0);OtDriveStatus s;
        OtDriveRequest a;a.action=OtDriveAction::arm;a.owner="controller";
        const auto id=[](OtDriveControl k){return static_cast<uint32_t>(k);};
        OtDriveRequest early=a;early.action=OtDriveAction::command;check(!c.press(early,4000,id(OtDriveControl::attach),s)); // not armed
        check(c.request(a,4000,s,ot_drive_steering)); // LCC only: no pedals
        OtDriveRequest press=a;press.action=OtDriveAction::command;press.epoch=s.epoch;
        auto keep=press;keep.sequence=0;
        const auto at=[&](uint64_t t,uint32_t axes=ot_drive_steering) {keep.sequence++;keep.deadline_ms=t+190;check(c.request(keep,t,s,axes));
                                       c.frame(t,true,{},0);return c.aux_frame();};
        auto stranger=press;stranger.owner="someone";check(!c.press(stranger,4001,id(OtDriveControl::attach),s));
        auto stale=press;stale.epoch=s.epoch+1;check(!c.press(stale,4001,id(OtDriveControl::attach),s));
        check(!c.press(press,4001,static_cast<uint32_t>(OtDriveControl::count),s)); // unknown control
        // Without the pedals: attach, lights and the horn go; the parking brake, gears and engine do not.
        for(auto k:{OtDriveControl::parkingbrake,OtDriveControl::reverse,OtDriveControl::gearreverse,OtDriveControl::engine,OtDriveControl::cruiectrl})
            check(!c.press(press,4001,id(k),s));
        check(c.press(press,4001,id(OtDriveControl::attach),s) && c.press(press,4001,id(OtDriveControl::horn),s) && c.activate(press,4001,s));
        const auto first=at(4002);check(first.control==int32_t(id(OtDriveControl::attach)) && first.activate); // runs alongside activate
        check(at(4101).control==int32_t(id(OtDriveControl::attach)) && at(4102).control==-1 && at(4201).control==-1);
        check(at(4202).control==int32_t(id(OtDriveControl::horn)) && at(4302).control==-1);
        // With the pedals (a new epoch): the pedal controls go, in the order pressed.
        c.release(OtDriveReason::disarmed);
        check(c.request(a,4400,s,ot_drive_all));press.epoch=s.epoch;keep=press;keep.sequence=0;
        check(c.press(press,4401,id(OtDriveControl::parkingbrake),s) && c.press(press,4401,id(OtDriveControl::gear0),s) && c.press(press,4401,id(OtDriveControl::reverse),s));
        check(at(4402,ot_drive_all).control==int32_t(id(OtDriveControl::parkingbrake)) && at(4502,ot_drive_all).control==-1 &&
              at(4602,ot_drive_all).control==int32_t(id(OtDriveControl::gear0)) && at(4702,ot_drive_all).control==-1 &&
              at(4802,ot_drive_all).control==int32_t(id(OtDriveControl::reverse)));
        // The device frame: the held control's input is 1, all others 0; controls are buttons.
        DriveFrame device;DriveAuxFrame aux;aux.control=int32_t(id(OtDriveControl::engine));device.begin({},aux);uint32_t i;float v;
        for(uint32_t k=0;k<DriveFrame::kInputs;++k) check(device.next(i,v) && i==k && v==(i==DriveFrame::kControlFirst+id(OtDriveControl::engine)?1.f:0.f) && (i<3 || DriveFrame::is_button(i)));
        check(DriveFrame::kControlFirst==DriveFrame::kActivate+1 && DriveFrame::kInputs==DriveFrame::kControlFirst+id(OtDriveControl::count));
        // The shared queue holds ot_drive_press_queue; a release drops the rest, the press in progress completes.
        c.release(OtDriveReason::disarmed);
        check(c.request(a,5000,s,ot_drive_all));press.epoch=s.epoch;keep=press;keep.sequence=0;
        for(uint32_t k=0;k<ot_drive_press_queue;++k) check(c.press(press,5000,id(OtDriveControl::light),s));
        check(!c.press(press,5000,id(OtDriveControl::light),s));
        check(at(5002,ot_drive_all).control==int32_t(id(OtDriveControl::light))); // 100 ms after the reverse press ended
        c.release(OtDriveReason::disarmed);
        c.frame(5050,true,{},0);check(c.aux_frame().control==int32_t(id(OtDriveControl::light)));
        c.frame(5102,true,{},0);check(c.aux_frame().control==-1);
        c.frame(5400,true,{},0);check(c.aux_frame().control==-1);
        // The driver's brake takes the pedals back: pedal controls stop, the others still go.
        check(c.request(a,6000,s,ot_drive_all));press.epoch=s.epoch;keep=press;keep.sequence=0;
        c.frame(6001,true,{0,0,1},ot_manual_brake);
        check(!c.press(press,6002,id(OtDriveControl::parkingbrake),s) && c.press(press,6002,id(OtDriveControl::hblight),s));
        // Masks: every control registered, the pedal set inside it.
        check(ot_drive_all_controls==(uint64_t{1}<<id(OtDriveControl::count))-1 && (ot_drive_pedal_controls&~ot_drive_all_controls)==0);
        check(!(ot_drive_pedal_controls&ot_drive_control_bit(OtDriveControl::attach)) && (ot_drive_pedal_controls&ot_drive_control_bit(OtDriveControl::engine)));
    }
    if(argc>2) { // Live profile: pedals gate on a custom modifier, deadzones 0/0.
        ManualInput profile{std::filesystem::path(argv[2])};PhysicalInput input{true};
        auto sample=profile.evaluate(input);check(!sample.active && sample.values==std::array<float,3>{});
        input.right_trigger=.001f;check(profile.evaluate(input).active); // Without a deadzone trigger noise is takeover.
        input.right_trigger=.5f;sample=profile.evaluate(input);check(sample.active && sample.values[1]==.5f);
        // Holding LB (joy.b5) freezes the game's throttle; the pull still counts as activity.
        input.buttons=0x0100;input.right_trigger=.8f;sample=profile.evaluate(input);check(sample.active && sample.values[1]==.5f);
        input.buttons=0;sample=profile.evaluate(input);check(sample.values[1]==.8f);
        input={false};input.keys[6]=true;sample=profile.evaluate(input);check(sample.active && sample.values[2]==1);
        // Doubled operators have no verified engine meaning and reject the profile.
        const auto path=std::filesystem::temp_directory_path()/"ot_drive_operator_test.sii";
        const auto loads=[&](const char* steering) {
            {std::ofstream file(path);file<<"SiiNunit\n{\ninput_config : _nameless.t {\n"
                " config_lines[0]: \"device keyboard `di8.keyboard`\"\n config_lines[1]: \"device joy `xinput.xinput_gamepad_1`\"\n"
                " config_lines[2]: \"mix dsteering `"<<steering<<"`\"\n"
                " config_lines[3]: \"mix steering `dsteering - semantical.steering?0`\"\n"
                " config_lines[4]: \"mix forward `keyboard.w?0 + semantical.aforward?0`\"\n"
                " config_lines[5]: \"mix backward `keyboard.s?0 + semantical.abackward?0`\"\n}\n}\n";}
            try {ManualInput accepted{path};return true;} catch(const std::exception&) {return false;}
        };
        check(loads("keyboard.a?0 & (! keyboard.d?0)"));check(!loads("keyboard.a?0 && keyboard.d?0"));check(!loads("keyboard.a?0 || keyboard.d?0"));
        std::filesystem::remove(path);
    }
    std::cout<<"Driving owner, epoch, expiry, takeover and override, auxiliary brake, turn signal, activate, game control and SDK frame contracts passed\n";
} catch(const std::exception& e) {std::cerr<<e.what()<<"\n";return 1;}
