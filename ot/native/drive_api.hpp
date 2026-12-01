#pragma once
#include <cstddef>
#include <cstdint>

// Optional resident-loader capability. No C++ ownership crosses DLL boundaries.
enum class OtDriveAction:uint32_t {status,arm,command,disarm};
enum class OtDriveReason:uint32_t {disabled,disarmed,armed,command,expired,manual,paused,panic,disconnected,unloaded,input_unavailable,profile_unsupported};
struct OtDriveRequest {
    OtDriveAction action{};
    const char* owner{};
    uint64_t epoch{},sequence{},deadline_ms{};
    float steering{},throttle{},brake{};
};
struct OtDriveStatus {
    uint32_t available{},permitted{},profile_supported{},armed{},active{};
    OtDriveReason reason=OtDriveReason::disabled;
    uint64_t epoch{},sequence{},deadline_ms{},command_window_ms{};
    float steering{},throttle{},brake{};
    float manual_steering{},manual_throttle{},manual_brake{};
    char owner[129]{},error[256]{};
};
// Auxiliary brakes, owned with ot_drive_auxiliary: retarder step 0..5 (the game's
// semantical retarder0..5 mixes) and the engine brake held (semantical motorbrake).
struct OtDriveAux {
    int32_t retarder{};
    uint32_t engine_brake{};
};
struct OtDriveHost {
    uint32_t abi,size;
    void* context;
    void (*configure)(void*,bool,const char*);
    bool (*request)(void*,const OtDriveRequest*,OtDriveStatus*);
    void (*release)(void*,OtDriveReason);
    // Optional ABI-1 tail. Prefix request retains all-axis ownership for old cores.
    bool (*request_axes)(void*,const OtDriveRequest*,uint32_t,OtDriveStatus*,uint32_t*);
    // Optional ABI-1 tail: request_axes plus the auxiliary brakes (axes up to 7). The
    // aux argument may be null; the last argument receives the commanded aux state.
    bool (*request_aux)(void*,const OtDriveRequest*,uint32_t,const OtDriveAux*,OtDriveStatus*,uint32_t*,OtDriveAux*);
    // Optional ABI-1 tail: one press of the turn signal lever, -1 left or 1 right (the
    // game's semantical lblinker/rblinker toggles), by the armed owner and epoch of the
    // request (any axes). Presses queue (up to ot_drive_signal_queue) and are sent one at a
    // time; a release drops the queue.
    bool (*signal)(void*,const OtDriveRequest*,int32_t,OtDriveStatus*);
    // Optional ABI-1 tail (loader 0.49.0): one press of the game's activate input (the mix
    // "activate": Enter, e.g. paying at a manual toll booth), by the armed owner and epoch of
    // the request (any axes). Timed and queued like the turn signal presses, in its own queue.
    bool (*activate)(void*,const OtDriveRequest*,OtDriveStatus*);
    // Optional ABI-1 tail (loader 0.50.0): one press of a game control (OtDriveControl below) by the
    // armed owner and epoch of the request. The controls in ot_drive_pedal_controls also need the
    // pedals in this epoch (the auxiliary brakes' rule). All controls share one queue (up to
    // ot_drive_press_queue presses, sent one at a time in order, timed like the turn signal presses);
    // a release drops it.
    bool (*press)(void*,const OtDriveRequest*,uint32_t,OtDriveStatus*);
    // The controls this host's input device registered: bit 1<<OtDriveControl.
    uint64_t controls;
};
// Hosts up to loader 0.48.0 end after signal, 0.49.0 after activate.
static_assert(sizeof(void*)!=8 || (offsetof(OtDriveHost,signal)==56 && offsetof(OtDriveHost,activate)==64 &&
    offsetof(OtDriveHost,press)==72 && offsetof(OtDriveHost,controls)==80 && sizeof(OtDriveHost)==88));
inline constexpr uint32_t ot_drive_steering=1,ot_drive_pedals=2,ot_drive_all=3,ot_drive_auxiliary=4,ot_drive_all_aux=7;
inline constexpr int32_t ot_drive_retarder_steps=5;
inline constexpr uint32_t ot_drive_signal_queue=4,ot_drive_press_queue=8;
// Game controls of the press tail (loader 0.50.0). Each is the game's semantical mix of the same name:
// both user profiles' 1.62.3.3 controls.sii end each of these mixes in `| semantical.<name>?0`, so no
// binding is needed. Numbers are part of the ABI: a later loader appends, never renumbers.
//   attach (trailer connect/disconnect), parkingbrake (toggle), gearup/geardown, gear0 (neutral),
//   geardrive, gearreverse, drive, reverse (the automatic and arcade selector), light (cycles the
//   lights), hblight (high beam), flasher4way (hazard), horn, liftaxle (truck), liftaxlet (trailer),
//   engine (start/stop), cruiectrl (set), cruiectrlinc, cruiectrldec, cruiectrlres (resume).
enum class OtDriveControl:uint32_t {attach,parkingbrake,gearup,geardown,gear0,geardrive,gearreverse,drive,reverse,
    light,hblight,flasher4way,horn,liftaxle,liftaxlet,engine,cruiectrl,cruiectrlinc,cruiectrldec,cruiectrlres,count};
inline constexpr const char* ot_drive_control_names[]={"attach","parkingbrake","gearup","geardown","gear0","geardrive","gearreverse",
    "drive","reverse","light","hblight","flasher4way","horn","liftaxle","liftaxlet","engine","cruiectrl","cruiectrlinc","cruiectrldec","cruiectrlres"};
static_assert(sizeof(ot_drive_control_names)/sizeof(*ot_drive_control_names)==static_cast<size_t>(OtDriveControl::count));
constexpr uint64_t ot_drive_control_bit(OtDriveControl control) {return uint64_t{1}<<static_cast<uint32_t>(control);}
inline constexpr uint64_t ot_drive_all_controls=(uint64_t{1}<<static_cast<uint32_t>(OtDriveControl::count))-1;
// Controls that change how the truck moves (parking brake, gear selection, engine, cruise control)
// go with the pedals like the auxiliary brakes: a session that does not own them (LCC only, or the
// driver's brake took them back this epoch) cannot press these.
inline constexpr uint64_t ot_drive_pedal_controls=ot_drive_control_bit(OtDriveControl::parkingbrake)|
    ot_drive_control_bit(OtDriveControl::gearup)|ot_drive_control_bit(OtDriveControl::geardown)|ot_drive_control_bit(OtDriveControl::gear0)|
    ot_drive_control_bit(OtDriveControl::geardrive)|ot_drive_control_bit(OtDriveControl::gearreverse)|ot_drive_control_bit(OtDriveControl::drive)|
    ot_drive_control_bit(OtDriveControl::reverse)|ot_drive_control_bit(OtDriveControl::engine)|ot_drive_control_bit(OtDriveControl::cruiectrl)|
    ot_drive_control_bit(OtDriveControl::cruiectrlinc)|ot_drive_control_bit(OtDriveControl::cruiectrldec)|ot_drive_control_bit(OtDriveControl::cruiectrlres);
// Driver activity in ManualInput::Sample::active_axes, one bit per profile input.
inline constexpr uint32_t ot_manual_steering=1,ot_manual_throttle=2,ot_manual_brake=8;
