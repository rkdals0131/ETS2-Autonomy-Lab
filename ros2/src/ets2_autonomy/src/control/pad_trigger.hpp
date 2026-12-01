#pragma once
// The autopilot's on/off switch read straight from the player's Xbox pad through XInput, apart from
// the game (drive_speed engage:=autopilot, P1-15). No ROS here.
// Why not only the game's cruise control button: the game sets its cruise speed only while the truck
// moves. The fourth drive (2026-12-01, bridge/recordings/20261201-210613-c745c98a) has eight sets, the
// lowest at 30.4 km/h, and the SDK's cruise speed stayed 0 in all thirteen stops of over 3 s; the SDK
// has no channel for the button itself, so a press at a standstill cannot be seen there. XInput reads
// the pad from any process while the game window is in front, the same pad the game reads.
// - A combination: buttons and triggers that must all be held ("LB+RT", the game profile's cruise
//   control button, by default). A press is the moment the whole combination is held after it was let
//   go; it counts again only after the combination was let go (any part of it). A combination held
//   when reading starts is no press.
// - A trigger is held from 128 of 255 and let go below 64 (no chatter around one threshold).
// - XInputPad (Windows): the first connected pad of the four slots (the input loader reads slot 0, the
//   game's first pad); a slot that is not connected is checked again only every second (the XInput
//   documentation: XInputGetState on an empty slot is slow). Elsewhere it reads no pad.
#include <array>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <Xinput.h>
#endif

struct PadState {
    bool connected=false;
    uint16_t buttons=0;                     // XInput wButtons
    uint8_t left_trigger=0,right_trigger=0; // 0..255
    int slot=-1;                            // the XInput slot read, -1 none
};

struct PadCombo {
    uint16_t buttons=0;bool left_trigger=false,right_trigger=false;
    std::string name;                       // as given, upper case ("LB+RT")
    static constexpr uint8_t trigger_on=128,trigger_off=64;
    // All of it held; was_held: the combination was held in the last reading (the triggers' let-go level).
    bool held(const PadState& s,bool was_held=false) const {
        if(!s.connected || (s.buttons&buttons)!=buttons) return false;
        const uint8_t level=was_held?trigger_off:trigger_on;
        return (!left_trigger || s.left_trigger>=level) && (!right_trigger || s.right_trigger>=level);
    }
};

// "LB+RT", "A+B", "back+start" (case and spaces ignored): A B X Y LB RB LT RT BACK (VIEW) START (MENU)
// LS RS UP DOWN LEFT RIGHT joined by '+'. None for an empty or unknown name.
inline std::optional<PadCombo> parse_pad_combo(const std::string& text) {
    struct Name {const char* name;uint16_t button;int trigger;};   // trigger: 1 left, 2 right
    static constexpr std::array<Name,18> names{{
        {"A",0x1000,0},{"B",0x2000,0},{"X",0x4000,0},{"Y",0x8000,0},{"LB",0x0100,0},{"RB",0x0200,0},
        {"LT",0,1},{"RT",0,2},{"BACK",0x0020,0},{"VIEW",0x0020,0},{"START",0x0010,0},{"MENU",0x0010,0},
        {"LS",0x0040,0},{"RS",0x0080,0},{"UP",0x0001,0},{"DOWN",0x0002,0},{"LEFT",0x0004,0},{"RIGHT",0x0008,0}}};
    PadCombo combo;std::string part,clean;
    for(const char c:text) if(!std::isspace(static_cast<unsigned char>(c))) clean+=char(std::toupper(static_cast<unsigned char>(c)));
    if(clean.empty()) return std::nullopt;
    clean+='+';
    for(const char c:clean) {
        if(c!='+') {part+=c;continue;}
        bool known=false;
        for(const auto& n:names) if(part==n.name) {
            known=true;combo.buttons|=n.button;
            if(n.trigger==1) combo.left_trigger=true;
            if(n.trigger==2) combo.right_trigger=true;
        }
        if(!known) return std::nullopt;
        part.clear();
    }
    combo.name=clean.substr(0,clean.size()-1);
    return combo;
}

// Presses of one combination (the header's rule).
class PadPress {
public:
    explicit PadPress(PadCombo combo):combo_(std::move(combo)) {}
    // Each reading; true once per press.
    bool update(const PadState& s) {
        const bool now=combo_.held(s,held_);
        const bool press=now && released_;
        held_=now;
        if(!now) released_=true; else if(press) released_=false;
        return press;
    }
    bool held() const {return held_;}
    const PadCombo& combo() const {return combo_;}
private:
    PadCombo combo_;bool held_=false,released_=false;
};

#ifdef _WIN32
// XInput through LoadLibrary (xinput1_4.dll, Windows 8+; else xinput9_1_0.dll): no link dependency.
class XInputPad {
public:
    using Clock=std::chrono::steady_clock;
    XInputPad() {
        for(const char* name:{"xinput1_4.dll","xinput9_1_0.dll","xinput1_3.dll"}) {
            module_=LoadLibraryA(name);
            if(module_) {get_=reinterpret_cast<GetState>(reinterpret_cast<void*>(GetProcAddress(module_,"XInputGetState")));if(get_) break;FreeLibrary(module_);module_=nullptr;}
        }
    }
    XInputPad(const XInputPad&)=delete;
    XInputPad& operator=(const XInputPad&)=delete;
    ~XInputPad() {if(module_) FreeLibrary(module_);}
    bool available() const {return get_!=nullptr;}
    PadState read(Clock::time_point now) {
        PadState out;
        if(!get_) return out;
        for(DWORD slot=0;slot<4;++slot) {
            if(!connected_[slot] && now<next_check_[slot]) continue;
            XINPUT_STATE state{};
            connected_[slot]=get_(slot,&state)==ERROR_SUCCESS;
            if(!connected_[slot]) {next_check_[slot]=now+std::chrono::seconds(1);continue;}
            if(!out.connected) {
                out.connected=true;out.slot=int(slot);out.buttons=state.Gamepad.wButtons;
                out.left_trigger=state.Gamepad.bLeftTrigger;out.right_trigger=state.Gamepad.bRightTrigger;
            }
        }
        return out;
    }
private:
    using GetState=DWORD (WINAPI*)(DWORD,XINPUT_STATE*);
    HMODULE module_=nullptr;GetState get_=nullptr;
    std::array<bool,4> connected_{};std::array<Clock::time_point,4> next_check_{};
};
#else
class XInputPad {
public:
    using Clock=std::chrono::steady_clock;
    bool available() const {return false;}
    PadState read(Clock::time_point) {return {};}
};
#endif
