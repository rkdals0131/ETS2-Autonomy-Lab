#pragma once
// Whether to stop at the next traffic light on the followed lane (docs/35 P2-1): a function of the
// world model (planning/world.hpp: the lights from the provider's events joined with the game's
// state), the settings and the previous tick's decision. No ROS here.
//
// For the nearest light ahead within range_m, with d the distance from the front bumper
// (path_s + gap_front_m) to the stop line less stop_margin_m and v the truck's speed:
//   red (2), amber to green (4): stop.
//   amber to red (1): stop if v^2 / (2 d) <= amber_decel_mps2, else go.
//   green (8): go, unless it will not be green on arrival (d / v s from now, the state then from
//     time_remaining_s and the plan: green, amber, red, red-amber): red or red-amber, stop (early
//     and gentle); amber, the amber rule with v and d now. Without a plan, a green whose time
//     remaining ends before arrival takes the amber rule. Below 1 m/s, go (no estimate: see
//     below); a go decided in a green holds until the light leaves green.
//   asleep (32), off (0): no stop.
//   no fresh state (no entry with the key, or the topic older than stale_s): stop if
//     v^2 / (2 d) <= unknown_decel_mps2, else go.
// A stop once decided holds until that light turns green (no flip-flopping between ticks); a
// green in which the stop was decided (the early case) does not count, the next one does. Asleep
// or off also ends it. A stop line more than passed_m behind the front bumper is passed.
#include "planning/world.hpp"
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>

namespace planning {

struct SignalStopSettings {
    double range_m=250,stop_margin_m=2,amber_decel_mps2=2.5,unknown_decel_mps2=3;
    double stale_s=.5,passed_m=2;
};

struct SignalStopDecision {
    bool stop=false;
    bool light=false;               // a light ahead within range (the fields below are its)
    double s=NAN;                   // its stop line (provider arc length)
    uint64_t prefab_uid=0;uint32_t number=0;
    double distance_m=NAN;          // front bumper to the stop line
    double decel_mps2=NAN;          // v^2 / (2 d), infinite when d <= 0 while moving
    std::string reason;             // why, short; "" without a light
    // The stop was decided while the light was green (red on arrival) and that green is still on.
    bool held_in_green=false;
    // A go decided in the green that is still on (it holds until the light leaves green).
    bool go_in_green=false;
};

namespace signal_state {
inline constexpr uint32_t off=0,amber_to_red=1,red=2,amber_to_green=4,green=8,asleep=32;
}

// The light's state dt seconds from now from its state, time remaining and plan (green, amber,
// red, red-amber); none when the plan or the time remaining is not known or the state is not one
// of the four phases.
inline std::optional<uint32_t> state_after(const TrafficLight& light,double dt) {
    using namespace signal_state;
    const double phase[4]={light.green_s,light.amber_s,light.red_s,std::isfinite(light.red_amber_s)?light.red_amber_s:0};
    const uint32_t value[4]={green,amber_to_red,red,amber_to_green};
    int i=light.state==green?0:light.state==amber_to_red?1:light.state==red?2:light.state==amber_to_green?3:-1;
    if(i<0 || !std::isfinite(light.time_remaining_s)) return std::nullopt;
    double left=dt-std::max(0.0,light.time_remaining_s);
    if(left<0) return light.state;
    for(const double p:phase) if(!std::isfinite(p) || p<0) return std::nullopt;
    const double cycle=phase[0]+phase[1]+phase[2]+phase[3];
    if(!(cycle>0)) return std::nullopt;
    left=std::fmod(left,cycle);
    for(int k=0;k<5;++k) {
        i=(i+1)%4;
        if(left<phase[i]) return value[i];
        left-=phase[i];
    }
    return value[i];
}

inline SignalStopDecision signal_stop(const World& w,const SignalStopSettings& s,const SignalStopDecision& previous) {
    using namespace signal_state;
    SignalStopDecision out;
    if(!w.lane) return out;
    const double front=w.path_s+w.gap_front_m;
    const TrafficLight* next=nullptr;
    for(const auto& light:w.lights) {
        const double ahead=light.s-front;
        if(ahead<-s.passed_m || ahead>s.range_m) continue;
        if(!next || light.s<next->s) next=&light;
    }
    if(!next) return out;
    const auto& light=*next;
    out.light=true;out.s=light.s;out.prefab_uid=light.prefab_uid;out.number=light.number;
    out.distance_m=light.s-front;
    const double v=std::max(0.0,w.speed),d=out.distance_m-s.stop_margin_m;
    out.decel_mps2=d>0?v*v/(2*d):v<.1?0:INFINITY;
    const bool fresh=light.known && w.semaphores_age_s<=s.stale_s;
    const auto decide=[&](bool stop,std::string why) {out.stop=stop;out.reason=std::move(why);return out;};
    // A stop already decided for this light.
    if(previous.stop && previous.prefab_uid==light.prefab_uid && previous.number==light.number) {
        if(fresh && (light.state==asleep || light.state==off)) return decide(false,light.state==asleep?"asleep":"off");
        if(!fresh) return decide(true,"state unknown, stopping until green");
        if(light.state==red) return decide(true,"red");
        if(light.state==amber_to_green) return decide(true,"red-amber");
        if(light.state!=green) return decide(true,light.state==amber_to_red?"amber, stopping until green":"stopping until green");
        if(previous.held_in_green) {out.held_in_green=true;return decide(true,"stopping until the next green");}
        // The light turned green: decided anew below (it may still be red on arrival).
    }
    if(!fresh) return out.decel_mps2<=s.unknown_decel_mps2?decide(true,"state unknown, can stop"):decide(false,"state unknown, too close to stop");
    const auto amber=[&](const char* can,const char* cannot) {return out.decel_mps2<=s.amber_decel_mps2?decide(true,can):decide(false,cannot);};
    switch(light.state) {
    case red: return decide(true,"red");
    case amber_to_green: return decide(true,"red-amber");
    case amber_to_red: return amber("amber, can stop","amber, too close to stop");
    case green: {
        // A go decided in this green holds through it (the amber rule decides when it ends): the
        // arrival estimate changes as the truck slows or speeds up and must not turn a go into a
        // stop and back. Below 1 m/s (standing in a queue, starting) the estimate is meaningless:
        // 98 m at 1 m/s is 98 s, past the green whatever its length, and with the stop held to the
        // next green the truck would never leave.
        if(previous.go_in_green && previous.prefab_uid==light.prefab_uid && previous.number==light.number) {out.go_in_green=true;return decide(false,"green");}
        if(v<1) {out.go_in_green=true;return decide(false,"green");}
        const double arrival=std::max(0.0,d)/v;
        const auto then=state_after(light,arrival);
        if(then && (*then==red || *then==amber_to_green)) {out.held_in_green=true;return decide(true,"green, red on arrival");}
        if(then && *then==amber_to_red) {
            amber("green, amber on arrival, can stop","green, amber on arrival, too close to stop");
            out.held_in_green=out.stop;
            return out;
        }
        // Without a plan, a green that ends before arrival is at least amber then.
        if(!then && light.time_remaining_s<arrival) {
            amber("green ends before arrival, can stop","green ends before arrival, too close to stop");
            out.held_in_green=out.stop;
            return out;
        }
        out.go_in_green=true;
        return decide(false,"green");
    }
    case asleep: return decide(false,"asleep");
    case off: return decide(false,"off");
    default: return out.decel_mps2<=s.unknown_decel_mps2?decide(true,"state unknown, can stop"):decide(false,"state unknown, too close to stop");
    }
}

} // namespace planning
