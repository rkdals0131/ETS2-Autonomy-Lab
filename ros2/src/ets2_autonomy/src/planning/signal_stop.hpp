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
//     v^2 / (2 d) <= unknown_decel_mps2, else go; but farther than absent_near_m with
//     v^2 / (2 d) below unknown_wait_decel_mps2, no stop yet (not needed yet).
//   no entry with the key in a fresh topic and the stop line within absent_near_m of the front
//     bumper: the light is not in the game, no stop (also ending a stop held for it).
// A stop once decided holds until that light turns green (no flip-flopping between ticks); a
// green in which the stop was decided (the early case) does not count, the next one does. Asleep
// or off also ends it. A stop line more than passed_m behind the front bumper is passed.
#include "planning/world.hpp"
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>

namespace planning {

// unknown_decel_mps2: 2.5, below the ACC's emergency threshold (acc_controller_params.m:
// C.mode.dreq_on 3.2 m/s^2); a stop for a light whose state is unknown is no emergency stop.
struct SignalStopSettings {
    double range_m=250,stop_margin_m=2,amber_decel_mps2=2.5,unknown_decel_mps2=2.5;
    double stale_s=.5,passed_m=2;
    // side_stop_lines: a light on a lane file beside is the same stop within this distance, m
    // (stop line to stop line, plan view).
    double side_match_m=25;
    // A light without an entry in a fresh SemaphoreState whose stop line is within absent_near_m of
    // the front bumper is not in the game (the game lists its lights well before that): no stop,
    // also releasing one held for it.
    double absent_near_m=30;
    // A light without a fresh state farther than absent_near_m, no stop held for it: below this
    // needed deceleration no stop yet (the game often lists a far light only seconds later, and
    // it may be asleep or green then); from it up to unknown_decel_mps2 the unknown rule stops.
    double unknown_wait_decel_mps2=1.0;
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
    // The topic is fresh and lists no light with this key this close: the light does not exist in
    // the game (a semaphore number the junction's profile has no slot for). Before the held stop,
    // so that a stop held for it ends.
    if(w.semaphores_age_s<=s.stale_s && !light.known && out.distance_m<=s.absent_near_m) return decide(false,"not in the game");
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
    if(!fresh) {
        // Far and not needed yet: wait for the game to list it.
        if(out.distance_m>s.absent_near_m && out.decel_mps2<s.unknown_wait_decel_mps2) return decide(false,"state unknown, not needed yet");
        return out.decel_mps2<=s.unknown_decel_mps2?decide(true,"state unknown, can stop"):decide(false,"state unknown, too close to stop");
    }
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

// The decided stop on the lane files beside the followed one (drive_speed follows one of them after
// a lane change until the provider restarts the main path, and needs the stop there in that
// file's path_id and s). The same stop on a side lane: a traffic_light event of the same prefab
// (the junction) whose stop line, in plan view, is the nearest of that prefab's events on that
// lane to the decided one's and within side_match_m of it. The semaphore number is not compared:
// lanes of one approach can carry different SemaphoreIds (the provider README's toll gate: 10 and 1
// side by side). A prefab's lights for other approaches are tens of metres away and a side lane
// goes the same way as the followed one, so the distance keeps them apart. Empty without a stop.
struct SideStopLine {uint64_t path_id=0;double s=NAN;int side=0;uint32_t number=0;};
inline std::vector<SideStopLine> side_stop_lines(const World& w,const SignalStopDecision& d,const SignalStopSettings& settings) {
    std::vector<SideStopLine> out;
    if(!d.stop || !w.lane || !std::isfinite(d.s)) return out;
    const auto line=w.lane->at(d.s-w.lane->start_s);
    for(const int side:{-1,1}) {
        const auto& lane=w.side(side);
        if(!lane || lane->path_id==w.lane->path_id) continue;
        const TrafficLight* best=nullptr;double nearest=INFINITY;
        for(const auto& light:w.side_lights(side)) {
            if(light.prefab_uid!=d.prefab_uid || !std::isfinite(light.s)) continue;
            const auto p=lane->at(light.s-lane->start_s);
            const double distance=std::hypot(p.x-line.x,p.y-line.y);
            if(distance<nearest) {nearest=distance;best=&light;}
        }
        if(best && nearest<=settings.side_match_m) out.push_back({uint64_t(lane->path_id),best->s,side,best->number});
    }
    return out;
}

} // namespace planning
