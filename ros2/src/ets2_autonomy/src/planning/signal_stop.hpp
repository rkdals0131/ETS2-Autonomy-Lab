#pragma once
// Whether to stop at the next traffic light on the followed lane (docs/35 P2-1): a function of the
// world model (planning/world.hpp: the lights from the provider's events joined with the game's
// state), the settings and the previous tick's decision. No ROS here.
//
// For the nearest light ahead within range_m, with d the distance from the front bumper
// (path_s + gap_front_m) to the stop line less stop_margin_m and v the truck's speed:
//   red (2), amber to green (4): stop if v^2 / (2 d) <= red_decel_mps2, else go ("red, too close
//     to stop", "red-amber, too close to stop"; P1-8, before 2026-12-01 always a stop).
//   amber to red (1): stop if v^2 / (2 d) <= amber_decel_mps2, else go.
//   green (8): go, unless it will not be green on arrival (d / v s from now, the state then from
//     time_remaining_s and the plan: green, amber, red, red-amber): red or red-amber, stop (early
//     and gentle); amber, the amber rule with v and d now. Without a plan, a green whose time
//     remaining ends before arrival takes the amber rule. Below 1 m/s, go (no estimate: see
//     below); a go decided in a green holds until the light leaves green.
//   asleep (32), off (0): no stop.
//   not in the game: a fresh topic (not older than stale_s) without an entry with the key, the stop
//     line within absent_near_m of the front bumper and within the topic's reach (the light head,
//     at most the front bumper's offset plus listing_margin_m beyond the stop line, nearer than
//     World::semaphores_reach_m), and the light not listed before on this approach (listed): no
//     stop, also ending a stop held for it.
//   no fresh state otherwise (the topic older than stale_s; a light not in a fresh topic beyond
//     absent_near_m or beyond its reach; a light that was listed and is not any more): stop if
//     v^2 / (2 d) <= unknown_decel_mps2, else go; but farther than unknown_wait_far_m with
//     v^2 / (2 d) below unknown_wait_decel_mps2, no stop yet (not needed yet).
// A stop once decided holds until that light turns green (no flip-flopping between ticks); a
// green in which the stop was decided (the early case) does not count, the next one does. Asleep
// or off also ends it. A stop line more than passed_m behind the front bumper is passed.
//
// When the game lists a light (P1-8, the three 1.62 drive recordings of 2026-12-01, measured from
// /ets2/ground_truth/semaphores and the replays' lane files): every light the game has was listed
// while the truck was 402 m or more from its head (34 lights newly listed while driving, 402-1541 m
// straight; at the topic's first message the list already reached 614-808 m), and the lights of the
// followed lane that were listed were in the list before the planner's 250 m range reached them
// (419.6 and 919.7 m along the lane when listed). The list held at most 40 entries (the limit is
// 64). Lights of the followed lane that were never listed (4cd14de47826a1d4/0, 4cd14de4d9269cbf/1:
// passed without an entry) are lights the game does not have. Hence absent_near_m 250 m, the
// planner's whole range: the replays' stops for such lights 133 and 76 m out (1.08 and 1.49 m/s^2,
// "state unknown") go; before, absent_near_m was 30 m.
#include "planning/world.hpp"
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>

namespace planning {

// The deceleration a stop needs (the stop rules' "too close to stop": this light's, the yield's, the
// stop sign's), for a stop position distance m ahead of the front bumper at speed v: to margin m before
// it (where drive_speed stops), v^2 / (2 (distance - margin)). Below 1 m/s (P1-12) to the stop position
// itself: there the ACC stops within centimetres (GO goes back to STOP for a stopped lead below 1 m/s,
// STOP applies no throttle within 3 m of its gap), and with the margin a truck creeping to its stop
// inside the margin needed an infinite deceleration: the city simulator's truck, stopped at a stop sign
// and creeping at 0.19 m/s, read "too close to stop", went, and was hit by a vehicle with priority
// (de-start seed 4). Past it while moving: infinite; standing (below 0.1 m/s): 0.
inline double stop_decel_mps2(double v,double distance,double margin) {
    v=std::isfinite(v)?std::max(0.0,v):0.0;
    if(!std::isfinite(distance)) return NAN;
    const double room=v<1?distance:distance-margin;
    return room>0?v*v/(2*room):v<.1?0:INFINITY;
}

// Each deceleration limit below is for a rig up to 44 t and times World::brake_factor for a heavier one.
// unknown_decel_mps2: 2.5, below the ACC's emergency threshold (acc_controller_params.m:
// C.mode.dreq_on 3.2 m/s^2); a stop for a light whose state is unknown is no emergency stop.
// red_decel_mps2: 3.2, that emergency threshold itself. Below it the ACC brakes for the stop point in
// its normal modes (C.mpc.a_min_comf 3.0 m/s^2); a stop needing more is one the ACC makes only in
// EMERGENCY (up to C.mpc.a_min_emerg 6 m/s^2), and the truck stands in or past the junction's mouth.
// A red first seen that late (the replay's 01:09:23.8: 3.8 m ahead at 32 km/h, 21.9 m/s^2, the lane
// file had just switched to the street the driver took) is passed, as amber's "too close to stop";
// red gets more than amber's 2.5 because running a red is worse than a hard normal stop.
struct SignalStopSettings {
    double range_m=250,stop_margin_m=2,amber_decel_mps2=2.5,unknown_decel_mps2=2.5;
    double red_decel_mps2=3.2;
    double stale_s=.5,passed_m=2;
    // side_stop_lines: a light on a lane file beside is the same stop within this distance, m
    // (stop line to stop line, plan view).
    double side_match_m=25;
    // A light without an entry in a fresh SemaphoreState whose stop line is within absent_near_m of
    // the front bumper (and within the topic's reach) is not in the game: no stop, also releasing one
    // held for it. 250 m: the game lists its lights from 400 m and more (the header's measurement).
    double absent_near_m=250;
    // The reach check: the light's head is taken as up to this far beyond the stop line, m.
    double listing_margin_m=30;
    // A light without a fresh state and no stop held for it, farther than unknown_wait_far_m: below
    // unknown_wait_decel_mps2 no stop yet (it may be asleep or green once known); from it up to
    // unknown_decel_mps2 the unknown rule stops. unknown_wait_far_m 30 m keeps the rule as it was
    // when it shared absent_near_m's 30 m (a stale topic decides as before P1-8).
    double unknown_wait_decel_mps2=1.0,unknown_wait_far_m=30;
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
    // The game listed this light (a fresh entry with its key) on this approach: its absence later is
    // an unknown state, not a light the game does not have.
    bool listed=false;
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
    const double v=std::isfinite(w.speed)?std::max(0.0,w.speed):0.0,d=out.distance_m-s.stop_margin_m;
    out.decel_mps2=stop_decel_mps2(v,out.distance_m,s.stop_margin_m);
    const double factor=rig_brake_share(w.brake_factor);
    const double amber_decel=s.amber_decel_mps2*factor,red_decel=s.red_decel_mps2*factor;
    const double unknown_decel=s.unknown_decel_mps2*factor,unknown_wait_decel=s.unknown_wait_decel_mps2*factor;
    const bool topic=w.semaphores_age_s<=s.stale_s,fresh=light.known && topic;
    const bool same=previous.light && previous.prefab_uid==light.prefab_uid && previous.number==light.number;
    out.listed=fresh || (same && previous.listed);
    const auto decide=[&](bool stop,std::string why) {out.stop=stop;out.reason=std::move(why);return out;};
    // The topic is fresh and lists no light with this key this close, within the list's reach, and
    // it never did on this approach: the light does not exist in the game (a semaphore number the
    // junction's profile has no slot for). Before the held stop, so that a stop held for it ends.
    if(topic && !light.known && !out.listed && out.distance_m<=s.absent_near_m &&
       out.distance_m+w.gap_front_m+s.listing_margin_m<w.semaphores_reach_m) return decide(false,"not in the game");
    // A stop already decided for this light.
    if(previous.stop && same) {
        if(fresh && (light.state==asleep || light.state==off)) return decide(false,light.state==asleep?"asleep":"off");
        if(!fresh) return decide(true,"state unknown, stopping until green");
        if(light.state==red) return decide(true,"red");
        if(light.state==amber_to_green) return decide(true,"red-amber");
        if(light.state!=green) return decide(true,light.state==amber_to_red?"amber, stopping until green":"stopping until green");
        if(previous.held_in_green) {out.held_in_green=true;return decide(true,"stopping until the next green");}
        // The light turned green: decided anew below (it may still be red on arrival).
    }
    if(!fresh) {
        // Far and not needed yet: wait for a state.
        if(out.distance_m>s.unknown_wait_far_m && out.decel_mps2<unknown_wait_decel) return decide(false,"state unknown, not needed yet");
        return out.decel_mps2<=unknown_decel?decide(true,"state unknown, can stop"):decide(false,"state unknown, too close to stop");
    }
    const auto amber=[&](const char* can,const char* cannot) {return out.decel_mps2<=amber_decel?decide(true,can):decide(false,cannot);};
    const auto red_rule=[&](const char* stop,const char* cannot) {return out.decel_mps2<=red_decel?decide(true,stop):decide(false,cannot);};
    switch(light.state) {
    case red: return red_rule("red","red, too close to stop");
    case amber_to_green: return red_rule("red-amber","red-amber, too close to stop");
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
    default: return out.decel_mps2<=unknown_decel?decide(true,"state unknown, can stop"):decide(false,"state unknown, too close to stop");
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
