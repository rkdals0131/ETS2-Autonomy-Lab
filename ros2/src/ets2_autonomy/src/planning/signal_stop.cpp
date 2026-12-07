#include "planning/signal_stop.hpp"

namespace planning {

std::optional<uint32_t> state_after(const TrafficLight& light,double dt) {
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

SignalStopDecision signal_stop(const World& w,const SignalStopSettings& s,const SignalStopDecision& previous) {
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

std::vector<SideStopLine> side_stop_lines(const World& w,const SignalStopDecision& d,const SignalStopSettings& settings) {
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
