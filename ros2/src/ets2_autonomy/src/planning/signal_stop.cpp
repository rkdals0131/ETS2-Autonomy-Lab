#include "planning/signal_stop.hpp"
#include "control/stop_point.hpp"

namespace planning {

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
    const double v=std::isfinite(w.speed)?std::max(0.0,w.speed):0.0;
    out.decel_mps2=stop_decel_mps2(v,out.distance_m,s.stop_margin_m);
    out.reaction_decel_mps2=stop_line_decel_after_reaction(v,out.distance_m,s.stop_margin_m,s.reaction_s);
    const double after=out.reaction_decel_mps2;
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
    }
    if(!fresh) {
        // Far and not needed yet: wait for a state.
        if(out.distance_m>s.unknown_wait_far_m && after<unknown_wait_decel) return decide(false,"state unknown, not needed yet");
        return after<=unknown_decel?decide(true,"state unknown, can stop"):decide(false,"state unknown, too close to stop");
    }
    const auto red_rule=[&](const char* stop,const char* cannot) {return out.decel_mps2<=red_decel?decide(true,stop):decide(false,cannot);};
    switch(light.state) {
    case red: return red_rule("red","red, too close to stop");
    case amber_to_green: return red_rule("red-amber","red-amber, too close to stop");
    case amber_to_red: {
        if(after<=amber_decel) return decide(true,"amber, can stop");
        // The transition can have occurred just after the last green sample.
        // Require the same longitudinal clearance on either side of the line.
        const double elapsed=w.t-previous.green_at_s;
        const double slowing=std::isfinite(w.accel)?std::max(0.,-w.accel):0.;
        const auto travel=[&](double t) {return slowing*t>v?braking_distance_m(v,slowing):v*t-slowing*t*t/2;};
        const double reach=travel(light.amber_s-elapsed);
        const double braking=stop_line_decel(std::max(0.,v-slowing*s.reaction_s),out.distance_m-travel(s.reaction_s),s.stop_margin_m);
        if(same && elapsed>0 && elapsed<=s.stale_s && light.amber_s>0 &&
           out.distance_m+s.stop_margin_m>reach && braking<=red_decel)
            return decide(true,"황색 동안 정지선에 도달할 수 없음");
        return decide(false,"amber, too close to stop");
    }
    case green: out.green_at_s=w.t;return decide(false,"green");
    case asleep: return decide(false,"asleep");
    case off: return decide(false,"off");
    default: return after<=unknown_decel?decide(true,"state unknown, can stop"):decide(false,"state unknown, too close to stop");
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
