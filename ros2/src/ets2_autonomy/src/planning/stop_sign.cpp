#include "planning/stop_sign.hpp"

namespace planning {

StopSignDecision stop_sign(const World& w,const StopSignSettings& s,const StopSignDecision& previous) {
    StopSignDecision out;
    out.done=previous.done;
    const double front=w.path_s+w.gap_front_m,v=std::abs(w.speed);
    if(w.lane && w.lane->points.size()>=2)
        for(auto& [uid,seen]:out.done)
            for(const auto& j:w.junctions)
                if(j.prefab_uid==uid && front<=j.stop_s()+s.passed_m) {seen=w.t;break;}
    std::erase_if(out.done,[&](const auto& d) {return w.t-d.second>s.forget_s;});
    if(!w.lane || w.lane->points.size()<2) return out;
    std::vector<const Junction*> order;
    for(const auto& j:w.junctions) if(j.stop_sign) order.push_back(&j);
    std::stable_sort(order.begin(),order.end(),[](const Junction* a,const Junction* b) {return a->stop_s()<b->stop_s();});
    for(const auto* j:order) {
        const double stop=j->stop_s();
        const bool held=previous.stop && previous.prefab_uid==j->prefab_uid;
        if(!std::isfinite(stop) || front>stop+(held?s.passed_m:0)) continue;     // passed
        if(stop-front>s.range_m) return out;                                    // the nearest is beyond the range
        out.junction=true;out.s=stop;out.prefab_uid=j->prefab_uid;out.distance_m=stop-front;
        if(out.made(j->prefab_uid)) {out.reason="stopped, checking the junction";return out;}
        if(!held) {
            const double decel=stop_decel_mps2(v,out.distance_m,s.stop_margin_m);
            if(decel>s.decel_mps2*rig_brake_share(w.brake_factor)) {out.reason="too close to stop";return out;}
        }
        out.stop=true;out.reason="stopping";
        if(v<s.stopped_mps && out.distance_m<=s.near_m) {
            out.still_since=held && std::isfinite(previous.still_since)?previous.still_since:w.t;
            if(w.t-out.still_since>=s.hold_s) {
                out.done.push_back({j->prefab_uid,w.t});
                out.stop=false;out.still_since=NAN;out.reason="stopped, checking the junction";
            }
        }
        return out;
    }
    return out;
}

} // namespace planning
