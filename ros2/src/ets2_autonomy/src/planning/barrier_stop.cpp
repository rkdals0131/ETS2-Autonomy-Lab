#include "planning/barrier_stop.hpp"

namespace planning {

BarrierStopDecision barrier_stop(const World& w,const BarrierStopSettings& s,const BarrierStopDecision& previous) {
    using namespace barrier_state;
    BarrierStopDecision out;
    if(!w.lane) return out;
    const double front=w.path_s+w.gap_front_m;
    const Barrier* next=nullptr;double next_line=INFINITY;
    for(const auto& barrier:w.barriers) {
        const double line=barrier_line(barrier,s.line_before_m);
        const double ahead=line-front;
        if(!std::isfinite(line) || ahead<-s.passed_m || ahead>s.range_m) continue;
        const bool approached=previous.barrier && same_barrier(previous,barrier,s.match_m);
        if(front>line+s.line_before_m && !approached) continue;
        if(line<next_line) {next=&barrier;next_line=line;}
    }
    if(!next) return out;
    const auto& barrier=*next;
    out.barrier=true;out.s=next_line;out.prefab_uid=barrier.prefab_uid;out.number=barrier.number;
    out.distance_m=next_line-front;
    out.barrier_s=next_line+s.line_before_m;out.semaphore_type=barrier.semaphore_type;
    for(const auto& booth:barrier.booths) if(booth.number==out.number) out.usable&=booth.usable;
    out.gate=barrier.gate;out.x=barrier.x;out.y=barrier.y;
    const bool topic=w.semaphores_age_s<=s.stale_s,fresh=barrier.known && topic;
    if(previous.go_held && same_barrier(previous,barrier,s.match_m) && w.speed>s.passing_mps) {
        const bool lowering=fresh && (barrier.state==closing || barrier.state==closed);
        const bool before_arm=front<out.barrier_s;
        if(!lowering || !before_arm) {
            out.go_held=true;out.reason="barrier open, passing";
            return out;
        }
    }
    if(fresh) out.state=barrier.state;
    out.listed=fresh || (previous.barrier && same_barrier(previous,barrier,s.match_m) && previous.listed);
    if(topic && !barrier.known && !out.listed && out.distance_m<=s.absent_near_m && barrier.entry_near_m>s.absent_clear_m &&
       out.distance_m+w.gap_front_m+s.listing_margin_m<w.semaphores_reach_m) {
        out.reason="barrier not in the game";
        return out;
    }
    if(fresh && barrier.state==open) {
        // A toll arm can open for the vehicle immediately ahead, then
        // close again. Keep the existing stop through that vehicle's rear
        // clearance rather than releasing the ACC for a few seconds.
        if(!barrier.booths.empty() && previous.stop && same_barrier(previous,barrier,s.match_m) &&
           front<out.barrier_s && vehicle_on_lane_between(w,std::max(front,out.barrier_s-s.hold_within_m),
                                                        out.barrier_s+s.line_before_m)) {
            out.stop=true;out.reason="vehicle passing through toll booth";
            return out;
        }
        out.go_held=out.distance_m<=s.hold_within_m;
        out.reason="barrier open";
        return out;
    }
    out.stop=true;
    out.reason=!fresh?"barrier state unknown":barrier.state==closed?"barrier closed":barrier.state==closing?"barrier closing":
               barrier.state==opening?"barrier opening":"barrier state unknown";
    if(barrier.semaphore_type=="BarrierManualTimed") out.reason+=" (manual booth)";
    if(barrier.gate) out.reason+=" (gate)";
    return out;
}

std::vector<SideStopLine> barrier_side_stop_lines(const World& w,const BarrierStopDecision& d,const BarrierStopSettings& settings) {
    std::vector<SideStopLine> out;
    if(!d.stop || d.gate || !w.lane || !std::isfinite(d.s)) return out;
    const auto line=w.lane->at(d.s-w.lane->start_s);
    for(const int side:{-1,1}) {
        const auto& lane=w.side(side);
        if(!lane || lane->path_id==w.lane->path_id) continue;
        const Barrier* best=nullptr;double nearest=INFINITY,best_s=NAN;
        for(const auto& barrier:w.side_barriers(side)) {
            const double s=barrier_line(barrier,settings.line_before_m);
            if(barrier.prefab_uid!=d.prefab_uid || !std::isfinite(s)) continue;
            const auto p=lane->at(s-lane->start_s);
            const double distance=std::hypot(p.x-line.x,p.y-line.y);
            if(distance<nearest) {nearest=distance;best=&barrier;best_s=s;}
        }
        if(best && nearest<=settings.side_match_m) out.push_back({uint64_t(lane->path_id),best_s,side,best->number});
    }
    return out;
}

} // namespace planning
