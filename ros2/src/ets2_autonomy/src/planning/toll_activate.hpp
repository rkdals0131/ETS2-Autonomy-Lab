#pragma once
// Paying at a manual toll booth (docs/35 P2-3b): the game's activate input (Enter by default) pressed
// while the truck is held at a manual booth's closed barrier. The planner counts the presses it wants
// (TollActivate::presses, /ets2/planning/activate); drive_speed presses each new count while armed
// (control/activate_press.hpp, DriveCommand activate_presses). Enter also acts at fuel stations and
// company gates, so nothing else ever asks for it. Decided once per tick right after the barrier
// decision (behavior.hpp's BarrierStop node), from the world model, that decision and the game's toll
// events. No ROS here.
//
// A press in a tick when all of these hold:
//   - the barrier decision (barrier_stop.hpp) stops at a barrier whose semaphore type is one of
//     types (planner toll_activate_types, default BarrierManualTimed: the provider's type of a manual
//     booth; an assumption until seen in the game);
//   - its state is closed (1) and fresh (an entry joined, the semaphore topic not older than the
//     barrier stop's stale_s: BarrierStopDecision::state);
//   - drive_speed's ACC is on (the truck is held by the stop, not driven by the driver);
//   - the truck stopped: below stopped_mps (0.3 m/s) continuously for stopped_s (1 s);
//   - the front bumper within within_m (15 m, the barrier stop's hold_within_m) of the stop line (or
//     past it);
//   - no vehicle between the front bumper and the barrier itself on the followed lane (the queue: the
//     one at the booth pays for itself, and a press from behind would be spent where it does
//     nothing), by traffic not older than traffic_stale_s (0.5 s);
//   - fewer than max_presses (3) presses for this barrier, after the retry interval;
//   - not paid: no player.tollgate.paid game event since this barrier became the one paid, and the
//     barrier not seen open after a press of ours.
// "This barrier": the key (prefab uid, number) of the last manual booth barrier the decision stopped
// at, from as far as the barrier stop looks (150 m); its counts start anew only for another key, so a
// barrier that drops out of the decision for a tick (the lane file read again) keeps them. A barrier
// that opened without a press of ours (for a vehicle ahead) changes nothing.
// Without on (planner barriers and toll_activate both true) the decision is made and shown, and the
// published counter (presses) stays.
#include "planning/barrier_stop.hpp"
#include "planning/world.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace planning {

struct TollActivateSettings {
    std::vector<std::string> types{"BarrierManualTimed"};
    double stopped_mps=.3,stopped_s=1;
    double within_m=15;
    double retry_s=5;int max_presses=3;
    double traffic_stale_s=.5;
};

// A vehicle on the followed lane (not parked, on the truck's level, within half the lane's and half its
// own width of the lane) whose box along the lane overlaps from to to (provider arc length): its id,
// none.
inline std::optional<uint64_t> vehicle_on_lane_between(const World& w,double from,double to) {
    if(!w.lane || w.lane->points.size()<2 || !(to>=from)) return std::nullopt;
    const auto& lane=*w.lane;
    for(const auto& o:w.objects) {
        if(std::find(w.parked.begin(),w.parked.end(),o.id)!=w.parked.end()) continue;
        const auto p=lane.project(o.x,o.y,std::max(0.0,from-lane.start_s-50),to-lane.start_s+50);
        const double s=lane.start_s+p.s;
        if(!(p.d<=(lane.width+o.width)/2) || other_level(o,w.z,w.grade,s-w.path_s)) continue;
        if(s+o.length/2>=from && s-o.length/2<=to) return o.id;
    }
    return std::nullopt;
}

class TollActivate {
public:
    uint32_t presses=0;                 // presses asked since the planner started (/ets2/planning/activate)
    // The barrier being paid and its counts (the header's "this barrier"); current false before the first.
    bool current=false;uint64_t prefab_uid=0;uint32_t number=0;
    int tries=0;double pressed=-INFINITY;
    bool paid=false;                    // a paid event, or the barrier open after a press of ours
    std::string status;                 // this tick's words for the planner's status, "" none

    // A player.tollgate.paid game event: the barrier being paid is paid.
    void paid_event() {if(current) paid=true;}

    // Once per tick after the barrier decision d. Returns true when it presses (on) this tick.
    bool update(const World& w,const BarrierStopDecision& d,const TollActivateSettings& s,bool on) {
        status.clear();
        if(w.speed<s.stopped_mps) {if(std::isnan(stopped_since_)) stopped_since_=w.t;}
        else stopped_since_=NAN;
        const bool same=current && d.barrier && d.prefab_uid==prefab_uid && d.number==number;
        // Open after a press of ours: paid (the arm may close again before the truck is through).
        if(same && !d.stop && tries>0) paid=true;
        const bool manual=d.barrier && d.usable && d.stop && std::find(s.types.begin(),s.types.end(),d.semaphore_type)!=s.types.end();
        if(!manual) return false;
        if(!same) {current=true;prefab_uid=d.prefab_uid;number=d.number;tries=0;pressed=-INFINITY;paid=false;}
        if(paid) {status="paid, waiting for the barrier";return false;}
        // At a mapped truck booth the 12/21 Enter-to-opening interval was
        // 6.898 s without a paid event. Allow that interval plus a full
        // stationary check before retrying. Remember it across map refreshes.
        if(!same) mapped_timed_=false;
        if(!mapped_timed_ && d.semaphore_type=="BarrierManualTimed")
            for(const auto& b:w.barriers) if(b.prefab_uid==prefab_uid && b.number==number)
                for(const auto& booth:b.booths)
                    if(booth.number==number && booth.usable && booth.semaphore_type==d.semaphore_type)
                        mapped_timed_=true;
        const double retry=mapped_timed_?std::max(s.retry_s,7.+s.stopped_s):s.retry_s;
        const bool due=w.t-pressed>=retry;
        if(tries>=s.max_presses) {
            status=due?"not paid after "+std::to_string(tries)+" presses: pay by hand":count_text(s);
            return false;
        }
        const double front=w.path_s+w.gap_front_m;
        const bool stopped=!std::isnan(stopped_since_) && w.t-stopped_since_>=s.stopped_s;
        const bool ready=w.acc && d.state==barrier_state::closed && stopped && d.distance_m<=s.within_m &&
                         w.traffic_age_s<=s.traffic_stale_s && !vehicle_on_lane_between(w,front,d.barrier_s);
        if(ready && due) {
            ++tries;pressed=w.t;
            if(on) ++presses;
            status=count_text(s);
            return on;
        }
        if(tries>0) status=count_text(s);
        return false;
    }
private:
    bool mapped_timed_=false;
    double stopped_since_=NAN;
    std::string count_text(const TollActivateSettings& s) const {return "paying (press "+std::to_string(tries)+"/"+std::to_string(s.max_presses)+")";}
};

} // namespace planning
