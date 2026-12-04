#pragma once
// drive_speed's turn signal lane change (cruise mode with LCC): the request from the turn signal
// lever, why it waits, when it starts, and the change under way until merged. No ROS here; the
// caller reads the target lane, merges and logs.
// - The lever being on to one side is the request, whenever it went on (before engaging, before
//   the side lane appears); hazards (both on) are none. It waits until the change can start, one
//   change per time the lever goes on: after a change the lever has to go off (or to the other
//   side) and on again for the next.
// - A change can start while LCC steers on the followed lane (the provider's file, not a side
//   lane), with the truck on it and no change under way. It then waits, in this order, for: a
//   lane on that side; that lane one lane over (the truck's offset from it between 0.5 and 1.6
//   of its width, on the far side: a left lane has the truck right of it, offset < 0); that lane
//   still one lane over all along the change (lane_along below: not leaving, merging or ending
//   before the merge reaches its centre; a lane that leaves, an exit lane splitting off, is taken
//   when the merge's path stays on the two lanes, S48); the assistance's own signal on for 3 s
//   (the driver's starts as soon as the gap allows); the gap (lane_gap.hpp).
// - own_signal must be the attribution of this frame's lever: the caller observes the lever in
//   its TurnSignalControl before update(), so a lever change that follows the assistance's own
//   press is its own from the first frame (2026-12-01: checked before, it read as the driver's
//   and the change started at once).
// - The lever going off while a request waits withdraws it.
// - The change runs until its merge is done or LCC stops steering. Done: the merge reached the
//   target lane's centre while LCC steered. Interrupted: LCC stopped steering first (the driver's
//   steering, the truck off the merge's path, LCC off); the caller resets the merge with it, so
//   "no merge" alone does not tell the two apart.
#include "lane_gap.hpp"
#include "lane_merge.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <string>

// How the target lane runs beside the followed one over a lane change: one lane over all along
// (Beside), or it leaves (an exit lane splitting off), merges with the followed lane (a lane that
// ends by joining ours, or ours joining it), or ends within the change. LeavesAfterMerge (S48): it
// leaves, but the merge's path stays on the two lanes until the truck is on it (the change can start:
// moving into an exit lane before it splits off is the point of a route's change there).
enum class LaneAlong {Beside,Leaves,Merges,Ends,LeavesAfterMerge};
inline const char* lane_along_text(LaneAlong a) {
    switch(a) {
    case LaneAlong::Leaves: return "that lane leaves this one within the lane change";
    case LaneAlong::Merges: return "that lane merges with this one within the lane change";
    case LaneAlong::Ends: return "that lane ends within the lane change";
    default: return "";
    }
}
// Whether the change may start toward a lane that runs so (Beside, LeavesAfterMerge).
inline bool lane_along_ok(LaneAlong a) {return a==LaneAlong::Beside || a==LaneAlong::LeavesAfterMerge;}

// The target lane against the followed one over the stretch the merge takes: from the target's
// lane distance s0 (the reference point's, where the merge starts) over length (LaneMerge's
// length, along the target lane as the merge runs; past it the truck is on the target's centre).
// Sampled every 5 m (at least 10 samples, both ends included): at each the target's centre point,
// projected onto the followed lane, must have the followed lane 0.5 to 1.6 target widths away on
// the far side (side -1: the target left, the followed lane right of it), the rule the start
// applies to the truck. The first sample outside decides: more than 1.6 widths Leaves, less than
// 0.5 (or on the wrong side) Merges. A sample past the target's last point: Ends. Samples whose
// projection falls on the followed lane's last point are not compared (the followed lane ends
// there: nothing to be beside). The check does not tell which lane bends. lane_beside() (the
// planner's overtake and keep right, which never move into a lane that leaves) is this rule alone.
inline LaneAlong lane_beside(const LanePath& followed,const LanePath& target,double s0,double length,int side) {
    if(followed.points.size()<2 || target.points.size()<2 || !std::isfinite(s0) || !std::isfinite(length) || side==0) return LaneAlong::Beside;
    const double step=std::min(5.0,std::max(length,0.0)/10),end=target.points.back().s,followed_end=followed.points.back().s;
    const int n=step>0?int(std::ceil(std::max(length,0.0)/step-1e-9)):0;
    double previous=NAN;
    for(int i=0;i<=n;++i) {
        const double s=std::max(0.0,s0+std::min(i*step,length));
        if(s>end) return LaneAlong::Ends;
        const auto c=target.at(s);
        // The followed lane near the last sample's projection (the first: the whole lane).
        const auto p=std::isfinite(previous)?followed.project(c.x,c.y,std::max(0.0,previous-10),previous+step+30):followed.project(c.x,c.y);
        previous=p.s;
        if(p.s>=followed_end-1e-6) break;
        const double beside=-p.offset*side;   // the followed lane's centre from the target's, toward the far side
        if(beside>=1.6*target.width) return LaneAlong::Leaves;
        if(beside<=.5*target.width) return LaneAlong::Merges;
    }
    return LaneAlong::Beside;
}

// lane_beside(), and for a lane that Leaves (S48, the sim's koln exits: the route's change into an
// exit lane waited "leaves" until the lane was gone): the merge's path over the same samples. The
// truck's planned offset from the target's centre (merge: the change's own LaneMerge; nullptr: the
// merge from the truck on the followed lane's centre with its heading, s0 and length as given) must
// keep it on a lane at every sample: within half the target's width plus gap_m of the target's
// centre, or within half the followed lane's width plus gap_m of the followed lane's centre (gap_m
// 0.5 m: halfway through the change the centre is on the line between the lanes, which an exit lane
// already moving away opens a little; the koln exit's first refusal was 0.02 m into that gap). Off
// both (the area between the two lanes where an exit splits off: drive 2's 02:31:21 change, 3.17 m off
// a lane already 7.2 deg away, would have crossed metres of it) stays Leaves; else LeavesAfterMerge.
// Merges and Ends as lane_beside().
inline LaneAlong lane_along(const LanePath& followed,const LanePath& target,double s0,double length,int side,const LaneMerge* merge=nullptr,double gap_m=.5) {
    const auto beside_only=lane_beside(followed,target,s0,length,side);
    if(beside_only!=LaneAlong::Leaves) return beside_only;
    LaneMerge m;
    if(merge) m=*merge;
    else {
        const auto c=target.at(std::max(0.0,s0));
        const auto p=followed.project(c.x,c.y);
        m.s0=s0;m.length=length;m.e0=-p.offset;   // the followed lane's centre from the target's (left +)
        m.m0=std::tan(std::clamp(std::remainder(followed.heading(p.s)-target.heading(std::max(0.0,s0)),2*std::numbers::pi),-1.0,1.0));
    }
    const double step=std::min(5.0,std::max(length,0.0)/10),end=target.points.back().s,followed_end=followed.points.back().s;
    const int n=step>0?int(std::ceil(std::max(length,0.0)/step-1e-9)):0;
    double previous=NAN;
    for(int i=0;i<=n;++i) {
        const double s=std::max(0.0,s0+std::min(i*step,length));
        if(s>end) return LaneAlong::Ends;
        const auto c=target.at(s);
        const auto p=std::isfinite(previous)?followed.project(c.x,c.y,std::max(0.0,previous-10),previous+step+30):followed.project(c.x,c.y);
        previous=p.s;
        if(p.s>=followed_end-1e-6) break;
        const double beside=-p.offset*side;          // the followed lane's centre from the target's, toward the far side
        const double truck=m.at(s).offset*side;      // the truck's planned place from the target's centre, the same way
        if(truck>target.width/2+gap_m && std::abs(beside-truck)>followed.width/2+gap_m) return LaneAlong::Leaves;
    }
    return LaneAlong::LeavesAfterMerge;
}

// The merge a lane change's start plans (LaneMerge::start from the truck's offset and heading against
// the target with a_max and t_min) and how the target runs beside the followed lane over it
// (lane_along with that merge). For a target that leaves within it (S48, the sim's koln exit: a
// vehicle in the exit lane beside the truck until the lane was splitting off, then the change waited
// "leaves" until the lane was gone), the longest shorter merge whose path stays on the lanes
// (LeavesAfterMerge): a_max raised by 1.25 a step up to fit_a_max (1.8 m/s^2), t_min at most fit_t_min
// (2.5 s). None fits: the first merge, Leaves (the request waits).
struct PlannedLaneChange {LaneMerge merge;LaneAlong along=LaneAlong::Beside;bool shortened=false;};
inline PlannedLaneChange plan_lane_change(const LanePath& followed,const LanePath& target,double s,double offset,double heading_error,double speed,
                                          double a_max,double t_min,int side,double fit_a_max=1.8,double fit_t_min=2.5) {
    PlannedLaneChange out{LaneMerge::start(s,offset,heading_error,speed,a_max,t_min)};
    out.along=lane_along(followed,target,s,out.merge.length,side,&out.merge);
    if(out.along!=LaneAlong::Leaves || !(fit_a_max>a_max)) return out;
    const double t_fit=std::min(t_min,fit_t_min);
    for(double a=a_max;a<fit_a_max;) {
        a=std::min(fit_a_max,a*1.25);
        const auto merge=LaneMerge::start(s,offset,heading_error,speed,a,t_fit);
        const auto along=lane_along(followed,target,s,merge.length,side,&merge);
        if(lane_along_ok(along)) return {merge,along,true};
    }
    return out;
}

struct LaneChangeRequest {
    using Clock=std::chrono::steady_clock;
    int request=0;          // the side requested and waiting this frame, 0 none
    int changing=0;         // the side of the change under way, 0 none
    std::string waiting;    // why the request waits ("" not waiting or not checked yet)
    uint64_t blocker=0;     // the vehicle in the gap while it waits for one
    int interrupted=0;      // the side of the last change if it was interrupted, 0 none; kept until the next change starts

    // The target lane as the caller found it: exists, the truck's offset from it, its width, and
    // how it runs beside the followed lane over the change (lane_along; Beside when not checked;
    // Beside and LeavesAfterMerge let the change start).
    struct Target {bool exists=false;double offset=0,width=0;LaneAlong along=LaneAlong::Beside;};
    struct Events {
        bool withdrawn=false;     // the lever went off while a request waited
        bool wait_changed=false;  // waiting has a new reason (log it)
        bool start=false;         // the change starts now (changing: its side)
    };

    // Once per frame. signal: the lever (-1 left, 1 right, 0 off, hazards or unknown); allowed:
    // cruise mode with LCC enabled; ready: LCC steers on the followed lane and the truck is on it;
    // own_signal: the assistance set the current signal (TurnSignalControl::by == 2).
    // read_target(side) -> Target and gap() -> LaneGap are called only when the request is checked,
    // in that order and only as far as the checks go.
    template<class ReadTarget,class Gap>
    Events update(int signal,Clock::time_point now,bool allowed,bool ready,bool own_signal,ReadTarget&& read_target,Gap&& gap) {
        using namespace std::chrono_literals;
        Events e;
        if(signal!=previous_signal_) {
            e.withdrawn=request && !signal;
            previous_signal_=signal;used_=0;waiting.clear();blocker=0;since_=now;
        }
        request=signal && signal!=used_ && allowed?signal:0;
        const auto wait=[&](const std::string& problem,uint64_t id=0) {
            e.wait_changed=problem!=waiting;
            waiting=problem;blocker=id;
        };
        if(request && ready && !changing) {
            const Target target=read_target(request);
            if(!target.exists) wait("no lane on that side");
            else if(!(target.offset*request>.5*target.width && target.offset*request<1.6*target.width)) wait("that lane is not beside the truck");
            else if(!lane_along_ok(target.along)) wait(lane_along_text(target.along));
            else if(own_signal && now-since_<3s) wait("turn signal on for 3 s");
            else if(const auto g=gap();!g.free()) wait(lane_gap_text(g),g.id);
            else {
                changing=request;used_=request;request=0;waiting.clear();blocker=0;interrupted=0;
                e.start=true;
            }
        }
        return e;
    }
    // The change that ended this frame: its side (0 none) and whether it was interrupted.
    struct Ended {int side=0;bool interrupted=false;};
    // After LCC's state for the frame (merging: a merge is left after the caller's reset and done
    // checks; steering: LCC is Active). The change ends when its merge is done (merging false)
    // while LCC steers, or is interrupted when LCC stopped steering, whatever is left of the merge.
    Ended finish(bool merging,bool steering) {
        if(!changing || (merging && steering)) return {};
        const Ended ended{changing,!steering};
        changing=0;interrupted=ended.interrupted?ended.side:0;
        return ended;
    }
private:
    int previous_signal_=0,used_=0;
    Clock::time_point since_{};
};
