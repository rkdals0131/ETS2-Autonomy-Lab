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
//   when the merge's path stays on the two lanes); the assistance's own signal on for 3 s
//   (the driver's starts as soon as the gap allows); the gap (lane_gap.hpp).
// - own_signal must be the attribution of this frame's lever: the caller observes the lever in
//   its TurnSignalControl before update(), so a lever change that follows the assistance's own
//   press is its own from the first frame (2026-12-01: checked before, it read as the driver's
//   and the change started at once).
// - The lever going off while a request waits withdraws it.
// - Gap making (the sim's koln exit waited on a vehicle beside the trailer until the exit lane
//   split off): a request of the assistance's own signal that waits for a gap while the target lane
//   stays one lane over for less than gap_room_s at the truck's speed (Target::room_s, lane_room)
//   slows the truck to go behind the vehicle in the way, beside or ahead (gap_speed: its speed less
//   gap_below_mps, at least gap_floor_mps); one behind passes or falls back
//   by itself.
//   The wait text says so ("...; slowing to go behind it"); when the target lane then goes
//   before a gap came, the wait text for it ends "; no gap came in time".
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
#include <memory>
#include <string>
#include <vector>

// How the target lane runs beside the followed one over a lane change: one lane over all along
// (Beside), or it leaves (an exit lane splitting off), merges with the followed lane (a lane that
// ends by joining ours, or ours joining it), or ends within the change. LeavesAfterMerge: it
// leaves, but the merge's path stays on the two lanes until the truck is on it (the change can start:
// moving into an exit lane before it splits off is the point of a route's change there). Across: the
// merge from the truck's heading would carry it more than lane_change_overshoot_m past the target's
// centre or the followed lane's (the truck still turning against the lanes, as in a junction).
enum class LaneAlong {Beside,Leaves,Merges,Ends,LeavesAfterMerge,Across};
inline constexpr double lane_change_overshoot_m=.5;
inline const char* lane_along_text(LaneAlong a) {
    switch(a) {
    case LaneAlong::Leaves: return "that lane leaves this one within the lane change";
    case LaneAlong::Merges: return "that lane merges with this one within the lane change";
    case LaneAlong::Ends: return "that lane ends within the lane change";
    case LaneAlong::Across: return "the truck heads across the lanes: the change would pass that lane's centre";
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

// lane_beside(), and for a lane that Leaves (the sim's koln exits: the route's change into an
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

// How far the target lane stays one lane over the followed one ahead of the target's lane distance
// s0 (lane_beside's rule, 5 m samples, up to max_m): the room a lane change into it has left, m.
// A real end of either lane ends it (end_reason other than the provider's distance_limit: a lane
// that ends; the followed lane's end makes the change necessary); a file filled only to the
// provider's distance counts as going on.
inline double lane_room(const LanePath& followed,const LanePath& target,double s0,int side,double max_m) {
    if(followed.points.size()<2 || target.points.size()<2 || !std::isfinite(s0) || side==0) return INFINITY;
    const double end=target.points.back().s,followed_end=followed.points.back().s;
    const bool target_ends=!target.end_reason.empty() && target.end_reason!="distance_limit";
    const bool followed_ends=!followed.end_reason.empty() && followed.end_reason!="distance_limit";
    double previous=NAN;
    for(double d=0;d<=max_m;d+=5) {
        const double s=std::max(0.0,s0+d);
        if(s>end) return target_ends?d:INFINITY;
        const auto c=target.at(s);
        const auto p=std::isfinite(previous)?followed.project(c.x,c.y,std::max(0.0,previous-10),previous+35):followed.project(c.x,c.y);
        previous=p.s;
        if(p.s>=followed_end-1e-6) return followed_ends?d:INFINITY;
        const double beside=-p.offset*side;
        if(beside>=1.6*target.width || beside<=.5*target.width) return d;
    }
    return INFINITY;
}

// The followed lane's centre from the target's (left +, along the target's normal) every step_m of the
// target from s0 over range_m (LaneMerge::change's samples); it stops where either lane ends.
inline std::vector<double> lane_spacing(const LanePath& followed,const LanePath& target,double s0,double range_m,double step_m=2) {
    std::vector<double> out;
    if(followed.points.size()<2 || target.points.size()<2 || !std::isfinite(s0) || !(step_m>0)) return out;
    const double followed_end=followed.points.back().s;
    double previous=NAN;
    for(double x=0;x<=std::max(0.0,range_m)+1e-9;x+=step_m) {
        const double s=std::max(0.0,s0+x);
        if(s>target.points.back().s) break;
        const auto c=target.local(s);
        const double nx=-std::sin(c.heading),ny=std::cos(c.heading);
        const auto closest=[&](double x_,double y_) {
            return std::isfinite(previous)?followed.project(x_,y_,std::max(0.0,previous-10),previous+step_m+30):followed.project(x_,y_);
        };
        const auto p=closest(c.x,c.y);
        if(p.s>=followed_end-1e-6) break;
        // The point on the target's normal where the followed lane's centre is (Newton on its offset there).
        double d=-p.offset;
        for(int k=0;k<3;++k) {
            const double qx=c.x+d*nx,qy=c.y+d*ny;
            const auto q=closest(qx,qy);
            const double e=followed.offset(qx,qy,q.s),cos_angle=std::cos(followed.heading(q.s)-c.heading);
            if(!(std::abs(cos_angle)>.5)) break;
            d-=e/cos_angle;
        }
        previous=p.s;
        out.push_back(d);
    }
    return out;
}

// Whether the followed lane ends by merging into the lane on that side (a lane_end event of the
// followed lane with that merge side) at a lane distance of the followed lane from from_s to to_s.
// Its own path then joins the target there: the target coming nearer over a change is the followed
// lane bending into it.
inline bool ends_into(const LanePath& followed,int side,double from_s,double to_s) {
    for(const auto& e:followed.lane_ends) {
        const double s=e.s-followed.start_s;
        if(e.merge==side && side!=0 && s>=from_s && s<=to_s) return true;
    }
    return false;
}

// The merge a lane change's start plans (LaneMerge::change from the truck's offset and heading against
// the target with a_max and t_min, against the followed lane's centre sampled every 2 m over twice the
// offset's change length, never farther from the target than nearer it) and how the target runs beside the followed lane over it (lane_along with that
// merge), Across when that merge leaves the stretch between the two lanes' centres. For a target that
// leaves within it (the sim's koln exit: a vehicle in the exit lane beside the truck until the lane was
// splitting off, then the change waited "leaves" until the lane was gone), the longest shorter merge
// whose path stays on the lanes (LeavesAfterMerge) and within control::planned_lateral_limit as planned:
// a_max raised by 1.25 a step up to fit_a_max (1.8 m/s^2), t_min at most fit_t_min (2.5 s). None fits:
// the first merge, Leaves (the request waits). A target that Merges within the merge while the followed
// lane ends into it (ends_into, its end from the merge's start to a merge length past its end: an
// acceleration lane bending into the through lane) is Beside: the change can start.
// The start rule's band (LaneChangeRequest::update): the truck's offset from the target lane between these
// fractions of its width, on the far side.
inline constexpr double lane_change_band_near=.5,lane_change_band_far=LanePath::adjacent_reach;
// The most the truck may head against the target lane for a lane change to start: the heading error a merge plans
// from (LaneMerge::max_heading_error). Beyond it the merge would be planned for a smaller angle than the truck's.
inline constexpr double lane_change_max_heading=LaneMerge::max_heading_error;

struct PlannedLaneChange {LaneMerge merge;LaneAlong along=LaneAlong::Beside;bool shortened=false;};
inline PlannedLaneChange plan_lane_change(const LanePath& followed,const LanePath& target,double s,double offset,double heading_error,double speed,
                                          double a_max,double t_min,int side,double fit_a_max=1.8,double fit_t_min=2.5) {
    constexpr double step=2;
    const double v=std::max(std::abs(speed),5.0),reach=std::max({20.0,v*t_min,std::sqrt(5.78*std::abs(offset)*v*v/a_max)});
    // The reference follows the followed lane only while it comes nearer the target (a lane joining at an
    // angle); one that moves away (an exit lane splitting off) is left, the reference keeps to the target.
    auto spacing=lane_spacing(followed,target,s,2*reach+50,step);
    for(size_t i=1;i<spacing.size();++i) if(std::abs(spacing[i])>std::abs(spacing[i-1])) spacing[i]=spacing[i-1];
    const auto beside=std::make_shared<const std::vector<double>>(std::move(spacing));
    PlannedLaneChange out{LaneMerge::change(s,offset,heading_error,speed,beside,step,a_max,t_min)};
    out.along=lane_along(followed,target,s,out.merge.length,side,&out.merge);
    if(out.along==LaneAlong::Merges) {
        const auto from=target.at(std::max(0.0,s)),to=target.at(std::max(0.0,s+out.merge.length));
        const double f0=followed.project(from.x,from.y).s,f1=followed.project(to.x,to.y).s;
        if(ends_into(followed,side,f0,f1+out.merge.length)) out.along=LaneAlong::Beside;
    }
    if(lane_along_ok(out.along) && out.merge.outside_m()>lane_change_overshoot_m) out.along=LaneAlong::Across;
    if(out.along!=LaneAlong::Leaves || !(fit_a_max>a_max)) return out;
    const double t_fit=std::min(t_min,fit_t_min);
    for(double a=a_max;a<fit_a_max;) {
        a=std::min(fit_a_max,a*1.25);
        const auto merge=LaneMerge::change(s,offset,heading_error,speed,beside,step,a,t_fit,false);
        if(merge.limit_ratio(speed)>1 || merge.outside_m()>lane_change_overshoot_m) continue;
        const auto along=lane_along(followed,target,s,merge.length,side,&merge);
        if(lane_along_ok(along)) return {merge,along,true};
    }
    return out;
}

// Confirm a crossing already made under V3 control. A signal alone never
// shortens the three-second notice for initiating a manoeuvre.
inline bool entered_adjacent(const LanePath& from,const LanePath& to,double x,double y,double s,int side) {
    return -side*from.project(x,y,from.progress).offset>=from.width/2 &&
           to.project(x,y,s).d<to.width/2 && lane_beside(from,to,s,10,side)==LaneAlong::Beside;
}

struct LaneChangeRequest {
    using Clock=std::chrono::steady_clock;
    int request=0;          // the side requested and waiting this frame, 0 none
    int changing=0;         // the side of the change under way, 0 none
    std::string waiting;    // why the request waits ("" not waiting or not checked yet)
    uint64_t blocker=0;     // the vehicle in the gap while it waits for one
    int interrupted=0;      // the side of the last change if it was interrupted, 0 none; kept until the next change starts
    // Gap making (header): this frame's gap that holds the request (Free: none, or not checked) and
    // whether the request makes one; the settings.
    LaneGap blocking{};
    bool making_gap=false;
    double gap_room_s=20,gap_below_mps=4,gap_floor_mps=3;

    // The target lane as the caller found it: exists, the truck's offset from it, its width, and
    // how it runs beside the followed lane over the change (lane_along; Beside when not checked;
    // Beside and LeavesAfterMerge let the change start).
    // room_s: how long the target lane stays one lane over ahead at the truck's speed (lane_room over
    // the speed), s; infinite: no limit known (no gap making).
    // heading_error: the truck's heading against the target lane (rad); max_heading: the most a change starts with
    // (lane_change_max_heading; infinite: not checked).
    enum class Policy {None,Approaching,Entered};
    struct Target {bool exists=false;double offset=0,width=0;LaneAlong along=LaneAlong::Beside;double room_s=INFINITY;double heading_error=0,max_heading=INFINITY;Policy policy=Policy::None;};
    struct Events {
        bool withdrawn=false;     // the lever went off while a request waited
        std::string withdrawn_waiting;   // withdrawn: what it waited for (empty: nothing yet)
        bool wait_changed=false;  // waiting has a new reason (log it)
        bool start=false;         // the change starts now (changing: its side)
    };

    // Once per frame. signal: the lever (-1 left, 1 right, 0 off, hazards or unknown); allowed:
    // cruise mode with LCC enabled; ready: LCC steers on the followed lane and the truck is on it;
    // own_signal: the assistance set the current signal (TurnSignalControl::by == 2).
    // read_target(side) -> Target and gap() -> LaneGap are called only when the request is checked,
    // in that order and only as far as the checks go, gap() earlier with little room left.
    template<class ReadTarget,class Gap>
    Events update(int signal,Clock::time_point now,bool allowed,bool ready,bool own_signal,ReadTarget&& read_target,Gap&& gap) {
        using namespace std::chrono_literals;
        Events e;
        if(signal!=previous_signal_) {
            e.withdrawn=request && !signal;
            if(e.withdrawn) e.withdrawn_waiting=waiting;
            previous_signal_=signal;used_=0;waiting.clear();blocker=0;since_=now;made_gap_=false;
        }
        request=signal && signal!=used_ && allowed?signal:0;
        // A route can need several lanes to one side. With the signal still on, only a crossing the policy has
        // already made counts as the next change.
        const bool next=signal && signal==used_ && own_signal && allowed;
        blocking={};making_gap=false;
        const auto wait=[&](const std::string& problem,uint64_t id=0) {
            e.wait_changed=problem!=waiting;
            waiting=problem;blocker=id;
        };
        if((request || next) && ready && !changing) {
            const Target target=read_target(signal);
            // The target lane gone while the request made a gap: say so.
            const auto lane_wait=[&](const std::string& problem) {wait(made_gap_?problem+"; no gap came in time":problem);};
            const bool crossed=own_signal && target.exists && target.policy==Policy::Entered && std::abs(target.offset)<target.width/2;
            if(next && !crossed) return e;
            request=signal;
            // With little room left the truck falls back from the vehicle in the way while the signal runs its
            // time and while the change does not fit at this speed, too.
            const bool little_room=own_signal && target.room_s<gap_room_s;
            const auto fall_back=[&](const LaneGap& g) {
                if(!little_room || g.free() || g.kind==LaneGap::Behind) return;
                blocking=g;making_gap=made_gap_=true;
            };
            if(!target.exists) lane_wait("no lane on that side");
            else if(!crossed && !(target.offset*request>lane_change_band_near*target.width && target.offset*request<lane_change_band_far*target.width)) lane_wait("that lane is not beside the truck");
            else if(std::abs(target.heading_error)>target.max_heading) lane_wait("that lane points away from the truck's way");
            else if(!lane_along_ok(target.along)) {lane_wait(lane_along_text(target.along));if(little_room) fall_back(gap());}
            else if(own_signal && !crossed && now-since_<3s) {wait("turn signal on for 3 s");if(little_room) fall_back(gap());}
            else if(const auto g=gap();!g.free()) {
                blocking=g;fall_back(g);
                wait(lane_gap_text(g)+(making_gap?"; slowing to go behind it":""),g.id);
            } else {
                policy_change_=own_signal && target.policy!=Policy::None;
                changing=request;used_=request;request=0;waiting.clear();blocker=0;interrupted=0;made_gap_=false;
                e.start=true;
            }
        }
        return e;
    }
    // The speed that makes the gap this frame (making_gap): the vehicle's speed less gap_below_mps, at least
    // gap_floor_mps; NaN without gap making. It stays below the vehicle's own: at the same speed no gap comes.
    double gap_speed() const {
        if(!making_gap || !std::isfinite(blocking.speed)) return NAN;
        return std::max(blocking.speed-gap_below_mps,gap_floor_mps);
    }
    // The change that ended this frame: its side (0 none) and whether it was interrupted.
    struct Ended {int side=0;bool interrupted=false;};
    // After LCC's state for the frame (merging: a merge is left after the caller's reset and done
    // checks; steering: LCC is Active). The change ends when its merge is done (merging false)
    // while LCC steers, or is interrupted when LCC stopped steering, whatever is left of the merge.
    // When the policy steers, its actual crossing can precede or follow
    // acceptance. The nominal LCC merge length does not predict that time.
    Ended finish(bool merging,bool steering,bool policy_settled=false) {
        if(!changing || (merging && steering && !(policy_change_ && policy_settled))) return {};
        const Ended ended{changing,!steering};
        policy_change_=false;changing=0;interrupted=ended.interrupted?ended.side:0;
        return ended;
    }
private:
    bool policy_change_=false;
    int previous_signal_=0,used_=0;
    Clock::time_point since_{};
    bool made_gap_=false;   // this request made a gap (until it starts or the lever changes)
};
