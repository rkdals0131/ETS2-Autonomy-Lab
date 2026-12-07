#pragma once
// LCC's state in drive_speed and the driver's steering that overrides it. No ROS here.
// LCC steers (Active, merging softly onto the lane at every (re)engagement), yields to the
// driver's steering (Yield), or searches (Search: no lane, or the truck is off it or not yet
// settled in it, e.g. during the driver's lane change). The steering axis stays owned
// throughout; the input is 0 unless steering, the same as the stick let go, and the driver's
// stick always passes alone.
// - Taking the lane: settled in it (lane_fit) and the driver not steering. Keeping it: on it
//   (within half the lane width of the path LCC steers on, the merge's during a merge).
// - While the autopilot drives (keep): LCC keeps steering on its lane while the truck's body still
//   overlaps it and heads along it (held), and takes a lane without the driver once the truck is
//   within the lane heading along it and the merge from there (LaneMerge::start, as drive_speed
//   starts it) stays within the lane (retake): a lane it lost, or the first lane of an engagement
//   while driving. A heading that the merge cannot turn back inside the lane is no retake: the
//   merge would carry the truck about 0.2 L tan h across the lanes.
// - The driver's steering (any non-zero stick) yields while it lasts and 0.5 s after (Yield on
//   the lane, Search off it); ACC keeps running. Steering for the takeover time (pauses under
//   0.3 s, the stick crossing centre, do not count as a stop) ends both.
// - Start mode without a lane steers the fixed steering_target (Active) unless the driver steers.
#include "lane_merge.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <numbers>

enum class Lcc:uint8_t {Off,Active,Yield,Search}; // AssistState.lcc_state, DisengageSample.lcc

// The truck against the lane: offset and heading error from the lane (LateralController), the
// merge's offset there (0 without one).
struct LaneFit {bool on_lane=false,settled=false,held=false,retake=false;};
// The truck's half width: 2.55 m, the EU limit for a truck's width.
inline constexpr double truck_half_width_m=1.275;
// Heading along a lane rather than across it.
inline constexpr double along_lane_rad=std::numbers::pi/4;
inline LaneFit lane_fit(double offset,double heading_error,double merge_offset,double width,double speed) {
    LaneFit f;
    // On the lane: within half its width of the path LCC steers on.
    f.on_lane=std::abs(offset-merge_offset)<=width/2;
    // Settled: the merge back stays inside the lane (0.4 m from its edge): heading away from the
    // centre, turning back takes v^2 h^2 / 2 of lateral travel at 1 m/s^2; and within 0.1 rad.
    const auto v=std::max(0.0,speed),h=heading_error;
    f.settled=std::abs(offset)+(h*offset>0?v*v*h*h/2:0)<=width/2-.4 && std::abs(h)<=.1;
    f.held=std::abs(offset-merge_offset)<=width/2+truck_half_width_m && std::abs(h)<=along_lane_rad;
    f.retake=std::abs(offset)<=width/2 && std::abs(h)<=along_lane_rad && LaneMerge::start(0,offset,h,speed).widest_m()<=width/2;
    return f;
}

struct LccState {
    Lcc state=Lcc::Off;
    struct Step {
        Lcc previous;
        bool merge_reset;   // not steering: no merge
        bool merge_start;   // (re)engaged on a lane, or a new lane: a new merge from where the truck is
    };
    // LCC has no lane it took itself (none yet in this engagement, or lost while the autopilot drove,
    // not to the driver): with keep it takes one by retake.
    bool lost=true;
    // lcc: LCC enabled; lane: a lane in use; cruise_engage: cruise mode (start mode otherwise);
    // lane_replaced: the lane was taken anew this frame; keep: the autopilot drives.
    Step update(bool lcc,bool lane,bool cruise_engage,bool driver_steering,const LaneFit& fit,bool lane_replaced,bool keep=false) {
        const auto previous=state;
        if(!lcc) {state=Lcc::Off;lost=false;}
        else if(!lane && !cruise_engage) state=driver_steering?Lcc::Yield:Lcc::Active; // start mode, no lane: steering_target
        else if(driver_steering) {state=fit.on_lane?Lcc::Yield:Lcc::Search;lost=false;}
        else if(state==Lcc::Active?fit.on_lane || (keep && fit.held):fit.settled || (keep && lost && fit.retake)) state=Lcc::Active;
        else {lost=lost || (state==Lcc::Active && keep);state=Lcc::Search;}
        if(state==Lcc::Active) lost=false;
        const bool reset=state!=Lcc::Active;
        return {previous,reset,!reset && lane && (previous!=Lcc::Active || lane_replaced)};
    }
};

struct DriverSteering {
    using Clock=std::chrono::steady_clock;
    Clock::time_point since{},seen{},until{};  // steering since (no pause over 0.3 s), last seen, LCC yields until
    // Each frame with the driver's stick (NaN unknown: not steering). True: steered for takeover_s.
    bool update(double stick,bool lcc,Clock::time_point now,double takeover_s) {
        using namespace std::chrono_literals;
        if(!std::isfinite(stick) || stick==0) return false;
        if(now-seen>300ms) since=now;
        seen=now;
        if(lcc) until=now+500ms;
        return now-since>=std::chrono::duration<double>(takeover_s);
    }
    bool yields(bool lcc,Clock::time_point now) const {return lcc && now<until;}
};
