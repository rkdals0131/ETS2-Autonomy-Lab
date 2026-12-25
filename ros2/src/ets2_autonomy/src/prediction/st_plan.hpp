#pragma once
// The distance-time decision (docs/43 contract C9-3, stage 4, speed and timing). No ROS.
//
// Cells (st_conflicts): every hypothesis box (grown grow_along_m at both ends, grow_side_m at both
// sides: Prediction's values) against every station of the sweep in someone else's space (the tractor
// grown by the sweep's tractor_margin_m, the trailer as it is), where the box (not grown) reaches out of
// the own lane's band: a vehicle wholly inside it is the ACC's lead, not a cell. At a station in a lane of the
// same direction (Space::SameWay) only a box heading within SceneSpace::aligned_deg of the own lane there counts:
// the body only reaches over beside its lane, and a vehicle there is alongside it going its way; a hypothesis
// that cuts across (a straight line off a curved lane) is not where that vehicle goes. Consecutive boxes of a
// hypothesis that overlap make one cell: the reference point's s range [s_lo, s_hi] over those boxes,
// the time [t_in, t_out]; margin_s = margin_s + margin_per_s t_in, at most margin_max_s. A cell still
// overlapping at the hypothesis' last box has no end (t_out infinite) only when that box stands (a standing
// vehicle that stays, one braking to a stop there); a moving one ends at the horizon. In a lane of the same
// direction (Space::SameWay) a moving hypothesis braking to a stop ends where it comes to a stand: its stop
// is in its own lane beside the truck's path, and once it stands there its Standing box decides (the
// contact rule below), not the prediction of the stop. Cells of poses the
// truck has passed (s_hi before it: a sweep that starts behind the truck) are left out, s_lo clipped to it.
// A profile s(t) of the reference point (0.1 s steps) conflicts with a cell when the time it is in
// [s_lo, s_hi] meets [t_in - margin, t_out + margin] (not there within the horizon: only a cell
// without an end), unless it is in that range by first_by: a moving vehicle (faster than
// interaction.moving_mps, not accelerating more than interaction.moving_accel_mps2) whose cell has an end
// and that could still stop before it at first_yield_decel_mps2 then (first_by = t_in - margin -
// speed / (2 first_yield_decel_mps2) - launch_delay_s, the truck's lag behind its profile) lets the truck go first. A cell whose vehicle has priority (Theirs) may only be passed before by leaving it before t_in - margin, which
// is the same test. A cell the truck has priority in (Ours) counts only when its vehicle could not stop
// for it at 2.5 m/s^2 or less (speed / (2 t_in)). In the order of arrival
// (Equal) one counts only when it moves and is there before the truck.
// Candidates, the first without a conflict wins:
//   Go     the speed drive_speed would drive (SpeedInputs::caps, from s on at most v; 0.7 m/s^2 up, down
//          toward a lower cap ahead at cap_decel_mps2, a stop line in force not passed)
//   Slow   (moving at slow_min_mps - 0.2 or more) the present speed held, or down at 0.5 or 1.0 m/s^2 to
//          75, 50, 25 % of it (at least slow_min_mps, 1 m/s), held until the cells passed after are over
//          (t_out + margin), then as Go. Leave room to brake before each crossing until it clears.
//   Wait   stopped with the reference point at the wait (EgoSweep::wait_s; nearer when the truck is past
//          it: as soon as it can, before leave_s) if that needs at most 2.5 m/s^2; then off at the
//          earliest 0.25 s step whose launch (0.75 s, then 0.7 m/s^2: junction_yield's YieldProfile)
//          meets no cell; none within the horizon: "no gap within 30 s"
// None possible (too close to stop before the space, and every Slow meets a cell): Go. The truck in
// someone else's space already (past leave_s, before back_s): Go, it does not stop there (docs/43; the
// ACC and its emergency act), with two exceptions (43-1b, "stop before hitting someone, even where you
// would rather not"): a truck that was stopping (the last plan Wait, Blocked or Creep) and slid at most
// hold_in_m (3 m) in decides as before the space with its wait as soon as it can; and a cell the Go profile
// meets with no margin at all (the grown boxes, no time margin) whose s_lo is far enough ahead to stop
// before it (at 2.5 m/s^2, plus blocked_back_m) gives a Wait before it ("inside the space: stopping"); only a
// vehicle moving at inside_moving_mps (1 m/s) or more; of one braking harder than inside_braking_mps2 (1 m/s^2)
// only its stop; a stop (a cell without an end) only where its own box there touches the path (contact_s).
// 43-1b, also:
//   A vehicle staying where it stands (its Standing box, a cell without an end) counts only where its own box,
//   grown by contact_margin_m (0.3 m) only, touches the body (the tractor with its tracking margin):
//   contact_s. Where it stands is known; the growth is for vehicles that move, and its launch is a hypothesis
//   of its own. Touching, it counts even when it yields (it yields, but it is in the way).
//   A moving hypothesis whose own box meets the truck's body now (EgoNow: the sweep's station at s_now)
//   before any cell, heading within follower_heading_deg (60 deg) of the part it meets, is a vehicle behind
//   the truck going its way (queued behind it, following it): no cells. So is one standing out now in the own
//   lane's band behind the body's rear end, heading within follower_heading_deg of the own lane (queued behind
//   the truck with a gap: its straight line need not touch the body before it cuts across the truck's swept path).
//   A standing vehicle whose launch meets the truck's body now first, whatever its heading, gives none either: it
//   cannot come to the space before the truck has moved out of its way.
//   A moving vehicle braking harder than Prediction::braking_mps2 (it has its stop hypothesis) gives no cell its
//   present braking stops it before (the cell begins with the hypothesis' centre past that stop): where it stops is
//   its stop hypothesis' (a vehicle braking to its own line beside or behind the truck).
//   The approach cap: with a cell whose slack to the Go profile is under approach_window_s (10 s; a vehicle
//   there about when the truck is), Go and Slow come to the wait at approach_floor_mps (2 m/s) at most, from
//   approach_decel_mps2 (1.5 m/s^2) before it: a wait decided late (a vehicle stopping for the truck in its
//   path) is still one the truck can make at the wait (SpeedDecision::approach; the cap given is the one
//   approach_lookahead_s ahead).
//   A new Wait (the last plan not Wait, Blocked or Creep) of a moving truck waits where the truck stops at
//   approach_decel_mps2 when the wait is nearer and that point is before the space; else at the wait, stopping
//   at up to wait_max_decel_mps2, or a Go, "late", when it cannot stop before the space. A wait line the front
//   bumper has already reached is a Go, "late", too.
// A standing vehicle with no path around it (SpeedInputs::blocked_by, stage 1; or a parked one, or one
// standing standing_s, in the space at once (43-1b), whose own box touches the path ahead, contact_s): Blocked, waiting before it
// (blocked_back_m) or at the wait, the nearer; in the space before it; a truck already (nearly) standing short of
// that, where it stands (43-1b, blocked_still_mps). Creep, and the hold after a wait, are the interaction's
// (interaction.hpp: plan_speed).
#include "prediction/ego_sweep.hpp"
#include "prediction/predict.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <numbers>
#include <string>
#include <vector>

namespace prediction {

enum class Right : std::uint8_t {Ours=0,Theirs=1,Equal=2};
inline const char* right_name(Right r) {return r==Right::Ours?"ours":r==Right::Theirs?"theirs":"equal";}

struct StConflict {
    std::uint64_t actor=0;int hypothesis=-1;Source source=Source::Velocity;Right right=Right::Theirs;
    Space space=Space::Unknown;  // where they meet
    double s_lo=0,s_hi=0;        // the truck's reference point s range overlapping the box (EgoSweep::s)
    double t_in=0,t_out=0;       // the first and last time that range is taken (s from now), without the margin
    double margin_s=0;           // margin_s + margin_per_s t_in, at most margin_max_s
    double first_by=-INFINITY;   // a profile in [s_lo, s_hi] by this time (from now) goes first (decide fills it)
    // Beyond docs/43:
    std::uint64_t front=0;       // the vehicle's combination front (the interaction's other)
    bool clearing=false;
    bool yields=false;           // the hypothesis yields
    // 43-1b: a cell without an end (the vehicle stays where its last box is): the first s where its box itself,
    // grown only by SpeedSettings::contact_margin_m, touches the body (the tractor with its tracking margin);
    // NaN: it does not (only the prediction's growth meets the path).
    double contact_s=NAN;
};

enum class Plan : std::uint8_t {Go=0,Slow=1,Wait=2,Creep=3,Blocked=4};
inline const char* plan_name(Plan p) {
    switch(p) {case Plan::Go: return "go";case Plan::Slow: return "slow";case Plan::Wait: return "wait";case Plan::Creep: return "creep";default: return "blocked";}
}

struct SpeedDecision {
    Plan plan=Plan::Go;
    double cap_mps=INFINITY;     // the cap now (Slow, Creep)
    double wait_line_s=NAN;      // provider s, StopPoint meaning (Wait, Creep: the creep's end, Blocked)
    double go_in_s=NAN;          // when the plan leaves the wait (from now); NaN unknown
    std::vector<std::array<float,2>> profile;   // the chosen profile (s, v), every 1 m
    int deciding=-1;             // the cell in conflicts that decided (a Wait: the one that blocked the Go)
    double ego_in=NAN,ego_out=NAN;   // the chosen profile's time in and out of that cell's s range
    std::vector<StConflict> conflicts;   // every cell seen (the record)
    std::vector<int> live;               // 43-1b: the cells that counted (indices into conflicts)
    std::string key,text;        // key: the decision without its numbers; text: the log line
    // Beyond docs/43:
    double wait_s=NAN;           // the reference point's s at the wait (Wait, Creep's end, Blocked)
    bool inside=false;           // the body is in someone else's space already (the plan says whether it goes on)
    double go_ego_in=NAN,go_ego_out=NAN;   // Go's time in and out of the deciding cell (the log's "the truck there")
    bool approach=false;         // 43-1b: cap_mps on a Go or Slow is the approach cap (a stop at the wait stays possible)
};

struct SpeedInputs {
    double t=0,speed=0,accel=0;  // the truck
    double s_now=0;              // the reference point on the EgoSweep
    double stop_line_s=NAN;      // the planner's stop line (provider s); not passed
    std::vector<std::array<float,2>> caps;   // (s, v): from s on at most v (until the next); empty: max(speed, 30 km/h)
    // Beyond docs/43:
    std::string what;            // "turn 8a475262": the log line's start
    // The fronts of the vehicles that give way to the truck (cells Ours) and of those that go in the order of arrival
    // (Equal); the others Theirs.
    std::vector<std::uint64_t> below,equal;
    double waited_s=NAN;         // the truck stands waiting this long
    double stop_margin_m=2;      // StopPoint meaning: the front bumper stops this far before a line
    bool must_stop=false;        // a stop the truck keeps on its side (red light, stop sign before its stop, barrier): no creep
    std::uint64_t blocked_by=0;  // stage 1: no path around this standing vehicle; 0 none
    double blocked_s=NAN;        // the first s (EgoSweep::s) where the body would touch it
    const SpeedDecision* previous=nullptr;
    Plan last=Plan::Go;          // the decision before (a Slow turns to Go only with SpeedSettings::slow_keep_s of slack)
};

// The interaction's values (interaction.hpp; docs/43 open question 5: tuned in the simulator).
struct InteractionSettings {
    double creep_after_s=4;      // the truck waited at the wait this long
    double standing_s=2;         // its vehicle below moving_mps this long
    double creep_mps=1.0;        // the creep's speed (drive_speed: CrawlSpeed)
    double creep_confirm_s=1.5;  // standing at the creep's end this long, the vehicle still standing: it yields
    int max_creeps=3;            // creeps broken off by the vehicle moving: then Deadlock (waits on)
    double deadlock_s=6;         // both standing this long: "waiting for each other" (recorded)
    double creep_max_m=3,creep_leave_m=.5;   // a creep goes at most this far, and ends this far before leave_s
    double creep_room_m=.8;      // 43-1b: less room than this before the space: the creep goes on into it (interaction.hpp)
    double moving_mps=.5,moving_accel_mps2=.3;   // the vehicle moves: faster, or accelerating more
    double ahead_clear_m=10;     // no standing vehicle this close ahead of it (it would wait for that one)
    double near_m=15;            // it stands this close to the space
    double at_line_m=1.5;        // the truck is at the wait within this
    double standing_ego_mps=.3;  // the truck stands below this
};

struct SpeedSettings {
    double dt_s=.1,grid_s=.25;
    double accel_mps2=.7;                 // Go, and after a Slow
    double cap_decel_mps2=.45;            // toward a lower cap ahead (the curve rule's)
    double stop_decel_mps2=1.0;           // the profiles' stop at a line or the wait
    double wait_max_decel_mps2=2.5;       // Wait needs at most this
    std::array<double,2> slow_decel_mps2{.5,1.0};
    std::array<double,3> slow_fraction{.75,.5,.25};
    double slow_min_mps=1.0;
    double launch_delay_s=.75,launch_accel_mps2=.7;   // junction_yield's YieldProfile
    double release_s=.5,release_moving_s=1.5;   // a Wait holds this long after its cells are gone, standing and moving
    double slow_keep_s=.5;                // a Slow before: Go only with this much slack to every cell
    double blocked_back_m=2;              // Blocked: the reference point this far before the first touch
    double blocked_still_mps=.3;          // 43-1b: Blocked, a truck slower than this short of its line stays where it is
    double inside_m=.05;                  // the reference point this close to leave_s is in the space
    InteractionSettings interaction;
    // 43-1b (the header's rules):
    double contact_margin_m=.3;           // a staying vehicle's own box grown this much touches the body: in the way
    double follower_heading_deg=60;       // a path into the truck's body now, heading within this of the part it meets: behind it
    double approach_floor_mps=2,approach_decel_mps2=1.5;  // the approach cap: this at the wait, rising at this deceleration before it
                                          // (0.7 at first: a slow turn through the swing let the car come and stand in it, drive4-road3)
    double approach_window_s=10;          // a cell this close in time to the truck's passage asks for the approach cap
    double approach_lookahead_s=1;        // the cap given is the approach cap this far ahead (the ACC's lag)
    double hold_in_m=3;                   // a truck that was stopping and slid this far into the space still stops
    double inside_moving_mps=1,inside_braking_mps2=1;   // 43-1b: in the space, a vehicle this fast stops it; braking harder, only its stop
    // In the space, a vehicle that can stop before the cell at this deceleration or less does not stop the truck: the game's
    // AI stops for a truck in its path (external: 1.62.3.3 measured -4.2 to -4.8 m/s^2 for a turning truck). 0: off.
    double inside_yield_decel_mps2=3;
    // Before the space, the truck goes first into a cell whose moving vehicle could still stop before it at this deceleration or
    // less (the header's first_by): the game's AI stops for the truck in its path (external: 1.62.3.3 measured 0.8-1.2 m/s^2 at a
    // roundabout). 0: off.
    // From courtesy_from_s to courtesy_to_s of the truck waiting it rises to first_yield_decel_max_mps2.
    double first_yield_decel_mps2=1,first_yield_decel_max_mps2=2,courtesy_from_s=5,courtesy_to_s=15;
    double courtesy_mps2(double waited_s) const {
        const double f=waited_s>courtesy_from_s?std::min(1.0,(waited_s-courtesy_from_s)/std::max(1e-9,courtesy_to_s-courtesy_from_s)):0.0;
        return first_yield_decel_mps2+f*std::max(0.0,first_yield_decel_max_mps2-first_yield_decel_mps2);
    }
};

// The truck's own decelerations above (its stops, Wait's limit, Slow's, the approach cap's) times factor
// (World::brake_factor: a heavier rig brakes less); the other vehicles' stay.
inline SpeedSettings with_brake_factor(SpeedSettings s,double factor) {
    s.stop_decel_mps2*=factor;s.wait_max_decel_mps2*=factor;s.approach_decel_mps2*=factor;
    for(auto& a:s.slow_decel_mps2) a*=factor;
    return s;
}

namespace detail {
struct Obb {double cx,cy,ux,uy,hl,hw;};   // centre, forward unit, half length, half width
inline Obb obb(const std::array<Xy,4>& c,double grow) {
    // Corners: front left, front right, rear right, rear left.
    const double fx=(c[0][0]+c[1][0])/2,fy=(c[0][1]+c[1][1])/2,rx=(c[2][0]+c[3][0])/2,ry=(c[2][1]+c[3][1])/2;
    const double len=std::hypot(fx-rx,fy-ry),wid=std::hypot(c[0][0]-c[1][0],c[0][1]-c[1][1]);
    return {(fx+rx)/2,(fy+ry)/2,len>0?(fx-rx)/len:1,len>0?(fy-ry)/len:0,len/2+grow,wid/2+grow};
}
inline bool overlap(const Obb& a,const Obb& b) {
    const double dx=b.cx-a.cx,dy=b.cy-a.cy;
    const std::array<std::array<double,2>,4> axes{{{a.ux,a.uy},{-a.uy,a.ux},{b.ux,b.uy},{-b.uy,b.ux}}};
    for(const auto& n:axes) {
        const double ra=a.hl*std::abs(a.ux*n[0]+a.uy*n[1])+a.hw*std::abs(-a.uy*n[0]+a.ux*n[1]);
        const double rb=b.hl*std::abs(b.ux*n[0]+b.uy*n[1])+b.hw*std::abs(-b.uy*n[0]+b.ux*n[1]);
        if(std::abs(dx*n[0]+dy*n[1])>ra+rb) return false;
    }
    return true;
}
inline double interp(const std::vector<float>& xs,const std::vector<float>& ys,double x) {
    if(xs.empty()) return NAN;
    if(x<=xs.front()) return ys.front();
    if(x>=xs.back()) return ys.back();
    const auto it=std::upper_bound(xs.begin(),xs.end(),float(x));
    const auto i=std::size_t(it-xs.begin());
    const double x0=xs[i-1],x1=xs[i];
    return x1>x0?ys[i-1]+(ys[i]-ys[i-1])*(x-x0)/(x1-x0):ys[i];
}
// A profile: time, s and v every dt.
struct Profile {
    std::vector<float> t,s,v;
    // The first time s reaches x (INFINITY never).
    double reach(double x) const {
        if(s.empty() || s.back()<x) return INFINITY;
        if(s.front()>=x) return t.front();
        const auto it=std::lower_bound(s.begin(),s.end(),float(x));
        const auto i=std::size_t(it-s.begin());
        const double s0=s[i-1],s1=s[i];
        return s1>s0?t[i-1]+(t[i]-t[i-1])*(x-s0)/(s1-s0):t[i];
    }
    double reach_past(double x) const {return reach(x+1e-3);}
};
// The speed envelope from s0 to s1 every 0.5 m: the caps (step function), down to a lower cap ahead at
// decel, a stop at stop_s (NaN none) at stop_decel.
struct Envelope {
    double s0=0,ds=.5;std::vector<double> v;
    double at(double s) const {
        if(v.empty()) return 0;
        const double k=(s-s0)/ds;
        if(k<=0) return v.front();
        const auto i=std::size_t(k);
        if(i+1>=v.size()) return v.back();
        return v[i]+(v[i+1]-v[i])*(k-double(i));
    }
};
Envelope envelope(const SpeedInputs& in,double s1,double decel,double stop_s,double stop_decel);
// Drives a profile from (s, v) for horizon seconds: target(t, s) the speed wanted, up at accel, down at
// most at down (INFINITY: at once). Stops early once past s_end or standing where the target is 0.
template<class Target> Profile drive(double s,double v,double horizon,double dt,double s_end,double accel,double down,Target&& target) {
    Profile p;v=std::max(0.0,std::isfinite(v)?v:0.0);
    double t=0;
    p.t.push_back(0);p.s.push_back(float(s));p.v.push_back(float(v));
    while(t<horizon-1e-9 && s<s_end) {
        const double want=std::max(0.0,target(t,s));
        double next=want>v?std::min(want,v+accel*dt):std::max(want,v-down*dt);
        const double ds=(v+next)/2*dt;
        s+=ds;v=next;t+=dt;
        p.t.push_back(float(t));p.s.push_back(float(s));p.v.push_back(float(v));
        if(v<=1e-3 && want<=1e-3 && t>1) {   // standing at a line: it stays
            p.t.push_back(float(horizon+1));p.s.push_back(float(s));p.v.push_back(0.f);
            break;
        }
    }
    return p;
}
} // namespace detail

// The truck's body now (43-1b): its outlines at the sweep's station at s_now (no margin).
struct EgoNow {bool valid=false,trailer_ok=false;detail::Obb tractor{},trailer{};};
inline EgoNow ego_now(const EgoSweep& w,double s_now) {
    EgoNow out;
    if(w.stations.empty() || s_now<w.stations.front().s-w.step_m || s_now>w.stations.back().s+w.step_m) return out;
    const auto it=std::lower_bound(w.stations.begin(),w.stations.end(),s_now,[](const Station& a,double v){return a.s<v;});
    const Station& st=it==w.stations.end()?w.stations.back():it!=w.stations.begin() && s_now-(it-1)->s<it->s-s_now?*(it-1):*it;
    out.valid=true;out.tractor=detail::obb(st.tractor,0);
    out.trailer_ok=std::isfinite(st.trailer[0][0]);
    if(out.trailer_ok) out.trailer=detail::obb(st.trailer,0);
    return out;
}

// The cells (the header's rule). below: the fronts whose cells are Ours, the others Theirs. contact_margin_m: a staying vehicle's contact test
// (StConflict::contact_s). now (optional): the truck's body now; a moving hypothesis (a launch, a path) whose box
// itself meets it before any cell gives no cells when its vehicle stands, or heads within follower_cos (its cosine)
// of the part it meets: it cannot come to the space before the truck.
std::vector<StConflict> st_conflicts(const EgoSweep& w,const Prediction& p,const std::vector<std::uint64_t>& below={},const std::vector<std::uint64_t>& equal={},double contact_margin_m=.3,
                                            const EgoNow* now=nullptr,double follower_cos=.5);

namespace detail {
// Whether a profile meets cell c: its time in c's s range against c's window with the margin.
inline bool meets(const Profile& pr,const StConflict& c) {
    const double in=pr.reach(c.s_lo);
    if(!std::isfinite(in)) return !std::isfinite(c.t_out);   // not there within the horizon: after a cell that ends
    if(in<=c.first_by) return false;
    const double out=pr.reach_past(c.s_hi);
    return in<=c.t_out+c.margin_s && out>=c.t_in-c.margin_s;
}
} // namespace detail

// The raw decision without the interaction (Go, Slow, Wait, Blocked; the header's rule).
SpeedDecision decide(const EgoSweep& w,const Prediction& p,const SpeedInputs& in,const SpeedSettings& set);

} // namespace prediction

#include "prediction/interaction.hpp"
