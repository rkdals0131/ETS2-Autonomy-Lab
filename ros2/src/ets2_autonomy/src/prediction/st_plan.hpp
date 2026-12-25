#pragma once
#include "control/standstill.hpp"
#include "prediction/ego_sweep.hpp"
#include "prediction/predict.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <map>
#include <numbers>
#include <string>
#include <vector>

namespace prediction {

enum class Right : std::uint8_t {Ours=0,Theirs=1,Equal=2};
inline const char* right_name(Right r) {return r==Right::Ours?"ours":r==Right::Theirs?"theirs":"equal";}

struct StConflict {
    std::uint64_t actor=0;int hypothesis=-1;Source source=Source::Velocity;Right right=Right::Theirs;
    Space space=Space::Unknown;
    double s_lo=0,s_hi=0;        // the truck's reference point s range overlapping the box (EgoSweep::s)
    double t_in=0,t_out=0;       // the first and last time that range is taken (s from now), without the margin
    double margin_s=0;
    double arrival_mps=NAN;
    double first_by=-INFINITY;   // a profile in [s_lo, s_hi] by this time (from now) goes first (decide fills it)
    std::uint64_t front=0;       // the vehicle's combination front (the interaction's other)
    bool clearing=false;
    bool yields=false;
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
    double cap_mps=INFINITY;
    double wait_line_s=NAN;      // provider s, StopPoint meaning (Wait, Creep: the creep's end, Blocked)
    double go_in_s=NAN;
    std::vector<std::array<float,2>> profile;   // the chosen profile (s, v), every 1 m
    int deciding=-1;
    double ego_in=NAN,ego_out=NAN;
    std::vector<StConflict> conflicts;
    std::vector<int> live;
    std::string key,text;
    double wait_s=NAN;           // the reference point's s at the wait (Wait, Creep's end, Blocked)
    bool inside=false;
    double entry_s=NAN;
    double go_ego_in=NAN,go_ego_out=NAN;   // Go's time in and out of the deciding cell (the log's "the truck there")
    bool approach=false;
};

inline Right stronger(Right a,Right b) {
    if(a==Right::Theirs || b==Right::Theirs) return Right::Theirs;
    return a==Right::Equal || b==Right::Equal?Right::Equal:Right::Ours;
}

struct PointRight {
    double from=0,to=0;
    Right unmatched=Right::Theirs;
    std::map<std::uint64_t,Right> actors;
};
using PointRights=std::map<double,PointRight>;
Right right_at(const PointRights& rights,std::uint64_t front,double lo,double hi,const EgoSweep& sweep,bool buffer_only=false);

struct SpeedInputs {
    double t=0,speed=0,accel=0;
    double s_now=0;
    double stop_line_s=NAN;
    std::vector<std::array<float,2>> caps;   // (s, v): from s on at most v (until the next); empty: max(speed, 30 km/h)
    std::string what;
    const PointRights* rights=nullptr;
    double waited_s=NAN;         // the truck stands waiting this long
    double stop_margin_m=2;      // StopPoint meaning: the front bumper stops this far before a line
    bool must_stop=false;        // a stop the truck keeps on its side (red light, stop sign before its stop, barrier): no creep
    std::uint64_t blocked_by=0;  // stage 1: no path around this standing vehicle; 0 none
    double blocked_s=NAN;        // the first s (EgoSweep::s) where the body would touch it
    const SpeedDecision* previous=nullptr;
    Plan last=Plan::Go;          // the decision before (a Slow turns to Go only with SpeedSettings::slow_keep_s of slack)
};

struct InteractionSettings {
    double creep_after_s=4;      // the truck waited at the wait this long
    double standing_s=2;         // its vehicle below moving_mps this long
    double creep_mps=1.0;        // the creep's speed (drive_speed: CrawlSpeed)
    double creep_confirm_s=1.5;  // standing at the creep's end this long, the vehicle still standing: it yields
    int max_creeps=3;            // creeps broken off by the vehicle moving: then Deadlock (waits on)
    double deadlock_s=6;         // both standing this long: "waiting for each other" (recorded)
    double creep_max_m=3,creep_leave_m=.5;   // a creep goes at most this far, and ends this far before leave_s
    double creep_room_m=.8;      // 43-1b: less room than this before the space: the creep goes on into it (interaction.hpp)
    double moving_mps=standstill::crossing_motion,moving_accel_mps2=.3;   // the vehicle moves: faster, or accelerating more
    double ahead_clear_m=10;     // no standing vehicle this close ahead of it (it would wait for that one)
    double near_m=15;            // it stands this close to the space
    double at_line_m=1.5;        // the truck is at the wait within this
    double standing_ego_mps=standstill::junction_wait;  // the truck stands below this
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
    double launch_delay_s=.75,launch_accel_mps2=.7;
    double release_s=.5,release_moving_s=1.5;   // a Wait holds this long after its cells are gone, standing and moving
    double slow_keep_s=.5;                // a Slow before: Go only with this much slack to every cell
    double blocked_back_m=2;              // Blocked: the reference point this far before the first touch
    double blocked_still_mps=standstill::junction_wait;          // A blocked truck below this speed stays where it is.
    double inside_m=.05;
    InteractionSettings interaction;
    double contact_margin_m=.3;           // a staying vehicle's own box grown this much touches the body: in the way
    double follower_heading_deg=60;
    double approach_floor_mps=2,approach_decel_mps2=1.5;
    double approach_window_s=10;
    double approach_lookahead_s=1;
    double hold_in_m=3;
    double inside_moving_mps=standstill::inside_crossing,inside_braking_mps2=1;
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

std::vector<StConflict> st_conflicts(const EgoSweep& w,const Prediction& p,const PointRights* rights=nullptr,double contact_margin_m=.3,
                                            const EgoNow* now=nullptr,double follower_cos=.5);

SpeedDecision decide(const EgoSweep& w,const Prediction& p,const SpeedInputs& in,const SpeedSettings& set);

} // namespace prediction

#include "prediction/interaction.hpp"
