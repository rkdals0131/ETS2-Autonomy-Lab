#pragma once
// The distance-time decision (docs/43 contract C9-3, stage 4, speed and timing). No ROS.
//
// Cells (st_conflicts): every hypothesis box (grown grow_along_m at both ends, grow_side_m at both
// sides: Prediction's values) against every station of the sweep in someone else's space (the tractor
// grown by the sweep's tractor_margin_m, the trailer as it is), where the box (not grown) reaches out of
// the own lane's band: a vehicle wholly inside it is the ACC's lead, not a cell. Consecutive boxes of a
// hypothesis that overlap make one cell: the reference point's s range [s_lo, s_hi] over those boxes,
// the time [t_in, t_out]; margin_s = margin_s + margin_per_s t_in. A cell still overlapping at the
// hypothesis' last box (a standing vehicle that stays) has no end: t_out infinite. Cells of poses the
// truck has passed (s_hi before it: a sweep that starts behind the truck) are left out, s_lo clipped to it.
// A profile s(t) of the reference point (0.1 s steps) conflicts with a cell when the time it is in
// [s_lo, s_hi] meets [t_in - margin, t_out + margin] (not there within the horizon: only a cell
// without an end). A cell whose vehicle has priority (Theirs; turns:
// always, the truck leaves its lane) may only be passed before by leaving it before t_in - margin, which
// is the same test. A cell the truck has priority in (Ours) counts only when its vehicle could not stop
// for it at 2.5 m/s^2 or less (speed / (2 t_in), the defence of docs/43, who goes first).
// Candidates, the first without a conflict wins:
//   Go     the speed drive_speed would drive (SpeedInputs::caps, from s on at most v; 0.7 m/s^2 up, down
//          toward a lower cap ahead at cap_decel_mps2, a stop line in force not passed)
//   Slow   (moving at slow_min_mps - 0.2 or more) the present speed held, or down at 0.5 or 1.0 m/s^2 to
//          75, 50, 25 % of it (at least slow_min_mps, 1 m/s), held until the cells passed after are over
//          (t_out + margin), then as Go; the faster first; a truck that can still stop before the space only
//          on a profile that enters it no earlier than that (the cells it yields to are over when it is
//          inside, where it no longer stops). After a Slow, Go needs slow_keep_s (0.5 s) of slack to every
//          cell (no Slow-Go-Slow at the boundary)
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
//   the truck going its way (queued behind it, following it): no cells.
//   The approach cap: with a cell whose slack to the Go profile is under approach_window_s (10 s; a vehicle
//   there about when the truck is), Go and Slow come to the wait at approach_floor_mps (2 m/s) at most, from
//   approach_decel_mps2 (1.5 m/s^2) before it: a wait decided late (a vehicle stopping for the truck in its
//   path) is still one the truck can make at the wait (SpeedDecision::approach; the cap given is the one
//   approach_lookahead_s ahead).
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
    double margin_s=0;           // margin_s + margin_per_s t_in
    // Beyond docs/43:
    std::uint64_t front=0;       // the vehicle's combination front (the interaction's other)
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
    int deciding=-1;             // the cell in conflicts that decided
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
    Right right=Right::Theirs;   // every cell's (turns: Theirs)
    double stop_margin_m=2;      // StopPoint meaning: the front bumper stops this far before a line
    bool must_stop=false;        // a stop the truck keeps on its side (red light, stop sign before its stop, barrier): no creep
    std::uint64_t blocked_by=0;  // stage 1: no path around this standing vehicle; 0 none
    double blocked_s=NAN;        // the first s (EgoSweep::s) where the body would touch it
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
    double release_s=.5;                  // a Wait holds this long after its cells are gone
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
inline Envelope envelope(const SpeedInputs& in,double s1,double decel,double stop_s,double stop_decel) {
    Envelope e;e.s0=in.s_now;
    const auto n=std::size_t(std::max(2.0,std::ceil((s1-in.s_now)/e.ds)+2));
    const double fallback=std::max(std::isfinite(in.speed)?in.speed:0.0,30/3.6);
    e.v.assign(n,fallback);
    if(!in.caps.empty()) {
        auto caps=in.caps;std::stable_sort(caps.begin(),caps.end(),[](const auto& a,const auto& b){return a[0]<b[0];});
        for(std::size_t i=0;i<n;++i) {
            const double s=e.s0+double(i)*e.ds;double v=caps.front()[1];
            for(const auto& c:caps) if(c[0]<=s+1e-6) v=c[1];
            e.v[i]=std::max(0.0,v);
        }
    }
    for(std::size_t i=n-1;i-->0;) e.v[i]=std::min(e.v[i],std::sqrt(e.v[i+1]*e.v[i+1]+2*decel*e.ds));
    if(std::isfinite(stop_s)) for(std::size_t i=0;i<n;++i) e.v[i]=std::min(e.v[i],std::sqrt(2*stop_decel*std::max(0.0,stop_s-(e.s0+double(i)*e.ds))));
    return e;
}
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

// The cells (the header's rule). right: every cell's. contact_margin_m: a staying vehicle's contact test
// (StConflict::contact_s). now (optional): the truck's body now; a moving hypothesis (a launch, a path) whose box
// itself meets it before any cell, heading within follower_cos (its cosine) of the part it meets, is of a vehicle
// behind the truck going its way (queued behind it, following it): it cannot come to the space before the
// truck, and gives no cells (43-1b).
inline std::vector<StConflict> st_conflicts(const EgoSweep& w,const Prediction& p,Right right,double contact_margin_m=.3,
                                            const EgoNow* now=nullptr,double follower_cos=.5) {
    std::vector<StConflict> out;
    struct Body {std::size_t i;detail::Obb tractor,trailer;bool trailer_ok;double x0,y0,x1,y1;};
    std::vector<Body> bodies;
    double x0=INFINITY,y0=INFINITY,x1=-INFINITY,y1=-INFINITY;
    for(std::size_t i=0;i<w.stations.size();++i) {
        const auto& st=w.stations[i];
        if(!others(st.space)) continue;
        Body b{i,detail::obb(st.tractor,w.tractor_margin_m),{},std::isfinite(st.trailer[0][0]),INFINITY,INFINITY,-INFINITY,-INFINITY};
        if(b.trailer_ok) b.trailer=detail::obb(st.trailer,0);
        for(const auto* c:{&st.tractor,&st.trailer}) for(const auto& q:*c) if(std::isfinite(q[0])) {
            b.x0=std::min(b.x0,q[0]-w.tractor_margin_m);b.y0=std::min(b.y0,q[1]-w.tractor_margin_m);
            b.x1=std::max(b.x1,q[0]+w.tractor_margin_m);b.y1=std::max(b.y1,q[1]+w.tractor_margin_m);
        }
        x0=std::min(x0,b.x0);y0=std::min(y0,b.y0);x1=std::max(x1,b.x1);y1=std::max(y1,b.y1);
        bodies.push_back(b);
    }
    if(bodies.empty()) return out;
    // A grid of the bodies' boxes (4 m cells).
    constexpr double cell=4;
    const int nx=std::max(1,int(std::ceil((x1-x0)/cell))),ny=std::max(1,int(std::ceil((y1-y0)/cell)));
    std::vector<std::vector<std::uint32_t>> grid(std::size_t(nx)*std::size_t(ny));
    const auto cx=[&](double x){return std::clamp(int(std::floor((x-x0)/cell)),0,nx-1);};
    const auto cy=[&](double y){return std::clamp(int(std::floor((y-y0)/cell)),0,ny-1);};
    for(std::uint32_t k=0;k<bodies.size();++k)
        for(int j=cy(bodies[k].y0);j<=cy(bodies[k].y1);++j) for(int i=cx(bodies[k].x0);i<=cx(bodies[k].x1);++i)
            grid[std::size_t(j)*std::size_t(nx)+std::size_t(i)].push_back(k);
    std::vector<std::uint32_t> stamp(bodies.size(),0);std::uint32_t visit=0;
    for(std::size_t hi=0;hi<p.hypotheses.size();++hi) {
        const auto& h=p.hypotheses[hi];
        const Actor* a=p.actor(h.actor);
        if(!a) continue;
        const double hl=a->length/2+p.grow_along_m,hw=a->width/2+p.grow_side_m,r=std::hypot(hl,hw);
        bool open=false;StConflict c;double last_t=0;
        const auto close=[&] {if(open) {c.t_out=last_t;c.margin_s=p.margin_s+p.margin_per_s*c.t_in;out.push_back(c);open=false;}};
        const bool moving=h.source!=Source::Standing && now && now->valid;
        for(const auto& box:h.boxes) {
            // Behind the truck: its own box meets the truck's body now first (the header's rule).
            if(moving) {
                const double cb=std::cos(double(box.yaw)),sb=std::sin(double(box.yaw));
                const detail::Obb own{box.x,box.y,cb,sb,a->length/2,a->width/2};
                const auto behind=[&](const detail::Obb& part) {
                    if(std::hypot(own.cx-part.cx,own.cy-part.cy)>std::hypot(own.hl,own.hw)+std::hypot(part.hl,part.hw)) return false;
                    return detail::overlap(own,part) && cb*part.ux+sb*part.uy>=follower_cos;
                };
                if(behind(now->tractor) || (now->trailer_ok && behind(now->trailer))) {open=false;break;}
            }
            bool hit=false;double lo=INFINITY,hi_s=-INFINITY;Space space=Space::Unknown;
            if(box.x+r>=x0 && box.x-r<=x1 && box.y+r>=y0 && box.y-r<=y1) {
                const detail::Obb ob{box.x,box.y,std::cos(double(box.yaw)),std::sin(double(box.yaw)),hl,hw};
                ++visit;
                for(int j=cy(box.y-r);j<=cy(box.y+r);++j) for(int i=cx(box.x-r);i<=cx(box.x+r);++i)
                    for(const auto k:grid[std::size_t(j)*std::size_t(nx)+std::size_t(i)]) {
                        if(stamp[k]==visit) continue;
                        stamp[k]=visit;
                        const auto& b=bodies[k];
                        if(box.x+r<b.x0 || box.x-r>b.x1 || box.y+r<b.y0 || box.y-r>b.y1) continue;
                        if(!detail::overlap(ob,b.tractor) && !(b.trailer_ok && detail::overlap(ob,b.trailer))) continue;
                        // The box (not grown) reaches out of the own band: not a lead in the own lane.
                        const auto [off,ko]=w.own_offset(box.x,box.y,w.own_hint.size()>b.i?w.own_hint[b.i]:0);
                        if(std::isfinite(off)) {
                            const double phi=double(box.yaw)-w.own[ko][2];
                            const double ext=std::abs(std::sin(phi))*a->length/2+std::abs(std::cos(phi))*a->width/2;
                            if(std::abs(off)+ext<=w.own_half_m) continue;
                        }
                        const auto& st=w.stations[b.i];
                        if(!hit) space=st.space;
                        hit=true;lo=std::min(lo,st.s);hi_s=std::max(hi_s,st.s);
                    }
            }
            if(hit) {
                if(!open) {
                    c=StConflict{};c.actor=h.actor;c.hypothesis=int(hi);c.source=h.source;c.right=right;c.space=space;
                    c.front=a->front?a->front:a->id;c.yields=h.yields;c.s_lo=lo;c.s_hi=hi_s;c.t_in=box.t;open=true;
                } else {c.s_lo=std::min(c.s_lo,lo);c.s_hi=std::max(c.s_hi,hi_s);}
                last_t=box.t;
            } else close();
        }
        // Still overlapping at the hypothesis' last box: no end known (a standing car stays): t_out infinite. Where
        // its box itself (grown by contact_margin_m only) touches the body: contact_s.
        if(open) {
            last_t=INFINITY;
            if(!h.boxes.empty()) {
                const auto& box=h.boxes.back();
                const detail::Obb ob{box.x,box.y,std::cos(double(box.yaw)),std::sin(double(box.yaw)),a->length/2+contact_margin_m,a->width/2+contact_margin_m};
                for(const auto& b:bodies) {
                    if(!detail::overlap(ob,b.tractor) && !(b.trailer_ok && detail::overlap(ob,b.trailer))) continue;
                    c.contact_s=w.stations[b.i].s;
                    break;
                }
            }
        }
        close();
    }
    return out;
}

namespace detail {
// Whether a profile meets cell c: its time in c's s range against c's window with the margin.
inline bool meets(const Profile& pr,const StConflict& c) {
    const double in=pr.reach(c.s_lo);
    if(!std::isfinite(in)) return !std::isfinite(c.t_out);   // not there within the horizon: after a cell that ends
    const double out=pr.reach_past(c.s_hi);
    return in<=c.t_out+c.margin_s && out>=c.t_in-c.margin_s;
}
} // namespace detail

// The raw decision without the interaction (Go, Slow, Wait, Blocked; the header's rule).
inline SpeedDecision decide(const EgoSweep& w,const Prediction& p,const SpeedInputs& in,const SpeedSettings& set) {
    SpeedDecision d;
    const auto now=ego_now(w,in.s_now);
    d.conflicts=st_conflicts(w,p,in.right,set.contact_margin_m,&now,std::cos(set.follower_heading_deg*std::numbers::pi/180));
    const std::string head=in.what.empty()?std::string():in.what+": ";
    char text[320];
    const double v0=std::max(0.0,std::isfinite(in.speed)?in.speed:0.0);
    const auto line_of=[&](double s){return w.path_s_at(s+w.front_m+in.stop_margin_m);};
    const double stopping=v0*v0/(2*set.wait_max_decel_mps2);   // the hardest stop a Wait asks for
    // Which cells count: not those of poses the truck has passed (a sweep that starts behind it), Ours
    // only where its vehicle could not stop for it. A vehicle staying where it stands (its Standing box) counts
    // only where its own box touches the path (contact_s): where it stands is known, the prediction's growth is
    // for vehicles that move (its launch is a hypothesis of its own); touching, it counts even when it yields
    // (it yields, but it is in the way).
    for(auto& c:d.conflicts) if(c.s_lo<in.s_now && c.s_hi>=in.s_now) {c.s_lo=in.s_now;if(c.contact_s<in.s_now) c.contact_s=in.s_now;}
    const auto staying=[](const StConflict& c) {return c.source==Source::Standing && !std::isfinite(c.t_out);};
    std::vector<int> live;
    for(int i=0;i<int(d.conflicts.size());++i) {
        const auto& c=d.conflicts[std::size_t(i)];
        if(c.s_hi<in.s_now) continue;
        if(staying(c)) {if(!std::isfinite(c.contact_s)) continue;}
        else if(c.yields) continue;
        if(c.right==Right::Ours) {
            const Actor* a=p.actor(c.actor);
            const double v=a?std::max(0.0,a->speed):0.0;
            if(c.t_in>0 && v/(2*c.t_in)<=set.wait_max_decel_mps2) continue;
        }
        live.push_back(i);
    }
    d.live=live;
    const bool has_leave=std::isfinite(w.leave_s);
    const bool past=has_leave && std::isfinite(w.back_s) && in.s_now>=w.back_s;
    const bool in_space=has_leave && !past && in.s_now>=w.leave_s-set.inside_m;
    d.inside=in_space;
    // In the space, a truck that was stopping and slid at most hold_in_m in still stops, as soon as it can.
    const bool stopping_before=in.last==Plan::Wait || in.last==Plan::Blocked || in.last==Plan::Creep;
    const bool hold=in_space && stopping_before && in.s_now<w.leave_s-set.inside_m+set.hold_in_m;
    // A standing vehicle no path goes around: stage 1's (blocked_by), or a parked one, or one standing
    // standing_s, whose own box touches the path ahead (contact_s). In the space too: the truck stops before it
    // where it would rather not, not into it (a truck that slid in while stopping: where it can).
    std::uint64_t blocked_by=in.blocked_by;double blocked_s=in.blocked_s;
    if(!blocked_by) for(const int i:live) {
        const auto& c=d.conflicts[std::size_t(i)];
        const Actor* a=p.actor(c.actor);
        if(!staying(c) || !a || !(c.contact_s>=in.s_now)) continue;
        // In the space, at once: there the ACC does not see a vehicle on another curve (drive4-rb: it stopped in the
        // swing and the truck ran into it before it had stood standing_s).
        if(a->kind!=ParkedKind && a->stopped_s<set.interaction.standing_s && !in_space) continue;
        if(!blocked_by || c.contact_s<blocked_s) {blocked_by=c.front;blocked_s=c.contact_s;d.deciding=i;}
    }
    if(blocked_by && !past) {
        double wait=std::isfinite(blocked_s)?blocked_s-set.blocked_back_m:in_space?NAN:w.wait_s;
        if(std::isfinite(w.wait_s) && !in_space) wait=std::isfinite(wait)?std::min(wait,w.wait_s):w.wait_s;
        if(hold) wait=in.s_now+stopping;
        if(std::isfinite(wait) && wait<in.s_now) wait=in.s_now+stopping;
        // A truck (nearly) standing short of the line stays where it stands: nearer, it cannot pass that vehicle
        // either, and it may close that vehicle's own way out (drive4-rb, drive4-road2: the truck crawled the last
        // metres to the line into the path of the car standing for it, which then held for good).
        if(v0<set.blocked_still_mps && std::isfinite(wait) && wait>in.s_now) wait=in.s_now;
        d.plan=Plan::Blocked;d.wait_s=wait;d.wait_line_s=std::isfinite(wait)?line_of(wait):NAN;
        d.key="blocked "+std::to_string(blocked_by);
        std::snprintf(text,sizeof text,in_space?"inside the space: stopping before standing vehicle %llu; no path around it"
                                               :"blocked by standing vehicle %llu inside the space; no path around it",(unsigned long long)blocked_by);
        d.text=head+text;
        return d;
    }
    if(!has_leave) {d.key="clear";d.text=head+"the path stays in its lane";return d;}
    if(past) {d.key="passed";d.text="";return d;}
    // In the space: on (it does not stop there), unless the truck was stopping and slid at most hold_in_m in (hold:
    // it still stops, as soon as it can), or the path meets a vehicle ahead with no margin at all, far enough to
    // stop before it (below).
    // The envelope and the profiles.
    double s_end=in.s_now+1;
    for(const int i:live) s_end=std::max(s_end,d.conflicts[std::size_t(i)].s_hi+1);
    const double stop_s=std::isfinite(in.stop_line_s)?w.s_at_path(in.stop_line_s)-w.front_m-in.stop_margin_m:NAN;
    const double stop_ref=std::isfinite(stop_s) && stop_s>=in.s_now-.5?stop_s:NAN;
    const auto env=detail::envelope(in,s_end+5,set.cap_decel_mps2,stop_ref,set.stop_decel_mps2);
    const double horizon=p.horizon_s>0?p.horizon_s:30;
    const auto first_meeting=[&](const detail::Profile& pr) {
        for(const int i:live) if(detail::meets(pr,d.conflicts[std::size_t(i)])) return i;
        return -1;
    };
    auto go=detail::drive(in.s_now,v0,horizon,set.dt_s,s_end,set.accel_mps2,INFINITY,[&](double,double s){return env.at(s);});
    if(in_space && !hold) {
        // A vehicle the path meets with no margin at all (grown boxes, no time margin), far enough ahead to stop
        // before it: stop before it, as soon as it can.
        int hit=-1;
        for(const int i:live) {
            const auto& c=d.conflicts[std::size_t(i)];
            if(c.s_lo<in.s_now+stopping+set.blocked_back_m) continue;
            // Only a vehicle coming on (moving): one standing may be standing for the truck, and the truck stopping
            // for its launch in the space leaves both standing; one that stays is Blocked's, by contact. Of one
            // braking (it may be stopping for the truck) only its stop, and a stop (a cell without an end) only where
            // the vehicle's own box there touches the path (contact_s): its grown box ahead of the truck is no reason
            // to stop in the space (drive4-road3: both stood), its stop in the swing is (drive4-rb: it stopped there
            // and the truck ran into it).
            const Actor* a=p.actor(c.actor);
            if(!a || !(a->speed>=set.inside_moving_mps)) continue;
            const bool braking=std::isfinite(a->accel) && a->accel<-set.inside_braking_mps2;
            if(set.inside_yield_decel_mps2>0 && std::isfinite(c.t_in) && c.t_in>0 && a->speed*a->speed/(2*a->speed*c.t_in)<=set.inside_yield_decel_mps2) continue;
            if(std::isfinite(c.t_out)?braking:!std::isfinite(c.contact_s)) continue;
            const double t0=go.reach(c.s_lo),t1=go.reach_past(c.s_hi);
            const bool meets=std::isfinite(t0)?t0<=c.t_out && t1>=c.t_in:!std::isfinite(c.t_out);
            if(meets && (hit<0 || c.s_lo<d.conflicts[std::size_t(hit)].s_lo)) hit=i;
        }
        if(hit<0) {
            d.key="inside";d.text=head+"inside the space: going on (it does not stop there; the ACC acts on what comes)";
            return d;
        }
        const auto& c=d.conflicts[std::size_t(hit)];
        d.plan=Plan::Wait;d.deciding=hit;d.wait_s=std::max(in.s_now+stopping,c.s_lo-set.blocked_back_m);d.wait_line_s=line_of(d.wait_s);
        d.go_ego_in=go.reach(c.s_lo);d.go_ego_out=go.reach_past(c.s_hi);
        d.key="inside wait "+std::to_string(c.front);
        std::snprintf(text,sizeof text,"inside the space: stopping at s %.0f, vehicle %llu meets the path ahead (in %.1f-%.1f s; the truck there %.1f-%.1f s)",
                      d.wait_line_s,(unsigned long long)c.front,c.t_in,c.t_out,d.go_ego_in,d.go_ego_out);
        d.text=head+text;
        return d;
    }
    // The approach cap (43-1b): with a cell close in time to the truck's passage (approach_window_s) the truck comes
    // to the wait at approach_floor_mps at most, slowing from approach_decel_mps2 before it, so that a wait decided
    // late (a vehicle stopping for the truck in its path) is still one it can make at the wait.
    bool approach=false;
    if(!in_space && std::isfinite(w.wait_s) && in.s_now<w.wait_s)
        for(const int i:live) {
            const auto& c=d.conflicts[std::size_t(i)];
            const double t0=go.reach(c.s_lo),t1=go.reach_past(c.s_hi);
            const double before=c.t_in-c.margin_s-t1,after=std::isfinite(t0)?t0-(c.t_out+c.margin_s):std::isfinite(c.t_out)?INFINITY:-INFINITY;
            if(std::max(before,after)<set.approach_window_s) {approach=true;break;}
        }
    const auto approach_at=[&](double s) {
        return approach && s<w.wait_s?std::sqrt(set.approach_floor_mps*set.approach_floor_mps+2*set.approach_decel_mps2*(w.wait_s-s)):INFINITY;
    };
    const auto env_at=[&](double s) {return std::min(env.at(s),approach_at(s));};
    if(approach) go=detail::drive(in.s_now,v0,horizon,set.dt_s,s_end,set.accel_mps2,INFINITY,[&](double,double s){return env_at(s);});
    const double approach_cap=approach_at(in.s_now+v0*set.approach_lookahead_s);
    const auto sample=[&](const detail::Profile& pr) {
        std::vector<std::array<float,2>> out;double next=in.s_now;
        for(std::size_t k=0;k<pr.s.size();++k) if(pr.s[k]>=next-1e-6) {out.push_back({pr.s[k],pr.v[k]});next=pr.s[k]+1;}
        return out;
    };
    const auto describe_cell=[&](const StConflict& c) {
        char cell[320],when[48];   // its own buffers: the callers' text is still in use
        if(std::isfinite(c.t_out)) std::snprintf(when,sizeof when,"in %.1f-%.1f s",c.t_in,c.t_out);
        else std::snprintf(when,sizeof when,"in from %.1f s on",c.t_in);
        std::snprintf(cell,sizeof cell,"vehicle %llu (%s, %s, %s, margin %.1f s",(unsigned long long)c.front,space_words(c.space),
                      p.hypotheses.size()>std::size_t(c.hypothesis) && c.hypothesis>=0?p.hypotheses[std::size_t(c.hypothesis)].why.c_str():source_name(c.source),
                      when,c.margin_s);
        return std::string(cell);
    };
    // The last point before the space; a truck that was stopping and slid a little in (hold): where it can stop.
    const double latest=hold?in.s_now+stopping:w.leave_s-set.inside_m;
    const bool can_stop=hold || !(in.s_now+stopping>latest+1e-6 && v0>.3);
    int go_hit=first_meeting(go);
    // Capped for the approach, a Go that comes after a cell is a Slow: not into the space before that cell is over
    // while the truck can still stop before it (the Slow's rule below).
    if(go_hit<0 && approach && can_stop) for(const int i:live) {
        const auto& c=d.conflicts[std::size_t(i)];
        const double end=c.t_out+c.margin_s;
        if(go.reach(c.s_lo)>end && go.reach(latest)<end-1e-6) {go_hit=i;break;}
    }
    // The nearest cell's slack (the log; a Slow before keeps on below slow_keep_s).
    double slack=INFINITY;int nearest=-1;
    if(go_hit<0) for(const int i:live) {
        const auto& c=d.conflicts[std::size_t(i)];
        const double in_t=go.reach(c.s_lo),out_t=go.reach_past(c.s_hi);
        const double before=c.t_in-c.margin_s-out_t,after=in_t-(c.t_out+c.margin_s);
        const double sl=std::max(before,after);
        if(sl<slack) {slack=sl;nearest=i;}
    }
    const auto go_decision=[&] {
        d.plan=Plan::Go;d.profile=sample(go);d.key="go";
        if(std::isfinite(approach_cap) && approach_cap<env.at(in.s_now)) {d.cap_mps=approach_cap;d.approach=true;}
        char cap[64]="";
        if(d.approach) std::snprintf(cap,sizeof cap,", approaching the wait at %.1f m/s",approach_cap);
        if(nearest>=0) {
            const auto& c=d.conflicts[std::size_t(nearest)];
            d.key="go "+std::to_string(c.front);   // a line when the vehicle it goes before or after changes
            d.deciding=nearest;d.ego_in=go.reach(c.s_lo);d.ego_out=go.reach_past(c.s_hi);
            std::snprintf(text,sizeof text,"go (vehicle %llu clear by %.1f s%s)",(unsigned long long)c.front,slack,cap);
            d.text=head+text;
        } else d.text=head+"go (no vehicle meets the path)";
        return d;
    };
    const bool go_ok=go_hit<0;
    if(go_ok && in.last==Plan::Slow && nearest>=0 && slack<set.slow_keep_s && v0>=set.slow_min_mps-.2) go_hit=nearest;
    if(go_hit<0) return go_decision();
    const auto& gc=d.conflicts[std::size_t(go_hit)];
    d.go_ego_in=go.reach(gc.s_lo);d.go_ego_out=go.reach_past(gc.s_hi);
    // Slow (a moving truck only: standing it waits): the faster first; holding the present speed first, so
    // a truck already slowed keeps its Slow instead of turning to Wait at the next decision.
    std::vector<double> speeds;
    if(v0>=set.slow_min_mps-.2) {
        speeds.push_back(std::max(set.slow_min_mps,v0));
        for(const double f:set.slow_fraction) speeds.push_back(std::max(set.slow_min_mps,f*v0));
        speeds.push_back(set.slow_min_mps);
    }
    std::sort(speeds.begin(),speeds.end(),std::greater<double>());
    speeds.erase(std::unique(speeds.begin(),speeds.end(),[](double a,double b){return std::abs(a-b)<.05;}),speeds.end());
    for(const double vk:speeds) {
        for(const double ak:set.slow_decel_mps2) {
            const auto held=detail::drive(in.s_now,v0,horizon,set.dt_s,s_end,set.accel_mps2,ak,[&](double,double s){return std::min(vk,env_at(s));});
            if(first_meeting(held)>=0) continue;
            double release=0;
            for(const int i:live) {
                const auto& c=d.conflicts[std::size_t(i)];
                if(held.reach(c.s_lo)>c.t_out+c.margin_s) release=std::max(release,c.t_out+c.margin_s);
            }
            const auto pr=detail::drive(in.s_now,v0,horizon,set.dt_s,s_end,set.accel_mps2,ak,
                                        [&](double t,double s){return t<release?std::min(vk,env_at(s)):env_at(s);});
            if(first_meeting(pr)>=0) continue;
            // Not into the space before the cells it comes after are over: a truck that can still stop before
            // the space decides there (inside it no longer stops); one that cannot takes the slower profile.
            if(can_stop && pr.reach(latest)<release-1e-6) continue;
            d.plan=Plan::Slow;d.cap_mps=std::min(vk,approach_cap);d.approach=approach_cap<vk;d.profile=sample(pr);d.deciding=go_hit;
            d.ego_in=pr.reach(gc.s_lo);d.ego_out=pr.reach_past(gc.s_hi);
            d.key="slow "+std::to_string(gc.front);
            std::snprintf(text,sizeof text,"slow to %.1f m/s, vehicle %llu passes first (in %.1f-%.1f s)",vk,(unsigned long long)gc.front,gc.t_in,gc.t_out);
            d.text=head+text;
            return d;
        }
    }
    if(go_ok) {d.go_ego_in=d.go_ego_out=NAN;return go_decision();}   // the Slow kept on found nothing: Go
    // Wait: at the wait, or as soon as the truck can before leave_s (an ACC that brakes late near the line
    // stops a little past it).
    double wait=std::isfinite(w.wait_s)?w.wait_s:latest;
    if(wait<in.s_now+stopping) wait=std::min(latest,in.s_now+stopping);
    if(!can_stop) {
        d.plan=Plan::Go;d.profile=sample(go);d.deciding=go_hit;d.ego_in=d.go_ego_in;d.ego_out=d.go_ego_out;d.key="late";
        std::snprintf(text,sizeof text,"too close to stop before the space (%.1f m/s^2 needed): going on; ",
                      v0*v0/(2*std::max(.01,latest-in.s_now)));
        d.text=head+text;d.text+=describe_cell(gc)+")";
        return d;
    }
    d.plan=Plan::Wait;d.wait_s=wait;d.wait_line_s=line_of(wait);
    // Arrival at the wait, then the earliest launch on the grid that meets no cell.
    const double a_stop=std::max(set.stop_decel_mps2,wait>in.s_now+.01?v0*v0/(2*(wait-in.s_now)):set.stop_decel_mps2);
    const auto to_wait=detail::drive(in.s_now,v0,horizon,set.dt_s,wait+.01,set.accel_mps2,INFINITY,
                                     [&](double,double s){return std::min(env.at(s),std::sqrt(2*a_stop*std::max(0.0,wait-s)));});
    double arrive=0;
    for(std::size_t k=0;k<to_wait.t.size();++k) if(to_wait.v[k]<=.05 && k>0) {arrive=to_wait.t[k];break;}
    const auto launch=detail::drive(wait,0,horizon+5,set.dt_s,s_end,set.accel_mps2,INFINITY,
                                    [&](double t,double s){return t<set.launch_delay_s?0.0:env.at(s);});
    // launch from rest: the delay is the profile's first launch_delay_s (target 0).
    std::vector<std::array<double,2>> forbidden;
    for(const int i:live) {
        const auto& c=d.conflicts[std::size_t(i)];
        const double tin=launch.reach(c.s_lo),tout=launch.reach_past(c.s_hi);
        if(!std::isfinite(tin)) continue;
        forbidden.push_back({c.t_in-c.margin_s-tout,c.t_out+c.margin_s-tin});
    }
    double go_at=NAN;int blocking=go_hit;
    for(double T=std::ceil(arrive/set.grid_s)*set.grid_s;T<=horizon+1e-9;T+=set.grid_s) {
        bool ok=true;
        for(std::size_t k=0;k<forbidden.size();++k) if(T>forbidden[k][0] && T<forbidden[k][1]) {ok=false;break;}
        if(ok) {go_at=T;break;}
    }
    // The cell that pushed the launch latest (the one the truck waits for).
    if(std::isfinite(go_at)) {
        double latest_end=-INFINITY;
        for(std::size_t k=0;k<forbidden.size();++k) if(forbidden[k][1]<=go_at+1e-9 && forbidden[k][1]>latest_end && forbidden[k][1]>arrive) {latest_end=forbidden[k][1];blocking=live[k];}
    }
    d.go_in_s=go_at;d.deciding=blocking;
    const auto& bc=d.conflicts[std::size_t(blocking)];
    d.ego_in=std::isfinite(go_at)?go_at+launch.reach(bc.s_lo):INFINITY;d.ego_out=std::isfinite(go_at)?go_at+launch.reach_past(bc.s_hi):INFINITY;
    d.go_ego_in=go.reach(bc.s_lo);d.go_ego_out=go.reach_past(bc.s_hi);
    d.profile=sample(to_wait);
    if(!std::isfinite(go_at)) {
        d.key="wait nogap "+std::to_string(bc.front);
        std::snprintf(text,sizeof text,"wait at s %.0f, no gap within %.0f s: ",d.wait_line_s,horizon);
        d.text=head+text;d.text+=describe_cell(bc)+")";
    } else {
        d.key="wait "+std::to_string(bc.front);
        std::snprintf(text,sizeof text,"wait at s %.0f for ",d.wait_line_s);
        std::string tail=describe_cell(bc);
        char ego[96];std::snprintf(ego,sizeof ego,"; the truck there %.1f-%.1f s)",d.go_ego_in,d.go_ego_out);
        d.text=head+text+tail+ego;
    }
    return d;
}

} // namespace prediction

#include "prediction/interaction.hpp"
