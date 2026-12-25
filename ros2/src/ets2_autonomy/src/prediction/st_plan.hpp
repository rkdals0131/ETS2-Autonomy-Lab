#pragma once
#include "control/standstill.hpp"
#include "control/driving_style.hpp"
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
    double along=0;              // cosine between the two headings where they first overlap
    double behind_m=0;           // the rig behind the other's front bumper there, along the other's heading, the truck at s_lo
    std::uint64_t front=0;
    double contact_s=NAN;
};

enum class Plan : std::uint8_t {Go=0,Wait=2,Blocked=4};
inline const char* plan_name(Plan p) {
    switch(p) {case Plan::Go: return "go";case Plan::Wait: return "wait";default: return "blocked";}
}

struct SpeedDecision {
    Plan plan=Plan::Go;
    double accel_cap_mps2=INFINITY,enter_s=INFINITY;
    double wait_line_s=NAN;
    int deciding=-1;
    double ego_in=NAN,ego_out=NAN;
    std::vector<StConflict> conflicts;
    std::string key,text;
    double wait_s=NAN;
    bool inside=false;
    double entry_s=NAN;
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
    double accel_now_mps2=0;
    double speed=0,speed_down_mps2=driving_style::relaxed.set_speed_down_mps2;
    double s_now=0;
    double stop_line_s=NAN;
    std::vector<std::array<float,2>> caps;   // (s, v): from s on at most v (until the next); empty: max(speed, 30 km/h)
    std::string what;
    const PointRights* rights=nullptr;
    double stop_margin_m=2;      // StopPoint meaning: the front bumper stops this far before a line
    std::uint64_t blocked_by=0;  // stage 1: no path around this standing vehicle; 0 none
    double blocked_s=NAN;        // the first s (EgoSweep::s) where the body would touch it
};

struct SpeedSettings {
    double dt_s=.1;
    double accel_mps2=.7,cap_decel_mps2=.45;
    double stop_decel_mps2=1,wait_max_decel_mps2=2.5;
    double blocked_back_m=2,contact_margin_m=.3,follower_heading_deg=60;
    double reaction_s=1,yield_decel_mps2=3,gap_s=1;
};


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
    double speed_at(double at) const {return interp(t,v,at);}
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
template<class Target> Profile drive(double s,double v,double horizon,double dt,double s_end,double accel,double down,double current_accel,Target&& target) {
    Profile p;v=std::max(0.0,std::isfinite(v)?v:0.0);
    // 게임 녹화 네 편에서 14 m까지 ACC 앞차 표시가 없던 출발 3건의 브레이크 해제부터
    // 구르기까지 중앙값 0.419초를 가속 응답의 시정수로 근사한다.
    constexpr double response_s=.42;
    const double gain=-std::expm1(-dt/response_s);
    double t=0;
    p.t.push_back(0);p.s.push_back(float(s));p.v.push_back(float(v));
    while(t<horizon-1e-9 && s<s_end) {
        const double want=std::max(0.0,target(t,s));
        const double ask=std::clamp((want-v)/dt,-down,accel);
        current_accel=ask>current_accel?current_accel+gain*(ask-current_accel):ask;
        const double next=std::max(0.,v+current_accel*dt);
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

struct Occupancy {
    double enter_s,clear_s,required_decel_mps2;
    bool yields(const StConflict& cell,const SpeedSettings& set) const {
        return std::isfinite(enter_s) && enter_s<cell.t_out+set.gap_s && clear_s+set.gap_s>cell.t_in
            && required_decel_mps2>set.yield_decel_mps2;
    }
};
Occupancy occupancy(const StConflict& cell,const Prediction& prediction,const detail::Profile& path,
                    bool inside,const SpeedSettings& set,double delay_s=0);
double yield_accel(double distance,double speed,double enter_s);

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
