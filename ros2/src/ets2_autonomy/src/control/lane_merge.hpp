#pragma once
// Soft (re)engagement and lane change of LCC: a reference from the truck's lateral offset e0
// and heading error h0 to the lane centre, a quintic in lane distance over a length L
// (r(0)=e0, r'(0)=tan h0, r''(0)=0, r(L)=r'(L)=r''(L)=0: minimum jerk, no step of lateral
// acceleration at either end). The lateral controller steers on the errors against it and
// gets its curvature as feedforward, so engaging off-centre or at an angle (after the
// driver's lane change, or a stick release mid-lane) is a merge instead of a correction
// step. L keeps the offset term's peak lateral acceleration v^2*|r''| at a_max (5.77|e0|/L^2)
// and the heading term's at 2*a_max (3.94|tan h0|/L: turning the heading back needs lateral
// travel v^2 h0^2/(2a) whatever the path, so a long path only carries the truck further off),
// and is at least t_min of driving. The heading term alone moves the reference up to
// 0.2 L tan h0 to the side the truck heads: widest_m() says how far a merge goes.
// A lane change (change()) is planned against the lane the truck leaves: r = (1 - b(u)) d + q,
// with d the followed lane's centre from the target's along the change (sampled at the start,
// so the target lane taken from another file later keeps the same reference), b the quintic
// blend 0 -> 1 over L and q the merge above from the truck's offset and heading against the
// followed lane. Where the two lanes are not parallel (a lane that joins at an angle) the angle
// between them is the lanes' own, not a heading error of the truck to turn back.
// Every merge is lengthened until its lateral acceleration and jerk beyond following the lanes
// stay within control::planned_lateral_limit (change() with within_limit false: as planned, for the
// caller to check with limit_ratio()).
#include "lateral_limits.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <vector>

struct LaneMerge {
    // The heading error a merge plans from at most (rad); a larger one is taken as this.
    static constexpr double max_heading_error=1.0;
    double s0=0,length=0,e0=0,m0=0;
    // A lane change's followed lane centre from the target's (left +), every step_m of the target from s0.
    std::shared_ptr<const std::vector<double>> beside;
    double step_m=2;
    static LaneMerge start(double s,double offset,double heading_error,double speed,double a_max=.5,double t_min=2) {
        auto out=planned(s,offset,heading_error,speed,a_max,t_min);
        out.fit_limit(speed);
        return out;
    }
    // offset, heading_error: the truck against the target lane at s; beside: lane_spacing's samples.
    static LaneMerge change(double s,double offset,double heading_error,double speed,std::shared_ptr<const std::vector<double>> beside,double step_m,
                            double a_max=.9,double t_min=4,bool within_limit=true) {
        if(!beside || beside->empty() || !(step_m>0)) {
            auto out=planned(s,offset,heading_error,speed,a_max,t_min);
            if(within_limit) out.fit_limit(speed);
            return out;
        }
        LaneMerge m;m.s0=s;m.beside=std::move(beside);m.step_m=step_m;
        const auto d=m.spacing(0);
        const auto v=std::max(std::abs(speed),5.0);
        m.e0=offset-d.d;m.m0=std::tan(std::clamp(heading_error,-max_heading_error,max_heading_error))-d.d1;
        const auto b=3.94*std::abs(m.m0)*v*v/2,c=5.78*(std::abs(d.d)+std::abs(m.e0))*v*v;
        m.length=std::max({20.0,v*t_min,(b+std::sqrt(b*b+4*a_max*c))/(2*a_max)});
        if(within_limit) m.fit_limit(speed);
        return m;
    }
    bool done(double s) const {return s-s0>=length;}
    struct Reference {double offset,heading,curvature;};
    Reference at(double s) const {
        if(done(s)) return {0,0,0};
        const auto p=parts(s);
        return {p.r,std::atan(p.dr),p.ddr/std::pow(1+p.dr*p.dr,1.5)};
    }
    // The largest of the reference's lateral acceleration (beyond following the lanes) and its jerk at
    // speed, each over control::planned_lateral_limit: within the limit up to 1.
    double limit_ratio(double speed) const {
        const auto limit=control::planned_lateral_limit(speed);
        const double v=std::isfinite(speed)?std::abs(speed):0,dx=scan_step();
        double previous=NAN,ratio=0;
        for(double x=0;x<=length;x+=dx) {
            const auto p=parts(s0+x);
            const double a=v*v*(p.ddr-p.follow);
            ratio=std::max(ratio,std::abs(a)/limit.acceleration_mps2);
            if(std::isfinite(previous) && limit.jerk_mps3>0) ratio=std::max(ratio,std::abs(a-previous)/dx*v/limit.jerk_mps3);
            previous=a;
        }
        return ratio;
    }
    // The reference's largest distance from the lane's centre, m.
    double widest_m() const {
        double out=0;
        for(double x=0;x<=length;x+=scan_step()) out=std::max(out,std::abs(parts(s0+x).r));
        return out;
    }
    // How far the reference leaves the stretch between the lane's centre and the followed lane's
    // (a lane change; a merge from start(): its start offset), m.
    double outside_m() const {
        double out=0;
        for(double x=0;x<=length;x+=scan_step()) {
            const double r=parts(s0+x).r,d=beside && !beside->empty()?spacing(x).d:e0;
            out=std::max({out,r-std::max(0.0,d),std::min(0.0,d)-r});
        }
        return out;
    }
private:
    static LaneMerge planned(double s,double offset,double heading_error,double speed,double a_max,double t_min) {
        const auto v=std::max(std::abs(speed),5.0),m=std::tan(std::clamp(heading_error,-max_heading_error,max_heading_error));
        const auto b=3.94*std::abs(m)*v*v/2,c=5.78*std::abs(offset)*v*v;
        LaneMerge out;out.s0=s;out.e0=offset;out.m0=m;
        out.length=std::max({20.0,v*t_min,(b+std::sqrt(b*b+4*a_max*c))/(2*a_max)});
        return out;
    }
    double scan_step() const {return std::max(.5,length/400);}
    // Lengthens the merge until limit_ratio is within 1: the lateral acceleration falls with L^2, the
    // jerk with L^3.
    void fit_limit(double speed) {
        for(int i=0;i<40;++i) {
            const double ratio=limit_ratio(speed);
            if(!(ratio>1)) break;
            length*=std::max(1.02,std::cbrt(ratio));
        }
    }
    struct Spacing {double d,d1,d2;};
    // The followed lane's centre from the target's and its first two derivatives at x past s0: central
    // differences over +-3 samples (the map's float32 points leave millimetre steps that a 2 m second
    // difference would turn into curvature).
    Spacing spacing(double x) const {
        if(!beside || beside->empty()) return {0,0,0};
        const auto& b=*beside;const auto n=b.size();const double h=step_m;
        if(n==1) return {b[0],0,0};
        const auto around=[&](size_t i) {
            const size_t k=std::min<size_t>(3,(n-1)/2),c=std::clamp(i,k,n-1-k);
            return std::array<size_t,3>{c-k,c,c+k};
        };
        const auto d1=[&](size_t i) {const auto w=around(i);return w[2]>w[0]?(b[w[2]]-b[w[0]])/(double(w[2]-w[0])*h):0.0;};
        const auto d2=[&](size_t i) {const auto [a,c,e]=around(i);const double k=double(c-a)*h;return k>0?(b[e]-2*b[c]+b[a])/(k*k):0.0;};
        const double last=double(n-1)*h;
        if(x>=last) return {b[n-1],0,0};
        x=std::max(x,0.0);
        const auto i=size_t(x/h);const double t=x/h-double(i);
        return {b[i]+t*(b[i+1]-b[i]),d1(i)+t*(d1(i+1)-d1(i)),d2(i)+t*(d2(i+1)-d2(i))};
    }
    // The reference r, r', r'' and the part of r'' that follows the lanes' own bend, (1 - b) d''.
    struct Parts {double r,dr,ddr,follow;};
    Parts parts(double s) const {
        const auto u=std::clamp((s-s0)/length,0.0,1.0),L=length,u2=u*u,u3=u2*u;
        Parts p{e0*(1-10*u3+15*u3*u-6*u3*u2)+L*m0*(u-6*u3+8*u3*u-3*u3*u2),
                (e0*(-30*u2+60*u3-30*u3*u)+L*m0*(1-18*u2+32*u3-15*u3*u))/L,
                (e0*(-60*u+180*u2-120*u3)+L*m0*(-36*u+96*u2-60*u3))/(L*L),0};
        if(beside && !beside->empty()) {
            const auto d=spacing(s-s0);
            const auto keep=1-(10*u3-15*u3*u+6*u3*u2),b1=(30*u2-60*u3+30*u3*u)/L,b2=(60*u-180*u2+120*u3)/(L*L);
            p.r+=keep*d.d;p.dr+=keep*d.d1-b1*d.d;p.follow=keep*d.d2;p.ddr+=p.follow-2*b1*d.d1-b2*d.d;
        }
        return p;
    }
};
