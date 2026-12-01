// P2-11a: reverse parking of a tractor-semitrailer, and reversing a bobtail tractor under a trailer's
// kingpin, in real company yards (README.md). No game: the yards come from the installed map
// (make_scenarios.py), the vehicle is the kinematic model of research/junction_turn.
//
// Planner: Hybrid A* over (x, y, yaw, hitch angle, direction) of the tractor's rear point. Each motion
// primitive is 1 m of travel; the wheel angle ramps at a bounded rate per metre (it can be set freely
// only at a standstill, at a change of direction), so the plan respects the measured steering rate.
// The goal is reached by a closed-loop expansion: from a node in front of (or behind) the spot, the
// path follower itself is simulated on the planning model along the spot axis, and its path is taken
// when it is collision free and ends at the goal (as CL-RRT, Kuwata et al. 2009; Evestedt et al. 2016).
// Collision: circles over the tractor and trailer bodies against a distance field of the yard raster.
// Heuristic: grid Dijkstra (obstacles, 0.5 m) from the goal reference point, Euclidean as a floor.
//
// Path follower: LQR on the linearised path error of the trailer's effective axle (lateral, trailer
// yaw, hitch angle; Ljungqvist et al. 2019) with the plan's wheel angle as feed-forward, one gain per
// direction; bobtail: LQR on the rear point (lateral, yaw). Speed: a stop at the end of each segment,
// then the wheel is set at a standstill for the next one.
//
// Plant: 60 Hz frames, 50 Hz control, the command acts delay_frames later, relative steering
// d(applied)/dt = rate_scale*a(v)*u - 0.974*c(v)*applied (VirtualEps::plant), |applied| <= applied_max,
// wheel angle angle_per_unit*applied; kinematic tractor (rear point) with an off-axle hitch and a
// kinematic trailer; creep speed as a first-order lag with an acceleration limit. Variants change the
// plant (and some planner settings) while planner and follower keep the nominal model: model mismatch.
#include "control/virtual_eps.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <queue>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace {
using json=nlohmann::json;
constexpr double pi=std::numbers::pi;
double wrap(double a) {return std::remainder(a,2*pi);}
constexpr double deg(double d) {return d*pi/180;}
constexpr double game_dt=1.0/60,control_dt=.02,centering_scale=.974;
bool g_debug=false;

// ---------------------------------------------------------------- vehicle
struct Vehicle {
    double L1=3.158;        // steering axle to the rear point (drive axle, tag raised; docs/31)
    double M1=.478;         // fifth wheel behind the rear point (LCC fit; configuration 0.508)
    double L2=7.851;        // kingpin to the trailer's effective axle (LCC fit; configuration 7.923)
    double front=4.658,rear=2.0,half_w=1.25;   // tractor body about the rear point (front overhang 1.5 m estimate)
    double cab_back=2.36;   // cab back ahead of the rear point (estimate; coupling: only the cab meets the trailer nose)
    double kp_front=1.73,kp_rear=11.87,t_half_w=1.275; // 13.6 m box trailer about the kingpin (scs.box, junction_turn)
    // Kingpin to the game's parking reference point: hook 5.066 m ahead of the model origin (SDK configuration)
    // plus 7.045 m behind it (S23: 1.61 save, 3-axle box trailer vs its load spot; static analysis, research/job_target).
    double park_ref=5.066+7.045;
    double angle_per_unit=.70,applied_max=.94;
    int delay_frames=3;
    double rate_scale=1;    // multiplier on the measured steering rate
    double speed_tau=.3,accel_max=1.0;  // creep speed loop (assumed)
    double rear_end() const {return kp_rear-L2;}
    double ref_behind_axle() const {return park_ref-L2;}
    double alpha_max() const {return applied_max*angle_per_unit;}
};

struct State {double x=0,y=0,th=0,beta=0;};
struct Pose {double x,y,th;};
Pose hitch(const State& s,const Vehicle& v) {return {s.x-v.M1*std::cos(s.th),s.y-v.M1*std::sin(s.th),s.th-s.beta};}
Pose axle2(const State& s,const Vehicle& v) {const auto h=hitch(s,v);return {h.x-v.L2*std::cos(h.th),h.y-v.L2*std::sin(h.th),h.th};}
Pose park_point(const State& s,const Vehicle& v) {const auto h=hitch(s,v);return {h.x-v.park_ref*std::cos(h.th),h.y-v.park_ref*std::sin(h.th),h.th};}

// d/ds of the state per metre of rear point travel in direction d (+1 forward, -1 reverse).
std::array<double,4> deriv(const State& s,double d,double alpha,const Vehicle& v,bool trailer) {
    const auto w=d*std::tan(alpha)/v.L1;
    return {d*std::cos(s.th),d*std::sin(s.th),w,trailer?w*(1+v.M1*std::cos(s.beta)/v.L2)-d*std::sin(s.beta)/v.L2:0.0};
}
void step(State& s,double d,double alpha,double ds,const Vehicle& v,bool trailer) {
    const auto k1=deriv(s,d,alpha,v,trailer);
    State m{s.x+k1[0]*ds/2,s.y+k1[1]*ds/2,s.th+k1[2]*ds/2,s.beta+k1[3]*ds/2};
    const auto k2=deriv(m,d,alpha,v,trailer);
    s.x+=k2[0]*ds;s.y+=k2[1]*ds;s.th=wrap(s.th+k2[2]*ds);s.beta=wrap(s.beta+k2[3]*ds);
}

// ---------------------------------------------------------------- yard raster and distance fields
// Squared distance transform of a sampled function (lower envelope of parabolas; only finite samples
// enter the envelope, a line without any gives infinity).
constexpr double edt_inf=1e30;
void dt1d(const std::vector<double>& f,std::vector<double>& d,std::vector<int>& v,std::vector<double>& z,int n) {
    int k=-1;
    for(int q=0;q<n;++q) {
        if(f[q]>=edt_inf) continue;
        if(k<0) {k=0;v[0]=q;z[0]=-edt_inf;z[1]=edt_inf;continue;}
        double s;
        while(true) {
            s=((f[q]+double(q)*q)-(f[v[k]]+double(v[k])*v[k]))/(2.0*q-2.0*v[k]);
            if(s<=z[k] && k>0) {--k;continue;}
            break;
        }
        ++k;v[k]=q;z[k]=s;z[k+1]=edt_inf;
    }
    if(k<0) {for(int q=0;q<n;++q) d[q]=edt_inf;return;}
    int j=0;
    for(int q=0;q<n;++q) {while(z[j+1]<q) ++j;d[q]=double(q-v[j])*(q-v[j])+f[v[j]];}
}
// Euclidean distance (cells) from every cell to the nearest site (Felzenszwalb & Huttenlocher 2012).
std::vector<float> edt(const std::vector<uint8_t>& site,int nx,int ny) {
    std::vector<double> g(size_t(nx)*ny);
    const int n=std::max(nx,ny);
    std::vector<double> f(n),d(n),z(n+1);std::vector<int> v(n);
    for(int i=0;i<nx;++i) {
        for(int j=0;j<ny;++j) f[j]=site[size_t(j)*nx+i]?0:edt_inf;
        dt1d(f,d,v,z,ny);
        for(int j=0;j<ny;++j) g[size_t(j)*nx+i]=d[j];
    }
    std::vector<float> out(g.size());
    for(int j=0;j<ny;++j) {
        for(int i=0;i<nx;++i) f[i]=g[size_t(j)*nx+i];
        dt1d(f,d,v,z,nx);
        for(int i=0;i<nx;++i) out[size_t(j)*nx+i]=float(std::sqrt(std::min(d[i],1e12)));
    }
    return out;
}

struct Field {
    int nx=0,ny=0;double res=.1,x0=0,y0=0;
    std::vector<uint8_t> blocked;
    std::vector<float> clear,depth;  // m from a cell centre to the nearest blocked / free cell edge
    long long idx(double x,double y) const {
        const int i=int(std::floor((x-x0)/res)),j=int(std::floor((y-y0)/res));
        if(i<0||j<0||i>=nx||j>=ny) return -1;
        return (long long)j*nx+i;
    }
    double clearance(double x,double y) const {const auto k=idx(x,y);return k<0?0.0:clear[size_t(k)];}
    double penetration(double x,double y) const {const auto k=idx(x,y);return k<0?5.0:depth[size_t(k)];}
    // Marks a polygon (convex or not) blocked.
    void stamp(const std::vector<std::array<double,2>>& poly,uint8_t value=1) {
        double lo_x=1e18,hi_x=-1e18,lo_y=1e18,hi_y=-1e18;
        for(const auto& p:poly) {lo_x=std::min(lo_x,p[0]);hi_x=std::max(hi_x,p[0]);lo_y=std::min(lo_y,p[1]);hi_y=std::max(hi_y,p[1]);}
        for(int j=std::max(0,int((lo_y-y0)/res)-1);j<=std::min(ny-1,int((hi_y-y0)/res)+1);++j)
        for(int i=std::max(0,int((lo_x-x0)/res)-1);i<=std::min(nx-1,int((hi_x-x0)/res)+1);++i) {
            const double px=x0+(i+.5)*res,py=y0+(j+.5)*res;bool in=false;
            for(size_t a=0,b=poly.size()-1;a<poly.size();b=a++)
                if((poly[a][1]>py)!=(poly[b][1]>py) && px<(poly[b][0]-poly[a][0])*(py-poly[a][1])/(poly[b][1]-poly[a][1])+poly[a][0]) in=!in;
            if(in) blocked[size_t(j)*nx+i]=value;
        }
    }
    void compute() {
        const auto a=edt(blocked,nx,ny);
        std::vector<uint8_t> free(blocked.size());for(size_t k=0;k<free.size();++k) free[k]=!blocked[k];
        const auto b=edt(free,nx,ny);
        clear.resize(a.size());depth.resize(b.size());
        for(size_t k=0;k<a.size();++k) {clear[k]=std::max(0.0f,float(a[k]*res-res/2));depth[k]=std::max(0.0f,float(b[k]*res-res/2));}
    }
};
std::vector<std::array<double,2>> rect(double x,double y,double th,double ahead,double behind,double half) {
    const auto c=std::cos(th),s=std::sin(th);
    std::vector<std::array<double,2>> out;
    for(const auto& [a,b]:std::array<std::array<double,2>,4>{{{ahead,half},{ahead,-half},{-behind,-half},{-behind,half}}}) out.push_back({x+a*c-b*s,y+a*s+b*c});
    return out;
}

// ---------------------------------------------------------------- collision
struct Circles {std::vector<double> off;double r=0;};
Circles cover(double from,double to,double half,int n) {
    Circles c;const auto sp=(to-from)/n;
    for(int k=0;k<n;++k) c.off.push_back(from+sp*(k+.5));
    c.r=std::hypot(half,sp/2);return c;
}
struct Body {
    Circles tractor,cab,trailer;
    explicit Body(const Vehicle& v):tractor(cover(-v.rear,v.front,v.half_w,6)),cab(cover(v.cab_back,v.front,v.half_w,2)),trailer(cover(-v.kp_rear,v.kp_front,v.t_half_w,12)) {}
};
// Oriented box: centre line through (x, y) with yaw th, from `behind` to `ahead` along it, +-half across.
struct Box {double x,y,th,ahead,behind,half;};
std::array<std::array<double,2>,4> corners(const Box& b) {
    const auto c=std::cos(b.th),s=std::sin(b.th);
    std::array<std::array<double,2>,4> out{};int k=0;
    for(const auto& [a,h]:std::array<std::array<double,2>,4>{{{b.ahead,b.half},{b.ahead,-b.half},{-b.behind,-b.half},{-b.behind,b.half}}}) out[size_t(k++)]={b.x+a*c-h*s,b.y+a*s+h*c};
    return out;
}
// Separating axis test: smallest interval overlap over the four box axes (> 0: the boxes intersect by
// at least that much along every axis; <= 0: separated, its magnitude a gap along one axis).
double overlap(const Box& a,const Box& b) {
    const auto ca=corners(a),cb=corners(b);double worst=1e18;
    for(const double th:{a.th,a.th+pi/2,b.th,b.th+pi/2}) {
        const auto ux=std::cos(th),uy=std::sin(th);
        double a0=1e18,a1=-1e18,b0=1e18,b1=-1e18;
        for(const auto& p:ca) {const auto q=p[0]*ux+p[1]*uy;a0=std::min(a0,q);a1=std::max(a1,q);}
        for(const auto& p:cb) {const auto q=p[0]*ux+p[1]*uy;b0=std::min(b0,q);b1=std::max(b1,q);}
        worst=std::min(worst,std::min(a1,b1)-std::max(a0,b0));
    }
    return worst;
}
struct World {
    Field field;                  // blocked for every part (circle check against its distance field)
    std::optional<Box> low,nose;  // coupling, exact boxes: the target trailer from its landing gear back (every
                                  // part of the tractor) and its raised nose (the cab only)
};
// Exact test of a body rectangle: points every `spacing` m on its outline keep `margin` from blocked cells.
bool rect_clear(const Field& f,double x,double y,double th,double ahead,double behind,double half,double margin,double spacing) {
    const auto c=std::cos(th),s=std::sin(th);
    const auto edge=[&](double a0,double b0,double a1,double b1) {
        const auto len=std::hypot(a1-a0,b1-b0);const int n=std::max(1,int(std::ceil(len/spacing)));
        for(int k=0;k<=n;++k) {
            const auto a=a0+(a1-a0)*k/n,b=b0+(b1-b0)*k/n;
            if(f.clearance(x+a*c-b*s,y+a*s+b*c)<margin) return false;
        }
        return true;
    };
    return edge(ahead,half,ahead,-half)&&edge(ahead,-half,-behind,-half)&&edge(-behind,-half,-behind,half)&&edge(-behind,half,ahead,half);
}
// Circles first (they contain the body, so passing them is enough); where they touch something, the
// exact outline test decides (the circles overhang the flat ends by about 0.8 m, too much at docks).
bool collision_free(const State& s,const Vehicle& v,const Body& b,bool trailer,const World& w,double margin) {
    const auto c=std::cos(s.th),sn=std::sin(s.th);
    bool ok=true;
    for(const auto o:b.tractor.off) if(w.field.clearance(s.x+o*c,s.y+o*sn)<b.tractor.r+margin) {ok=false;break;}
    if(!ok && !rect_clear(w.field,s.x,s.y,s.th,v.front,v.rear,v.half_w,margin,.25)) return false;
    if(w.low && overlap({s.x,s.y,s.th,v.front,v.rear,v.half_w},*w.low)>-margin) return false;
    if(w.nose && overlap({s.x,s.y,s.th,v.front,-v.cab_back,v.half_w},*w.nose)>-margin) return false;
    if(trailer) {
        const auto h=hitch(s,v);const auto c2=std::cos(h.th),s2=std::sin(h.th);
        ok=true;
        for(const auto o:b.trailer.off) if(w.field.clearance(h.x+o*c2,h.y+o*s2)<b.trailer.r+margin) {ok=false;break;}
        if(!ok && !rect_clear(w.field,h.x,h.y,h.th,v.kp_front,v.kp_rear,v.t_half_w,margin,.25)) return false;
    }
    return true;
}
// Deepest point of the exact body rectangles inside blocked space, m (0: none).
double penetration(const State& s,const Vehicle& v,bool trailer,const World& w) {
    double worst=0;
    const auto scan=[&](double x,double y,double th,double ahead,double behind,double half,const Field& f) {
        const auto c=std::cos(th),sn=std::sin(th);
        for(double a=-behind;a<=ahead+1e-9;a+=.25) for(double b=-half;b<=half+1e-9;b+=half/5)
            worst=std::max(worst,f.penetration(x+a*c-b*sn,y+a*sn+b*c));
    };
    scan(s.x,s.y,s.th,v.front,v.rear,v.half_w,w.field);
    if(w.low) worst=std::max(worst,overlap({s.x,s.y,s.th,v.front,v.rear,v.half_w},*w.low));
    if(w.nose) worst=std::max(worst,overlap({s.x,s.y,s.th,v.front,-v.cab_back,v.half_w},*w.nose));
    if(trailer) {const auto h=hitch(s,v);scan(h.x,h.y,h.th,v.kp_front,v.kp_rear,v.t_half_w,w.field);}
    return worst;
}

// ---------------------------------------------------------------- LQR path follower gains
// Linearised spatial error model about straight motion (per metre of rear point travel, direction d):
// trailer z = [lateral of the trailer axle, trailer yaw, hitch angle], input = wheel angle;
// bobtail  z = [lateral of the rear point, tractor yaw].
struct Gain {std::array<double,3> k{};int n=3;};
Gain lqr(int n,const std::array<std::array<double,3>,3>& A,const std::array<double,3>& B,const std::array<double,3>& Q,double R,double ds) {
    std::array<std::array<double,3>,3> Ad{},P{};std::array<double,3> Bd{};
    for(int i=0;i<n;++i) {for(int j=0;j<n;++j) Ad[i][j]=(i==j)+A[i][j]*ds;Bd[i]=B[i]*ds;P[i][i]=Q[i];}
    Gain g;g.n=n;
    for(int it=0;it<200000;++it) {
        // K = (R + B'PB)^-1 B'PA ; P = Q + A'PA - A'PB K
        std::array<double,3> PB{};for(int i=0;i<n;++i) for(int j=0;j<n;++j) PB[i]+=P[i][j]*Bd[j];
        double s=R;for(int i=0;i<n;++i) s+=Bd[i]*PB[i];
        std::array<double,3> BPA{};for(int j=0;j<n;++j) for(int i=0;i<n;++i) BPA[j]+=PB[i]*Ad[i][j];
        std::array<double,3> K{};for(int j=0;j<n;++j) K[j]=BPA[j]/s;
        std::array<std::array<double,3>,3> PA{},Pn{};
        for(int i=0;i<n;++i) for(int j=0;j<n;++j) for(int k=0;k<n;++k) PA[i][j]+=P[i][k]*Ad[k][j];
        double change=0;
        for(int i=0;i<n;++i) for(int j=0;j<n;++j) {
            double v=(i==j)?Q[i]:0;
            for(int k=0;k<n;++k) v+=Ad[k][i]*PA[k][j];
            v-=BPA[i]*K[j];
            Pn[i][j]=v;change=std::max(change,std::abs(v-P[i][j]));
        }
        P=Pn;g.k=K;
        if(change<1e-9*std::max(1.0,std::abs(P[0][0]))) break;
    }
    return g;
}
struct Gains {Gain trailer_fwd,trailer_rev,tractor_fwd,tractor_rev;};
Gains gains(const Vehicle& v) {
    Gains g;
    // Bryson weights: 0.25 m, 4 deg trailer yaw, 8 deg hitch; wheel angle 0.35 rad.
    const std::array<double,3> Qt{1/(.25*.25),1/(deg(4)*deg(4)),1/(deg(8)*deg(8))},Qb{1/(.15*.15),1/(deg(4)*deg(4)),0};
    const double R=1/(.35*.35);
    for(const int d:{1,-1}) {
        std::array<std::array<double,3>,3> A{};std::array<double,3> B{};
        A[0][1]=d;A[1][2]=d/v.L2;A[2][2]=-d/v.L2;
        B[1]=-d*v.M1/(v.L1*v.L2);B[2]=d*(1/v.L1+v.M1/(v.L1*v.L2));
        (d>0?g.trailer_fwd:g.trailer_rev)=lqr(3,A,B,Qt,R,.05);
        std::array<std::array<double,3>,3> Ab{};std::array<double,3> Bb{};
        Ab[0][1]=d;Bb[1]=d/v.L1;
        (d>0?g.tractor_fwd:g.tractor_rev)=lqr(2,Ab,Bb,Qb,R,.05);
    }
    return g;
}

// ---------------------------------------------------------------- planner
struct PlanSettings {
    double cell=.5,th_bin=deg(7.5),beta_bin=deg(7.5),step=1.0,sub=.1;
    double alpha_frac=.8;            // planning wheel angle limit, fraction of the model's
    double rate_fwd=.24,rate_rev=.36; // rad of wheel angle per metre (0.8 x the standstill rate 0.455 rad/s at 1.5 / 1.0 m/s)
    double beta_max=deg(50);
    double w_rev=1.5,w_switch=8,w_steer=.2,w_dsteer=.5,w_beta=.5,h_weight=2.0;
    double margin=.15;               // m beyond the covering circles
    int max_expand=600000;double time_limit_s=20,replan_time_limit_s=8;
    // Two stages: the fine search above for fine_time_s (replans: half), then, if it ran out, a coarse
    // greedy one (1 m, 10 deg, 10 deg, heuristic weight 3) for the rest of the time limit.
    double fine_time_s=3;bool coarse=true;
    double cl_lat=.15,cl_th=deg(3),cl_beta=deg(6);
    double smooth=6;                 // m, moving average of the feed-forward curvature of curved expansions
    bool cl_forward=true;            // also try entering the spot forward (drive-through)
    bool dubins=true;                // curved reverse expansion (Dubins path of the lead body)
    std::array<double,3> radii_trailer{14,18,24},radii_bobtail{6,8,11};
    double follow_lat=1.5;
    double pose_radius_trailer=16,pose_radius_bobtail=8;  // m, turning radius of the heading-aware guide
};
struct PathPoint {State s;double alpha;int dir;};
using Segment=std::vector<PathPoint>;
struct Goal {
    bool trailer=true;   // trailer: the trailer's axle at (x, y) with yaw th (from the spot and the model); bobtail: the rear point
    double x=0,y=0,th=0;
};
struct Plan {bool ok=false;std::vector<Segment> segments;double ms=0;int expansions=0,cl_tries=0;std::string why;};

struct Heuristic {
    double cell=.5,x0=0,y0=0;int nx=0,ny=0;std::vector<float> h;
    double at(double x,double y) const {
        const int i=int(std::floor((x-x0)/cell)),j=int(std::floor((y-y0)/cell));
        if(i<0||j<0||i>=nx||j>=ny) return 1e6;
        return h[size_t(j)*nx+i];
    }
};
Heuristic dijkstra(const Field& f,double gx,double gy,double min_clear) {
    Heuristic H;H.x0=f.x0;H.y0=f.y0;H.nx=int(f.nx*f.res/H.cell)+1;H.ny=int(f.ny*f.res/H.cell)+1;
    H.h.assign(size_t(H.nx)*H.ny,1e6f);
    const auto ok=[&](int i,int j) {return f.clearance(H.x0+(i+.5)*H.cell,H.y0+(j+.5)*H.cell)>=min_clear;};
    using Q=std::pair<float,int>;std::priority_queue<Q,std::vector<Q>,std::greater<>> q;
    const int gi=int((gx-H.x0)/H.cell),gj=int((gy-H.y0)/H.cell);
    if(gi<0||gj<0||gi>=H.nx||gj>=H.ny) return H;
    H.h[size_t(gj)*H.nx+gi]=0;q.push({0.f,gj*H.nx+gi});
    while(!q.empty()) {
        const auto [d,k]=q.top();q.pop();
        if(d>H.h[size_t(k)]) continue;
        const int i=k%H.nx,j=k/H.nx;
        for(int di=-1;di<=1;++di) for(int dj=-1;dj<=1;++dj) {
            if(!di&&!dj) continue;
            const int a=i+di,b=j+dj;
            if(a<0||b<0||a>=H.nx||b>=H.ny||!ok(a,b)) continue;
            const float nd=d+float(H.cell*((di&&dj)?std::sqrt(2.0):1.0));
            if(nd<H.h[size_t(b)*H.nx+a]) {H.h[size_t(b)*H.nx+a]=nd;q.push({nd,b*H.nx+a});}
        }
    }
    return H;
}

// Heading-aware guide: the lead body (trailer about its axle, or the bobtail about its rear point) as a
// car on a grid of (x, y, yaw) with 1 m cells and 36 headings, moving 1.6 m straight or on arcs of the
// given radius, forward or reverse at equal cost, passable where circles along the body clear the
// yard (0.25 m overlap allowed). Searched once from the goal pose; it ignores the hitch and the other
// body, so it guides the search toward arriving with the right heading but is not a bound.
struct PoseHeuristic {
    double cell=1.0,x0=0,y0=0;int nx=0,ny=0,nth=36;std::vector<float> h;
    double cap=90;   // m: the search stops there; poses not reached count as cap (unknown, at least that far)
    size_t id(int i,int j,int k) const {return (size_t(k)*ny+j)*nx+i;}
    double at(double x,double y,double th) const {
        const int i=int(std::floor((x-x0)/cell)),j=int(std::floor((y-y0)/cell));
        if(i<0||j<0||i>=nx||j>=ny) return 1e6;
        const int k=int(std::lround((wrap(th)+pi)/(2*pi/nth)))%nth;
        return h[id(i,j,k)];
    }
};
PoseHeuristic pose_dijkstra(const Field& f,double gx,double gy,double gth,double radius,double ahead,double behind,double half) {
    PoseHeuristic H;H.x0=f.x0;H.y0=f.y0;H.nx=int(std::ceil(f.nx*f.res/H.cell));H.ny=int(std::ceil(f.ny*f.res/H.cell));
    const size_t n=size_t(H.nx)*H.ny*H.nth;
    H.h.assign(n,1e6f);
    std::vector<int8_t> pass(n,-1);
    const auto dth=2*pi/H.nth;
    const auto ok=[&](int i,int j,int k) {
        auto& p=pass[H.id(i,j,k)];
        if(p<0) {
            const auto x=H.x0+(i+.5)*H.cell,y=H.y0+(j+.5)*H.cell,th=-pi+k*dth,c=std::cos(th),s=std::sin(th);
            p=rect_clear(f,x,y,th,ahead,behind,half,-.25,.5)?1:0;(void)c;(void)s;
        }
        return p==1;
    };
    const int gi=int(std::floor((gx-H.x0)/H.cell)),gj=int(std::floor((gy-H.y0)/H.cell)),gk=int(std::lround((wrap(gth)+pi)/dth))%H.nth;
    if(gi<0||gj<0||gi>=H.nx||gj>=H.ny) return H;
    using Q=std::pair<float,size_t>;std::priority_queue<Q,std::vector<Q>,std::greater<>> q;
    H.h[H.id(gi,gj,gk)]=0;q.push({0.f,H.id(gi,gj,gk)});
    const double ds=std::max(1.6,radius*deg(10));   // one 10 deg heading bin per arc step
    while(!q.empty()) {
        const auto [d,id]=q.top();q.pop();
        if(d>H.h[id]) continue;
        if(d>H.cap) break;
        const int i=int(id%size_t(H.nx)),j=int(id/size_t(H.nx)%size_t(H.ny)),k=int(id/(size_t(H.nx)*H.ny));
        const auto x=H.x0+(i+.5)*H.cell,y=H.y0+(j+.5)*H.cell,th=-pi+k*dth;
        for(const int dir:{1,-1}) for(const double c:{-1/radius,0.0,1/radius}) {
            double nx_,ny_,nth_=th;
            if(c==0) {nx_=x+dir*ds*std::cos(th);ny_=y+dir*ds*std::sin(th);}
            else {nth_=th+dir*c*ds;nx_=x+(std::sin(nth_)-std::sin(th))/c;ny_=y-(std::cos(nth_)-std::cos(th))/c;}
            const int a=int(std::floor((nx_-H.x0)/H.cell)),b=int(std::floor((ny_-H.y0)/H.cell)),kk=int(std::lround((wrap(nth_)+pi)/dth))%H.nth;
            if(a<0||b<0||a>=H.nx||b>=H.ny||!ok(a,b,kk)) continue;
            const float nd=d+float(ds);
            if(nd<H.h[H.id(a,b,kk)]) {H.h[H.id(a,b,kk)]=nd;q.push({nd,H.id(a,b,kk)});}
        }
    }
    return H;
}

// Steady turning of the rig: hitch angle and wheel angle that keep the trailer's axle on a circle of
// curvature k2 (signed, in the sense of the trailer yaw). Tractor curvature k1 = sin b / (L2 + M1 cos b),
// trailer axle curvature k2 = k1 / (cos b + M1 k1 sin b); solved for b by bisection.
std::pair<double,double> steady(double k2,const Vehicle& v) {
    if(std::abs(k2)<1e-9) return {0,0};
    const auto curv=[&](double b) {const auto k1=std::sin(b)/(v.L2+v.M1*std::cos(b));return k1/(std::cos(b)+v.M1*k1*std::sin(b));};
    double lo=-1.4,hi=1.4;
    for(int i=0;i<60;++i) {const auto m=(lo+hi)/2;(curv(m)<k2?lo:hi)=m;}
    const auto b=(lo+hi)/2;
    return {b,std::atan(v.L1*std::sin(b)/(v.L2+v.M1*std::cos(b)))};
}
// Shortest CSC Dubins path (LSL, RSR, LSR, RSL; Shkel & Lumelsky 2001) of radius R, sampled every ds
// as {x, y, heading, curvature}; false if none or the sampled end misses the goal by over 2 cm.
bool dubins(Pose a,Pose b,double R,double ds,std::vector<std::array<double,4>>& out) {
    const auto m2=[](double x) {x=std::fmod(x,2*pi);return x<0?x+2*pi:x;};
    const auto dx=b.x-a.x,dy=b.y-a.y,d=std::hypot(dx,dy)/R,th=std::atan2(dy,dx);
    const auto al=m2(a.th-th),be=m2(b.th-th);
    const auto sa=std::sin(al),sb=std::sin(be),ca=std::cos(al),cb=std::cos(be),cab=std::cos(al-be);
    struct W {double t,p,q;std::array<int,3> k;};std::vector<W> words;
    {const auto p2=2+d*d-2*cab+2*d*(sa-sb);if(p2>=0) {const auto tmp=std::atan2(cb-ca,d+sa-sb);words.push_back({m2(-al+tmp),std::sqrt(p2),m2(be-tmp),{1,0,1}});}}
    {const auto p2=2+d*d-2*cab+2*d*(sb-sa);if(p2>=0) {const auto tmp=std::atan2(ca-cb,d-sa+sb);words.push_back({m2(al-tmp),std::sqrt(p2),m2(-be+tmp),{-1,0,-1}});}}
    {const auto p2=-2+d*d+2*cab+2*d*(sa+sb);if(p2>=0) {const auto p=std::sqrt(p2);const auto tmp=std::atan2(-ca-cb,d+sa+sb)-std::atan2(-2.0,p);words.push_back({m2(-al+tmp),p,m2(-m2(be)+tmp),{1,0,-1}});}}
    {const auto p2=-2+d*d+2*cab-2*d*(sa+sb);if(p2>=0) {const auto p=std::sqrt(p2);const auto tmp=std::atan2(ca+cb,d-sa-sb)-std::atan2(2.0,p);words.push_back({m2(al-tmp),p,m2(be-tmp),{-1,0,1}});}}
    std::sort(words.begin(),words.end(),[](const W& x,const W& y){return x.t+x.p+x.q<y.t+y.p+y.q;});
    for(const auto& w:words) {
        out.clear();double x=a.x,y=a.y,h=a.th;
        const std::array<double,3> len{w.t*R,w.p*R,w.q*R};
        int first=0;while(first<2 && len[size_t(first)]<ds/2) ++first;
        out.push_back({x,y,h,w.k[size_t(first)]/R});
        for(int s=0;s<3;++s) {
            const auto k=w.k[s]/R;const int n=int(std::ceil(len[s]/ds));
            for(int i=0;i<n;++i) {
                const auto l=len[s]/n;
                if(k==0) {x+=l*std::cos(h);y+=l*std::sin(h);}
                else {const auto h2=h+k*l;x+=(std::sin(h2)-std::sin(h))/k;y-=(std::cos(h2)-std::cos(h))/k;h=h2;}
                out.push_back({x,y,h,k});
            }
        }
        if(std::hypot(x-b.x,y-b.y)<.02 && std::abs(wrap(h-b.th))<.01) return true;
    }
    return false;
}
struct RefPoint {double x,y,th,beta,alpha;};

class Planner {
public:
    Planner(const Vehicle& v,const PlanSettings& p,const World& w,bool trailer):v_(v),p_(p),w_(w),trailer_(trailer),body_(v),g_(gains(v)) {}
    const Gains& gains_() const {return g_;}

    // Reverse path of the lead body (trailer axle, or bobtail rear point) to the goal: a Dubins path of
    // radius R for the body turned around, with the steady hitch and wheel angles as feed-forward.
    // The Dubins part ends `pre` metres in front of the goal on its axis; a straight run follows so the
    // trailer settles before the spot. The feed-forward curvature is a moving average over `smooth`
    // metres (the geometric path keeps its corners; the follower closes the difference).
    bool reverse_ref(const Pose& from,const Goal& goal,double R,double pre,std::vector<RefPoint>& ref,double max_len) const {
        std::vector<std::array<double,4>> d;
        const auto ux=std::cos(goal.th),uy=std::sin(goal.th);
        if(std::hypot(from.x-goal.x-pre*ux,from.y-goal.y-pre*uy)>max_len) return false;
        if(!dubins({from.x,from.y,from.th+pi},{goal.x+pre*ux,goal.y+pre*uy,goal.th+pi},R,p_.sub,d)) return false;
        if(d.size()*p_.sub+pre>max_len) return false;
        for(double s=p_.sub;s<=pre+1e-9;s+=p_.sub) d.push_back({goal.x+(pre-s)*ux,goal.y+(pre-s)*uy,goal.th+pi,0.0});
        const int half=int(std::round(p_.smooth/2/p_.sub));
        std::vector<double> k(d.size());
        for(size_t i=0;i<d.size();++i) {
            double sum=0;int n=0;
            for(long j=long(i)-half;j<=long(i)+half;++j) {sum+=d[size_t(std::clamp<long>(j,0,long(d.size())-1))][3];++n;}
            k[i]=-sum/n;   // curvature in the sense of the body's own yaw
        }
        ref.clear();
        for(size_t i=0;i<d.size();++i) {
            if(trailer_) {const auto [b,a]=steady_table(k[i]);ref.push_back({d[i][0],d[i][1],wrap(d[i][2]-pi),b,a});}
            else ref.push_back({d[i][0],d[i][1],wrap(d[i][2]-pi),0,std::atan(v_.L1*k[i])});
        }
        return true;
    }
    std::pair<double,double> steady_table(double k) const {
        if(table_.empty()) {for(int i=0;i<=400;++i) table_.push_back(steady((i-200)*.001,v_));}
        const auto f=std::clamp(k/.001+200,0.0,399.999);const auto i=size_t(f);const auto t=f-double(i);
        return {table_[i].first*(1-t)+table_[i+1].first*t,table_[i].second*(1-t)+table_[i+1].second*t};
    }
    mutable std::vector<std::pair<double,double>> table_;
    // Path follower on the planning model along a reference of the lead body, reversing, until the body
    // passes the goal along the goal's axis.
    bool follow(State s,double alpha,const std::vector<RefPoint>& ref,const Goal& goal,Segment& out,bool cusp) const {
        const int d=-1;
        const auto amax=p_.alpha_frac*v_.alpha_max();
        const auto rate=p_.rate_rev*p_.sub;
        const auto& K=trailer_?g_.trailer_rev:g_.tractor_rev;
        const auto ux=std::cos(goal.th),uy=std::sin(goal.th);
        size_t j=0;
        for(int n=0;n<1500;++n) {
            const auto p=trailer_?axle2(s,v_):Pose{s.x,s.y,s.th};
            double bd=1e18;size_t bj=j;
            for(size_t k=j;k<ref.size() && k<j+40;++k) {const auto dd=std::hypot(p.x-ref[k].x,p.y-ref[k].y);if(dd<bd) {bd=dd;bj=k;}}
            j=bj;
            const auto along=(p.x-goal.x)*ux+(p.y-goal.y)*uy;
            if(j+3>=ref.size() && along<=0) {
                const auto lat=-(p.x-goal.x)*uy+(p.y-goal.y)*ux,eth=wrap(p.th-goal.th);
                const bool ok=std::abs(lat)<=p_.cl_lat && std::abs(eth)<=p_.cl_th && (!trailer_ || std::abs(s.beta)<=p_.cl_beta);
                if(!ok) {++fails[0];if(debug) std::fprintf(stderr,"  end lat %.2f th %.1f beta %.1f\n",lat,eth*180/pi,s.beta*180/pi);}
                return ok;
            }
            const auto& r=ref[j];
            const auto lat=-(p.x-r.x)*std::sin(r.th)+(p.y-r.y)*std::cos(r.th),eth=wrap(p.th-r.th),eb=trailer_?s.beta-r.beta:0.0;
            if(std::abs(lat)>p_.follow_lat) {++fails[1];return false;}
            const auto cmd=std::clamp(r.alpha-(K.k[0]*lat+K.k[1]*eth+K.k[2]*eb),-amax,amax);
            alpha=(n==0 && cusp)?cmd:alpha+std::clamp(cmd-alpha,-rate,rate);
            step(s,d,alpha,p_.sub,v_,trailer_);
            if(trailer_ && std::abs(s.beta)>p_.beta_max) {++fails[2];return false;}
            if(n%2==1 && !collision_free(s,v_,body_,trailer_,w_,p_.margin)) {++fails[3];return false;}
            out.push_back({s,alpha,d});
        }
        ++fails[4];return false;
    }
    mutable std::array<int,5> fails{};bool debug=false;

    // Path follower on the planning model along the straight line through the goal (closed-loop expansion).
    bool line(State s,double alpha,int d,const Goal& goal,Segment& out,bool cusp) const {
        const auto amax=p_.alpha_frac*v_.alpha_max();
        const auto rate=(d>0?p_.rate_fwd:p_.rate_rev)*p_.sub;
        const auto& K=trailer_?(d>0?g_.trailer_fwd:g_.trailer_rev):(d>0?g_.tractor_fwd:g_.tractor_rev);
        const auto ux=std::cos(goal.th),uy=std::sin(goal.th);
        double travelled=0;
        for(int n=0;n<1200;++n) {
            const auto p=trailer_?axle2(s,v_):Pose{s.x,s.y,s.th};
            const auto along=(p.x-goal.x)*ux+(p.y-goal.y)*uy,lat=-(p.x-goal.x)*uy+(p.y-goal.y)*ux,eth=wrap(p.th-goal.th);
            if((d<0 && along<=0) || (d>0 && along>=0)) {
                if(std::abs(lat)>p_.cl_lat||std::abs(eth)>p_.cl_th||(trailer_ && std::abs(s.beta)>p_.cl_beta)) return false;
                return true;
            }
            const auto z0=lat,z1=eth,z2=trailer_?s.beta:0.0;
            const auto cmd=std::clamp(-(K.k[0]*z0+K.k[1]*z1+K.k[2]*z2),-amax,amax);
            alpha=(n==0 && cusp)?cmd:alpha+std::clamp(cmd-alpha,-rate,rate);
            step(s,d,alpha,p_.sub,v_,trailer_);travelled+=p_.sub;
            if(trailer_ && std::abs(s.beta)>p_.beta_max) return false;
            if(n%2==1 && !collision_free(s,v_,body_,trailer_,w_,p_.margin)) return false;
            out.push_back({s,alpha,d});
            if(travelled>90) return false;
        }
        return false;
    }

    Plan plan(const State& start,double start_alpha,const Goal& goal,const Heuristic& H,const PoseHeuristic& P) const {
        const auto t0=std::chrono::steady_clock::now();
        Plan out;
        struct Node {State s;double alpha,alpha0;int dir;double g,f;int parent;};
        std::vector<Node> nodes;nodes.reserve(size_t(p_.max_expand)*2);
        std::unordered_map<uint64_t,int> best;best.reserve(size_t(p_.max_expand)*4);
        std::unordered_set<uint64_t> tried,tried_dubins;
        using Q=std::pair<double,int>;std::priority_queue<Q,std::vector<Q>,std::greater<>> open;
        const auto amax=p_.alpha_frac*v_.alpha_max();
        const auto ref=[&](const State& s) {return trailer_?axle2(s,v_):Pose{s.x,s.y,s.th};};
        // A replan may start beyond the hitch limit (the follower overshot); the search may then go up to there.
        const auto beta_lim=std::max(p_.beta_max,std::abs(start.beta)+deg(5));
        const auto heur=[&](const State& s) {const auto r=ref(s);const auto e=std::hypot(r.x-goal.x,r.y-goal.y);auto h2=H.at(r.x,r.y);if(h2>=1e5) h2=e+20;return std::max({h2,std::min(P.at(r.x,r.y,r.th),P.cap),e});};
        const auto key=[&](const State& s,int dir) {
            const auto ix=uint64_t(int64_t(std::floor(s.x/p_.cell))+32768)&0xFFFF,iy=uint64_t(int64_t(std::floor(s.y/p_.cell))+32768)&0xFFFF;
            const auto it=uint64_t(std::floor((wrap(s.th)+pi)/p_.th_bin))&0xFF,ib=uint64_t(std::floor((s.beta+pi)/p_.beta_bin))&0xFF;
            return (((ix<<16|iy)<<8|it)<<8|ib)<<1|uint64_t(dir>0);
        };
        if(!collision_free(start,v_,body_,trailer_,w_,0)) {out.why="start in collision";return out;}
        nodes.push_back({start,start_alpha,start_alpha,0,0,p_.h_weight*heur(start),-1});
        if(debug) {const auto r0=ref(start);std::fprintf(stderr,"  start ref (%.1f,%.1f,%.0f) goal (%.1f,%.1f,%.0f) h grid %.1f pose %.1f%c",r0.x,r0.y,r0.th*180/pi,goal.x,goal.y,goal.th*180/pi,H.at(r0.x,r0.y),P.at(r0.x,r0.y,r0.th),10);}
        double closest=1e9;
        open.push({nodes[0].f,0});
        const std::array<double,7> full{-1,-.66,-.33,0,.33,.66,1};
        const std::array<double,5> ramps{-1,-.5,0,.5,1};
        int goal_node=-1;Segment tail;
        const auto elapsed=[&] {return std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count();};
        while(!open.empty()) {
            const auto [f,i]=open.top();open.pop();
            if(f>nodes[size_t(i)].f+1e-9) continue;
            if(++out.expansions>p_.max_expand) {out.why="expansion limit";break;}
            if((out.expansions&255)==0 && elapsed()>p_.time_limit_s) {out.why="time limit";break;}
            const Node n=nodes[size_t(i)];
            if(debug) {const auto rr=ref(n.s);const auto dd=std::hypot(rr.x-goal.x,rr.y-goal.y);if(dd<closest) {closest=dd;if((out.expansions%1)==0) std::fprintf(stderr,"  exp %d closest %.1f at (%.1f,%.1f,%.0f) beta %.0f g %.1f f %.1f%c",out.expansions,dd,rr.x,rr.y,rr.th*180/pi,n.s.beta*180/pi,n.g,n.f,10);}}
            // Closed-loop expansion to the goal.
            const auto r=ref(n.s);
            const auto ux=std::cos(goal.th),uy=std::sin(goal.th);
            const auto along=(r.x-goal.x)*ux+(r.y-goal.y)*uy,lat=-(r.x-goal.x)*uy+(r.y-goal.y)*ux,eth=wrap(r.th-goal.th);
            for(const int d:{-1,1}) {
                if(d>0 && (!trailer_ || !p_.cl_forward)) continue;
                const bool cone=d<0?(along>.5 && along<60 && std::abs(lat)<15 && std::abs(eth)<deg(80)):(along<-1 && along>-60 && std::abs(lat)<10 && std::abs(eth)<deg(60));
                if(!cone || (trailer_ && std::abs(n.s.beta)>deg(40))) continue;
                const auto coarse=(key(State{std::floor(n.s.x/2)*2,std::floor(n.s.y/2)*2,std::floor(n.s.th/deg(15))*deg(15),std::floor(n.s.beta/deg(15))*deg(15)},d));
                if(!tried.insert(coarse).second) continue;
                ++out.cl_tries;
                Segment seg;
                if(line(n.s,n.alpha,d,goal,seg,n.dir!=d)) {goal_node=i;tail=std::move(seg);break;}
            }
            // Curved reverse into the spot.
            if(goal_node<0 && p_.dubins && std::hypot(r.x-goal.x,r.y-goal.y)<45 && (!trailer_ || std::abs(n.s.beta)<deg(25))) {
                const auto coarse=key(State{std::floor(n.s.x/1.5)*1.5,std::floor(n.s.y/1.5)*1.5,std::floor(n.s.th/deg(10))*deg(10),std::floor(n.s.beta/deg(10))*deg(10)},0);
                if(tried_dubins.insert(coarse).second) {
                    for(const auto R:trailer_?p_.radii_trailer:p_.radii_bobtail) {
                        for(const auto pre:trailer_?std::array<double,3>{8,14,22}:std::array<double,3>{3,6,9}) {
                            std::vector<RefPoint> refpath;
                            if(!reverse_ref(r,goal,R,pre,refpath,60)) continue;
                            ++out.cl_tries;
                            Segment seg;
                            if(follow(n.s,n.alpha,refpath,goal,seg,n.dir!=-1)) {goal_node=i;tail=std::move(seg);break;}
                        }
                        if(goal_node>=0) break;
                    }
                }
            }
            if(goal_node>=0) break;
            for(const int d:{1,-1}) {
                const bool cusp=n.dir!=d;
                const auto rate=(d>0?p_.rate_fwd:p_.rate_rev)*p_.step;
                std::vector<double> ends;
                if(cusp) for(const auto a:full) ends.push_back(a*amax);
                else for(const auto a:ramps) {const auto e=std::clamp(n.alpha+a*rate,-amax,amax);if(ends.empty()||std::abs(ends.back()-e)>1e-6) ends.push_back(e);}
                for(const auto a1:ends) {
                    const auto a0=cusp?a1:n.alpha;
                    State s=n.s;bool ok=true;double beta_cost=0;
                    const int subs=int(std::round(p_.step/p_.sub));
                    for(int k=1;k<=subs;++k) {
                        const auto a=a0+(a1-a0)*(k-.5)/subs;
                        step(s,d,a,p_.sub,v_,trailer_);
                        if(trailer_ && std::abs(s.beta)>beta_lim) {ok=false;break;}
                        beta_cost+=std::abs(s.beta)*p_.sub;
                        if((k%2==0||k==subs) && !collision_free(s,v_,body_,trailer_,w_,p_.margin)) {ok=false;break;}
                    }
                    if(!ok) continue;
                    double g=n.g+p_.step*(d<0?p_.w_rev:1)+(cusp&&n.dir!=0?p_.w_switch:0)+p_.w_steer*std::abs(a1)/amax*p_.step+p_.w_dsteer*std::abs(a1-n.alpha)/amax+p_.w_beta*beta_cost;
                    const auto k=key(s,d);
                    const auto it=best.find(k);
                    if(it!=best.end() && nodes[size_t(it->second)].g<=g) continue;
                    const auto h=heur(s);
                    (void)h;   // cells the 2D guide cannot reach (axle within 0.8 m of obstacles) stay, at a large cost
                    nodes.push_back({s,a1,a0,d,g,g+p_.h_weight*h,i});
                    best[k]=int(nodes.size()-1);
                    open.push({nodes.back().f,int(nodes.size()-1)});
                }
            }
        }
        out.ms=elapsed()*1000;
        if(debug) std::fprintf(stderr,"  follow fails: end %d lat %d beta %d collision %d length %d\n",fails[0],fails[1],fails[2],fails[3],fails[4]);
        if(goal_node<0) {if(out.why.empty()) out.why="no path";return out;}
        // Rebuild the points of each primitive from its parent, then the closed-loop tail.
        std::vector<int> chain;for(int k=goal_node;k>=0;k=nodes[size_t(k)].parent) chain.push_back(k);
        std::reverse(chain.begin(),chain.end());
        std::vector<PathPoint> pts;
        pts.push_back({start,start_alpha,0});
        for(size_t c=1;c<chain.size();++c) {
            const auto& n=nodes[size_t(chain[c])];State s=nodes[size_t(chain[c-1])].s;
            const int subs=int(std::round(p_.step/p_.sub));
            for(int k=1;k<=subs;++k) {const auto a=n.alpha0+(n.alpha-n.alpha0)*(k-.5)/subs;step(s,n.dir,a,p_.sub,v_,trailer_);pts.push_back({s,a,n.dir});}
        }
        for(const auto& p:tail) pts.push_back(p);
        // Segments split where the direction changes; each starts at the previous segment's end state.
        for(size_t k=1;k<pts.size();++k) {
            if(out.segments.empty()||out.segments.back().back().dir!=pts[k].dir) {
                out.segments.emplace_back();
                auto first=pts[k-1];first.dir=pts[k].dir;first.alpha=pts[k].alpha;
                out.segments.back().push_back(first);
            }
            out.segments.back().push_back(pts[k]);
        }
        out.ok=true;
        return out;
    }
private:
    Vehicle v_;PlanSettings p_;const World& w_;bool trailer_;Body body_;Gains g_;
};

// ---------------------------------------------------------------- closed loop
struct TrackSettings {
    double v_fwd=1.5,v_rev=1.0,a_stop=.4,creep=.15;
    double replan_lat=.7,replan_th=deg(12),replan_beta=deg(12);
    int max_replans=4;
    double pre_steer_tol=.04;
    // Assumed completion tolerances (the game's are not known, README A4).
    // Parking: the trailer's reference point within tol_radius of the spot and its yaw within tol_th (S23's
    // reading of the game's check, static analysis: 1.2 m, 10 deg). The hitch angle is not checked.
    double tol_radius=1.2,tol_th=deg(10);
    double ctol_lat=.25,ctol_lon=.5,ctol_th=deg(5);                // coupling: fifth wheel vs kingpin
    double time_limit_s=900;
};
struct Result {
    bool success=false,planned=false;std::string why;
    double first_plan_ms=0,plan_ms=0,heur_ms=0;int first_stage=0;int expansions=0,cl_tries=0,replans=0,plans=0;
    int plan_cusps=0;double plan_length=0;
    int cusps=0;double distance=0,time=0,max_beta=0,max_pen=0,max_lat=0;
    double err_lon=0,err_lat=0,err_th=0,err_beta=0;
};

struct Case {
    std::string yard;int spot=0;std::string depot,difficulty;bool couple=false;
    double sx=0,sy=0,syaw=0;   // spot: trailer rear end, yaw from rear to nose
};

struct Variant {
    std::string name;
    std::function<void(Vehicle&)> plant;            // true vehicle changes (model stays nominal)
    std::function<void(PlanSettings&,TrackSettings&)> settings;
    bool empty_yard=false;bool model_knows=false;    // model_knows: planner and follower get the changed vehicle too
};

Goal goal_of(const Case& c,const Vehicle& model) {
    Goal g;g.th=c.syaw;
    const auto ux=std::cos(c.syaw),uy=std::sin(c.syaw);
    if(!c.couple) {g.trailer=true;g.x=c.sx+model.ref_behind_axle()*ux;g.y=c.sy+model.ref_behind_axle()*uy;}
    else {g.trailer=false;const auto kx=c.sx+model.kp_rear*ux,ky=c.sy+model.kp_rear*uy;g.x=kx+model.M1*ux;g.y=ky+model.M1*uy;}
    return g;
}

// The two guides of one goal (computed once per spot, yard and planning model, then shared by the runs).
struct Guides {Heuristic H;PoseHeuristic P;double ms=0;};
Guides guides(const Case& c,const World& w,const Vehicle& model,const PlanSettings& ps) {
    const bool trailer=!c.couple;
    const auto goal=goal_of(c,model);
    const auto t0=std::chrono::steady_clock::now();
    Guides g;
    g.H=dijkstra(w.field,goal.x,goal.y,.8);
    g.P=pose_dijkstra(w.field,goal.x,goal.y,goal.th,trailer?ps.pose_radius_trailer:ps.pose_radius_bobtail,trailer?model.L2+model.kp_front:model.front,trailer?model.rear_end():model.rear,trailer?model.t_half_w:model.half_w);
    g.ms=std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count()*1000;
    return g;
}

Result run(const Case& c,const World& w,const Vehicle& model,const Vehicle& plant,PlanSettings ps,const TrackSettings& ts,
           const State& start,const Guides& guide,std::ofstream* trace,std::ofstream* plans) {
    Result r;
    const bool trailer=!c.couple;
    const auto goal=goal_of(c,model);
    const auto& H=guide.H;const auto& P=guide.P;
    r.heur_ms=guide.ms;
    // Fine and coarse planners for the first plan and for replans (time budgets in the settings).
    const auto make=[&](bool first,bool coarse) {
        PlanSettings q=ps;
        const auto total=first?ps.time_limit_s:std::min(ps.time_limit_s,ps.replan_time_limit_s);
        const auto fine=first?ps.fine_time_s:ps.fine_time_s/2;
        if(!coarse) q.time_limit_s=ps.coarse?std::min(fine,total):total;
        else {q.time_limit_s=std::max(.5,total-fine);q.cell=1.0;q.th_bin=deg(10);q.beta_bin=deg(10);q.h_weight=3;}
        if(!first) q.margin=std::min(q.margin,.05);   // a replan often starts close to something
        Planner pl(model,q,w,trailer);pl.debug=g_debug;return pl;
    };
    const Planner fine_first=make(true,false),coarse_first=make(true,true),fine_again=make(false,false),coarse_again=make(false,true);
    const auto& G=fine_first.gains_();
    State s=start;double applied=0,v=0,t=0,next_control=.003;
    std::deque<double> pipe(size_t(plant.delay_frames),0.0);
    VirtualEps eps;double command=0;
    enum Mode {PreSteer,Drive,Stop,Final} mode=PreSteer;
    Plan plan;size_t seg=0,idx=0;double v_target=0,presteer_since=-1;bool replan_now=true;int plan_id=0;int last_dir=0;
    std::vector<double> cum;std::vector<Pose> refp;
    const auto controlled=[&](const State& x,const Vehicle& veh) {return trailer?axle2(x,veh):Pose{x.x,x.y,x.th};};
    const auto set_segment=[&] {
        cum.clear();refp.clear();double acc=0;
        for(size_t k=0;k<plan.segments[seg].size();++k) {
            const auto p=controlled(plan.segments[seg][k].s,model);
            if(k) acc+=std::hypot(p.x-refp.back().x,p.y-refp.back().y);
            refp.push_back(p);cum.push_back(acc);
        }
        idx=0;
    };
    const auto do_plan=[&] {
        const bool first=r.plans==0;
        Plan p=(first?fine_first:fine_again).plan(s,applied*model.angle_per_unit,goal,H,P);
        int stage=1;
        if(!p.ok && ps.coarse && (p.why=="time limit"||p.why=="expansion limit")) {
            Plan q=(first?coarse_first:coarse_again).plan(s,applied*model.angle_per_unit,goal,H,P);
            q.ms+=p.ms;q.expansions+=p.expansions;q.cl_tries+=p.cl_tries;p=std::move(q);stage=2;
        }
        if(first) r.first_stage=stage;
        ++r.plans;r.plan_ms+=p.ms;r.expansions+=p.expansions;r.cl_tries+=p.cl_tries;
        if(r.plans==1) {r.first_plan_ms=p.ms;r.planned=p.ok;}
        if(!p.ok) {r.why="plan: "+p.why;return false;}
        if(r.plans==1) {
            r.plan_cusps=int(p.segments.size())-1;
            for(const auto& sg:p.segments) for(size_t k=1;k<sg.size();++k) r.plan_length+=std::hypot(sg[k].s.x-sg[k-1].s.x,sg[k].s.y-sg[k-1].s.y);
        }
        if(plans) for(size_t a=0;a<p.segments.size();++a) for(const auto& q:p.segments[a]) {
            const auto ax=axle2(q.s,model);
            *plans<<plan_id<<','<<a<<','<<q.dir<<','<<q.s.x<<','<<q.s.y<<','<<q.s.th<<','<<q.s.beta<<','<<q.alpha<<','<<ax.x<<','<<ax.y<<'\n';
        }
        ++plan_id;
        plan=std::move(p);seg=0;set_segment();mode=PreSteer;return true;
    };
    const auto final_errors=[&] {
        const auto ux=std::cos(c.syaw),uy=std::sin(c.syaw);
        if(trailer) {
            const auto re=park_point(s,plant);
            r.err_lon=(re.x-c.sx)*ux+(re.y-c.sy)*uy;r.err_lat=-(re.x-c.sx)*uy+(re.y-c.sy)*ux;r.err_th=wrap(re.th-c.syaw);r.err_beta=s.beta;
            return std::hypot(r.err_lat,r.err_lon)<=ts.tol_radius && std::abs(r.err_th)<=ts.tol_th;
        }
        const auto kx=c.sx+plant.kp_rear*ux,ky=c.sy+plant.kp_rear*uy;   // the trailer stands still: its kingpin
        const auto fx=s.x-plant.M1*std::cos(s.th),fy=s.y-plant.M1*std::sin(s.th);
        r.err_lon=(fx-kx)*ux+(fy-ky)*uy;r.err_lat=-(fx-kx)*uy+(fy-ky)*ux;r.err_th=wrap(s.th-c.syaw);r.err_beta=0;
        return std::abs(r.err_lat)<=ts.ctol_lat && std::abs(r.err_lon)<=ts.ctol_lon && std::abs(r.err_th)<=ts.ctol_th;
    };
    for(long n=0;t<ts.time_limit_s;++n) {
        t=n*game_dt;
        for(;next_control<=t;next_control+=control_dt) {
            if(replan_now) {
                if(std::abs(v)>.01) {v_target=0;}
                else {
                    replan_now=false;
                    if(r.plans>0) ++r.replans;
                    if(r.replans>ts.max_replans) {r.why="too many replans";goto done;}
                    if(!do_plan()) goto done;
                }
            }
            if(replan_now) {command=eps.command(applied,0,applied,v,control_dt,{});continue;}
            const auto& S=plan.segments[seg];
            const int d=S.back().dir;
            double desired=applied;
            if(mode!=PreSteer) presteer_since=-1;
            if(mode==PreSteer) {
                if(presteer_since<0) presteer_since=t;
                v_target=0;desired=S.front().alpha/model.angle_per_unit;
                if((std::abs(applied*model.angle_per_unit-S.front().alpha)<=ts.pre_steer_tol || t-presteer_since>4) && std::abs(v)<.02) {
                    presteer_since=-1;
                    mode=Drive;
                    if(last_dir!=0 && d!=last_dir) ++r.cusps;
                    last_dir=d;
                }
            } else if(mode==Drive) {
                // Measured: the trailer pose (kingpin) comes from GT (/ets2/vehicle/trailers), so the follower
                // takes the true kingpin and puts its axle point L2 (model) behind it.
                const auto kp=hitch(s,plant);
                const auto p=trailer?Pose{kp.x-model.L2*std::cos(kp.th),kp.y-model.L2*std::sin(kp.th),kp.th}:controlled(s,model);
                // Projection on the reference polyline, searched forward from the last index.
                size_t bi=idx;double bd=1e18,bt=0;
                for(size_t k=idx>3?idx-3:0;k+1<refp.size() && k<idx+60;++k) {
                    const auto ax=refp[k].x,ay=refp[k].y,bx=refp[k+1].x,by=refp[k+1].y;
                    const auto dx=bx-ax,dy=by-ay,l2=dx*dx+dy*dy;
                    const auto tt=l2>0?std::clamp(((p.x-ax)*dx+(p.y-ay)*dy)/l2,0.0,1.0):0.0;
                    const auto dd=std::hypot(p.x-ax-tt*dx,p.y-ay-tt*dy);
                    if(dd<bd) {bd=dd;bi=k;bt=tt;}
                }
                idx=bi;
                const auto& q=S[std::min(idx+(bt>.5),S.size()-1)];
                const auto rp=refp[std::min(idx+(bt>.5),refp.size()-1)];
                const auto lat=-(p.x-rp.x)*std::sin(rp.th)+(p.y-rp.y)*std::cos(rp.th);
                const auto eth=wrap(p.th-rp.th),eb=trailer?wrap(s.beta-q.s.beta):0.0;
                r.max_lat=std::max(r.max_lat,std::abs(lat));
                const auto& K=trailer?(d>0?G.trailer_fwd:G.trailer_rev):(d>0?G.tractor_fwd:G.tractor_rev);
                const auto alpha=std::clamp(q.alpha-(K.k[0]*lat+K.k[1]*eth+K.k[2]*eb),-model.alpha_max(),model.alpha_max());
                desired=alpha/model.angle_per_unit;
                const auto s_now=cum[idx]+bt*(idx+1<cum.size()?cum[idx+1]-cum[idx]:0);
                const auto rem=cum.back()-s_now;
                const auto vmax=d>0?ts.v_fwd:ts.v_rev;
                // Stop at the segment end: braking at a_stop, anticipating the nominal creep lag (0.3 s).
                const auto vs=std::sqrt(2*ts.a_stop*std::max(0.0,rem-.02-.3*std::abs(v)));
                v_target=d*std::max(std::min(vmax,vs),rem>.02?ts.creep:0.0);
                if(std::abs(lat)>ts.replan_lat||std::abs(eth)>ts.replan_th||std::abs(eb)>ts.replan_beta) {replan_now=true;v_target=0;}
                if(rem<=.02 || (idx+2>=refp.size() && bt>=1)) {mode=Stop;v_target=0;}
            } else if(mode==Stop) {
                v_target=0;
                if(std::abs(v)<.01) {
                    if(seg+1<plan.segments.size()) {++seg;set_segment();mode=PreSteer;}
                    else mode=Final;
                }
            }
            if(mode==Final) {
                if(final_errors()) {r.success=true;goto done;}
                replan_now=true;r.why="final error";
            }
            command=eps.command(std::clamp(desired,-1.0,1.0),0,applied,v,control_dt,{});
        }
        // Plant
        const auto active=pipe.empty()?command:pipe.front();
        if(!pipe.empty()) {pipe.pop_front();pipe.push_back(command);}
        const auto pl=VirtualEps::plant(v);
        applied=std::clamp(applied+game_dt*(plant.rate_scale*pl.rate*active-centering_scale*pl.centering*applied),-plant.applied_max,plant.applied_max);
        const auto dv=std::clamp((v_target-v)/plant.speed_tau*game_dt,-plant.accel_max*game_dt,plant.accel_max*game_dt);
        const auto v_mid=v+dv/2;v+=dv;
        if(std::abs(v_mid)>1e-6) step(s,v_mid>0?1:-1,plant.angle_per_unit*applied,std::abs(v_mid)*game_dt,plant,trailer);
        r.distance+=std::abs(v_mid)*game_dt;
        r.max_beta=std::max(r.max_beta,std::abs(s.beta));
        if(n%6==0) {
            r.max_pen=std::max(r.max_pen,penetration(s,plant,trailer,w));
            if(trace) {
                const auto ax=axle2(s,plant);
                *trace<<t<<','<<s.x<<','<<s.y<<','<<s.th<<','<<s.beta<<','<<v<<','<<applied<<','<<int(mode)<<','<<seg<<','<<plan_id-1<<','<<ax.x<<','<<ax.y<<'\n';
            }
        }
    }
    r.why="time limit";
done:
    r.time=t;
    if(!r.success) {final_errors();}
    if(r.success) r.why="";
    return r;
}

json read_json(const std::filesystem::path& f) {std::ifstream in(f);if(!in) throw std::runtime_error("Cannot open "+f.string());json j;in>>j;return j;}

std::vector<Variant> variants() {
    std::vector<Variant> v;
    v.push_back({"nominal",{},{}});
    for(const double m:{0.0,.9}) {char n[32];std::snprintf(n,sizeof n,"m1_%.1f",m);v.push_back({n,[m](Vehicle& x){x.M1=m;},{}});}
    for(const double l:{7.2,8.5}) {char n[32];std::snprintf(n,sizeof n,"l2_%.1f",l);v.push_back({n,[l](Vehicle& x){x.L2=l;},{}});}
    v.push_back({"steer_lim_0.75",[](Vehicle& x){x.applied_max=.75;},{}});
    v.push_back({"steer_gain_0.6",[](Vehicle& x){x.angle_per_unit=.60;},{}});
    for(const int d:{6,12}) v.push_back({"delay_"+std::to_string(d),[d](Vehicle& x){x.delay_frames=d;},{}});
    v.push_back({"steer_rate_0.5",[](Vehicle& x){x.rate_scale=.5;},{}});
    for(const double s:{.5,1.5,2.0}) {char n[32];std::snprintf(n,sizeof n,"vrev_%.1f",s);v.push_back({n,{},[s](PlanSettings& p,TrackSettings& t){t.v_rev=s;p.rate_rev=std::min(p.rate_rev,.8*.455/s);}});}
    v.push_back({"creep_lag_1.0",[](Vehicle& x){x.speed_tau=1.0;x.accel_max=.5;},{}});
    for(const double b:{40.0,60.0}) {char n[32];std::snprintf(n,sizeof n,"beta_%.0f",b);v.push_back({n,{},[b](PlanSettings& p,TrackSettings&){p.beta_max=deg(b);}});}
    v.push_back({"no_forward_entry",{},[](PlanSettings& p,TrackSettings&){p.cl_forward=false;}});
    {Variant e{"empty_yard",{},{}};e.empty_yard=true;v.push_back(e);}
    {Variant e{"m1_0.9_known",[](Vehicle& x){x.M1=.9;},{}};e.model_knows=true;v.push_back(e);}
    {Variant e{"l2_8.5_known",[](Vehicle& x){x.L2=8.5;},{}};e.model_knows=true;v.push_back(e);}
    return v;
}

std::vector<std::string> split(const std::string& s) {std::vector<std::string> out;std::stringstream ss(s);std::string x;while(std::getline(ss,x,',')) if(!x.empty()) out.push_back(x);return out;}

// Checks of the model pieces in free space (--selftest).
int selftest() {
    const Vehicle v;
    for(const double R:{12.0,20.0,-12.0}) for(const int d:{1,-1}) {
        const auto [b,a]=steady(1/R,v);
        State s{0,0,0,b};const auto p0=axle2(s,v);double len=0,bmax=0;Pose prev=p0;
        for(int k=0;k<20;++k) {step(s,d,a,.1,v,true);const auto p=axle2(s,v);len+=std::hypot(p.x-prev.x,p.y-prev.y);prev=p;bmax=std::max(bmax,std::abs(s.beta-b));}
        const auto p1=axle2(s,v);
        std::printf("R %+.0f dir %+d: beta %.2f deg alpha %.2f deg; axle curvature %.4f (want %.4f), beta drift %.4f deg over 2 m\n",R,d,b*180/pi,a*180/pi,
                    wrap(p1.th-p0.th)/(d*len),1/R,bmax*180/pi);
    }
    for(const auto& g:gains(v).trailer_rev.k) std::printf("K rev %.3f\n",g);
    for(const auto& g:gains(v).trailer_fwd.k) std::printf("K fwd %.3f\n",g);
    // Follow reverse Dubins references in an empty field.
    World w;w.field.nx=2000;w.field.ny=2000;w.field.res=.1;w.field.x0=-100;w.field.y0=-100;w.field.blocked.assign(4000000,0);
    for(int i=0;i<2000;++i) {w.field.blocked[i]=1;w.field.blocked[size_t(1999)*2000+i]=1;}
    w.field.compute();
    PlanSettings ps;ps.beta_max=deg(80);Planner P(v,ps,w,true);P.debug=true;
    Goal goal;goal.x=0;goal.y=0;goal.th=pi;   // the trailer must end at the origin, nose west
    for(const auto& [x,y,th]:std::vector<std::array<double,3>>{{-25,0,pi},{-25,8,pi},{-20,15,-pi/2},{-25,20,-pi/2},{-30,25,-pi/2}}) {
        // Rig straight with the trailer axle at (x, y), trailer yaw th.
        State s;s.th=th;s.beta=0;s.x=x+(v.L2+v.M1)*std::cos(th);s.y=y+(v.L2+v.M1)*std::sin(th);
        for(const double R:{12.0,16.0,20.0}) {
            std::vector<RefPoint> ref;
            if(!P.reverse_ref(axle2(s,v),goal,R,8,ref,300)) {std::printf("no dubins\n");continue;}
            double bref=0;for(const auto& q:ref) bref=std::max(bref,std::abs(q.beta));
            Segment seg;const bool ok=P.follow(s,0,ref,goal,seg,true);
            double bm=0;for(const auto& q:seg) bm=std::max(bm,std::abs(q.s.beta));
            const auto e=seg.empty()?axle2(s,v):axle2(seg.back().s,v);
            std::printf("start (%g,%g,%.0f) R %g: ref %.1f m, ref beta max %.1f, ok %d, steps %zu, beta max %.1f, end (%.2f,%.2f,%.1f)\n",x,y,th*180/pi,R,ref.size()*.1,bref*180/pi,ok,seg.size(),bm*180/pi,e.x,e.y,e.th*180/pi);
        }
    }
    return 0;
}
} // namespace

int main(int argc,char** argv) {
    std::string scen_file,mode="park",out_file="results.csv",trace_dir;
    std::vector<std::string> only_spots,only_variants,traces,sets;
    bool& debug_planner=g_debug;
    for(int i=1;i<argc;++i) {
        const std::string a=argv[i];const auto next=[&]{if(i+1>=argc) throw std::runtime_error("Missing value for "+a);return std::string(argv[++i]);};
        if(a=="--scen") scen_file=next();
        else if(a=="--mode") mode=next();
        else if(a=="--spots") only_spots=split(next());
        else if(a=="--variants") only_variants=split(next());
        else if(a=="--out") out_file=next();
        else if(a=="--trace-dir") trace_dir=next();
        else if(a=="--trace") traces=split(next());  // spot:variant
        else if(a=="--set") sets.push_back(next());
        else if(a=="--debug") debug_planner=true;
        else if(a=="--selftest") return selftest();
        else {std::cerr<<"Unknown option "<<a<<"\n";return 2;}
    }
    if(scen_file.empty()) {std::cerr<<"yard_sim --scen out/scen/<yard>.json [--mode park|couple] [--spots 1,2] [--variants nominal,...] [--out results.csv] [--trace-dir d --trace spot:variant]\n";return 2;}
    const std::filesystem::path sp(scen_file);
    const auto scen=read_json(sp);
    Field base;
    base.nx=scen["grid"]["nx"];base.ny=scen["grid"]["ny"];base.res=scen["grid"]["res"];base.x0=scen["grid"]["x0"];base.y0=scen["grid"]["y0"];
    {
        std::ifstream in(sp.parent_path()/scen["grid"]["file"].get<std::string>(),std::ios::binary);
        base.blocked.resize(size_t(base.nx)*base.ny);in.read(reinterpret_cast<char*>(base.blocked.data()),std::streamsize(base.blocked.size()));
        if(!in) throw std::runtime_error("short grid file");
    }
    const bool couple=mode=="couple";
    auto vars=variants();
    if(!only_variants.empty()) std::erase_if(vars,[&](const Variant& v){return std::find(only_variants.begin(),only_variants.end(),v.name)==only_variants.end();});
    std::ofstream out(out_file);
    out<<"yard,mode,spot,depot,difficulty,variant,success,planned,why,first_plan_ms,plan_ms,expansions,cl_tries,plans,replans,plan_cusps,plan_length_m,cusps,distance_m,time_s,max_beta_deg,max_penetration_m,max_lat_m,err_lon_m,err_lat_m,err_th_deg,err_beta_deg,field_ms,heur_ms,first_stage\n";
    const State start{scen["start"]["x"],scen["start"]["y"],scen["start"]["th"],0};
    const Vehicle nominal;
    for(const auto& s:scen["spots"]) {
        Case c;c.yard=scen["yard"];c.spot=s["index"];c.depot=s["depot"];c.difficulty=s["difficulty"];c.couple=couple;c.sx=s["x"];c.sy=s["y"];c.syaw=s["yaw"];
        if(couple!=(c.depot=="Load")) continue;
        if(!only_spots.empty() && std::find(only_spots.begin(),only_spots.end(),std::to_string(c.spot))==only_spots.end()) continue;
        // Obstacles: trailers on the other load spots (job trailers, assumed present), and in coupling the
        // target trailer from its landing gear (2 m behind the kingpin, assumed) back; its raised nose
        // blocks only the cab. Built once per spot and per "empty yard" flag.
        struct Built {World w;double ms=0;};
        std::unique_ptr<Built> built[2];
        const auto world=[&](bool empty)->Built& {
            auto& b=built[empty];
            if(b) return *b;
            const auto t0=std::chrono::steady_clock::now();
            b=std::make_unique<Built>();b->w.field=base;
            // The spot itself is drivable whatever the UI map polygons say (they are approximate: one hard
            // spot of kaarfor_budapest sits 0.8 m inside its building outline): its 13.6 m trailer box from
            // 0.3 m behind the reference point, 0.3 m wider each side, is cleared.
            b->w.field.stamp(rect(c.sx,c.sy,c.syaw,13.6+1.0,.3,1.275+.3),0);
            for(const auto& o:scen["spots"]) {
                if(o["depot"]!="Load" || int(o["index"])==c.spot || empty) continue;
                b->w.field.stamp(rect(o["x"],o["y"],o["yaw"],13.6,0,1.275));
            }
            if(couple) {
                b->w.low=Box{c.sx,c.sy,c.syaw,nominal.kp_rear-2.0,0,1.275};
                b->w.nose=Box{c.sx,c.sy,c.syaw,13.6,0,1.275};
            }
            b->w.field.compute();
            b->ms=std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count()*1000;
            return *b;
        };
        std::unordered_map<std::string,Guides> guide_cache;
        for(const auto& var:vars) {
            const auto& B=world(var.empty_yard);
            const auto& w=B.w;const auto field_ms=B.ms;
            Vehicle plant=nominal;if(var.plant) var.plant(plant);
            const Vehicle model=var.model_knows?plant:nominal;
            PlanSettings ps;TrackSettings ts;if(var.settings) var.settings(ps,ts);
            for(const auto& kv:sets) {
                const auto k=kv.substr(0,kv.find('='));const double val=std::stod(kv.substr(kv.find('=')+1));
                if(k=="alpha_frac") ps.alpha_frac=val; else if(k=="beta_max_deg") ps.beta_max=deg(val); else if(k=="h_weight") ps.h_weight=val;
                else if(k=="max_expand") ps.max_expand=int(val); else if(k=="margin") ps.margin=val; else if(k=="step") ps.step=val;
                else if(k=="w_switch") ps.w_switch=val; else if(k=="w_rev") ps.w_rev=val; else if(k=="time_limit") ps.time_limit_s=val;
                else if(k=="pose_radius") ps.pose_radius_trailer=val; else if(k=="cell") ps.cell=val; else if(k=="th_bin_deg") ps.th_bin=deg(val); else if(k=="beta_bin_deg") ps.beta_bin=deg(val);
                else if(k=="fine_time") ps.fine_time_s=val; else if(k=="coarse") ps.coarse=val!=0;
                else if(k=="v_rev") ts.v_rev=val; else if(k=="v_fwd") ts.v_fwd=val; else throw std::runtime_error("unknown --set "+k);
            }
            std::unique_ptr<std::ofstream> trace,plans;
            const auto tag=std::to_string(c.spot)+":"+var.name;
            if(!trace_dir.empty() && std::find(traces.begin(),traces.end(),tag)!=traces.end()) {
                std::filesystem::create_directories(trace_dir);
                const auto base_name=(std::filesystem::path(trace_dir)/(c.yard+"__"+mode+"_"+std::to_string(c.spot)+"__"+var.name)).string();
                trace=std::make_unique<std::ofstream>(base_name+"__run.csv");*trace<<"t,x,y,th,beta,v,applied,mode,seg,plan,ax,ay\n";
                plans=std::make_unique<std::ofstream>(base_name+"__plans.csv");*plans<<"plan,seg,dir,x,y,th,beta,alpha,ax,ay\n";
            }
            char gkey[256];std::snprintf(gkey,sizeof gkey,"%d %.3f %.3f %.3f %.3f %.3f",int(var.empty_yard),model.L2,model.M1,model.kp_rear,ps.pose_radius_trailer,ps.pose_radius_bobtail);
            auto git=guide_cache.find(gkey);
            if(git==guide_cache.end()) git=guide_cache.emplace(gkey,guides(c,w,model,ps)).first;
            const auto r=run(c,w,model,plant,ps,ts,start,git->second,trace.get(),plans.get());
            char line[1024];
            std::snprintf(line,sizeof line,"%s,%s,%d,%s,%s,%s,%d,%d,%s,%.1f,%.1f,%d,%d,%d,%d,%d,%.1f,%d,%.1f,%.1f,%.1f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.0f,%.0f,%d\n",
                          c.yard.c_str(),mode.c_str(),c.spot,c.depot.c_str(),c.difficulty.c_str(),var.name.c_str(),r.success,r.planned,r.why.c_str(),r.first_plan_ms,r.plan_ms,r.expansions,r.cl_tries,
                          r.plans,r.replans,r.plan_cusps,r.plan_length,r.cusps,r.distance,r.time,r.max_beta*180/pi,r.max_pen,r.max_lat,r.err_lon,r.err_lat,r.err_th*180/pi,r.err_beta*180/pi,field_ms,r.heur_ms,r.first_stage);
            out<<line;out.flush();
            std::cerr<<c.yard<<" "<<mode<<" spot "<<c.spot<<" "<<c.difficulty<<" "<<var.name<<": "<<(r.success?"ok":"FAIL "+r.why)<<" plan "<<r.first_plan_ms<<" ms\n";
        }
    }
    return 0;
}
