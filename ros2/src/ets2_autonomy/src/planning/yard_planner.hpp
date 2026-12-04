#pragma once
// Yard path planner (P2-11): reverse parking of the tractor-semitrailer at a company spot and reversing
// the bobtail tractor under a trailer's kingpin, on the yard's occupancy (planning/yard_map.hpp). The
// method of research/yard_parking (README "모형과 방법", yard_sim.cpp), moved into the stack and fed the
// measured model (control/rig_model.hpp). No ROS. Output: a C5 trajectory (control/trajectory.hpp).
//
// Search: Hybrid A* (Dolgov et al. 2010) over (x, y, tractor yaw, hitch angle, direction) of the
// tractor's rear no-slip point P. Cells cell_m (0.5 m), yaw and hitch bins 7.5 deg. Each motion
// primitive is step_m (1 m) of travel integrated every sub_m (0.1 m); the front angle ramps at most
// rate_forward_per_m / rate_reverse_per_m (0.24 / 0.36 rad/m: 0.8 x the measured standstill-to-crawl
// wheel rate, about 0.45 rad/s at u = 1, at 1.5 / 1.0 m/s) and may be set to any of 7 values only at a
// change of direction (a standstill). Front angle limit front_fraction (0.8) of the model's, hitch limit
// 50 deg (a replan from beyond it may go up to its start + 5 deg). Cost: distance (reverse 1.5x), 8 m
// per change of direction, steering size and change, hitch angle. Heuristic (weight 2): the larger of a
// 2D shortest distance of the lead body's reference point (trailer no-slip point, or P without a trailer;
// 0.5 m cells, clearance 0.8 m) and a shortest distance on an (x, y, yaw) grid of the lead body as a car
// of radius 16 m (8 m without a trailer), capped at 90 m. Two stages: this fine search for fine_time_s
// (3 s; replans half), then, when it ran out of time or expansions, a coarse one (1 m, 10 deg, 10 deg,
// weight 3) for the rest of time_limit_s (20 s; replans replan_time_limit_s, 8 s).
// Far goals (S48, S40's proposal 5; S45's time limits were 76-163 m away): when both stages ran out
// and the lead body's 2D distance at the start is over two_stage_from_m (70 m), two more stages get
// two_stage_extra_s (10 s) beyond time_limit_s (the plan up to 30 s then; the one-stage plans are
// untouched: an S48 try that cut the coarse stage at 9 s for this lost more plans than it won):
// (A) to a waypoint on the lead body's 2D shortest path two_stage_back_m (35 m) before its goal,
// heading along that path (within two_stage_radius_m 3 m, two_stage_yaw_rad 25 deg, hitch within
// two_stage_hitch_rad 10 deg; heuristic: the 2D distance to the goal less two_stage_back_m, a lower
// bound of the distance to the waypoint; on the coarse stage's grid with two_stage_coarse_a; forward
// only with two_stage_forward_only; up to two_stage_time_s 4 s), (B) the plan (fine, then coarse)
// from A's end for the rest, moving on from A's direction and front angle. A's points and B's make one trajectory (stage 3 in YardPlan).
// Goal: closed-loop expansions. From a node in a cone before the goal the path follower itself is
// simulated on the planning model (as CL-RRT, Kuwata et al. 2009): (1) straight along the goal axis
// (reversing in, or driving in forward when forward_entry), (2) reversing on a Dubins path of the lead
// body (radii 14/18/24 m, then straight for 8/14/22 m; tractor alone 6/8/11 m, 3/6/9 m) with the steady
// turn's hitch and front angles of the 6 m moving-average curvature as feed-forward. Accepted when
// collision free and ending within 0.15 m, 3 deg (hitch 6 deg) of the goal axis.
// Collision: circles over the bodies against the clearance field; where a circle touches, the exact body
// rectangles (outline points every 0.25 m and rows inside, rect_clear) decide. Margin 0.15 m (replans
// 0.05 m). Coupling: the target trailer's boxes (yard_map.hpp) by a separating axis test.
// Checks before the search (S43, from S40's mass test): the start's body rectangles inside blocked space
// (penetration() > 0) fail at once "start in collision (D m deep)"; prepare() puts the rig on the goal
// (parking: the trailer on the spot, the tractor at every hitch angle within goal_hitch_check_rad, 50 deg,
// in 5 deg steps; coupling: the tractor on the kingpin), and blocked at all of them plan() fails at once
// "goal in collision (D m deep ...)" instead of searching until the time limit.
//
// Goal points: parking puts the trailer's parking reference point (park_ref_behind_kingpin_m behind the
// kingpin) on the spot point with the trailer along the spot's yaw: the planner aims the trailer's
// no-slip point park_ref - L2 ahead of the spot. Coupling puts the fifth wheel on the kingpin
// (couple_fifth_wheel_ahead_m before it; the game attached at 0.55 m ahead, docs/29, so the maneuver may
// stop short) with the tractor along the trailer's yaw.
//
// Trajectory (C5): base_link points every sub_m of travel; segments split at changes of direction (the
// point repeated with the next direction and its first front angle); hitch_rad the plan's hitch (NaN when
// coupling); steer_wheel_rad the plan's front angle; curvature_per_m base_link's path curvature;
// v_mps min(cruise, sqrt(2 a_stop remaining)) with 0 at every segment end, a_mps2 -a_stop where that
// braking part applies (else 0); t_s NaN. Goal fields: trailer_spot (spot point and yaw) with the S23
// candidate 1.2 m, 1.2 m, 10 deg as a box, or kingpin with 0.5 m, 0.25 m, 5 deg (assumed, docs/29 has
// only the 0.55 m attach); hitch_offset_m and trailer_wheelbase_m the model's when parking, NaN coupling.
#include "control/rig_model.hpp"
#include "control/trajectory.hpp"
#include "planning/yard_map.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <limits>
#include <memory>
#include <numbers>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace planning {

enum class YardMode : std::uint8_t {Park,Couple};

struct YardGoal {
    YardMode mode=YardMode::Park;
    double x_m=0,y_m=0,yaw_rad=0;     // Park: the spot point and its yaw (C6, job target); Couple: the kingpin and the trailer's yaw
};

// base_link pose, measured hitch angle (ignored when coupling) and the applied front angle.
struct YardStart {double x_m=0,y_m=0,yaw_rad=0,hitch_rad=0,front_rad=0;};

// The rig straight along the entrance's inward direction, the front bumper front_inside_m inside the
// outline (assumption A3 of the study).
inline YardStart yard_start_at_entrance(const YardEntrance& e,const control::RigModel& m,double front_inside_m=3.0) {
    const double a=front_inside_m-m.front_m;
    return {e.x+a*std::cos(e.yaw_in),e.y+a*std::sin(e.yaw_in),control::wrap_angle(e.yaw_in),0,0};
}

struct YardPlannerSettings {
    double cell_m=.5,yaw_bin_rad=7.5*std::numbers::pi/180,hitch_bin_rad=7.5*std::numbers::pi/180,step_m=1.0,sub_m=.1;
    double front_fraction=.8;                       // planning front angle limit, fraction of the model's
    double rate_forward_per_m=.24,rate_reverse_per_m=.36;
    double hitch_max_rad=50*std::numbers::pi/180;
    double w_reverse=1.5,w_switch=8,w_steer=.2,w_dsteer=.5,w_hitch=.5,h_weight=2.0;
    double margin_m=.15,replan_margin_m=.05;
    int max_expansions=600000;
    double time_limit_s=20,replan_time_limit_s=8,fine_time_s=3;
    bool coarse=true;
    double coarse_cell_m=1.0,coarse_bin_rad=10*std::numbers::pi/180,coarse_h_weight=3;
    double cl_lateral_m=.15,cl_yaw_rad=3*std::numbers::pi/180,cl_hitch_rad=6*std::numbers::pi/180;
    double smooth_m=6;                              // moving average of the feed-forward curvature of curved entries
    bool forward_entry=true,curved_entry=true;
    std::array<double,3> radii_trailer{14,18,24},radii_tractor{6,8,11};
    std::array<double,3> straight_trailer{8,14,22},straight_tractor{3,6,9};
    double follow_lateral_m=1.5;                    // the simulated follower gives up beyond this
    double pose_radius_trailer_m=16,pose_radius_tractor_m=8;
    double guide_clearance_m=.8,guide_cap_m=90;
    // Trajectory speeds and goal tolerances.
    double v_forward_mps=1.5,v_reverse_mps=1.0,a_stop_mps2=.4;
    double park_tol_long_m=1.2,park_tol_lat_m=1.2,park_tol_yaw_rad=10*std::numbers::pi/180;
    double couple_tol_long_m=.5,couple_tol_lat_m=.25,couple_tol_yaw_rad=5*std::numbers::pi/180;
    double couple_fifth_wheel_ahead_m=0;
    double goal_hitch_check_rad=50*std::numbers::pi/180;   // prepare()'s goal check (the header)
    // Far goals in two stages (the header; S48).
    bool two_stage=true;
    double two_stage_from_m=70,two_stage_extra_s=10,two_stage_back_m=35,two_stage_time_s=4,two_stage_radius_m=3;bool two_stage_forward_only=false,two_stage_coarse_a=true;
    double two_stage_yaw_rad=25*std::numbers::pi/180,two_stage_hitch_rad=10*std::numbers::pi/180;
    control::RigGainWeights gains;
};

struct YardPlan {
    bool ok=false;
    std::string why;                  // when not ok: not prepared, start in collision (...), goal in collision (...), time limit, expansion limit, no path
    control::Trajectory trajectory;
    double ms=0;                      // search time, both stages
    int stage=0;                      // 1 fine, 2 coarse, 3 two stages (forward to a waypoint, then the plan)
    int expansions=0,cl_tries=0;
    int cusps=0;double length_m=0;    // changes of direction; base_link path length
};

namespace yard_detail {

constexpr double kPi=std::numbers::pi;
inline double wrap(double a) {return std::remainder(a,2*kPi);}

struct Circles {std::vector<double> off;double r=0;};
inline Circles cover(double from,double to,double half,int n) {
    Circles c;const double sp=(to-from)/n;
    for(int k=0;k<n;++k) c.off.push_back(from+sp*(k+.5));
    c.r=std::hypot(half,sp/2);
    return c;
}
struct Bodies {
    Circles tractor,trailer;
    explicit Bodies(const control::RigModel& m)
        :tractor(cover(-m.rear_m,m.front_m,m.half_width_m,6)),trailer(cover(-m.trailer_rear_m,m.trailer_front_m,m.trailer_half_width_m,12)) {}
};

// Exact test of a body rectangle: points every `spacing` m on its outline, and rows `spacing` apart inside
// it (each walked forward by the clearance found there less the margin, at least `spacing`), are outside
// blocked cells (and the grid) and keep `margin` from them. Before S43 only the outline's clearance was
// compared with the margin: clearance() is 0 inside blocked cells, so a margin of 0 never failed on the
// grid (S40, research/yard_parking/report/mass_test.md) and a blocked patch inside the body was not seen.
// A margin below 0 (guide_pose's "0.25 m overlap allowed") keeps that old outline test, which passes
// everywhere: the guide stays as the S34 and S40 timings measured it.
inline bool rect_clear(const YardGrid& g,double x,double y,double th,double ahead,double behind,double half,double margin,double spacing) {
    const double c=std::cos(th),s=std::sin(th);
    const bool strict=margin>=0;
    const auto hit=[&](double a,double b) {
        const double px=x+a*c-b*s,py=y+a*s+b*c;
        return (strict && g.is_blocked(px,py)) || g.clearance(px,py)<margin;
    };
    const auto edge=[&](double a0,double b0,double a1,double b1) {
        const double len=std::hypot(a1-a0,b1-b0);const int n=std::max(1,int(std::ceil(len/spacing)));
        for(int k=0;k<=n;++k) if(hit(a0+(a1-a0)*k/n,b0+(b1-b0)*k/n)) return false;
        return true;
    };
    if(!(edge(ahead,half,ahead,-half) && edge(ahead,-half,-behind,-half) && edge(-behind,-half,-behind,half) && edge(-behind,half,ahead,half))) return false;
    if(!strict) return true;
    const int rows=std::max(1,int(std::ceil(2*half/spacing)));
    for(int j=1;j<rows;++j) {
        const double b=-half+2*half*j/rows;
        for(double a=-behind;a<ahead;) {
            if(hit(a,b)) return false;
            a+=std::max(spacing,g.clearance(x+a*c-b*s,y+a*s+b*c)-margin);
        }
    }
    return true;
}

inline bool collision_free(const control::RigState& s,const control::RigModel& m,const Bodies& b,bool trailer,const YardWorld& w,double margin) {
    const auto base=control::base_pose(s,m);
    const double c=std::cos(base.yaw),sn=std::sin(base.yaw);
    bool ok=true;
    for(const double o:b.tractor.off) if(w.grid.clearance(base.x+o*c,base.y+o*sn)<b.tractor.r+margin) {ok=false;break;}
    if(!ok && !rect_clear(w.grid,base.x,base.y,base.yaw,m.front_m,m.rear_m,m.half_width_m,margin,.25)) return false;
    if(w.low && yard_box_overlap({base.x,base.y,base.yaw,m.front_m,m.rear_m,m.half_width_m},*w.low)>-margin) return false;
    if(w.nose && yard_box_overlap({base.x,base.y,base.yaw,m.front_m,-m.cab_back_m,m.half_width_m},*w.nose)>-margin) return false;
    if(trailer) {
        const auto k=control::kingpin_pose(s,m);const double c2=std::cos(k.yaw),s2=std::sin(k.yaw);
        ok=true;
        for(const double o:b.trailer.off) if(w.grid.clearance(k.x+o*c2,k.y+o*s2)<b.trailer.r+margin) {ok=false;break;}
        if(!ok && !rect_clear(w.grid,k.x,k.y,k.yaw,m.trailer_front_m,m.trailer_rear_m,m.trailer_half_width_m,margin,.25)) return false;
    }
    return true;
}

// 2D shortest distance from the goal reference point over cells with clearance >= min_clear.
struct Guide2d {
    double cell=.5,x0=0,y0=0;int nx=0,ny=0;std::vector<float> h;
    double at(double x,double y) const {
        const double fi=std::floor((x-x0)/cell),fj=std::floor((y-y0)/cell);
        if(!(fi>=0) || !(fj>=0) || fi>=nx || fj>=ny) return 1e6;
        return h[std::size_t(fj)*std::size_t(nx)+std::size_t(fi)];
    }
};
inline Guide2d guide_2d(const YardGrid& f,double gx,double gy,double min_clear) {
    Guide2d H;H.x0=f.x0;H.y0=f.y0;H.nx=int(f.nx*f.res/H.cell)+1;H.ny=int(f.ny*f.res/H.cell)+1;
    H.h.assign(std::size_t(H.nx)*std::size_t(H.ny),1e6f);
    const auto ok=[&](int i,int j) {return f.clearance(H.x0+(i+.5)*H.cell,H.y0+(j+.5)*H.cell)>=min_clear;};
    using Q=std::pair<float,int>;std::priority_queue<Q,std::vector<Q>,std::greater<>> q;
    const int gi=int((gx-H.x0)/H.cell),gj=int((gy-H.y0)/H.cell);
    if(gi<0 || gj<0 || gi>=H.nx || gj>=H.ny) return H;
    H.h[std::size_t(gj)*std::size_t(H.nx)+std::size_t(gi)]=0;q.push({0.f,gj*H.nx+gi});
    const float diag=float(H.cell*std::sqrt(2.0)),side=float(H.cell);
    while(!q.empty()) {
        const auto [d,k]=q.top();q.pop();
        if(d>H.h[std::size_t(k)]) continue;
        const int i=k%H.nx,j=k/H.nx;
        for(int di=-1;di<=1;++di) for(int dj=-1;dj<=1;++dj) {
            if(!di && !dj) continue;
            const int a=i+di,b=j+dj;
            if(a<0 || b<0 || a>=H.nx || b>=H.ny || !ok(a,b)) continue;
            const float nd=d+((di && dj)?diag:side);
            auto& slot=H.h[std::size_t(b)*std::size_t(H.nx)+std::size_t(a)];
            if(nd<slot) {slot=nd;q.push({nd,b*H.nx+a});}
        }
    }
    return H;
}

// Heading-aware guide: the lead body as a car on (x, y, yaw) cells of 1 m and 36 headings, moving straight
// or on arcs of the given radius, forward or reverse at equal cost, passable where its rectangle clears
// the yard with 0.25 m overlap allowed; searched once from the goal pose up to `cap` metres.
struct GuidePose {
    double cell=1.0,x0=0,y0=0;int nx=0,ny=0,nth=36;std::vector<float> h;
    double cap=90;
    std::size_t id(int i,int j,int k) const {return (std::size_t(k)*std::size_t(ny)+std::size_t(j))*std::size_t(nx)+std::size_t(i);}
    double at(double x,double y,double th) const {
        const double fi=std::floor((x-x0)/cell),fj=std::floor((y-y0)/cell);
        if(!(fi>=0) || !(fj>=0) || fi>=nx || fj>=ny) return 1e6;
        const int k=int(std::lround((wrap(th)+kPi)/(2*kPi/nth)))%nth;
        return h[id(int(fi),int(fj),k)];
    }
};
inline GuidePose guide_pose(const YardGrid& f,double gx,double gy,double gth,double radius,double ahead,double behind,double half,double cap) {
    GuidePose H;H.x0=f.x0;H.y0=f.y0;H.cap=cap;
    H.nx=int(std::ceil(f.nx*f.res/H.cell));H.ny=int(std::ceil(f.ny*f.res/H.cell));
    const std::size_t n=std::size_t(H.nx)*std::size_t(H.ny)*std::size_t(H.nth);
    H.h.assign(n,1e6f);
    std::vector<std::int8_t> pass(n,-1);
    const double dth=2*kPi/H.nth;
    const auto ok=[&](int i,int j,int k) {
        auto& p=pass[H.id(i,j,k)];
        if(p<0) p=rect_clear(f,H.x0+(i+.5)*H.cell,H.y0+(j+.5)*H.cell,-kPi+k*dth,ahead,behind,half,-.25,.5)?1:0;
        return p==1;
    };
    const int gi=int(std::floor((gx-H.x0)/H.cell)),gj=int(std::floor((gy-H.y0)/H.cell)),gk=int(std::lround((wrap(gth)+kPi)/dth))%H.nth;
    if(gi<0 || gj<0 || gi>=H.nx || gj>=H.ny) return H;
    using Q=std::pair<float,std::size_t>;std::priority_queue<Q,std::vector<Q>,std::greater<>> q;
    H.h[H.id(gi,gj,gk)]=0;q.push({0.f,H.id(gi,gj,gk)});
    const double ds=std::max(1.6,radius*10*kPi/180);   // one 10 deg heading bin per arc step
    while(!q.empty()) {
        const auto [d,id]=q.top();q.pop();
        if(d>H.h[id]) continue;
        if(d>H.cap) break;
        const int i=int(id%std::size_t(H.nx)),j=int(id/std::size_t(H.nx)%std::size_t(H.ny)),k=int(id/(std::size_t(H.nx)*std::size_t(H.ny)));
        const double x=H.x0+(i+.5)*H.cell,y=H.y0+(j+.5)*H.cell,th=-kPi+k*dth;
        for(const int dir:{1,-1}) for(const double c:{-1/radius,0.0,1/radius}) {
            double nx_,ny_,nth_=th;
            if(c==0) {nx_=x+dir*ds*std::cos(th);ny_=y+dir*ds*std::sin(th);}
            else {nth_=th+dir*c*ds;nx_=x+(std::sin(nth_)-std::sin(th))/c;ny_=y-(std::cos(nth_)-std::cos(th))/c;}
            const int a=int(std::floor((nx_-H.x0)/H.cell)),b=int(std::floor((ny_-H.y0)/H.cell)),kk=int(std::lround((wrap(nth_)+kPi)/dth))%H.nth;
            if(a<0 || b<0 || a>=H.nx || b>=H.ny || !ok(a,b,kk)) continue;
            const float nd=d+float(ds);
            if(nd<H.h[H.id(a,b,kk)]) {H.h[H.id(a,b,kk)]=nd;q.push({nd,H.id(a,b,kk)});}
        }
    }
    return H;
}

// The far goals' waypoint (the header): down the 2D guide from (x, y) (8 neighbours, the lowest each
// step; a start cell off the guide: the lowest guide cell within 3 m) to the first cell within `back` of
// the lead goal; heading along the path over its last 6 m. False when the descent stops or is shorter.
inline bool guide_waypoint(const Guide2d& H,double x,double y,double back,double& wx,double& wy,double& wth) {
    if(H.nx<=0 || H.ny<=0) return false;
    const auto h=[&](int a,int b) {return H.h[std::size_t(b)*std::size_t(H.nx)+std::size_t(a)];};
    const auto inside=[&](int a,int b) {return a>=0 && b>=0 && a<H.nx && b<H.ny;};
    int i=int(std::floor((x-H.x0)/H.cell)),j=int(std::floor((y-H.y0)/H.cell));
    if(!inside(i,j)) return false;
    if(h(i,j)>=1e5f) {
        int bi=-1,bj=-1;float best=1e5f;
        for(int di=-6;di<=6;++di) for(int dj=-6;dj<=6;++dj) if(inside(i+di,j+dj) && h(i+di,j+dj)<best) {best=h(i+di,j+dj);bi=i+di;bj=j+dj;}
        if(bi<0) return false;
        i=bi;j=bj;
    }
    std::vector<std::pair<int,int>> path{{i,j}};
    while(h(i,j)>back) {
        int bi=i,bj=j;float best=h(i,j);
        for(int di=-1;di<=1;++di) for(int dj=-1;dj<=1;++dj) if((di || dj) && inside(i+di,j+dj) && h(i+di,j+dj)<best) {best=h(i+di,j+dj);bi=i+di;bj=j+dj;}
        if(bi==i && bj==j) return false;
        i=bi;j=bj;path.push_back({i,j});
    }
    wx=H.x0+(i+.5)*H.cell;wy=H.y0+(j+.5)*H.cell;
    double along=0;std::size_t k=path.size()-1;
    while(k>0 && along<6) {along+=H.cell*std::hypot(double(path[k].first-path[k-1].first),double(path[k].second-path[k-1].second));--k;}
    if(along<2) return false;
    wth=std::atan2(wy-(H.y0+(path[k].second+.5)*H.cell),wx-(H.x0+(path[k].first+.5)*H.cell));
    return true;
}

// Shortest CSC Dubins path (LSL, RSR, LSR, RSL; Shkel and Lumelsky 2001) of radius R, sampled every ds
// as {x, y, heading, curvature}; false if none or the sampled end misses the goal by over 2 cm.
inline bool dubins(const control::RigPose& a,const control::RigPose& b,double R,double ds,std::vector<std::array<double,4>>& out) {
    const auto m2=[](double x) {x=std::fmod(x,2*kPi);return x<0?x+2*kPi:x;};
    const double dx=b.x-a.x,dy=b.y-a.y,d=std::hypot(dx,dy)/R,th=std::atan2(dy,dx);
    const double al=m2(a.yaw-th),be=m2(b.yaw-th);
    const double sa=std::sin(al),sb=std::sin(be),ca=std::cos(al),cb=std::cos(be),cab=std::cos(al-be);
    struct Word {double t,p,q;std::array<int,3> k;};std::vector<Word> words;
    {const double p2=2+d*d-2*cab+2*d*(sa-sb);if(p2>=0) {const double tmp=std::atan2(cb-ca,d+sa-sb);words.push_back({m2(-al+tmp),std::sqrt(p2),m2(be-tmp),{1,0,1}});}}
    {const double p2=2+d*d-2*cab+2*d*(sb-sa);if(p2>=0) {const double tmp=std::atan2(ca-cb,d-sa+sb);words.push_back({m2(al-tmp),std::sqrt(p2),m2(-be+tmp),{-1,0,-1}});}}
    {const double p2=-2+d*d+2*cab+2*d*(sa+sb);if(p2>=0) {const double p=std::sqrt(p2);const double tmp=std::atan2(-ca-cb,d+sa+sb)-std::atan2(-2.0,p);words.push_back({m2(-al+tmp),p,m2(-m2(be)+tmp),{1,0,-1}});}}
    {const double p2=-2+d*d+2*cab-2*d*(sa+sb);if(p2>=0) {const double p=std::sqrt(p2);const double tmp=std::atan2(ca+cb,d-sa-sb)-std::atan2(2.0,p);words.push_back({m2(al-tmp),p,m2(be-tmp),{-1,0,1}});}}
    std::sort(words.begin(),words.end(),[](const Word& x,const Word& y) {return x.t+x.p+x.q<y.t+y.p+y.q;});
    for(const auto& w:words) {
        out.clear();double x=a.x,y=a.y,h=a.yaw;
        const std::array<double,3> len{w.t*R,w.p*R,w.q*R};
        std::size_t first=0;while(first<2 && len[first]<ds/2) ++first;
        out.push_back({x,y,h,w.k[first]/R});
        for(std::size_t s=0;s<3;++s) {
            const double k=w.k[s]/R;const int n=int(std::ceil(len[s]/ds));
            for(int i=0;i<n;++i) {
                const double l=len[s]/n;
                if(k==0) {x+=l*std::cos(h);y+=l*std::sin(h);}
                else {const double h2=h+k*l;x+=(std::sin(h2)-std::sin(h))/k;y-=(std::cos(h2)-std::cos(h))/k;h=h2;}
                out.push_back({x,y,h,k});
            }
        }
        if(std::hypot(x-b.x,y-b.y)<.02 && std::abs(wrap(h-b.yaw))<.01) return true;
    }
    return false;
}

struct PathPoint {control::RigState s;double front=0;int dir=0;};
using Segment=std::vector<PathPoint>;
struct RefPoint {double x,y,th,hitch,front;};
// The goal of the lead body: the trailer's no-slip point (parking) or P (coupling), and its yaw.
struct LeadGoal {bool trailer=true;double x=0,y=0,th=0;};

struct StageResult {bool ok=false;std::vector<Segment> segments;double ms=0;int expansions=0,cl_tries=0;std::string why;};
// Stage A's goal (the header's far goals): the lead body's reference point within radius of (x, y), its yaw
// within yaw_tol of th, the hitch within hitch_tol; back: the waypoint's 2D distance to the lead goal.
struct Waypoint {double x=0,y=0,th=0,radius=3,yaw_tol=.44,hitch_tol=.17,back=35;};

// One search stage (fine or coarse settings) over a prepared world and guides.
class Search {
public:
    Search(const control::RigModel& m,const YardPlannerSettings& p,const YardWorld& w,bool trailer,const control::RigGains& g,
           const std::vector<std::pair<double,double>>& steady,const Bodies& bodies)
        :m_(m),p_(p),w_(w),trailer_(trailer),g_(g),steady_(steady),body_(bodies) {}

    control::RigPose lead(const control::RigState& s) const {return trailer_?control::trailer_axle_pose(s,m_):control::RigPose{s.x,s.y,s.yaw};}

    std::pair<double,double> steady(double k) const {
        const double f=std::clamp(k/.001+200,0.0,399.999);const auto i=std::size_t(f);const double t=f-double(i);
        return {steady_[i].first*(1-t)+steady_[i+1].first*t,steady_[i].second*(1-t)+steady_[i+1].second*t};
    }

    // Reverse path of the lead body to the goal: a Dubins path of radius R for the body turned around,
    // ending `pre` m before the goal on its axis, then straight; feed-forward from the steady turn of the
    // smoothed curvature.
    bool reverse_ref(const control::RigPose& from,const LeadGoal& goal,double R,double pre,std::vector<RefPoint>& ref,double max_len) const {
        std::vector<std::array<double,4>> d;
        const double ux=std::cos(goal.th),uy=std::sin(goal.th);
        if(std::hypot(from.x-goal.x-pre*ux,from.y-goal.y-pre*uy)>max_len) return false;
        if(!dubins({from.x,from.y,from.yaw+kPi},{goal.x+pre*ux,goal.y+pre*uy,goal.th+kPi},R,p_.sub_m,d)) return false;
        if(double(d.size())*p_.sub_m+pre>max_len) return false;
        for(double s=p_.sub_m;s<=pre+1e-9;s+=p_.sub_m) d.push_back({goal.x+(pre-s)*ux,goal.y+(pre-s)*uy,goal.th+kPi,0.0});
        const long half=std::lround(p_.smooth_m/2/p_.sub_m);
        const long n=long(d.size());
        ref.clear();
        for(long i=0;i<n;++i) {
            double sum=0;long cnt=0;
            for(long j=i-half;j<=i+half;++j) {sum+=d[std::size_t(std::clamp(j,0L,n-1))][3];++cnt;}
            const double k=-sum/double(cnt);   // curvature in the sense of the body's own yaw
            const auto& q=d[std::size_t(i)];
            if(trailer_) {const auto [b,a]=steady(k);ref.push_back({q[0],q[1],wrap(q[2]-kPi),b,a});}
            else ref.push_back({q[0],q[1],wrap(q[2]-kPi),0,m_.front_for_curvature(k)});
        }
        return true;
    }

    // The path follower on the planning model, reversing along a lead-body reference until the body passes the goal.
    bool follow(control::RigState s,double front,const std::vector<RefPoint>& ref,const LeadGoal& goal,Segment& out,bool cusp) const {
        const int d=-1;
        const double amax=p_.front_fraction*m_.front_max(),rate=p_.rate_reverse_per_m*p_.sub_m;
        const auto& K=trailer_?g_.trailer_reverse:g_.tractor_reverse;
        const double ux=std::cos(goal.th),uy=std::sin(goal.th);
        std::size_t j=0;
        for(int n=0;n<1500;++n) {
            const auto p=lead(s);
            double bd=1e18;std::size_t bj=j;
            for(std::size_t k=j;k<ref.size() && k<j+40;++k) {const double dd=std::hypot(p.x-ref[k].x,p.y-ref[k].y);if(dd<bd) {bd=dd;bj=k;}}
            j=bj;
            const double along=(p.x-goal.x)*ux+(p.y-goal.y)*uy;
            if(j+3>=ref.size() && along<=0) {
                const double lat=-(p.x-goal.x)*uy+(p.y-goal.y)*ux,eth=wrap(p.yaw-goal.th);
                return std::abs(lat)<=p_.cl_lateral_m && std::abs(eth)<=p_.cl_yaw_rad && (!trailer_ || std::abs(s.hitch)<=p_.cl_hitch_rad);
            }
            const auto& r=ref[j];
            const double lat=-(p.x-r.x)*std::sin(r.th)+(p.y-r.y)*std::cos(r.th),eth=wrap(p.yaw-r.th),eb=trailer_?s.hitch-r.hitch:0.0;
            if(std::abs(lat)>p_.follow_lateral_m) return false;
            const double cmd=std::clamp(r.front-(K.k[0]*lat+K.k[1]*eth+K.k[2]*eb),-amax,amax);
            front=(n==0 && cusp)?cmd:front+std::clamp(cmd-front,-rate,rate);
            control::rig_step(s,d,front,p_.sub_m,m_,trailer_);
            if(trailer_ && std::abs(s.hitch)>p_.hitch_max_rad) return false;
            if(n%2==1 && !collision_free(s,m_,body_,trailer_,w_,margin)) return false;
            out.push_back({s,front,d});
        }
        return false;
    }

    // The path follower on the planning model along the straight line through the goal.
    bool line(control::RigState s,double front,int d,const LeadGoal& goal,Segment& out,bool cusp) const {
        const double amax=p_.front_fraction*m_.front_max();
        const double rate=(d>0?p_.rate_forward_per_m:p_.rate_reverse_per_m)*p_.sub_m;
        const auto& K=trailer_?(d>0?g_.trailer_forward:g_.trailer_reverse):(d>0?g_.tractor_forward:g_.tractor_reverse);
        const double ux=std::cos(goal.th),uy=std::sin(goal.th);
        double travelled=0;
        for(int n=0;n<1200;++n) {
            const auto p=lead(s);
            const double along=(p.x-goal.x)*ux+(p.y-goal.y)*uy,lat=-(p.x-goal.x)*uy+(p.y-goal.y)*ux,eth=wrap(p.yaw-goal.th);
            if((d<0 && along<=0) || (d>0 && along>=0))
                return !(std::abs(lat)>p_.cl_lateral_m || std::abs(eth)>p_.cl_yaw_rad || (trailer_ && std::abs(s.hitch)>p_.cl_hitch_rad));
            const double z2=trailer_?s.hitch:0.0;
            const double cmd=std::clamp(-(K.k[0]*lat+K.k[1]*eth+K.k[2]*z2),-amax,amax);
            front=(n==0 && cusp)?cmd:front+std::clamp(cmd-front,-rate,rate);
            control::rig_step(s,d,front,p_.sub_m,m_,trailer_);travelled+=p_.sub_m;
            if(trailer_ && std::abs(s.hitch)>p_.hitch_max_rad) return false;
            if(n%2==1 && !collision_free(s,m_,body_,trailer_,w_,margin)) return false;
            out.push_back({s,front,d});
            if(travelled>90) return false;
        }
        return false;
    }

    // start_dir: the direction the rig moves in at the start (0 standing; stage B: stage A's, +1, so that going
    // on forward is no change of direction). wp: stage A (to the waypoint, no closed-loop goal; forward only
    // with two_stage_forward_only).
    StageResult run(const control::RigState& start,double start_front,const LeadGoal& goal,const Guide2d& H,const GuidePose& P,
                    int start_dir=0,const Waypoint* wp=nullptr) const {
        const auto t0=std::chrono::steady_clock::now();
        const auto elapsed=[&] {return std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count();};
        StageResult out;
        struct Node {control::RigState s;double front,front0;int dir;double g,f;int parent;};
        std::vector<Node> nodes;nodes.reserve(1<<16);
        std::unordered_map<std::uint64_t,int> best;best.reserve(1<<17);
        std::unordered_set<std::uint64_t> tried,tried_dubins;
        using Q=std::pair<double,int>;std::priority_queue<Q,std::vector<Q>,std::greater<>> open;
        const double amax=p_.front_fraction*m_.front_max();
        const double hitch_lim=std::max(p_.hitch_max_rad,std::abs(start.hitch)+5*kPi/180);
        const auto heur=[&](const control::RigState& s) {
            const auto r=lead(s);
            if(wp) {const double e=std::hypot(r.x-wp->x,r.y-wp->y);double h2=H.at(r.x,r.y);if(h2>=1e5) return e+20;return std::max(h2-wp->back,e);}
            const double e=std::hypot(r.x-goal.x,r.y-goal.y);
            double h2=H.at(r.x,r.y);if(h2>=1e5) h2=e+20;
            return std::max({h2,std::min(P.at(r.x,r.y,r.yaw),P.cap),e});
        };
        const double gx0=w_.grid.x0,gy0=w_.grid.y0;
        const auto key=[&](const control::RigState& s,int dir) {
            const auto ix=std::uint64_t(std::int64_t(std::floor((s.x-gx0)/p_.cell_m))+32768)&0xFFFF,iy=std::uint64_t(std::int64_t(std::floor((s.y-gy0)/p_.cell_m))+32768)&0xFFFF;
            const auto it=std::uint64_t(std::int64_t(std::floor((wrap(s.yaw)+kPi)/p_.yaw_bin_rad)))&0xFF,ib=std::uint64_t(std::int64_t(std::floor((s.hitch+kPi)/p_.hitch_bin_rad)))&0xFF;
            return (((ix<<16|iy)<<8|it)<<8|ib)<<1|std::uint64_t(dir>0?1:0);
        };
        // Bins of the closed-loop tries (each tried once per bin), on absolute coordinates as the study.
        const auto coarse_key=[&](const control::RigState& s,double cell,double bin,int dir) {
            return key(control::RigState{std::floor(s.x/cell)*cell,std::floor(s.y/cell)*cell,std::floor(s.yaw/bin)*bin,std::floor(s.hitch/bin)*bin},dir);
        };
        if(!collision_free(start,m_,body_,trailer_,w_,0)) {out.why="start in collision";return out;}
        nodes.push_back({start,start_front,start_front,start_dir,0,p_.h_weight*heur(start),-1});
        open.push({nodes[0].f,0});
        const std::array<double,7> full{-1,-.66,-.33,0,.33,.66,1};
        const std::array<double,5> ramps{-1,-.5,0,.5,1};
        int goal_node=-1;Segment tail;
        const int subs=int(std::lround(p_.step_m/p_.sub_m));
        while(!open.empty()) {
            const auto [f,i]=open.top();open.pop();
            if(f>nodes[std::size_t(i)].f+1e-9) continue;
            if(++out.expansions>p_.max_expansions) {out.why="expansion limit";break;}
            if((out.expansions&255)==0 && elapsed()>p_.time_limit_s) {out.why="time limit";break;}
            const Node n=nodes[std::size_t(i)];
            if(wp) {   // stage A: at the waypoint
                const auto q=lead(n.s);
                if(i>0 && std::hypot(q.x-wp->x,q.y-wp->y)<=wp->radius && std::abs(wrap(q.yaw-wp->th))<=wp->yaw_tol && (!trailer_ || std::abs(n.s.hitch)<=wp->hitch_tol)) {goal_node=i;break;}
            }
            // Closed-loop expansion to the goal.
            const auto r=lead(n.s);
            const double ux=std::cos(goal.th),uy=std::sin(goal.th);
            const double along=(r.x-goal.x)*ux+(r.y-goal.y)*uy,lat=-(r.x-goal.x)*uy+(r.y-goal.y)*ux,eth=wrap(r.yaw-goal.th);
            for(const int d:{-1,1}) {
                if(wp) break;
                if(d>0 && (!trailer_ || !p_.forward_entry)) continue;
                const bool cone=d<0?(along>.5 && along<60 && std::abs(lat)<15 && std::abs(eth)<80*kPi/180):(along<-1 && along>-60 && std::abs(lat)<10 && std::abs(eth)<60*kPi/180);
                if(!cone || (trailer_ && std::abs(n.s.hitch)>40*kPi/180)) continue;
                if(!tried.insert(coarse_key(n.s,2.0,15*kPi/180,d)).second) continue;
                ++out.cl_tries;
                Segment seg;
                if(line(n.s,n.front,d,goal,seg,n.dir!=d)) {goal_node=i;tail=std::move(seg);break;}
            }
            // Curved reverse into the spot.
            if(!wp && goal_node<0 && p_.curved_entry && std::hypot(r.x-goal.x,r.y-goal.y)<45 && (!trailer_ || std::abs(n.s.hitch)<25*kPi/180)) {
                if(tried_dubins.insert(coarse_key(n.s,1.5,10*kPi/180,0)).second) {
                    for(const double R:trailer_?p_.radii_trailer:p_.radii_tractor) {
                        for(const double pre:trailer_?p_.straight_trailer:p_.straight_tractor) {
                            std::vector<RefPoint> refpath;
                            if(!reverse_ref(r,goal,R,pre,refpath,60)) continue;
                            ++out.cl_tries;
                            Segment seg;
                            if(follow(n.s,n.front,refpath,goal,seg,n.dir!=-1)) {goal_node=i;tail=std::move(seg);break;}
                        }
                        if(goal_node>=0) break;
                    }
                }
            }
            if(goal_node>=0) break;
            for(const int d:{1,-1}) {
                if(wp && d<0 && p_.two_stage_forward_only) continue;
                const bool cusp=n.dir!=d;
                const double rate=(d>0?p_.rate_forward_per_m:p_.rate_reverse_per_m)*p_.step_m;
                std::vector<double> ends;
                if(cusp) for(const double a:full) ends.push_back(a*amax);
                else for(const double a:ramps) {const double e=std::clamp(n.front+a*rate,-amax,amax);if(ends.empty() || std::abs(ends.back()-e)>1e-6) ends.push_back(e);}
                for(const double a1:ends) {
                    const double a0=cusp?a1:n.front;
                    control::RigState s=n.s;bool ok=true;double hitch_cost=0;
                    for(int k=1;k<=subs;++k) {
                        const double a=a0+(a1-a0)*(k-.5)/subs;
                        control::rig_step(s,d,a,p_.sub_m,m_,trailer_);
                        if(trailer_ && std::abs(s.hitch)>hitch_lim) {ok=false;break;}
                        hitch_cost+=std::abs(s.hitch)*p_.sub_m;
                        if((k%2==0 || k==subs) && !collision_free(s,m_,body_,trailer_,w_,margin)) {ok=false;break;}
                    }
                    if(!ok) continue;
                    const double g=n.g+p_.step_m*(d<0?p_.w_reverse:1)+(cusp && n.dir!=0?p_.w_switch:0)+p_.w_steer*std::abs(a1)/amax*p_.step_m
                                   +p_.w_dsteer*std::abs(a1-n.front)/amax+p_.w_hitch*hitch_cost;
                    const auto k=key(s,d);
                    const auto it=best.find(k);
                    if(it!=best.end() && nodes[std::size_t(it->second)].g<=g) continue;
                    nodes.push_back({s,a1,a0,d,g,g+p_.h_weight*heur(s),i});
                    best[k]=int(nodes.size()-1);
                    open.push({nodes.back().f,int(nodes.size()-1)});
                }
            }
        }
        out.ms=elapsed()*1000;
        if(goal_node<0) {if(out.why.empty()) out.why="no path";return out;}
        // Rebuild the points of each primitive from its parent, then the closed-loop tail.
        std::vector<int> chain;for(int k=goal_node;k>=0;k=nodes[std::size_t(k)].parent) chain.push_back(k);
        std::reverse(chain.begin(),chain.end());
        std::vector<PathPoint> pts;
        pts.push_back({start,start_front,0});
        for(std::size_t c=1;c<chain.size();++c) {
            const auto& nd=nodes[std::size_t(chain[c])];control::RigState s=nodes[std::size_t(chain[c-1])].s;
            for(int k=1;k<=subs;++k) {const double a=nd.front0+(nd.front-nd.front0)*(k-.5)/subs;control::rig_step(s,nd.dir,a,p_.sub_m,m_,trailer_);pts.push_back({s,a,nd.dir});}
        }
        for(const auto& p:tail) pts.push_back(p);
        // Segments split where the direction changes; each starts at the previous segment's end state.
        for(std::size_t k=1;k<pts.size();++k) {
            if(out.segments.empty() || out.segments.back().back().dir!=pts[k].dir) {
                out.segments.emplace_back();
                auto first=pts[k-1];first.dir=pts[k].dir;first.front=pts[k].front;
                out.segments.back().push_back(first);
            }
            out.segments.back().push_back(pts[k]);
        }
        out.ok=!out.segments.empty();
        if(!out.ok) out.why="empty path";
        return out;
    }

    double margin=.15;
private:
    const control::RigModel& m_;const YardPlannerSettings& p_;const YardWorld& w_;bool trailer_;const control::RigGains& g_;
    const std::vector<std::pair<double,double>>& steady_;const Bodies& body_;
};

} // namespace yard_detail

class YardPlanner {
public:
    explicit YardPlanner(const control::RigModel& model,const YardPlannerSettings& settings={})
        :m_(model),p_(settings),gains_(control::rig_gains(model,settings.gains)),body_(model) {
        for(int i=0;i<=400;++i) steady_.push_back(control::steady_turn((i-200)*.001,m_));
    }

    // Once per world and goal: the guides (the study's yards: 0.3-2.5 s).
    void prepare(std::shared_ptr<const YardWorld> world,const YardGoal& goal) {
        const auto t0=std::chrono::steady_clock::now();
        world_=std::move(world);goal_=goal;
        trailer_=goal.mode==YardMode::Park;
        const double ux=std::cos(goal.yaw_rad),uy=std::sin(goal.yaw_rad);
        if(trailer_) {
            const double a=m_.park_ref_behind_kingpin_m-m_.trailer_wheelbase_m;
            lead_={true,goal.x_m+a*ux,goal.y_m+a*uy,goal.yaw_rad};
        } else {
            const double a=m_.hitch_offset_m+p_.couple_fifth_wheel_ahead_m;
            lead_={false,goal.x_m+a*ux,goal.y_m+a*uy,goal.yaw_rad};
        }
        goal_depth_=0;goal_hitch_=0;
        if(!world_) {prepare_ms_=0;return;}
        // The rig standing at the goal (S40's check, research/yard_parking/report/mass_test.md): park and exit,
        // the trailer on the goal (its parking reference point on the goal point) with the tractor turned
        // about the kingpin by a hitch angle of 0, +-5, ... +-goal_hitch_check_rad; couple, the tractor with the
        // fifth wheel on the kingpin. Blocked at every angle (penetration() > 0): plan() fails at once.
        if(trailer_) {
            const double kx=goal.x_m+m_.park_ref_behind_kingpin_m*ux,ky=goal.y_m+m_.park_ref_behind_kingpin_m*uy;
            const int steps=int(std::floor(p_.goal_hitch_check_rad/(5*std::numbers::pi/180)+1e-9));
            goal_depth_=std::numeric_limits<double>::infinity();
            for(int k=0;k<=2*steps;++k) {
                const double b=(k%2?1:-1)*((k+1)/2)*5*std::numbers::pi/180,yaw=goal.yaw_rad+b;
                const double d=penetration({kx+m_.hitch_offset_m*std::cos(yaw),ky+m_.hitch_offset_m*std::sin(yaw),yaw,b},m_,true,*world_);
                if(d<goal_depth_) {goal_depth_=d;goal_hitch_=b;}
                if(d<=0) break;
            }
        } else goal_depth_=penetration({lead_.x,lead_.y,goal.yaw_rad,0},m_,false,*world_);
        if(goal_depth_>0) {   // plan() fails at once: no guides
            guide2d_={};guide_pose_={};
            prepare_ms_=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
            return;
        }
        guide2d_=yard_detail::guide_2d(world_->grid,lead_.x,lead_.y,p_.guide_clearance_m);
        const double o=m_.rear_point_behind_base_m;
        if(trailer_) guide_pose_=yard_detail::guide_pose(world_->grid,lead_.x,lead_.y,lead_.th,p_.pose_radius_trailer_m,m_.trailer_wheelbase_m+m_.trailer_front_m,
                                                         m_.trailer_rear_m-m_.trailer_wheelbase_m,m_.trailer_half_width_m,p_.guide_cap_m);
        else guide_pose_=yard_detail::guide_pose(world_->grid,lead_.x,lead_.y,lead_.th,p_.pose_radius_tractor_m,m_.front_m+o,m_.rear_m-o,m_.half_width_m,p_.guide_cap_m);
        prepare_ms_=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
    }
    bool prepared() const {return world_!=nullptr;}
    double prepare_ms() const {return prepare_ms_;}
    // prepare()'s goal check: the least penetration found (0: the goal can be stood on) and its hitch angle.
    double goal_depth() const {return goal_depth_;}
    double goal_hitch() const {return goal_hitch_;}
    const control::RigModel& model() const {return m_;}
    const YardPlannerSettings& settings() const {return p_;}
    const control::RigGains& gains() const {return gains_;}
    const YardWorld* world() const {return world_.get();}
    const YardGoal& goal() const {return goal_;}

    YardPlan plan(const YardStart& start,bool replan=false,std::uint64_t plan_id=0) const {
        YardPlan out;
        if(!world_) {out.why="not prepared";return out;}
        const auto s0=control::state_from_base(start.x_m,start.y_m,start.yaw_rad,trailer_?start.hitch_rad:0.0,m_);
        if(goal_depth_>0) {
            char text[160];
            if(trailer_) std::snprintf(text,sizeof text,"goal in collision (%.2f m deep at the least, hitch %.0f deg; every hitch within %.0f deg blocked)",
                                       goal_depth_,goal_hitch_*180/std::numbers::pi,p_.goal_hitch_check_rad*180/std::numbers::pi);
            else std::snprintf(text,sizeof text,"goal in collision (%.2f m deep)",goal_depth_);
            out.why=text;return out;
        }
        if(const double depth=penetration(s0,m_,trailer_,*world_);depth>0) {
            char text[80];std::snprintf(text,sizeof text,"start in collision (%.2f m deep)",depth);
            out.why=text;return out;
        }
        const auto t0=std::chrono::steady_clock::now();
        const auto elapsed=[&] {return std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count();};
        const double total=replan?std::min(p_.time_limit_s,p_.replan_time_limit_s):p_.time_limit_s;
        const double fine=replan?p_.fine_time_s/2:p_.fine_time_s;
        const double margin=replan?std::min(p_.margin_m,p_.replan_margin_m):p_.margin_m;
        // Far (the header): the lead body's 2D distance at the start.
        const auto lead0=trailer_?control::trailer_axle_pose(s0,m_):control::RigPose{s0.x,s0.y,s0.yaw};
        const double far_m=guide2d_.at(lead0.x,lead0.y);
        const bool far_goal=p_.two_stage && !replan && p_.coarse && far_m>p_.two_stage_from_m && far_m<1e5;
        const auto limited=[](const yard_detail::StageResult& q) {return q.why=="time limit" || q.why=="expansion limit";};
        auto r=search(s0,start.front_rad,0,p_.coarse?std::min(fine,total):total,p_.coarse?std::max(.5,total-fine):0,margin,out.stage);
        if(!r.ok && far_goal && limited(r) && p_.two_stage_extra_s>1) {
            const double until=elapsed()+p_.two_stage_extra_s;
            double wx=0,wy=0,wth=0;
            std::string why2;
            if(yard_detail::guide_waypoint(guide2d_,lead0.x,lead0.y,p_.two_stage_back_m,wx,wy,wth)) {
                yard_detail::Waypoint wp;wp.x=wx;wp.y=wy;wp.th=wth;wp.radius=p_.two_stage_radius_m;wp.yaw_tol=p_.two_stage_yaw_rad;
                wp.hitch_tol=p_.two_stage_hitch_rad;wp.back=p_.two_stage_back_m;
                YardPlannerSettings a_settings=p_;a_settings.time_limit_s=std::min(p_.two_stage_time_s,p_.two_stage_extra_s/2);
                if(p_.two_stage_coarse_a) {   // A on the coarse stage's grid (its cells, bins and heuristic weight)
                    a_settings.cell_m=p_.coarse_cell_m;a_settings.yaw_bin_rad=p_.coarse_bin_rad;a_settings.hitch_bin_rad=p_.coarse_bin_rad;a_settings.h_weight=p_.coarse_h_weight;
                }
                yard_detail::Search a_search(m_,a_settings,*world_,trailer_,gains_,steady_,body_);a_search.margin=margin;
                auto a=a_search.run(s0,start.front_rad,lead_,guide2d_,guide_pose_,0,&wp);
                r.ms+=a.ms;r.expansions+=a.expansions;
                if(a.ok) {
                    const auto& end=a.segments.back().back();
                    const double rest_b=std::max(.5,until-elapsed());
                    int stage_b=0;
                    auto b=search(end.s,end.front,end.dir<0?-1:1,std::min(fine,rest_b),std::max(.5,rest_b-fine),margin,stage_b);
                    r.ms+=b.ms;r.expansions+=b.expansions;r.cl_tries+=b.cl_tries;
                    if(b.ok) {
                        auto segs=std::move(a.segments);
                        for(std::size_t k=0;k<b.segments.size();++k) {
                            auto& seg=b.segments[k];
                            if(k==0 && !segs.empty() && !seg.empty() && segs.back().back().dir==seg.front().dir) segs.back().insert(segs.back().end(),seg.begin()+1,seg.end());
                            else segs.push_back(std::move(seg));
                        }
                        r.segments=std::move(segs);r.ok=true;r.why.clear();out.stage=3;
                    } else why2="from the waypoint: "+b.why;
                } else why2="to the waypoint: "+a.why;
            } else why2="no waypoint on the 2D guide";
            if(!r.ok) r.why+=" (two stages: "+why2+")";
        }
        out.ms=r.ms;out.expansions=r.expansions;out.cl_tries=r.cl_tries;
        if(!r.ok) {out.why=r.why;return out;}
        out.cusps=int(r.segments.size())-1;
        out.trajectory=to_trajectory(r.segments,plan_id);
        if(!out.trajectory.points.empty()) out.length_m=out.trajectory.points.back().s_m;
        out.ok=true;
        return out;
    }

    // The fine search for fine_s, then (coarse_s > 0, it ran out) the coarse one for coarse_s; stage 1 or 2.
    yard_detail::StageResult search(const control::RigState& s0,double front,int start_dir,double fine_s,double coarse_s,double margin,int& stage) const {
        YardPlannerSettings fine_settings=p_;
        fine_settings.time_limit_s=fine_s;
        yard_detail::Search fine_search(m_,fine_settings,*world_,trailer_,gains_,steady_,body_);fine_search.margin=margin;
        auto r=fine_search.run(s0,front,lead_,guide2d_,guide_pose_,start_dir);
        stage=1;
        if(!r.ok && coarse_s>0 && (r.why=="time limit" || r.why=="expansion limit")) {
            YardPlannerSettings coarse_settings=p_;
            coarse_settings.time_limit_s=coarse_s;
            coarse_settings.cell_m=p_.coarse_cell_m;coarse_settings.yaw_bin_rad=p_.coarse_bin_rad;coarse_settings.hitch_bin_rad=p_.coarse_bin_rad;
            coarse_settings.h_weight=p_.coarse_h_weight;
            yard_detail::Search coarse_search(m_,coarse_settings,*world_,trailer_,gains_,steady_,body_);coarse_search.margin=margin;
            auto q=coarse_search.run(s0,front,lead_,guide2d_,guide_pose_,start_dir);
            q.ms+=r.ms;q.expansions+=r.expansions;q.cl_tries+=r.cl_tries;
            r=std::move(q);stage=2;
        }
        return r;
    }

    // Deepest point of the exact body rectangles inside blocked space or the coupling boxes, m (0: none).
    static double penetration(const control::RigState& s,const control::RigModel& m,bool trailer,const YardWorld& w) {
        double worst=0;
        const auto scan=[&](double x,double y,double th,double ahead,double behind,double half) {
            const double c=std::cos(th),sn=std::sin(th);
            for(double a=-behind;a<=ahead+1e-9;a+=.25) for(double b=-half;b<=half+1e-9;b+=half/5)
                worst=std::max(worst,w.grid.penetration(x+a*c-b*sn,y+a*sn+b*c));
        };
        const auto base=control::base_pose(s,m);
        scan(base.x,base.y,base.yaw,m.front_m,m.rear_m,m.half_width_m);
        if(w.low) worst=std::max(worst,yard_box_overlap({base.x,base.y,base.yaw,m.front_m,m.rear_m,m.half_width_m},*w.low));
        if(w.nose) worst=std::max(worst,yard_box_overlap({base.x,base.y,base.yaw,m.front_m,-m.cab_back_m,m.half_width_m},*w.nose));
        if(trailer) {const auto k=control::kingpin_pose(s,m);scan(k.x,k.y,k.yaw,m.trailer_front_m,m.trailer_rear_m,m.trailer_half_width_m);}
        return worst;
    }

private:
    control::Trajectory to_trajectory(const std::vector<yard_detail::Segment>& segs,std::uint64_t plan_id) const {
        control::Trajectory t;
        t.source=trailer_?control::TrajectorySource::YardPark:control::TrajectorySource::YardCouple;
        t.plan_id=plan_id;t.stop_at_end=true;
        t.goal_kind=trailer_?control::TrajectoryGoal::TrailerSpot:control::TrajectoryGoal::Kingpin;
        t.goal_x_m=goal_.x_m;t.goal_y_m=goal_.y_m;t.goal_yaw_rad=control::wrap_angle(goal_.yaw_rad);
        if(trailer_) {t.tol_long_m=p_.park_tol_long_m;t.tol_lat_m=p_.park_tol_lat_m;t.tol_yaw_rad=p_.park_tol_yaw_rad;t.hitch_offset_m=m_.hitch_offset_m;t.trailer_wheelbase_m=m_.trailer_wheelbase_m;}
        else {t.tol_long_m=p_.couple_tol_long_m;t.tol_lat_m=p_.couple_tol_lat_m;t.tol_yaw_rad=p_.couple_tol_yaw_rad;}
        double s=0;bool have=false;double px=0,py=0;
        for(const auto& seg:segs) {
            const std::size_t begin=t.points.size();
            for(const auto& q:seg) {
                const auto b=control::base_pose(q.s,m_);
                if(have) s+=std::hypot(b.x-px,b.y-py);
                px=b.x;py=b.y;have=true;
                control::TrajectoryPoint p;
                p.s_m=s;p.x_m=b.x;p.y_m=b.y;p.yaw_rad=control::wrap_angle(b.yaw);
                p.hitch_rad=trailer_?control::wrap_angle(q.s.hitch):control::kTrajectoryNaN;
                p.steer_wheel_rad=q.front;p.curvature_per_m=m_.base_curvature(m_.curvature(q.front));
                p.direction=q.dir>0?1:-1;
                t.points.push_back(p);
            }
            // Speed: cruise, braking at a_stop to 0 at the segment's end.
            const int dir=t.points.back().direction;
            const double cruise=dir>0?p_.v_forward_mps:p_.v_reverse_mps,end_s=t.points.back().s_m;
            for(std::size_t k=begin;k<t.points.size();++k) {
                const double vs=std::sqrt(2*p_.a_stop_mps2*std::max(0.0,end_s-t.points[k].s_m));
                t.points[k].v_mps=std::min(cruise,vs);
                t.points[k].a_mps2=vs<cruise?-p_.a_stop_mps2:0.0;
            }
            t.points.back().v_mps=0;
        }
        return t;
    }

    control::RigModel m_;YardPlannerSettings p_;control::RigGains gains_;yard_detail::Bodies body_;
    std::vector<std::pair<double,double>> steady_;
    std::shared_ptr<const YardWorld> world_;YardGoal goal_;bool trailer_=true;yard_detail::LeadGoal lead_;
    yard_detail::Guide2d guide2d_;yard_detail::GuidePose guide_pose_;double prepare_ms_=0,goal_depth_=0,goal_hitch_=0;
};

} // namespace planning
