#pragma once
// Yard path planner: reverse parking of the tractor-semitrailer at a company spot and reversing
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
// 50 deg (a replan from beyond it may go up to its start + 5 deg; reversing never beyond
// reverse_hitch_limit_rad, 3 deg inside the maneuver's kReverseHitchLimitRad, so a start beyond it moves
// forward first, and a failed plan from there says so). Cost: distance (reverse 1.5x), 8 m
// per change of direction, steering size and change, hitch angle. Heuristic (weight 2): the larger of a
// 2D shortest distance of the lead body's reference point (trailer no-slip point, or P without a trailer;
// 0.5 m cells, clearance 0.8 m) and a shortest distance on an (x, y, yaw) grid of the lead body as a car
// of radius 16 m (8 m without a trailer), capped at 90 m. Two stages: this fine search for fine_time_s
// (3 s; replans half), then, when it ran out of time or expansions, a coarse one (1 m, 10 deg, 10 deg,
// weight 3) for the rest of time_limit_s (20 s; replans replan_time_limit_s, 8 s).
// Far goals: when both stages ran out and the lead body's 2D distance at the start is over
// two_stage_from_m (70 m), two more stages get two_stage_extra_s (10 s) beyond time_limit_s (the plan up
// to 30 s then; the one-stage plans are untouched):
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
// Cheapest goal (cheapest_goal_couple, cheapest_goal_park; else the first one found ends the search):
// closed-loop paths are costed as primitives are, and the search goes on until the least f reaches the
// cheapest's cost or goal_extra_ratio x the expansions to the first (at least goal_extra_min) or
// goal_extra_s more were spent. Reverse turn limit (reverse_turn_max_couple_rad, 180 deg; parking none):
// the tractor's heading changes while reversing, summed since the last forward move of at least
// reverse_turn_reset_m (5 m, about its least turning radius), stay within it: with changes of direction
// any heading is reached by turning at most 180 deg one way or the other.
// Collision: circles over the bodies against the clearance field; where a circle touches, the exact body
// rectangles (outline points every 0.25 m and rows inside, rect_clear) decide. Margin 0.15 m (replans
// 0.05 m). Coupling: the target trailer's boxes (yard_map.hpp) by a separating axis test.
// Checks before the search: the start's body rectangles inside blocked space
// (penetration() > 0) fail at once "start in collision (D m deep)"; prepare() puts the rig on the goal
// (parking: the trailer on the spot, the tractor at every hitch angle within goal_hitch_check_rad, 50 deg,
// in 5 deg steps; coupling: the tractor on the kingpin), and blocked at all of them plan() fails at once
// "goal in collision (D m deep ...)" instead of searching until the time limit.
//
// Goal points: parking puts the trailer's parking reference point (park_ref_behind_kingpin_m behind the
// kingpin) on the spot point with the trailer along the spot's yaw: the planner aims the trailer's
// no-slip point park_ref - L2 ahead of the spot. Coupling puts the fifth wheel on the kingpin
// (couple_fifth_wheel_ahead_m before it; the game attached at 0.55 m ahead, so the maneuver may
// stop short) with the tractor along the trailer's yaw.
//
// Trajectory (C5): base_link points every sub_m of travel; segments split at changes of direction (the
// point repeated with the next direction and its first front angle); hitch_rad the plan's hitch (NaN when
// coupling); steer_wheel_rad the plan's front angle; curvature_per_m base_link's path curvature;
// v_mps min(cruise, sqrt(2 a_stop remaining)) with 0 at every segment end, a_mps2 -a_stop where that
// braking part applies (else 0); t_s NaN. Goal fields: trailer_spot (spot point and yaw) with
// 1.2 m, 1.2 m, 10 deg as a box, or kingpin with 0.5 m, 0.25 m, 5 deg (assumed: only the 0.55 m attach
// was measured); hitch_offset_m and trailer_wheelbase_m the model's when parking, NaN coupling.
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
struct YardStart {
    double x_m=0,y_m=0,yaw_rad=0,hitch_rad=0,front_rad=0;
    control::FollowingHitches following_hitches{};
};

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
    double reverse_hitch_limit_rad=control::kReverseHitchLimitRad-3*std::numbers::pi/180;   // every reversing state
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
    bool cheapest_goal_couple=true,cheapest_goal_park=false;
    double goal_extra_ratio=3,goal_extra_s=1;int goal_extra_min=5000;
    double reverse_turn_max_couple_rad=std::numbers::pi,reverse_turn_max_park_rad=std::numeric_limits<double>::infinity(),reverse_turn_reset_m=5;
    double pose_radius_trailer_m=16,pose_radius_tractor_m=8;
    double guide_clearance_m=.8,guide_cap_m=90;
    // Trajectory speeds and goal tolerances.
    double v_forward_mps=1.5,v_reverse_mps=1.0,a_stop_mps2=.4;
    double park_tol_long_m=1.2,park_tol_lat_m=1.2,park_tol_yaw_rad=10*std::numbers::pi/180;
    double couple_tol_long_m=.5,couple_tol_lat_m=.25,couple_tol_yaw_rad=5*std::numbers::pi/180;
    double couple_fifth_wheel_ahead_m=0;
    double goal_hitch_check_rad=50*std::numbers::pi/180;   // prepare()'s goal check (the header)
    // Far goals in two stages (the header).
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
    Circles tractor;
    std::vector<std::pair<Circles,Circles>> trailers;
    explicit Bodies(const control::RigModel& m):tractor(cover(-m.rear_m,m.front_m,m.half_width_m,6)) {
        for(std::size_t i=0;i<m.trailer_count();++i) {
            const auto link=m.trailer_link(i);
            const auto& chassis=link.chassis;
            trailers.emplace_back(cover(-link.rear_m,link.front_m,link.half_width_m,12),
                                  chassis.half_width_m>0?cover(-chassis.rear_m,chassis.front_m,chassis.half_width_m,12):Circles{});
        }
    }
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
    ok=true;
    if(trailer) {
        control::visit_trailers(s,m,[&](std::size_t i,const control::RigPose& k,const control::TrailerLink& link) {
            const double c2=std::cos(k.yaw),s2=std::sin(k.yaw);
            const auto clear=[&](const Circles& circles,double front,double rear,double half) {
                return std::all_of(circles.off.begin(),circles.off.end(),[&](double o) {
                    return w.grid.clearance(k.x+o*c2,k.y+o*s2)>=circles.r+margin;
                }) || rect_clear(w.grid,k.x,k.y,k.yaw,front,rear,half,margin,.25);
            };
            const auto& [body,chassis]=b.trailers[i];
            ok=clear(body,link.front_m,link.rear_m,link.half_width_m) &&
               clear(chassis,link.chassis.front_m,link.chassis.rear_m,link.chassis.half_width_m);
            return ok;
        });
    }
    return ok;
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
Guide2d guide_2d(const YardGrid& f,double gx,double gy,double min_clear);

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
GuidePose guide_pose(const YardGrid& f,double gx,double gy,double gth,double radius,double ahead,double behind,double half,double cap);

// The far goals' waypoint (the header): down the 2D guide from (x, y) (8 neighbours, the lowest each
// step; a start cell off the guide: the lowest guide cell within 3 m) to the first cell within `back` of
// the lead goal; heading along the path over its last 6 m. False when the descent stops or is shorter.
bool guide_waypoint(const Guide2d& H,double x,double y,double back,double& wx,double& wy,double& wth);

// Shortest CSC Dubins path (LSL, RSR, LSR, RSL; Shkel and Lumelsky 2001) of radius R, sampled every ds
// as {x, y, heading, curvature}; false if none or the sampled end misses the goal by over 2 cm.
bool dubins(const control::RigPose& a,const control::RigPose& b,double R,double ds,std::vector<std::array<double,4>>& out);

struct PathPoint {control::RigState s;double front=0;int dir=0;};
using Segment=std::vector<PathPoint>;
struct RefPoint {double x,y,th,front;control::RigState articulation;};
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
           const std::vector<std::pair<control::RigState,double>>& steady,const Bodies& bodies)
        :m_(m),p_(p),w_(w),trailer_(trailer),g_(g),steady_(steady),body_(bodies) {}

    control::RigPose lead(const control::RigState& s) const {return trailer_?control::trailer_axle_pose(s,m_):control::RigPose{s.x,s.y,s.yaw};}

    std::pair<control::RigState,double> steady(double k) const;

    bool entry_ref(const control::RigPose& from,const LeadGoal& goal,double R,double pre,std::vector<RefPoint>& ref,double max_len,int d,bool tail_reference) const;

    bool follow(control::RigState s,double front,const std::vector<RefPoint>& ref,const LeadGoal& goal,Segment& out,bool cusp,int d) const;

    // The path follower on the planning model along the straight line through the goal.
    bool line(control::RigState s,double front,int d,const LeadGoal& goal,Segment& out,bool cusp) const;

    // start_dir: the direction the rig moves in at the start (0 standing; stage B: stage A's, +1, so that going
    // on forward is no change of direction). wp: stage A (to the waypoint, no closed-loop goal; forward only
    // with two_stage_forward_only).
    StageResult run(const control::RigState& start,double start_front,const LeadGoal& goal,const Guide2d& H,const GuidePose& P,
                    int start_dir=0,const Waypoint* wp=nullptr) const;

    double margin=.15;
private:
    const control::RigModel& m_;const YardPlannerSettings& p_;const YardWorld& w_;bool trailer_;const control::RigGains& g_;
    const std::vector<std::pair<control::RigState,double>>& steady_;const Bodies& body_;
};

} // namespace yard_detail

class YardPlanner {
public:
    explicit YardPlanner(const control::RigModel& model,const YardPlannerSettings& settings={})
        :m_(model),p_(settings),gains_(control::rig_gains(model,settings.gains)),body_(model) {
        for(int i=0;i<=400;++i) steady_.push_back(control::steady_chain((i-200)*.001,m_));
    }

    // Once per world and goal: the guides (the study's yards: 0.3-2.5 s).
    void prepare(std::shared_ptr<const YardWorld> world,const YardGoal& goal);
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

    YardPlan plan(const YardStart& start,bool replan=false,std::uint64_t plan_id=0) const;

    // The fine search for fine_s, then (coarse_s > 0, it ran out) the coarse one for coarse_s; stage 1 or 2.
    yard_detail::StageResult search(const control::RigState& s0,double front,int start_dir,double fine_s,double coarse_s,double margin,int& stage) const;

    // Deepest point of the exact body rectangles inside blocked space or the coupling boxes, m (0: none).
    static double penetration(const control::RigState& s,const control::RigModel& m,bool trailer,const YardWorld& w);

private:
    control::Trajectory to_trajectory(const std::vector<yard_detail::Segment>& segs,std::uint64_t plan_id) const;

    control::RigModel m_;YardPlannerSettings p_;control::RigGains gains_;yard_detail::Bodies body_;
    std::vector<std::pair<control::RigState,double>> steady_;
    std::shared_ptr<const YardWorld> world_;YardGoal goal_;bool trailer_=true;yard_detail::LeadGoal lead_;
    yard_detail::Guide2d guide2d_;yard_detail::GuidePose guide_pose_;double prepare_ms_=0,goal_depth_=0,goal_hitch_=0;
};

} // namespace planning
