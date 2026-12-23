#pragma once
// C5 trajectory (docs/42): one reference path of the base_link point (the ground point under the drive
// axle) with direction segments and an end condition. The yard planner (P2-11, sources yard_park,
// yard_couple and yard_exit, planning/yard_planner.hpp) and the learned planner produce it; drive_speed's maneuver
// mode follows it (control/yard_follow.hpp for the yard). No ROS here; the message conversion belongs
// to the node that publishes it.
//
// Field names and meanings are docs/42's tables. Defaults chosen here (docs/42 leaves them to this
// header):
//   TrajectoryPoint: t_s, hitch_rad, steer_wheel_rad and a_mps2 NaN ("not given"); s_m, x_m, y_m,
//     yaw_rad, curvature_per_m and v_mps 0; direction +1.
//   Trajectory: stamp_s NaN, source Rule (4, recording only, so a default-built trajectory is never
//     taken for a plan to drive), plan_id 0, no points (an empty trajectory cancels its source),
//     stop_at_end true, goal_kind None, the goal, its tolerances, hitch_offset_m and
//     trailer_wheelbase_m NaN.
//
// segments(): the points split where `direction` changes. A planner repeats the point of a change of
// direction: the last point of one segment (v_mps 0) and the first of the next stand at the same place
// (within 1 cm), each with its own direction and the next one's steer_wheel_rad.
//
// validate(): docs/42's rules, every violation as a sentence ("" when the trajectory is valid). An
// empty trajectory (a cancel) is valid. Checked:
//   - x_m, y_m, yaw_rad, s_m, v_mps finite; yaw_rad in [-pi, pi] (1e-9 tolerance); v_mps >= 0;
//     direction +1 or -1;
//   - s_m strictly increasing inside a segment. docs/42 says "same value not allowed"; the repeated
//     point of a change of direction is 0 m from the one before it, so across a segment boundary s_m
//     may stay equal (it must not decrease);
//   - the last point of every segment has v_mps 0, except the trajectory's last when stop_at_end is
//     false; the first point of a segment is within 1 cm of the previous segment's last point;
//   - consecutive points at most 1.0 m apart (base_link distance); t_s either NaN on every point or
//     finite on every point, then increasing by at most 0.5 s per point;
//   - a learned trajectory goes forward only;
//   - goal_kind other than None: goal_x_m, goal_y_m, goal_yaw_rad finite and the three tolerances
//     finite and > 0.
//   curvature_per_m, hitch_rad, steer_wheel_rad and a_mps2 are not checked (NaN is allowed where
//   docs/42 allows it; curvature has no "not given" value but docs/42 does not list it among the
//   values that must be finite).
//
// project(): the nearest point of one segment's polyline to (x, y), searched over the pieces between
// two point indices (a follower passes a window around its last index). The result interpolates the
// point values linearly (yaw the shorter way round) and gives the signed lateral offset of the query
// left of the projection's yaw_rad: the tractor's nose direction, also on a reverse segment, so the
// sign does not flip with the direction of travel. beyond_m says how far the query lies past the
// segment's last point (> 0) or before its first (< 0) along the direction of travel at that end.
#include "control/rig_model.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace control {

inline constexpr double kTrajectoryNaN=std::numeric_limits<double>::quiet_NaN();

// Angle wrapped to (-pi, pi].
inline double wrap_angle(double a) {
    if(!std::isfinite(a)) return a;
    a=std::remainder(a,2*std::numbers::pi);
    return a<=-std::numbers::pi?a+2*std::numbers::pi:a;
}

struct TrajectoryPoint {
    double t_s=kTrajectoryNaN;            // s since the trajectory's stamp; NaN without times (yard plans)
    double s_m=0;                         // base_link distance travelled since the first point (either direction)
    double x_m=0,y_m=0;                   // base_link, world
    double yaw_rad=0;                     // tractor nose direction (also when reversing)
    double hitch_rad=kTrajectoryNaN;      // tractor yaw - trailer yaw; NaN without a trailer or when unknown
    double curvature_per_m=0;             // base_link path, + where the front wheels turn left (either direction)
    double steer_wheel_rad=kTrajectoryNaN;// feed-forward front wheel angle, left +; NaN when not given
    double v_mps=0;                       // target speed magnitude (>= 0)
    double a_mps2=kTrajectoryNaN;         // target acceleration along the direction of travel; NaN when not given
    int direction=1;                      // +1 forward, -1 reverse
    FollowingHitches following_hitches{};
};

// YardExit (5, ets2_msgs 0.10.0 SOURCE_YARD_EXIT, S48): the yard session's plan out of the yard onto a lane
// (planning/yard_session.hpp); planned and driven as yard_park (the trailer on), only the source differs.
enum class TrajectorySource : std::uint8_t {YardPark=1,YardCouple=2,Learned=3,Rule=4,YardExit=5};
enum class TrajectoryGoal : std::uint8_t {None=0,TrailerSpot=1,Kingpin=2};

struct Trajectory {
    double stamp_s=kTrajectoryNaN;        // simulation time of planning (pause time, as the other topics)
    TrajectorySource source=TrajectorySource::Rule;
    std::uint64_t plan_id=0;
    std::vector<TrajectoryPoint> points;  // empty: cancels the source's trajectory
    bool stop_at_end=true;
    TrajectoryGoal goal_kind=TrajectoryGoal::None;
    double goal_x_m=kTrajectoryNaN,goal_y_m=kTrajectoryNaN,goal_yaw_rad=kTrajectoryNaN;
    double tol_long_m=kTrajectoryNaN,tol_lat_m=kTrajectoryNaN,tol_yaw_rad=kTrajectoryNaN;
    double hitch_offset_m=kTrajectoryNaN;     // c used by the plan; NaN without a trailer
    double trailer_wheelbase_m=kTrajectoryNaN;// L2 used by the plan; NaN without a trailer
    // The whole rig model of the plan, for a follower in the same process (the message carries only c and
    // L2); none: the follower's own model with the c and L2 above.
    std::optional<RigModel> model;
};

// Segments: runs of points with one direction.
inline std::vector<std::span<const TrajectoryPoint>> segments(const Trajectory& trajectory) {
    std::vector<std::span<const TrajectoryPoint>> out;
    const auto& p=trajectory.points;
    std::size_t begin=0;
    for(std::size_t i=1;i<=p.size();++i) {
        if(i==p.size() || p[i].direction!=p[i-1].direction) {
            if(i>begin) out.emplace_back(p.data()+begin,i-begin);
            begin=i;
        }
    }
    return out;
}

inline std::string validate(const Trajectory& trajectory) {
    std::vector<std::string> problems;
    const auto add=[&](const char* format,auto... args) {
        char text[256];
        std::snprintf(text,sizeof text,format,args...);
        problems.emplace_back(text);
    };
    const auto& p=trajectory.points;
    if(p.empty()) return {};
    constexpr double pi=std::numbers::pi;
    for(std::size_t i=0;i<p.size();++i) {
        const auto& q=p[i];
        if(!std::isfinite(q.x_m) || !std::isfinite(q.y_m) || !std::isfinite(q.yaw_rad) || !std::isfinite(q.s_m) || !std::isfinite(q.v_mps))
            add("point %zu: x_m, y_m, yaw_rad, s_m and v_mps must be finite",i);
        else if(std::abs(q.yaw_rad)>pi+1e-9) add("point %zu: yaw_rad %.4f is outside (-pi, pi]",i,q.yaw_rad);
        if(q.v_mps<0) add("point %zu: v_mps %.3f is negative",i,q.v_mps);
        if(q.direction!=1 && q.direction!=-1) add("point %zu: direction %d is not +1 or -1",i,q.direction);
        if(trajectory.source==TrajectorySource::Learned && q.direction!=1) add("point %zu: a learned trajectory goes forward only",i);
    }
    const bool timed=std::isfinite(p.front().t_s);
    for(std::size_t i=1;i<p.size();++i) {
        const auto& a=p[i-1];const auto& b=p[i];
        const bool boundary=a.direction!=b.direction;
        const double gap=std::hypot(b.x_m-a.x_m,b.y_m-a.y_m);
        if(gap>1.0+1e-9) add("points %zu-%zu: %.3f m apart (at most 1.0 m)",i-1,i,gap);
        if(boundary) {
            if(gap>.01) add("points %zu-%zu: a new segment starts %.3f m from the previous segment's end (at most 0.01 m)",i-1,i,gap);
            if(b.s_m<a.s_m) add("points %zu-%zu: s_m decreases across the segment boundary",i-1,i);
            if(a.v_mps!=0) add("point %zu: the last point of a segment must have v_mps 0 (%.3f)",i-1,a.v_mps);
        } else if(!(b.s_m>a.s_m)) add("points %zu-%zu: s_m does not increase (%.4f, %.4f)",i-1,i,a.s_m,b.s_m);
        if(std::isfinite(a.t_s)!=std::isfinite(b.t_s)) add("points %zu-%zu: t_s must be NaN on every point or on none",i-1,i);
        else if(timed && (!(b.t_s>a.t_s) || b.t_s-a.t_s>.5+1e-9)) add("points %zu-%zu: t_s step %.3f s (more than 0 and at most 0.5 s)",i-1,i,b.t_s-a.t_s);
    }
    if(trajectory.stop_at_end && p.back().v_mps!=0) add("point %zu: the last point must have v_mps 0 (stop_at_end)",p.size()-1);
    if(trajectory.goal_kind!=TrajectoryGoal::None) {
        if(!std::isfinite(trajectory.goal_x_m) || !std::isfinite(trajectory.goal_y_m) || !std::isfinite(trajectory.goal_yaw_rad))
            add("the goal needs finite goal_x_m, goal_y_m and goal_yaw_rad");
        if(!(trajectory.tol_long_m>0) || !(trajectory.tol_lat_m>0) || !(trajectory.tol_yaw_rad>0) || !std::isfinite(trajectory.tol_long_m)
           || !std::isfinite(trajectory.tol_lat_m) || !std::isfinite(trajectory.tol_yaw_rad))
            add("the goal needs finite positive tol_long_m, tol_lat_m and tol_yaw_rad");
    }
    if(problems.empty()) return {};
    std::string out;
    const std::size_t shown=std::min<std::size_t>(problems.size(),8);
    for(std::size_t i=0;i<shown;++i) {if(i) out+="; ";out+=problems[i];}
    if(problems.size()>shown) out+="; and "+std::to_string(problems.size()-shown)+" more";
    return out;
}

// The part of `driven` from point `from` to point `at` (one segment), then `next`, planned from point `at`.
inline Trajectory join(const Trajectory& driven,std::size_t from,std::size_t at,Trajectory next) {
    if(next.points.empty() || at>=driven.points.size() || from>=at) return next;
    std::vector<TrajectoryPoint> points(driven.points.begin()+std::ptrdiff_t(from),driven.points.begin()+std::ptrdiff_t(at)+1);
    const double start=points.front().s_m;
    for(auto& p:points) p.s_m-=start;
    const double length=points.back().s_m;
    const bool goes_on=next.points.front().direction==points.back().direction;
    if(goes_on) points.pop_back();
    else for(auto& p:points) p.v_mps=std::min(p.v_mps,std::sqrt(2*.4*(length-p.s_m)));
    for(auto& p:next.points) {p.s_m+=length;points.push_back(p);}
    next.points=std::move(points);
    return next;
}

struct TrajectoryProjection {
    std::size_t index=0;       // the piece from point index to index + 1 of the span (index 0, fraction 0 for a one-point span)
    double fraction=0;         // 0..1 along that piece
    double s_m=0;              // interpolated s
    double x_m=0,y_m=0,yaw_rad=0;      // the projection; yaw interpolated the shorter way
    double curvature_per_m=0,steer_wheel_rad=kTrajectoryNaN,hitch_rad=kTrajectoryNaN,v_mps=0; // interpolated (NaN if either end is NaN)
    double distance_m=0;       // query to the projection
    double lateral_m=0;        // query left (+) of the projection's yaw_rad (the nose direction, also when reversing)
    double beyond_m=0;         // along the travel direction: past the last point (> 0) or before the first (< 0); 0 between
    double remaining_m=0;      // s of the span's last point - s_m
};

// Nearest point of a segment's polyline to (x_m, y_m), over the pieces from point `first` to point
// `last` (both clamped to the span; the default `last` is the span's end). nullopt for an empty span.
inline std::optional<TrajectoryProjection> project(std::span<const TrajectoryPoint> segment,double x_m,double y_m,std::size_t first=0,
                                                   std::size_t last=std::numeric_limits<std::size_t>::max()) {
    if(segment.empty()) return std::nullopt;
    const auto n=segment.size();
    last=std::min(last,n-1);first=std::min(first,last);
    std::size_t best_i=first;double best_t=0,best_d=std::numeric_limits<double>::infinity();
    if(last==first) best_d=std::hypot(x_m-segment[first].x_m,y_m-segment[first].y_m);
    for(std::size_t i=first;i<last;++i) {
        const auto& a=segment[i];const auto& b=segment[i+1];
        const double dx=b.x_m-a.x_m,dy=b.y_m-a.y_m,l2=dx*dx+dy*dy;
        const double t=l2>0?std::clamp(((x_m-a.x_m)*dx+(y_m-a.y_m)*dy)/l2,0.0,1.0):0.0;
        const double d=std::hypot(x_m-a.x_m-t*dx,y_m-a.y_m-t*dy);
        if(d<best_d) {best_d=d;best_i=i;best_t=t;}
    }
    TrajectoryProjection r;
    const auto& a=segment[best_i];const auto& b=segment[std::min(best_i+1,n-1)];
    const auto mix=[&](double u,double v) {return u+(v-u)*best_t;};
    r.index=best_i;r.fraction=best_t;
    r.s_m=mix(a.s_m,b.s_m);r.x_m=mix(a.x_m,b.x_m);r.y_m=mix(a.y_m,b.y_m);
    r.yaw_rad=wrap_angle(a.yaw_rad+wrap_angle(b.yaw_rad-a.yaw_rad)*best_t);
    r.curvature_per_m=mix(a.curvature_per_m,b.curvature_per_m);
    r.steer_wheel_rad=mix(a.steer_wheel_rad,b.steer_wheel_rad);
    r.hitch_rad=mix(a.hitch_rad,b.hitch_rad);
    r.v_mps=mix(a.v_mps,b.v_mps);
    r.distance_m=best_d;
    r.lateral_m=-(x_m-r.x_m)*std::sin(r.yaw_rad)+(y_m-r.y_m)*std::cos(r.yaw_rad);
    r.remaining_m=segment[n-1].s_m-r.s_m;
    // Past either end: distance along the direction of travel there.
    const auto along=[&](const TrajectoryPoint& from,const TrajectoryPoint& to) {
        const double dx=to.x_m-from.x_m,dy=to.y_m-from.y_m,l=std::hypot(dx,dy);
        if(l>1e-9) return ((x_m-to.x_m)*dx+(y_m-to.y_m)*dy)/l;
        const double h=to.yaw_rad+(to.direction<0?std::numbers::pi:0.0);
        return (x_m-to.x_m)*std::cos(h)+(y_m-to.y_m)*std::sin(h);
    };
    if(n==1) r.beyond_m=along(segment[0],segment[0]);
    else if(last==n-1 && best_i==n-2 && best_t>=1) r.beyond_m=std::max(0.0,along(segment[n-2],segment[n-1]));
    else if(first==0 && best_i==0 && best_t<=0) r.beyond_m=std::min(0.0,-along(segment[1],segment[0]));
    return r;
}

} // namespace control
