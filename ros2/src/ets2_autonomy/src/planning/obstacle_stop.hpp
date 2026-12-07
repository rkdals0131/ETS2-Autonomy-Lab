#pragma once
// Whether to stop for an obstacle on the followed lane that the LiDAR sees and no GT vehicle
// explains (perception/occupancy.hpp through the occupancy node: World::blocked_m, from the truck's
// pose along the lane to the first such point; inf clear, NaN without LiDAR). A function of the
// world model, the settings and the previous tick's decision, as barrier_stop.hpp. No ROS here.
//
// The first blocked point's place on the lane (provider arc length: path_s + blocked_m) is what is
// judged, so that a thing standing on the lane is told from returns that keep their distance ahead
// of the moving truck and from stray points that come and go:
//   a candidate: the lane blocked ahead of the front bumper (bumper_m behind it counts) on every tick,
//     its first points within still_m of each other; any other tick ends it;
//   a stop: a candidate that lasts confirm_s. The stop line is line_before_m before the nearest first
//     point seen since (drive_speed stops the front bumper its stop_margin_m before the line); a
//     nearer first point moves the line nearer at once.
//   The stop holds while a tick with LiDAR sees the lane blocked at or before the obstacle (its
//   farthest first point plus still_m). It ends after clear_s of ticks with LiDAR that do not (a tick
//   without LiDAR restarts that count), after unknown_s without LiDAR, or once the front bumper is
//   still_m past the obstacle.
// On another lane file (path_id) the obstacle keeps its place in plan view: projected onto the new
// lane, dropped when that lane passes farther than rejoin_m from it. A candidate starts again.
// Without a lane file this tick the decision stays as it was.
#include "planning/world.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>

namespace planning {

struct ObstacleStopSettings {
    double confirm_s=1,still_m=3,line_before_m=3;
    double clear_s=2,unknown_s=3;
    double bumper_m=1,rejoin_m=3;
};

struct ObstacleStopDecision {
    bool stop=false;
    double s=NAN;                    // the stop line (provider arc length)
    double distance_m=NAN;           // front bumper to the stop line
    double obstacle_s=NAN,far_s=NAN; // the nearest and the farthest first blocked point of the stop
    double obstacle_m=NAN;           // front bumper to obstacle_s
    std::string reason;              // while stopping: why; "" otherwise
    std::string ended;               // the tick a stop ended: why
    // The candidate: blocked on every tick since `since`, its first points within [lo, hi].
    double since=NAN,lo=NAN,hi=NAN;
    // The stop's start, its last tick seeing the lane blocked at or before the obstacle, the first
    // of the ticks with LiDAR since that did not (NaN: none), and the last tick with LiDAR.
    double started=NAN,seen=NAN,clear_since=NAN,lidar_seen=NAN;
    // obstacle_s's lane file and its place (ROS world).
    long long path_id=0;double x=NAN,y=NAN;
};

inline ObstacleStopDecision obstacle_stop(const World& w,const ObstacleStopSettings& s,const ObstacleStopDecision& previous) {
    ObstacleStopDecision out=previous;
    out.reason.clear();out.ended.clear();out.distance_m=out.obstacle_m=NAN;
    if(!w.lane) return out;
    const auto& lane=*w.lane;
    // A stop's end keeps the candidate (a farther obstacle may be one already).
    const auto end=[&out](std::string why) {
        ObstacleStopDecision next;
        next.ended=std::move(why);next.lidar_seen=out.lidar_seen;next.path_id=out.path_id;
        next.since=out.since;next.lo=out.lo;next.hi=out.hi;
        out=std::move(next);
    };
    const auto place=[&](double at) {
        const auto p=lane.at(at-lane.start_s);
        out.x=p.x;out.y=p.y;out.path_id=lane.path_id;
    };
    if(out.path_id!=lane.path_id) {
        out.since=NAN;
        if(out.stop) {
            const auto p=lane.project(out.x,out.y);
            if(p.d>s.rejoin_m) end("the obstacle is not on the new lane");
            else {
                const double shift=lane.start_s+p.s-out.obstacle_s;
                out.obstacle_s+=shift;out.far_s+=shift;out.path_id=lane.path_id;
            }
        }
        out.path_id=lane.path_id;
    }
    const double t=w.t,front=w.path_s+w.gap_front_m,b=w.blocked_m;
    const bool lidar=!std::isnan(b);
    if(lidar) out.lidar_seen=t;
    const double at=std::isfinite(b)?w.path_s+b:NAN;
    const bool ahead=std::isfinite(at) && at>=front-s.bumper_m;
    if(!ahead) out.since=NAN;
    else if(std::isfinite(out.since) && std::max(out.hi,at)-std::min(out.lo,at)<=s.still_m) {out.lo=std::min(out.lo,at);out.hi=std::max(out.hi,at);}
    else {out.since=t;out.lo=out.hi=at;}
    char text[160];
    if(out.stop) {
        const bool there=ahead && at<=out.far_s+s.still_m;
        if(there) {
            out.seen=t;out.clear_since=NAN;
            if(at<out.obstacle_s) {out.obstacle_s=at;place(at);}
        } else if(!lidar) out.clear_since=NAN;
        else if(std::isnan(out.clear_since)) out.clear_since=t;
        if(front>out.far_s+s.still_m) end("the front bumper is past the obstacle");
        else if(!lidar && t-out.lidar_seen>=s.unknown_s) {
            std::snprintf(text,sizeof text,"no LiDAR for %.1f s",t-out.lidar_seen);end(text);
        } else if(std::isfinite(out.clear_since) && t-out.clear_since>=s.clear_s) {
            std::snprintf(text,sizeof text,"the lane clear for %.1f s",t-out.clear_since);end(text);
        }
    }
    if(!out.stop && std::isfinite(out.since) && t-out.since>=s.confirm_s) {
        out.stop=true;out.started=out.seen=t;out.clear_since=NAN;
        out.obstacle_s=out.lo;out.far_s=out.hi;place(out.lo);
    }
    if(out.stop) {
        out.s=out.obstacle_s-s.line_before_m;out.distance_m=out.s-front;out.obstacle_m=out.obstacle_s-front;
        out.reason="obstacle on the lane";
    }
    return out;
}

} // namespace planning
