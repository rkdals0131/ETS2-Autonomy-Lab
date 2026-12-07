#pragma once
// Whether to stop for an obstacle on the followed lane that the LiDAR sees and no GT vehicle
// explains (perception/occupancy.hpp through the occupancy node: World::blocked_m, from the truck's
// pose along the lane to where the front bumper would be when the rig's swept body first meets it;
// inf clear, NaN without LiDAR). A function of the world model, the settings, the low-speed zones and
// the previous tick's decision, as barrier_stop.hpp. No ROS here.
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
// Acting on it (acts; else the stop is shown and logged only, shown_why says why): with zones_only, the
// obstacle's place in a low-speed zone (low_speed_zone.hpp), the truck at most max_speed_mps and the
// line reachable at max_decel_mps2 (signal_stop.hpp's stop_decel_mps2 with stop_margin_m). Checked every
// tick until it acts; once acting it acts until the stop ends.
// The driver's throttle (World::driver_throttle) ends a stop at once and releases its obstacle
// (released): no stop for a candidate up to the obstacle (its farthest first point plus still_m) until
// the front bumper is past that, or the truck stood (below stand_mps) and moves again (above move_mps).
// A stop that would start with the throttle down starts released.
// On another lane file (path_id) the obstacle keeps its place in plan view: projected onto the new
// lane, dropped when that lane passes farther than rejoin_m from it. A candidate starts again.
// Without a lane file this tick the decision stays as it was.
#include "planning/low_speed_zone.hpp"
#include "planning/signal_stop.hpp"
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
    // Where it acts (the header). max_speed_mps: an obstacle seen 41 m ahead of the reference point (as the
    // port entrance's was) leaves room for confirm_s plus 0.4 s of LiDAR, occupancy and planner ticks, then
    // drive_speed's 1.5 m/s^2 stop ramp to its stop_margin_m before a line line_before_m short of it, up to
    // 8.5 m/s.
    bool zones_only=true;
    double max_speed_mps=30/3.6,max_decel_mps2=2.5,stop_margin_m=2;
    double stand_mps=.1,move_mps=.5;
};

struct ObstacleStopDecision {
    bool stop=false;
    double s=NAN;                    // the stop line (provider arc length)
    double distance_m=NAN;           // front bumper to the stop line
    double obstacle_s=NAN,far_s=NAN; // the nearest and the farthest first blocked point of the stop
    double obstacle_m=NAN;           // front bumper to obstacle_s
    std::string reason;              // while stopping: why; "" otherwise
    std::string ended;               // the tick a stop ended: why
    // While stopping: whether it acts on the stop, the zone it is in (acting), why it is shown only (not acting).
    bool acts=false;std::string zone,shown_why;
    // The candidate: blocked on every tick since `since`, its first points within [lo, hi].
    double since=NAN,lo=NAN,hi=NAN;
    // The stop's start, its last tick seeing the lane blocked at or before the obstacle, the first
    // of the ticks with LiDAR since that did not (NaN: none), and the last tick with LiDAR.
    double started=NAN,seen=NAN,clear_since=NAN,lidar_seen=NAN;
    // obstacle_s's lane file and its place (ROS world).
    long long path_id=0;double x=NAN,y=NAN;
    // Released by the driver's throttle: up to released_s (provider s, the obstacle's farthest first point
    // plus still_m) on the lane, its place (ROS world), whether the truck stood since; released_ended: the
    // tick the release ended, why.
    bool released=false,stood=false;double released_s=NAN,released_x=NAN,released_y=NAN;
    std::string released_ended;
};

inline ObstacleStopDecision obstacle_stop(const World& w,const ObstacleStopSettings& s,const ObstacleStopDecision& previous,const ZoneMap& zones={}) {
    ObstacleStopDecision out=previous;
    out.reason.clear();out.ended.clear();out.released_ended.clear();out.distance_m=out.obstacle_m=NAN;
    if(!w.lane) return out;
    const auto& lane=*w.lane;
    // A stop's end keeps the candidate (a farther obstacle may be one already) and the release.
    const auto end=[&out](std::string why) {
        ObstacleStopDecision next;
        next.ended=std::move(why);next.lidar_seen=out.lidar_seen;next.path_id=out.path_id;
        next.since=out.since;next.lo=out.lo;next.hi=out.hi;
        next.released=out.released;next.stood=out.stood;next.released_s=out.released_s;next.released_x=out.released_x;next.released_y=out.released_y;
        out=std::move(next);
    };
    const auto place=[&](double at) {
        const auto p=lane.at(at-lane.start_s);
        out.x=p.x;out.y=p.y;out.path_id=lane.path_id;
    };
    const auto release=[&](double farthest) {
        out.released=true;out.stood=false;out.released_s=farthest+s.still_m;
        const auto p=lane.at(farthest-lane.start_s);
        out.released_x=p.x;out.released_y=p.y;
    };
    const auto unrelease=[&out](std::string why) {out.released=false;out.stood=false;out.released_s=out.released_x=out.released_y=NAN;out.released_ended=std::move(why);};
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
        if(out.released) {
            const auto p=lane.project(out.released_x,out.released_y);
            if(p.d>s.rejoin_m) unrelease("the released obstacle is not on the new lane");
            else out.released_s=lane.start_s+p.s+s.still_m;
        }
        out.path_id=lane.path_id;
    }
    const double t=w.t,front=w.path_s+w.gap_front_m,b=w.blocked_m,v=std::max(0.0,w.speed);
    if(out.released) {
        if(front>out.released_s) unrelease("the front bumper is past the released obstacle");
        else if(v<s.stand_mps) out.stood=true;
        else if(out.stood && v>s.move_mps) unrelease("the truck stopped and moves again");
    }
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
        if(w.driver_throttle) {const double farthest=out.far_s;end("the driver's throttle");release(farthest);}
        else if(front>out.far_s+s.still_m) end("the front bumper is past the obstacle");
        else if(!lidar && t-out.lidar_seen>=s.unknown_s) {
            std::snprintf(text,sizeof text,"no LiDAR for %.1f s",t-out.lidar_seen);end(text);
        } else if(std::isfinite(out.clear_since) && t-out.clear_since>=s.clear_s) {
            std::snprintf(text,sizeof text,"the lane clear for %.1f s",t-out.clear_since);end(text);
        }
    }
    if(!out.stop && std::isfinite(out.since) && t-out.since>=s.confirm_s && !(out.released && out.lo<=out.released_s)) {
        if(w.driver_throttle) release(out.hi);
        else {
            out.stop=true;out.started=out.seen=t;out.clear_since=NAN;out.acts=false;
            out.obstacle_s=out.lo;out.far_s=out.hi;place(out.lo);
        }
    }
    if(out.stop) {
        out.s=out.obstacle_s-s.line_before_m;out.distance_m=out.s-front;out.obstacle_m=out.obstacle_s-front;
        out.reason="obstacle on the lane";
        if(!out.acts) {
            const auto zone=zone_at(zones,zones.path_id==lane.path_id?out.obstacle_s:NAN,out.x,out.y);
            const double decel=stop_decel_mps2(v,out.distance_m,s.stop_margin_m);
            out.zone=zone?zone.what:"";
            if(s.zones_only && !zone) out.shown_why="outside the low-speed zones";
            else if(v>s.max_speed_mps) {std::snprintf(text,sizeof text,"%.0f km/h, above %.0f km/h",v*3.6,s.max_speed_mps*3.6);out.shown_why=text;}
            else if(!(decel<=s.max_decel_mps2)) {std::snprintf(text,sizeof text,"needs %.1f m/s^2, above %.1f",decel,s.max_decel_mps2);out.shown_why=text;}
            else {out.acts=true;out.shown_why.clear();}
        }
    } else {out.acts=false;out.zone.clear();out.shown_why.clear();}
    return out;
}

} // namespace planning
