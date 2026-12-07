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

ObstacleStopDecision obstacle_stop(const World& w,const ObstacleStopSettings& s,const ObstacleStopDecision& previous,const ZoneMap& zones={});

} // namespace planning
