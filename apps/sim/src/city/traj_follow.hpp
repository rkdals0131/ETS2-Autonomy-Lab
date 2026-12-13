#pragma once
// The ego driven by an external trajectory (sim_city --traj-policy): the truck's drive axle follows
// points (t, x, y, v) in the ROS world. Along the trajectory the plant's acceleration request tracks
// the speed and the arc length the trajectory has at each time. The feed-forward is the slope of the trajectory's
// speed lag_s ahead; when the trajectory and the truck are both slower than start_speed it is instead the constant
// acceleration that covers the trajectory's own travel over the next preview_s (the window ends where the
// trajectory stands: less than stand_m left to travel). A trajectory whose end is less than hold_travel_m ahead of
// the truck stands, and holds a truck slower than hold_speed. Across it the trajectory is the lane in use's offset
// reference (control/traj_reference.hpp). Only the trajectory decides: no stop line, signal or destination of the
// planner reaches it.
#include "control/direct_control.hpp"
#include "control/lcc_mpc.hpp"
#include "control/traj_reference.hpp"
#include <optional>
#include <vector>

namespace city {

class TrajFollow {
public:
    struct Point {double t,x,y,v,yaw=0;};
    struct Gains {
        double lag_s=.4;        // the plant's acceleration lag (city_sim.cpp's plant)
        double speed=1.5;       // 1/s on the speed error
        double position=.5;     // 1/s^2 on the arc length error
        double brake_max=direct_brake_max_mps2;   // m/s^2, the plant's full brake
        double hold=2.0;        // m/s^2 braking while the trajectory stands
        double start_speed=.5;  // m/s, below this (trajectory and truck) the feed-forward covers the travel
        double preview_s=3.0;   // the starting feed-forward's window from now
        double stand_m=.1;      // less travel than this to the window's end: the trajectory stands from there
        double hold_travel_m=1.0;   // the trajectory stands: its end closer than this ahead of the truck
        double hold_speed=.5;       // m/s, the hold brakes a truck slower than this
    };
    // Replaces the trajectory with the points in increasing time (others dropped); with fewer than two the
    // previous trajectory stays. Past its last point the truck keeps to that point.
    void set(std::vector<Point> points);
    bool ready() const {return pts_.size()>=2;}
    void clear() {pts_.clear();s_.clear();v_.clear();d_.clear();lane_.clear();}
    // The acceleration request at time t for the drive axle at (x, y) moving at v, within [-brake_max, accel_max].
    double accel(double t,double x,double y,double v,double accel_max);
    // The trajectory's own travel (its speeds integrated) from its first point to time t; 0 before it, the
    // whole travel after its last point.
    double travel(double t) const;
    void lateral(double t,double x,double y,double yaw,LccMpc::Input& in) const;
    // The trajectory's points projected on a lane (once per frame, before reference()).
    void project(const LanePath& lane) {lane_.clear();if(!pts_.empty()) lane_.project(lane,pts_);}
    // The offset reference at the lane's s; nullopt without projected points.
    std::optional<LaneMerge::Reference> reference(double s) const {return lane_.reference(s);}
    // The last accel() call's references, for the episode log.
    struct Last {double v_ref=0,s_error=0,accel=0;} last;
    Gains gains;
private:
    std::vector<Point> pts_;std::vector<double> s_,v_,d_;   // arc length, speed and travel at each point
    TrajReference lane_;                              // projected on the lane
    double at_time(const std::vector<double>& values,double t) const;
    double start_accel(double t,double v_ref) const;
};

} // namespace city
