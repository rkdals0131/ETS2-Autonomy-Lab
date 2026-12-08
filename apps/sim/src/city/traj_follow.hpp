#pragma once
// The ego driven by an external trajectory (sim_city --traj-policy): the truck's drive axle follows
// points (t, x, y, v) in the ROS world. Along the trajectory the plant's acceleration request tracks
// the speed and the arc length the trajectory has at each time; across it the trajectory becomes the
// lane in use's offset reference (offset, heading, curvature against the lane at s), the same input
// LaneMerge gives the LCC MPC in a lane change.
#include "control/lane_merge.hpp"
#include "control/path_following.hpp"
#include <optional>
#include <vector>

namespace city {

class TrajFollow {
public:
    struct Point {double t,x,y,v;};
    struct Gains {
        double lag_s=.4;        // the plant's acceleration lag (city_sim.cpp's plant)
        double speed=1.5;       // 1/s on the speed error
        double position=.5;     // 1/s^2 on the arc length error
        double brake_max=8.1;   // m/s^2, the plant's full brake
        double hold=2.0;        // m/s^2 braking while the trajectory stands
    };
    // Replaces the trajectory with the points in increasing time (others dropped); with fewer than two the
    // previous trajectory stays. Past its last point the truck keeps to that point.
    void set(std::vector<Point> points);
    bool ready() const {return pts_.size()>=2;}
    void clear() {pts_.clear();s_.clear();v_.clear();lane_s_.clear();lane_d_.clear();}
    // The acceleration request at time t for the drive axle at (x, y) moving at v, within [-brake_max, accel_max].
    double accel(double t,double x,double y,double v,double accel_max);
    // The trajectory's points projected on a lane (once per frame, before reference()).
    void project(const LanePath& lane);
    // The offset reference at the lane's s; nullopt without projected points.
    std::optional<LaneMerge::Reference> reference(double s) const;
    // The last accel() call's references, for the episode log.
    struct Last {double v_ref=0,s_error=0,accel=0;} last;
    Gains gains;
private:
    std::vector<Point> pts_;std::vector<double> s_,v_;   // arc length and speed at each point
    std::vector<double> lane_s_,lane_d_;              // projected on the lane: s increasing
    double at_time(const std::vector<double>& values,double t) const;
    double slope(double s) const;
};

} // namespace city
