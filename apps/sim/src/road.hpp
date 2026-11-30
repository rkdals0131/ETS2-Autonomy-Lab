#pragma once
// A synthetic divided road, one direction, 1 to 4 lanes on the game map's 4.5 m lane grid, built
// from a reference line (the centre of the rightmost lane, lane 0) as straights, clothoids and
// gentle arcs. Positions are Frenet (s along the reference line, d to its left, ROS world: left
// positive); lane k's centre is d = 4.5 k. The lanes the decision layer sees are the repo's own
// LanePath polylines (1.5 m points, as the map provider writes them), cut as rolling windows like
// the provider's follow files.
#include "control/path_following.hpp"
#include <array>
#include <cstdint>
#include <vector>

namespace sim {

constexpr double lane_width=4.5;
constexpr double lane_point_step=1.5;

struct RoadSpec {
    int lanes=3;
    double length_m=30000;
    bool curves=true;            // gentle arcs (R 900-3000 m) with 150 m clothoids, else straight
    uint64_t seed=0;             // the curve layout
};

class Road {
public:
    explicit Road(const RoadSpec& spec);
    int lanes() const {return lanes_;}
    double length() const {return length_;}
    struct Pose {double x,y,heading,curvature;};
    Pose ref(double s) const;                        // the reference line at s (clamped to the road)
    std::array<double,2> point(double s,double d) const;
    // Frenet (s, d) of a world point, Newton steps from s_guess (the point is near the road).
    std::array<double,2> frenet(double x,double y,double s_guess) const;
    static double center(int lane) {return lane*lane_width;}
    double right_edge() const {return -lane_width/2;}
    double left_edge() const {return (lanes_-.5)*lane_width;}
    // Lane k from s0 to s1 (reference arc length) as a LanePath of 1.5 m points; start_s is s0's
    // grid point so the window's s is comparable between rebuilds.
    LanePath window(int lane,double s0,double s1) const;
private:
    static constexpr double step_=.5;
    int lanes_;
    double length_;
    std::vector<double> x_,y_,h_,k_;
};

} // namespace sim
