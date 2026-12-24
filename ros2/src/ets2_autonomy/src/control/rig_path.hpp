#pragma once
// The drive axle's path within the lane: the least lateral jerk that keeps the bodies of the tractor and of
// every trailer inside the lane's edges.
#include "path_following.hpp"
#include "rig_model.hpp"
#include <Eigen/Core>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <optional>
#include <vector>

namespace control {

struct RigPathSettings {
    double horizon_s=6,horizon_min_m=60,horizon_max_m=150;
    int nodes=90,iterations=8;
    double converged=1e-3;                    // relative change of the cost
    // Each value costs 1 per second of driving.
    double jerk_mps3=.5,steering_share=.5;    // lateral jerk; share of the steering's fastest rate
    double pull_m=.4,change_pull_m=.3;        // off the lane's centre, a lane change's line
    double tractor_over_m=.01,trailer_over_m=.05;       // over an edge
    double beside_m=.3;                       // out of the own lane, inside the edges
    double curvature_over=.01;
    double curvature_max=.17;                 // 1/m, at most what the wheels reach with room to correct
    double wheel_limit_rad=.63,radius_room_m=.9;
    double margin_m=.15;                      // the edges moved in
    double lateral_mps2=2,deceleration_mps2=1,acceleration_mps2=.5;   // the speed expected ahead
    double restart_m=.5,restart_rad=.1;       // the truck this far off its path: the path starts anew at the truck
};

class RigPath {
public:
    // Against the lane, as LaneMerge::Reference.
    struct Reference {double offset=0,heading=0,curvature=0;};
    // At a lane distance: the line to return to, the distance off it that costs 1 per second, the edges (left +)
    // and the tractor's where it has nearer ones; the own lane's where the edges lie beyond it.
    struct Wanted {Reference line;double pull_m=1,left=0,right=0,tractor_left=INFINITY,tractor_right=-INFINITY,lane_left=INFINITY,lane_right=-INFINITY;};
    struct Input {
        const LanePath* lane=nullptr;
        double s=0,offset=0,heading=0,curvature=0;   // the drive axle's no-slip point against the lane; its path's curvature
        double speed=0;
        bool trailer=false;double hitch=0;FollowingHitches following{};   // an unknown following angle: aligned
        RigModel rig;
        double length_m=NAN;                         // of the path; NaN: the settings' horizon at this speed
        std::function<Wanted(double)> wanted;        // none: the lane's centre and edges
    };
    explicit RigPath(RigPathSettings settings={}):settings_(settings) {}
    const RigPathSettings& settings() const {return settings_;}
    void reset() {path_={};}
    // False: no path from here; the last one stays.
    [[nodiscard]] bool update(const Input& in);
    // Nullopt off the path's stretch or on another lane. curvature: the path's less lane.curvature(s,window_m).
    std::optional<Reference> at(double s,const LanePath& lane,double window_m) const;
    std::optional<double> offset_at(double s,long long path_id,double start_s) const;
    double end_s() const {return path_.x.empty()?0:path_.s0+path_.ds*double(path_.x.size()-1);}
    // The largest distance of a body over the edges with the drive axle between two lane distances (negative: inside).
    double over_m(double from=-INFINITY,double to=INFINITY) const;

private:
    static constexpr int kMaxStates=3+int(kMaxRigTrailers);
    // Offset, heading against the lane, curvature, each trailer's articulation.
    using State=Eigen::Matrix<double,Eigen::Dynamic,1,0,kMaxStates,1>;
    using Square=Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,0,kMaxStates,kMaxStates>;
    struct Road {double x=0,y=0,heading=0,curvature=0;std::array<double,3> left{},right{};};   // edges: the tractor's, the trailers', the own lane's
    struct World {double x=0,y=0,yaw=0,curvature=0;};
    struct Path {
        std::vector<State> x;std::vector<double> u,over;std::vector<World> world;
        double s0=0,ds=1,start_s=0;long long path_id=0;
    };
    struct Problem;
    RigPathSettings settings_;
    Path path_;

    std::optional<State> state_at(double s,long long path_id,double start_s) const;
    bool carried(const LanePath::Local& here,const Input& in,State& x0) const;
};

} // namespace control
