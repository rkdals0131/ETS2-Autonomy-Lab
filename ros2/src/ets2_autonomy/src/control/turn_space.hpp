#pragma once
// The space beside the followed lane that a turn through a junction may use: the junction's lanes, on the outer
// side of the turn and for the tractor at most beside_m of them, less the vehicles standing there.
#include "junction_geometry.hpp"
#include "path_following.hpp"
#include <algorithm>
#include <cstdint>
#include <optional>
#include <vector>

namespace control {

struct StandingVehicle {
    std::uint64_t id=0;double x=0,y=0,yaw=0,length=0,width=0;
    bool operator==(const StandingVehicle&) const=default;
};

struct TurnSpaceSettings {
    double before_m=15,after_m=12;    // from this far before the turn's onset to this far after its end
    double step_m=.5;
    double reach_m=6;                 // beside the lane's edge
    double beside_m=1;                // over the lane's edge
    double standing_margin_m=.3;
    junction_geometry::Settings geometry;
};

class TurnSpace {
public:
    // From the lane's middle, left +: the trailers' and the tractor's.
    struct Edges {
        double left=0,right=0,tractor_left=0,tractor_right=0;
        Edges widest(const Edges& o) const {
            return {std::max(left,o.left),std::min(right,o.right),std::max(tractor_left,o.tractor_left),std::min(tractor_right,o.tractor_right)};
        }
    };
    // None: the lane has no turn this tight between the lane distances s and s_end.
    static std::optional<TurnSpace> of(const LanePath& lane,double s,double s_end,std::vector<junction_geometry::Band> bands,
                                       const TurnSpaceSettings& settings={});
    void stand(const LanePath& lane,const std::vector<StandingVehicle>& vehicles);
    // At the provider's arc length p; none outside the turn's stretch. outside: the lanes on the turn's outer side too.
    std::optional<Edges> edges(double p,bool outside) const;
    double from() const {return from_;}
    double to() const {return from_+set_.step_m*double(road_.size()-1);}
    int outer_side() const {return outer_;}   // of the run that turns most: left +

private:
    struct Node {double left=0,right=0,clear_left=INFINITY,clear_right=-INFINITY;int outer=0;};
    TurnSpaceSettings set_;
    double from_=0,half_=0;int outer_=0;
    std::vector<Node> road_;
};

} // namespace control
