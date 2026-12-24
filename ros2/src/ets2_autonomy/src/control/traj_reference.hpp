#pragma once
// A trajectory as the lane in use's offset reference (offset, heading, curvature against the lane at s), the
// same input LaneMerge gives the LCC MPC in a lane change: sim_city's trajectory policy and drive_speed's
// neural_drive keep LCC on the lane in use while the trajectory, not LCC, steers.
#include "control/lane_merge.hpp"
#include "control/path_following.hpp"
#include <algorithm>
#include <cmath>
#include <iterator>
#include <optional>
#include <vector>

// The lane in use ends under the truck, so a truck off it sideways cannot be led back: a lane_end event of it (merge:
// no lane takes it on, or the lane on side, the side the truck left it to) between the rear point and the front
// bumper, or the real end of its points (end_reason other than the provider's distance_limit) at or behind the front
// bumper. rear_s, front_s: the lane's s; lane_s maps an event's provider s to the lane's s.
template<class LaneS>
bool lane_ends_under(const LanePath& lane,double rear_s,double front_s,int side,LaneS&& lane_s) {
    for(const auto& e:lane.lane_ends) {
        const double s=lane_s(e.s);
        if((e.merge==0 || e.merge==side) && s>=rear_s && s<=front_s) return true;
    }
    const bool real_end=!lane.end_reason.empty() && lane.end_reason!="distance_limit";
    return real_end && !lane.points.empty() && lane.points.back().s<=front_s;
}

class TrajReference {
public:
    // Each trajectory point continues from the previous one. Projecting the whole horizon against
    // the same long window can put the first point on the return leg of a looping ramp.
    template<class Points>
    void project(const LanePath& lane,const Points& points) {
        clear();
        if(lane.points.size()<2) return;
        const auto add=[&](double x,double y) {
            const auto q=lane.ego_projection(x,y,lane_s_.empty()?lane.progress:lane_s_.back(),30);
            if(!std::isfinite(q.d)) return;
            if(!lane_s_.empty() && q.s<lane_s_.back()+.5) return;
            lane_s_.push_back(q.s);lane_d_.push_back(lane.offset(x,y,q.s));
        };
        // Straight between two points on the ground, whatever the lane does there.
        constexpr double step=2;
        for(auto p=std::begin(points);p!=std::end(points);++p) {
            if(p!=std::begin(points)) {
                const auto& a=*std::prev(p);
                const int parts=int(std::ceil(std::hypot(p->x-a.x,p->y-a.y)/step));
                for(int i=1;i<parts;++i) add(a.x+(p->x-a.x)*i/parts,a.y+(p->y-a.y)*i/parts);
            }
            add(p->x,p->y);
        }
    }
    void clear() {lane_s_.clear();lane_d_.clear();}
    bool empty() const {return lane_s_.empty();}
    double end_s() const {return empty()?-INFINITY:lane_s_.back();}
    // The offset reference at the lane's s (the first and last offsets beyond the ends); nullopt without points.
    std::optional<LaneMerge::Reference> reference(double s) const {
        if(lane_s_.empty()) return std::nullopt;
        double d=lane_d_.front();
        if(s>=lane_s_.back()) d=lane_d_.back();
        else if(s>lane_s_.front()) {
            const auto upper=std::upper_bound(lane_s_.begin(),lane_s_.end(),s);
            const size_t i=size_t(upper-lane_s_.begin());
            d=lane_d_[i-1]+(s-lane_s_[i-1])/(lane_s_[i]-lane_s_[i-1])*(lane_d_[i]-lane_d_[i-1]);
        }
        const double k=slope(s),h=2.0;
        const double dk=(slope(s+h)-slope(s-h))/(2*h);
        return LaneMerge::Reference{d,std::atan(k),dk/std::pow(1+k*k,1.5)};
    }
private:
    std::vector<double> lane_s_,lane_d_;   // s increasing
    double slope(double s) const {
        if(lane_s_.size()<2 || s<=lane_s_.front() || s>=lane_s_.back()) return 0;
        const auto upper=std::upper_bound(lane_s_.begin(),lane_s_.end(),s);
        const size_t i=size_t(upper-lane_s_.begin());
        return (lane_d_[i]-lane_d_[i-1])/(lane_s_[i]-lane_s_[i-1]);
    }
};
