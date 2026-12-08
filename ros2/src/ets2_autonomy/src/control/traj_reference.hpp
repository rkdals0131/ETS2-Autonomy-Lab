#pragma once
// A trajectory as the lane in use's offset reference (offset, heading, curvature against the lane at s), the
// same input LaneMerge gives the LCC MPC in a lane change: sim_city's trajectory policy and drive_speed's
// mppi_drive keep LCC on the lane in use while the trajectory, not LCC, steers.
#include "control/lane_merge.hpp"
#include "control/path_following.hpp"
#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

// A truck off the lane in use sideways while a trajectory steers keeps that lane while a lane change is under way
// (changing: its side, 0 none) and the truck is between the lane it left and the target: its offset from the lane
// in use (the target) on the side it had when the change started (start_offset) and at most half a lane width
// farther out. Otherwise the caller takes the lane the truck is in.
inline bool keeps_change_target(double offset,int changing,double start_offset,double width) {
    return changing && offset*start_offset>0 && std::abs(offset)<=std::abs(start_offset)+width/2;
}

class TrajReference {
public:
    // The points (anything with x and y, in increasing time) projected on the lane from 30 m behind its progress
    // to 400 m ahead; a point less than 0.5 m along the lane past the last one kept is dropped.
    template<class Points>
    void project(const LanePath& lane,const Points& points) {
        clear();
        if(lane.points.size()<2) return;
        const double from=std::max(0.0,lane.progress-30),to=lane.progress+400;
        for(const auto& p:points) {
            const auto q=lane.project(p.x,p.y,from,to);
            if(!std::isfinite(q.d)) continue;
            if(!lane_s_.empty() && q.s<lane_s_.back()+.5) continue;
            lane_s_.push_back(q.s);lane_d_.push_back(lane.offset(p.x,p.y,q.s));
        }
    }
    void clear() {lane_s_.clear();lane_d_.clear();}
    bool empty() const {return lane_s_.empty();}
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
