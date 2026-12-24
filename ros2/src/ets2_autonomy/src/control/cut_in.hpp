#pragma once
// A vehicle about to enter the followed lane, from its motion alone: it keeps its speed and its rate of turn
// against the lane until it runs along the lane, for ahead_s. Turning away from the lane's direction, it
// follows the road for as much of the turn as the lane makes there itself. No ROS here.
#include "lane_gap.hpp"
#include "path_following.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

namespace cut_in {
inline constexpr double ahead_s=2;

// The traffic step_s to 2 step_s ago.
class History {
public:
    void update(double t,const std::vector<TrafficObject>& objects) {
        if(!recent_.empty() && t>=recent_t_ && t-recent_t_<step_s) return;
        if(t<recent_t_ || t-recent_t_>4*step_s) before_.clear();
        else {before_=std::move(recent_);before_t_=recent_t_;}
        recent_=objects;recent_t_=t;
    }
    const TrafficObject* before(uint64_t id) const {
        const auto it=std::find_if(before_.begin(),before_.end(),[&](const TrafficObject& o){return o.id==id;});
        return it==before_.end()?nullptr:&*it;
    }
    double age(double t) const {return t-before_t_;}
private:
    static constexpr double step_s=.25;
    std::vector<TrafficObject> before_,recent_;
    double before_t_=0,recent_t_=-INFINITY;
};

// m to the left in ahead_s. angle: the heading against the lane's (rad); rate: its change (rad/s).
inline double lateral_move(double speed,double angle,double rate) {
    if(std::abs(rate)<.02) return speed*ahead_s*std::sin(angle);
    const double end=angle*rate<0?std::min(ahead_s,-angle/rate):ahead_s;
    return speed*(std::cos(angle)-std::cos(angle+rate*end))/rate;
}

// Whether the vehicle's centre is in the lane within ahead_s. now: the vehicle on the lane.
inline bool entering(const LanePath& lane,const LanePath::Projection& now,const TrafficObject& a,const History& history,double t) {
    const auto* before=history.before(a.id);const double age=history.age(t);
    if(!before || !(age>0)) return false;
    const auto angle=[&](const TrafficObject& o,const LanePath::Projection& p) {return std::remainder(o.yaw-lane.heading(p.s),2*std::numbers::pi);};
    const double toward=angle(a,now);
    if(std::cos(toward)<=.7) return false;
    // Not yet at the neighbouring lane's centre it enters that one first, also where that lane only begins: a
    // slip road's vehicle comes in at an angle and then runs along the lane added for it. The lane counts change
    // at the end of the junction where a lane joins, so they are read twice the way ahead.
    const auto between=[&](double s) {
        const auto lanes=lane.lanes_at(s+lane.start_s);
        return now.offset>0?lanes.rank>0:lanes.rank>=0 && lanes.rank<lanes.count-1;
    };
    if(std::abs(now.offset)>lane.width && (between(now.s) || between(now.s+2*ahead_s*std::max(0.,a.speed)))) return false;
    const auto then=lane.project(before->x,before->y,std::max(0.,now.s-60),now.s+20);
    double rate=std::remainder(toward-angle(*before,then),2*std::numbers::pi)/age;
    if(toward*rate>0) {
        const double bend=std::remainder(lane.heading(now.s)-lane.heading(then.s),2*std::numbers::pi)/age;
        rate=std::copysign(std::max(0.,std::abs(rate)-std::abs(bend)),rate);
    }
    return std::abs(now.offset+lateral_move(a.speed,toward,rate))<lane.width/2;
}
} // namespace cut_in
