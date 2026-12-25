#pragma once
#include "control/standstill.hpp"
// Making room at a turn: the game's AI waits for a truck in its path without a time limit and goes once the
// truck stands more than 5 m short of its conflict (external: measured in 1.62.3.3). A truck that stands in a
// turn the AI waits in front of reverses along the path it drove, then decides again.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <map>
#include <numbers>
#include <string>
#include <vector>

#include "lane_gap.hpp"
#include "trajectory.hpp"

namespace control {

struct MakeRoomSettings {
    double stand_s=5;                       // the truck and the vehicle it waits for, both standing
    double still_mps=standstill::make_room,other_still_mps=standstill::other_make_room;
    double step_m=8,max_m=16,min_step_m=2;  // one reverse; all reverses at one turn; shorter is not done
    double speed_mps=1.0,stop_decel_mps2=.4;
    double trail_every_m=.5,trail_keep_m=80;
    double rear_m=12.6;                     // base_link to the body's rear end
    double half_width_m=1.3,clear_margin_m=.6;
    double clear_beyond_m=4,clear_beyond_moving_m=2;
};

enum class MakeRoomCall {None,Reverse,Stuck};
struct MakeRoomDecision {
    MakeRoomCall call=MakeRoomCall::None;
    Trajectory reverse;
    double step_m=0;
    std::string text;
};

class MakeRoom {
public:
    struct Pose {double x,y,yaw,hitch,s;};

    explicit MakeRoom(MakeRoomSettings settings={}):s_(settings) {}
    const MakeRoomSettings& settings() const {return s_;}
    const std::deque<Pose>& trail() const {return trail_;}

    void record(double x,double y,double yaw,double hitch,double speed) {
        if(!(speed>standstill::trail_motion)) return;
        if(trail_.empty()) {trail_.push_back({x,y,yaw,hitch,0});return;}
        const auto& b=trail_.back();
        const double d=std::hypot(x-b.x,y-b.y);
        if(d<s_.trail_every_m) return;
        trail_.push_back({x,y,yaw,hitch,b.s+d});
        while(trail_.size()>2 && trail_.back().s-trail_.front().s>s_.trail_keep_m) trail_.pop_front();
    }

    MakeRoomDecision decide(double t,double x,double y,double yaw,double hitch,double speed,const std::string& plan,bool inside,
                            std::uint64_t deciding,const std::string& turn,const std::vector<TrafficObject>& actors) {
        MakeRoomDecision d;
        if(std::abs(speed)<s_.still_mps) {if(truck_since_<0) truck_since_=t;}
        else truck_since_=-1;
        double other_speed=INFINITY;
        for(const auto& a:actors) if(a.id==deciding) other_speed=std::abs(a.speed);
        if(deciding && deciding==other_ && other_speed<s_.other_still_mps) {if(other_since_<0) other_since_=t;}
        else {other_=deciding;other_since_=other_speed<s_.other_still_mps?t:-1;}
        const bool waits=plan=="blocked" || (inside && (plan=="wait" || plan=="creep"));
        if(!waits || !deciding || truck_since_<0 || other_since_<0 || t-truck_since_<s_.stand_s || t-other_since_<s_.stand_s) return d;
        double& used=used_[turn];
        const auto stuck=[&](const std::string& why) {
            if(said_[turn]!=why) {d.call=MakeRoomCall::Stuck;d.text="make room at "+turn+": "+why+": the driver is needed";said_[turn]=why;}
            return d;
        };
        if(used>s_.max_m-s_.min_step_m) return stuck("reversed "+fmt(used)+" m already");
        const auto now=nearest(x,y);
        if(now<0) return stuck("no driven path behind");
        const double s_now=trail_[size_t(now)].s;
        double step=std::min(s_.step_m,s_.max_m-used);
        step=std::min(step,s_now-s_.rear_m-trail_.front().s);
        if(step<s_.min_step_m) return stuck("the driven path behind is "+fmt(std::max(0.0,s_now-trail_.front().s))+" m");
        const auto block=blocked_behind(actors,s_now,s_now-step,s_.clear_beyond_m);
        if(block.id) {
            step=std::min(step,s_now-s_.rear_m-block.s-s_.clear_beyond_m);
            if(step<s_.min_step_m) return stuck("vehicle "+std::to_string(block.id)+" behind");
        }
        d.reverse=reverse_path(x,y,yaw,hitch,size_t(now),s_now-step);
        if(d.reverse.points.size()<2) return stuck("no driven path behind");
        step=d.reverse.points.back().s_m;
        used+=step;target_s_=s_now-step;truck_since_=-1;other_since_=-1;
        d.call=MakeRoomCall::Reverse;d.step_m=step;
        d.text="make room at "+turn+": vehicle "+std::to_string(deciding)+" waits in front, reversing "+fmt(step)+" m ("+fmt(used)+" of "+fmt(s_.max_m)+")";
        return d;
    }

    // While reversing: the vehicle standing in the rest of the way back (0: none).
    std::uint64_t behind_now(double x,double y,const std::vector<TrafficObject>& actors) const {
        const auto now=nearest(x,y);
        if(now<0 || !std::isfinite(target_s_)) return 0;
        return blocked_behind(actors,trail_[size_t(now)].s,target_s_,s_.clear_beyond_moving_m).id;
    }

    // The reverse ended (any way): the trail continues from where the truck stands.
    void finished(double x,double y) {
        const auto now=nearest(x,y);
        if(now>=0) trail_.erase(trail_.begin()+now+1,trail_.end());
        target_s_=NAN;truck_since_=-1;other_since_=-1;
    }

private:
    struct Block {std::uint64_t id=0;double s=-INFINITY;};

    long nearest(double x,double y) const {
        long best=-1;double bd=3.0;
        for(long i=long(trail_.size())-1;i>=0;--i) {
            const auto& p=trail_[size_t(i)];
            const double d=std::hypot(p.x-x,p.y-y);
            if(d<bd) {bd=d;best=i;}
            if(trail_.back().s-p.s>40) break;
        }
        return best;
    }
    static double box_distance(const TrafficObject& a,double x,double y) {
        const double c=std::cos(a.yaw),s=std::sin(a.yaw),dx=x-a.x,dy=y-a.y;
        const double u=std::abs(dx*c+dy*s)-a.length/2,v=std::abs(-dx*s+dy*c)-a.width/2;
        return std::hypot(std::max(u,0.0),std::max(v,0.0));
    }
    // The first vehicle, nearest the truck, within the body's way from s_from back to s_to's rear and beyond.
    Block blocked_behind(const std::vector<TrafficObject>& actors,double s_from,double s_to,double beyond) const {
        Block b;
        const double hi=s_from-s_.rear_m,lo=s_to-s_.rear_m-beyond;
        for(const auto& p:trail_) {
            if(p.s<lo || p.s>hi) continue;
            for(const auto& a:actors) {
                if(box_distance(a,p.x,p.y)>=s_.half_width_m+s_.clear_margin_m) continue;
                if(p.s>b.s) b={a.id,p.s};
            }
        }
        return b;
    }
    Trajectory reverse_path(double x,double y,double yaw,double hitch,size_t now,double s_end) const {
        Trajectory t;
        t.source=TrajectorySource::Rule;t.stop_at_end=true;
        const auto curvature=[&](size_t i) {
            const size_t a=i>0?i-1:i,b=i+1<trail_.size()?i+1:i;
            const double ds=trail_[b].s-trail_[a].s;
            return ds>1e-6?std::remainder(trail_[b].yaw-trail_[a].yaw,2*std::numbers::pi)/ds:0.0;
        };
        const auto add=[&](double px,double py,double pyaw,double ph,double k) {
            TrajectoryPoint q;
            q.s_m=t.points.empty()?0:t.points.back().s_m+std::hypot(px-t.points.back().x_m,py-t.points.back().y_m);
            q.x_m=px;q.y_m=py;q.yaw_rad=std::remainder(pyaw,2*std::numbers::pi);q.hitch_rad=std::isfinite(ph)?ph:kTrajectoryNaN;
            q.curvature_per_m=k;q.direction=-1;
            t.points.push_back(q);
        };
        add(x,y,yaw,hitch,curvature(now));
        for(long i=long(now);i>=0;--i) {
            const auto& p=trail_[size_t(i)];
            if(p.s<s_end-1e-9) break;
            const auto& last=t.points.back();
            if(std::hypot(p.x-last.x_m,p.y-last.y_m)<.1) continue;
            if(t.points.size()==1 && (p.x-x)*std::cos(yaw)+(p.y-y)*std::sin(yaw)>0) continue;
            add(p.x,p.y,p.yaw,std::isfinite(hitch)?p.hitch:NAN,curvature(size_t(i)));
        }
        const double total=t.points.back().s_m;
        for(auto& q:t.points) q.v_mps=std::min(s_.speed_mps,std::sqrt(2*s_.stop_decel_mps2*std::max(0.0,total-q.s_m)));
        t.points.back().v_mps=0;
        return t;
    }
    static std::string fmt(double v) {char b[32];std::snprintf(b,sizeof b,"%.1f",v);return b;}

    MakeRoomSettings s_;
    std::deque<Pose> trail_;
    std::map<std::string,double> used_;
    std::map<std::string,std::string> said_;
    double truck_since_=-1,other_since_=-1,target_s_=NAN;
    std::uint64_t other_=0;
};

} // namespace control
