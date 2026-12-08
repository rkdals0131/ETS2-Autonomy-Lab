#pragma once
// Local path through a low-speed zone (toll plaza, checkpoint, gate, yard or port entrance): the followed
// lane is the reference, the path runs through the observed free space within corridor_half_m of it.
// No ROS. Forward Hybrid A* over (x, y, tractor yaw, hitch) of the tractor's rear no-slip point P on the
// measured rig model, with the yard planner's collision test; a node is a goal when the lane follower,
// simulated from it to goal_s, stays collision free and ends on the lane. Output: one forward C5 segment.
#include "control/rig_model.hpp"
#include "control/trajectory.hpp"
#include "perception/local_map.hpp"
#include "planning/yard_map.hpp"
#include "planning/yard_planner.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace planning {

// The followed lane's centre line in travel order, s from s0 at its first point.
class ZoneLane {
public:
    struct Pose {double x=0,y=0,heading=0,curvature=0;};
    struct Projection {double s=0,lateral=0,heading=0,curvature=0,distance=0;std::size_t segment=0;};

    ZoneLane()=default;
    explicit ZoneLane(const std::vector<std::array<double,2>>& points,double s0=0,double smooth_m=3) {
        for(const auto& p:points) {
            if(!x_.empty() && std::hypot(p[0]-x_.back(),p[1]-y_.back())<1e-3) continue;
            if(!x_.empty()) s_.push_back(s_.back()+std::hypot(p[0]-x_.back(),p[1]-y_.back()));
            else s_.push_back(s0);
            x_.push_back(p[0]);y_.push_back(p[1]);
        }
        const std::size_t n=x_.size();
        h_.assign(n,0);k_.assign(n,0);
        if(n<2) return;
        for(std::size_t i=0;i+1<n;++i) h_[i]=std::atan2(y_[i+1]-y_[i],x_[i+1]-x_[i]);
        h_[n-1]=h_[n-2];
        // Curvature: the heading change over smooth_m either side.
        for(std::size_t i=0;i<n;++i) {
            std::size_t a=i,b=i;
            while(a>0 && s_[i]-s_[a]<smooth_m) --a;
            while(b+1<n && s_[b]-s_[i]<smooth_m) ++b;
            if(s_[b]>s_[a]) k_[i]=std::remainder(h_[b]-h_[a],2*std::numbers::pi)/(s_[b]-s_[a]);
        }
    }
    bool valid() const {return x_.size()>=2;}
    double s_begin() const {return s_.empty()?0:s_.front();}
    double s_end() const {return s_.empty()?0:s_.back();}
    std::size_t size() const {return x_.size();}
    std::array<double,2> point(std::size_t i) const {return {x_[i],y_[i]};}

    Pose at(double s) const {
        if(!valid()) return {};
        s=std::clamp(s,s_.front(),s_.back());
        const auto it=std::upper_bound(s_.begin(),s_.end(),s);
        const std::size_t i=std::min<std::size_t>(std::size_t(std::max<std::ptrdiff_t>(0,(it-s_.begin())-1)),x_.size()-2);
        const double l=s_[i+1]-s_[i],t=l>0?(s-s_[i])/l:0;
        return {x_[i]+t*(x_[i+1]-x_[i]),y_[i]+t*(y_[i+1]-y_[i]),h_[i],k_[i]+t*(k_[i+1]-k_[i])};
    }

    // On the line, continued straight beyond either end.
    std::array<double,2> extended(double s) const {
        const double a=std::clamp(s,s_begin(),s_end());
        const auto p=at(a);
        return {p.x+(s-a)*std::cos(p.heading),p.y+(s-a)*std::sin(p.heading)};
    }

    // Nearest point over the segments first..last (clamped); beyond the ends the line is extended.
    Projection project(double px,double py,std::size_t first=0,std::size_t last=std::numeric_limits<std::size_t>::max()) const {
        Projection r;
        if(!valid()) return r;
        last=std::min(last,x_.size()-2);first=std::min(first,last);
        double best=std::numeric_limits<double>::infinity();
        for(std::size_t i=first;i<=last;++i) {
            const double dx=x_[i+1]-x_[i],dy=y_[i+1]-y_[i],l2=dx*dx+dy*dy;
            double t=l2>0?((px-x_[i])*dx+(py-y_[i])*dy)/l2:0;
            const bool open_lo=i==0,open_hi=i==x_.size()-2;
            t=std::clamp(t,open_lo?-1e9:0.0,open_hi?1e9:1.0);
            const double qx=x_[i]+t*dx,qy=y_[i]+t*dy,d=std::hypot(px-qx,py-qy);
            if(d<best) {
                best=d;r.segment=i;r.distance=d;r.s=s_[i]+t*std::sqrt(l2);r.heading=h_[i];
                r.lateral=-(px-qx)*std::sin(h_[i])+(py-qy)*std::cos(h_[i]);
                const double tc=std::clamp(t,0.0,1.0);r.curvature=k_[i]+tc*(k_[i+1]-k_[i]);
            }
        }
        return r;
    }

private:
    std::vector<double> x_,y_,s_,h_,k_;
};

struct ZoneWorldSettings {
    double res_m=.25;
    double corridor_half_m=9;
    double field_cell_m=.5;
    double pad_m=10;              // the grid reaches this far before s_from and beyond s_to
};

struct ZoneWorldInput {
    const perception::LocalObstacleMap* map=nullptr;double t_s=0;
    std::vector<YardPolygon> blocked;      // static geometry and vehicles
    std::vector<YardPolygon> keep_free;    // the followed lane's own barrier arm
};

struct ZoneField {
    double x0=0,y0=0,cell=.5;int nx=0,ny=0;
    std::vector<float> s,lateral;
    std::vector<std::uint8_t> seen;
    long long index(double x,double y) const {
        const double fi=std::floor((x-x0)/cell),fj=std::floor((y-y0)/cell);
        if(!(fi>=0) || !(fj>=0) || fi>=nx || fj>=ny) return -1;
        return (long long)(fj)*nx+(long long)(fi);
    }
};

struct ZoneWorld {
    YardWorld world;
    ZoneField field;
    double s_from=0,s_to=0;
    double build_ms=0;
};

ZoneWorld build_zone_world(const ZoneLane& lane,double s_from,double s_to,const ZoneWorldInput& in,const ZoneWorldSettings& st={});

struct ZoneFollowSettings {
    double sub_m=.1,rate_forward_per_m=.24,front_fraction=.8;
};

namespace zone_detail {

// One sub-step of P following the lane: the lane curvature's front angle plus the tractor's forward LQR on
// [lateral, yaw], rate-limited. Returns the projection used.
inline ZoneLane::Projection follow_step(control::RigState& s,double& front,const ZoneLane& lane,std::size_t& hint,const control::RigModel& m,
                                        const control::LqrGain& K,const ZoneFollowSettings& f,bool trailer) {
    const std::size_t lo=hint>3?hint-3:0;
    const auto p=lane.project(s.x,s.y,lo,hint+40);
    hint=p.segment;
    const double amax=f.front_fraction*m.front_max();
    const double eth=std::remainder(s.yaw-p.heading,2*std::numbers::pi);
    const double cmd=std::clamp(m.front_for_curvature(p.curvature)-(K.k[0]*p.lateral+K.k[1]*eth),-amax,amax);
    const double rate=f.rate_forward_per_m*f.sub_m;
    front+=std::clamp(cmd-front,-rate,rate);
    control::rig_step(s,1,front,f.sub_m,m,trailer);
    return p;
}

} // namespace zone_detail

struct LaneSweep {
    bool hit=false;
    double first_s=std::numeric_limits<double>::quiet_NaN();   // P's lane s at the first contact
    double last_s=std::numeric_limits<double>::quiet_NaN();    // P's lane s at the last contact
    double first_x=0,first_y=0;                                // base_link there
    double swept_m=0;
};

// The rig from s (P, hitch) following the lane for up to length_m, or until clear_run_m past the last
// contact, checked every 0.2 m at margin.
LaneSweep sweep_lane(const ZoneWorld& zw,const ZoneLane& lane,const control::RigModel& m,control::RigState s,double front,bool trailer,
                            double length_m,double margin,double clear_run_m=20,const ZoneFollowSettings& f={});

struct ZonePlannerSettings {
    double cell_m=.5,yaw_bin_rad=7.5*std::numbers::pi/180,hitch_bin_rad=7.5*std::numbers::pi/180,step_m=1.0,sub_m=.1;
    double front_fraction=.8,rate_forward_per_m=.24;
    double hitch_max_rad=40*std::numbers::pi/180;
    double w_lane=.6,w_lane_beside=.1,lane_free_m=.3,w_unknown=.5,w_steer=.2,w_dsteer=.5,w_hitch=.5,h_weight=1.5;
    double margin_m=.15;
    double guide_clearance_m=1.3;
    int max_expansions=200000;double time_limit_s=3;
    double goal_lat_m=.3,goal_yaw_rad=3*std::numbers::pi/180,goal_hitch_rad=6*std::numbers::pi/180;
    double rejoin_lat_m=10,rejoin_yaw_rad=60*std::numbers::pi/180,rejoin_hitch_rad=35*std::numbers::pi/180,rejoin_max_m=60;
    double settle_m=30;                    // past goal_s the rig may take this long to settle on the lane
    // Shifted-lane tries before the search: the lane moved sideways to a free offset beside the stretch.
    int max_offsets=8;double offset_step_m=.5;
    std::array<double,3> shift_in_fraction{.4,.7,1.0};
    std::array<double,2> shift_out_after_m{0,8},shift_out_length_m{20,30};
    double v_mps=1.5,a_stop_mps2=.4;
};

struct ZonePlan {
    bool ok=false;
    std::string why;               // not ok: start in collision, goal not on the lane, time limit, expansion limit, no path
    control::Trajectory trajectory;
    double ms=0;int expansions=0,rejoin_tries=0;
    double offset_m=0;             // the shifted lane's offset when one was taken, else 0 (the search)
    double length_m=0,max_lateral_m=0;   // base_link path length; P's largest lateral offset from the lane
};

class ZonePlanner {
public:
    explicit ZonePlanner(const control::RigModel& model,const ZonePlannerSettings& settings={})
        :m_(model),p_(settings),gains_(control::rig_gains(model)),body_(model) {}
    const ZonePlannerSettings& settings() const {return p_;}

    // From a standstill at start (base_link pose, hitch ignored without a trailer) to the lane at goal_s or past it.
    // block_from_s..block_to_s: P's lane s where the rig following the lane touches (the sweep). Shifted-lane tries
    // first, then the search; beside the stretch from the start to block_to_s the lateral offset costs w_lane_beside.
    ZonePlan plan(const ZoneWorld& zw,const ZoneLane& lane,const YardStart& start,bool trailer,double goal_s,std::uint64_t plan_id=0,
                  double block_from_s=NAN,double block_to_s=NAN) const;

    // Lateral offsets (left +) where P keeps the wider body's half width plus margin_m from blocked cells over
    // P's lane s from_s..to_s: points offset_step_m apart (the max_offsets nearest the lane) and each free
    // interval's middle, nearest the lane first.
    std::vector<double> offsets(const ZoneWorld& zw,const ZoneLane& lane,double from_s,double to_s) const;

    // The lane moved sideways by offset times a smooth step up from in_from over in_len and back from out_from
    // over out_len, sampled every metre from s0 to s1.
    static ZoneLane shifted_lane(const ZoneLane& lane,double s0,double s1,double offset,double in_from,double in_len,double out_from,double out_len);

private:
    // The lane follower on ref from s (front angle front) until P is at or past goal_s on lane and within the goal
    // tolerances, at most settle_m past it; collision free at margin_m every 0.2 m and within the hitch limit.
    bool follow_to_goal(const ZoneWorld& zw,const ZoneLane& ref,const ZoneLane& lane,control::RigState s,double front,bool trailer,double goal_s,
                        const ZoneFollowSettings& fs,std::vector<std::pair<control::RigState,double>>& tail) const;

    ZonePlan finish(ZonePlan out,const std::vector<std::pair<control::RigState,double>>& pts,const ZoneLane& lane,bool trailer,std::uint64_t plan_id,double seconds) const;

    control::Trajectory to_trajectory(const std::vector<std::pair<control::RigState,double>>& pts,bool trailer,std::uint64_t plan_id) const;

    control::RigModel m_;ZonePlannerSettings p_;control::RigGains gains_;yard_detail::Bodies body_;
};

} // namespace planning
