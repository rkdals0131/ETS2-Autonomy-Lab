#pragma once
#include "control/standstill.hpp"
// Vehicles below stopped_mps (0.5 m/s): a Standing hypothesis (where it is, all the time), and unless
// parked or farther than waiting_m (15 m) from the zone (PredictContext::zone, the space decided about),
// a launch now at launch_mps2 (1.5 m/s^2, up to launch_max_mps) along the predictor's paths. A parked
// vehicle (the GT's kind) gets Standing alone.
// Where the known lines end, or without one, a vehicle going along the truck's road (PredictContext::road, either way,
// within line_heading_deg) keeps its distance to the side of that road; any other goes straight on.
// A vehicle on another level (lane_gap.hpp other_level, along the truck's heading) gets none; one that
// cannot reach the zone within the horizon (its speed, or the launch) gets none either.
// A standing vehicle with another standing vehicle ahead of it (held_gap_m, 10 m, between them, within the
// wider's width to the side) is queued: it cannot start before that one, so it gets no launch (43-1b; that
// one's launch is the queue's).
// No vehicle drives through the one ahead of it: on each of its paths it goes no farther than the rear of the
// nearest vehicle there going its way (within the wider's width to the side, line_heading_deg), which itself goes on
// at its speed, launches (its launch above) or stands, behind the one ahead of it in turn. A parked one holds nobody.
// Boxes every dt_s (0.25 s) from 0 to horizon_s (30 s); the box's size is the actor's.
#include "control/lane_gap.hpp"
#include "prediction/ego_sweep.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <numbers>
#include <string>
#include <vector>


namespace prediction {

enum class Source : std::uint8_t {Velocity=0,Line=1,Intent=2,Learned=3,Standing=4};
inline const char* source_name(Source s) {
    switch(s) {
    case Source::Velocity: return "velocity";case Source::Line: return "line";case Source::Intent: return "intent";
    case Source::Learned: return "learned";default: return "standing";
    }
}
// Actor::kind.
enum ActorKind : std::uint8_t {VehicleKind=0,ParkedKind=1,TrailerKind=2};

struct Actor {                   // TrafficObject with its acceleration and kind
    std::uint64_t id=0,front=0;  // front: the combination's front vehicle (combination_of)
    double x=0,y=0,z=NAN,yaw=0,speed=0,accel=NAN,length=0,width=0,height=NAN;
    std::uint8_t kind=VehicleKind;   // ParkedKind: one Standing hypothesis
    double stopped_s=0;          // beyond docs/43: how long it has been below stopped_mps (StandingTracker), s
};
struct BoxAt {float t=0,x=0,y=0,yaw=0;double speed=NAN;};   // the box's size is the Actor's
struct Hypothesis {
    std::uint64_t actor=0;Source source=Source::Velocity;
    std::string why;             // "heading", "junction curve 3", "standing 4.0 s", "launch from standing"
    std::vector<BoxAt> boxes;    // t = 0, dt, ..., horizon
};
struct Prediction {
    double stamp_s=NAN,dt_s=.25,horizon_s=30;
    std::string predictor;       // "velocity" | "line" | "intent" | "learned:<model sha256's first 12>"
    std::vector<Actor> actors;
    std::vector<Hypothesis> hypotheses;   // several per vehicle (branches, a standing one's stay and launch)
    // Beyond docs/43: the overlap test's growth and the time margin the decision keeps (PredictSettings').
    double grow_along_m=2,grow_side_m=.5;
    const Actor* actor(std::uint64_t id) const {
        for(const auto& a:actors) if(a.id==id) return &a;
        return nullptr;
    }
};
// One segment of a vehicle's plan: its map prefab (0: a road lane, or a part without its map uid), the curves it
// names in path order (its first, its slots', its last) and its length (m, NaN unknown).
struct PlannedPart {std::uint64_t prefab=0;std::vector<int> curves;double length=NAN;};
// Each vehicle's plan by front id (planned_paths below).
using PlannedPaths=std::map<std::uint64_t,std::vector<PlannedPart>>;
struct PredictContext {          // what is there; the rest stays empty
    const std::vector<std::vector<Xy>>* lines=nullptr;      // C3 flow lines, scene junction curves
    // The intent predictor: lines' prefab and curve (one each; SceneSpace::junction_tags) and the plans.
    const std::vector<LineTag>* line_tags=nullptr;
    const PlannedPaths* planned=nullptr;
    const std::vector<Xy>* road=nullptr;     // the lane path the truck follows, from behind the rig on
    double ego_z=NAN,grade=NAN;  // another level left out (lane_gap.hpp's other_level)
    // Beyond docs/43:
    double ego_x=NAN,ego_y=NAN,ego_yaw=NAN;   // other_level's distance along the truck's heading
    const std::vector<Xy>* zone=nullptr;      // the space decided about (the sweep's stations in someone else's space)
    double stamp_s=NAN;
};
struct PredictSettings {
    std::string predictor="velocity";
    double dt_s=.25,horizon_s=30,stopped_mps=standstill::predicted_vehicle,standing_s=2,launch_mps2=1.5,waiting_m=15;
    double grow_along_m=2,grow_side_m=.5;
    double launch_until_s=3;     // a vehicle standing longer than this is parked or lets the truck go: no launch
    double launch_max_mps=13.9;
    double line_match_m=2.5,line_heading_deg=30,line_ahead_m=40;
    int max_branches=6;
    double held_gap_m=10;        // 43-1b: a standing vehicle this close behind another standing one gets no launch; 0 off
};

// Each vehicle's plan (the game's E4, planning::AiIntent: segments with kind, length, item_uid, curve_first and
// curve_last; slots with segment and curve, in path order) as PlannedParts. A part without its map uid (0)
// names nothing.
template<class Intent> PlannedPaths planned_paths(const std::vector<Intent>& intents) {
    PlannedPaths out;
    for(const auto& a:intents) {
        auto& parts=out[a.id];
        for(std::size_t k=0;k<a.segments.size();++k) {
            const auto& g=a.segments[k];
            PlannedPart p;p.length=g.length;
            if(g.kind==Intent::prefab_part && g.item_uid) {
                p.prefab=g.item_uid;
                const auto add=[&](int curve) {if(curve>=0 && (p.curves.empty() || p.curves.back()!=curve)) p.curves.push_back(curve);};
                add(g.curve_first);
                for(const auto& sl:a.slots) if(sl.segment==int(k)) add(sl.curve);
                add(g.curve_last);
            }
            parts.push_back(std::move(p));
        }
    }
    return out;
}

namespace detail {
// How far a vehicle gets within the horizon.
inline double reach_m(const Actor& a,const PredictSettings& s) {
    return std::max(std::isfinite(a.speed)?a.speed:0,s.launch_max_mps)*s.horizon_s;
}
// A path to move a box along: points with arc length; straight on past the end.
struct Route {
    std::vector<Xy> p;std::vector<double> s;
    static constexpr std::size_t block=32;                 // segments under one bounding box
    std::vector<std::array<double,4>> boxes;               // x and y from, x and y to
    // length: the way's length from the last point when it is longer than the straight distance.
    void add(const Xy& q,double length=0) {
        const double d=p.empty()?0:std::hypot(q[0]-p.back()[0],q[1]-p.back()[1]);
        if(!p.empty() && d<1e-6) return;
        s.push_back(p.empty()?0:s.back()+(std::isfinite(length)?std::max(d,length):d));p.push_back(q);
        const std::size_t i=p.size()-1;
        if(i%block==0) boxes.push_back({q[0],q[1],q[0],q[1]});
        for(std::size_t k=i/block-(i && i%block==0?1:0);k<=i/block;++k) {
            auto& b=boxes[k];
            b={std::min(b[0],q[0]),std::min(b[1],q[1]),std::max(b[2],q[0]),std::max(b[3],q[1])};
        }
    }
    // Position and heading at distance d (d past the end: on along the last segment).
    std::array<double,3> at(double d) const {
        if(p.size()<2) return {p.empty()?0:p[0][0],p.empty()?0:p[0][1],0};
        std::size_t i=0;
        if(d>=s.back()) i=p.size()-2;
        else if(d>0) i=std::size_t(std::upper_bound(s.begin(),s.end(),d)-s.begin())-1;
        const double l=s[i+1]-s[i],u=(d-s[i])/l;
        return {p[i][0]+u*(p[i+1][0]-p[i][0]),p[i][1]+u*(p[i+1][1]-p[i][1]),std::atan2(p[i+1][1]-p[i][1],p[i+1][0]-p[i][0])};
    }
    // The nearest point within a distance: its arc length (0 before the start), the distance to it and the heading there;
    // none: d infinite.
    struct Nearest {double s=0,d=INFINITY,yaw=0;};
    Nearest nearest(double x,double y,double within) const {
        double best=INFINITY,at=0;std::size_t seg=0;
        for(std::size_t i=0;i+1<p.size();++i) {
            if(const auto& b=boxes[i/block];i%block==0 && (x<b[0]-within || y<b[1]-within || x>b[2]+within || y>b[3]+within)) {i+=block-1;continue;}
            const double dx=p[i+1][0]-p[i][0],dy=p[i+1][1]-p[i][1],ex=x-p[i][0],ey=y-p[i][1];
            const double u=std::clamp((ex*dx+ey*dy)/(dx*dx+dy*dy),0.0,1.0),fx=ex-u*dx,fy=ey-u*dy,d2=fx*fx+fy*fy;
            if(d2<best) {best=d2;at=u;seg=i;}
        }
        if(!(best<=within*within)) return {};
        return {s[seg]+at*(s[seg+1]-s[seg]),std::sqrt(best),std::atan2(p[seg+1][1]-p[seg][1],p[seg+1][0]-p[seg][0])};
    }
};
// On from the route's end (heading yaw): beside road when it goes along it, to reach_m of the route, then or else straight.
void onward(Route& r,double yaw,const std::vector<Xy>* road,double heading_deg,double reach_m);
inline Route straight(double x,double y,double yaw) {Route r;r.add({x,y});r.add({x+std::cos(yaw)*1000,y+std::sin(yaw)*1000});return r;}
// Branches of a line predictor: the lines the vehicle is on or heads into (the header's rule).
std::vector<std::pair<Route,int>> branches(const Actor& a,const std::vector<std::vector<Xy>>& lines,const PredictSettings& s,
                                            const std::vector<Xy>* road=nullptr);
// The route along a vehicle's plan (the header's intent rule) and the line it starts on or heads into; none: line -1.
std::pair<Route,int> plan_route(const Actor& a,const std::vector<PlannedPart>& plan,const std::vector<std::vector<Xy>>& lines,
                                const std::vector<LineTag>& tags,const PredictSettings& s,const std::vector<Xy>* road=nullptr);
} // namespace detail

Prediction predict(const std::vector<Actor>& actors,const PredictContext& c,const PredictSettings& s);

// How long each vehicle has been below stopped_mps (its combination's front's speed for a trailer).
// update() every decision step with the traffic; an id not seen for forget_s goes.
class StandingTracker {
public:
    void update(double t,const std::vector<TrafficObject>& objects,double stopped_mps=standstill::predicted_vehicle,double forget_s=5) {
        for(const auto& o:objects) {
            double v=o.speed;
            if(o.towed_by) {const auto f=combination_of(objects,o.id);for(const auto& q:objects) if(q.id==f) {v=q.speed;break;}}
            seen_[o.id]=t;
            if(std::isfinite(v) && std::abs(v)<stopped_mps) since_.try_emplace(o.id,t);
            else since_.erase(o.id);
        }
        for(auto it=seen_.begin();it!=seen_.end();) {
            if(t-it->second>forget_s) {since_.erase(it->first);it=seen_.erase(it);}
            else ++it;
        }
    }
    double stopped_s(std::uint64_t id,double t) const {const auto it=since_.find(id);return it==since_.end()?0.0:std::max(0.0,t-it->second);}
    void clear() {since_.clear();seen_.clear();}
private:
    std::map<std::uint64_t,double> since_,seen_;
};

// The traffic GT as actors: the front of each combination, a trailer's speed its front's, the kind (parked,
// trailer) and how long it has stood (tracker; nullptr: 0).
inline std::vector<Actor> actors_from(const std::vector<TrafficObject>& objects,const StandingTracker* tracker,double t) {
    std::vector<Actor> out;out.reserve(objects.size());
    for(const auto& o:objects) {
        Actor a;
        a.id=o.id;a.front=combination_of(objects,o.id);
        a.x=o.x;a.y=o.y;a.z=o.z;a.yaw=o.yaw;a.speed=o.speed;a.accel=o.accel;a.length=o.length;a.width=o.width;a.height=o.height;
        if(a.front!=o.id) for(const auto& q:objects) if(q.id==a.front) {a.speed=q.speed;a.accel=q.accel;break;}
        a.kind=o.parked?ParkedKind:o.towed_by?TrailerKind:VehicleKind;
        a.stopped_s=tracker?tracker->stopped_s(o.id,t):0.0;
        out.push_back(a);
    }
    return out;
}

} // namespace prediction
