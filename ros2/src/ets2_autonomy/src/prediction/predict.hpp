#pragma once
// Where the other vehicles will be (docs/43 contract C9-2, stage 3, prediction). No ROS.
//
// A prediction is a list of hypotheses, several per vehicle; the decision (st_plan.hpp) keeps its margin
// against all of them (the union). Predictors, chosen by name (PredictSettings::predictor):
//   velocity  on along its heading at its speed (the earlier junction_turn occupant's rule). An AI
//             trailer moves at its combination's front vehicle's speed.
//   line      along a map line (PredictContext::lines: the scene's junction curves, later the C3 flow
//             lines) at its speed: every line whose nearest point is within line_match_m (2.5 m) of the
//             vehicle with its heading within line_heading_deg (30 deg) there, or that starts at most
//             line_ahead_m (40 m) ahead of it within line_match_m of its heading line and with that
//             heading (straight on to the start, then along it): one hypothesis each (a branch), past
//             the line's end straight on. None found: velocity. Trailers: velocity.
//   intent    line's branches narrowed by the game's plan for the vehicle (PredictContext::planned,
//             planned_curves: the junction curves of its plan E4 by prefab uid and descriptor curve index, the
//             scene's junction lines named by PredictContext::line_tags): the branches on a
//             planned curve (Source Intent). None of them planned (no plan for the vehicle, lines without
//             tags, the plan's curves not among the branches): line's branches (Source Line); none: velocity.
//             A prefab part's plan names its first and last curve and the curves of its slots (every
//             intersection record on its chain, 12-02 probe): a chain curve between without a record is not
//             named, so a vehicle on one keeps the branch it heads into next, or all of them.
// Vehicles below stopped_mps (0.5 m/s): a Standing hypothesis (where it is, all the time), and unless
// parked or farther than waiting_m (15 m) from the zone (PredictContext::zone, the space decided about),
// a launch now at launch_mps2 (1.5 m/s^2, up to launch_max_mps) along the predictor's paths. A parked
// vehicle (the GT's kind) gets Standing alone. A vehicle the interaction confirmed (PredictContext::
// yielding: the creep's confirmation, interaction.hpp) gets one Standing hypothesis with yields true.
// A vehicle on another level (lane_gap.hpp other_level, along the truck's heading) gets none; one that
// cannot reach the zone within the horizon (its speed, or the launch) gets none either.
// A moving vehicle braking harder than braking_mps2 (1 m/s^2, its GT acceleration) gets, beside each of its
// paths, the same path braking at that rate to a stop and standing there ("braking to a stop", 43-1b: an
// AI stopping for the truck stands where it stops, which may be on the truck's path).
// A standing vehicle with another standing vehicle ahead of it (held_gap_m, 10 m, between them, within the
// wider's width to the side) is queued: it cannot start before that one, so it gets no launch (43-1b; that
// one's launch is the queue's).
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
struct BoxAt {float t=0,x=0,y=0,yaw=0;};   // the box's size is the Actor's
struct Hypothesis {
    std::uint64_t actor=0;Source source=Source::Velocity;
    bool yields=false;           // "this vehicle yields to the truck" (made by the interaction rules only)
    std::string why;             // "heading", "junction curve 3", "standing 4.0 s", "launch from standing", "yields to the truck"
    std::vector<BoxAt> boxes;    // t = 0, dt, ..., horizon
};
struct Prediction {
    double stamp_s=NAN,dt_s=.25,horizon_s=30;
    std::string predictor;       // "velocity" | "line" | "intent" | "learned:<model sha256's first 12>"
    std::vector<Actor> actors;
    std::vector<Hypothesis> hypotheses;   // several per vehicle (branches, a standing one's stay and launch)
    // Beyond docs/43: the overlap test's growth and the time margin the decision keeps (PredictSettings').
    double grow_along_m=2,grow_side_m=.5,margin_s=1,margin_per_s=.2;
    const Actor* actor(std::uint64_t id) const {
        for(const auto& a:actors) if(a.id==id) return &a;
        return nullptr;
    }
};
// The junction curves of each vehicle's plan (front id; planned_curves below).
using PlannedCurves=std::map<std::uint64_t,std::vector<LineTag>>;
struct PredictContext {          // what is there; the rest stays empty
    const std::vector<std::vector<Xy>>* lines=nullptr;      // C3 flow lines, scene junction curves
    // The intent predictor: lines' prefab and curve (one each; SceneSpace::junction_tags) and the plans.
    const std::vector<LineTag>* line_tags=nullptr;
    const PlannedCurves* planned=nullptr;
    double ego_z=NAN,grade=NAN;  // another level left out (lane_gap.hpp's other_level)
    // Beyond docs/43:
    double ego_x=NAN,ego_y=NAN,ego_yaw=NAN;   // other_level's distance along the truck's heading
    const std::vector<Xy>* zone=nullptr;      // the space decided about (the sweep's stations in someone else's space)
    std::vector<std::uint64_t> yielding;      // front ids the interaction confirmed (one yielding Standing hypothesis)
    double stamp_s=NAN;
};
struct PredictSettings {
    std::string predictor="velocity";
    double dt_s=.25,horizon_s=30,stopped_mps=.5,standing_s=2,launch_mps2=1.5,waiting_m=15;
    double grow_along_m=2,grow_side_m=.5,margin_s=1,margin_per_s=.2;
    // Beyond docs/43:
    double launch_max_mps=13.9;
    double line_match_m=2.5,line_heading_deg=30,line_ahead_m=40;
    int max_branches=6;
    double braking_mps2=1;       // 43-1b: braking harder than this, a moving vehicle also gets a stop hypothesis; 0 none
    double held_gap_m=10;        // 43-1b: a standing vehicle this close behind another standing one gets no launch; 0 off
};

// The junction curves of each vehicle's plan (the game's E4, planning::AiIntent: segments with kind,
// item_uid, curve_first and curve_last; slots with segment and curve): per prefab part its map prefab
// with its first and last curve and its slots' curves. A part without its map uid (0) names nothing.
template<class Intent> PlannedCurves planned_curves(const std::vector<Intent>& intents) {
    PlannedCurves out;
    for(const auto& a:intents) {
        auto& tags=out[a.id];
        const auto add=[&](std::uint64_t prefab,int curve) {
            if(!prefab || curve<0) return;
            for(const auto& q:tags) if(q.prefab==prefab && q.curve==curve) return;
            tags.push_back({prefab,curve});
        };
        for(std::size_t k=0;k<a.segments.size();++k) {
            const auto& g=a.segments[k];
            if(g.kind!=Intent::prefab_part) continue;
            add(g.item_uid,g.curve_first);add(g.item_uid,g.curve_last);
            for(const auto& sl:a.slots) if(sl.segment==int(k)) add(g.item_uid,sl.curve);
        }
    }
    return out;
}

namespace detail {
// A path to move a box along: points with arc length; straight on past the end.
struct Route {
    std::vector<Xy> p;std::vector<double> s;
    void add(const Xy& q) {
        if(!p.empty() && std::hypot(q[0]-p.back()[0],q[1]-p.back()[1])<1e-6) return;
        s.push_back(p.empty()?0:s.back()+std::hypot(q[0]-p.back()[0],q[1]-p.back()[1]));p.push_back(q);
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
};
inline Route straight(double x,double y,double yaw) {Route r;r.add({x,y});r.add({x+std::cos(yaw)*1000,y+std::sin(yaw)*1000});return r;}
// Branches of a line predictor: the lines the vehicle is on or heads into (the header's rule).
inline std::vector<std::pair<Route,int>> branches(const Actor& a,const std::vector<std::vector<Xy>>& lines,const PredictSettings& s) {
    std::vector<std::pair<Route,int>> out;
    const double cos_max=std::cos(s.line_heading_deg*std::numbers::pi/180);
    const double c=std::cos(a.yaw),sn=std::sin(a.yaw);
    for(std::size_t li=0;li<lines.size() && int(out.size())<s.max_branches;++li) {
        const auto& l=lines[li];
        if(l.size()<2) continue;
        // On it: the nearest point within line_match_m, the heading there within the angle.
        double best=INFINITY;std::size_t seg=0;double u=0;
        for(std::size_t i=0;i+1<l.size();++i) {
            const double dx=l[i+1][0]-l[i][0],dy=l[i+1][1]-l[i][1],l2=dx*dx+dy*dy;
            const double t=l2>0?std::clamp(((a.x-l[i][0])*dx+(a.y-l[i][1])*dy)/l2,0.0,1.0):0;
            const double d=std::hypot(a.x-l[i][0]-t*dx,a.y-l[i][1]-t*dy);
            if(d<best) {best=d;seg=i;u=t;}
        }
        const auto dir=[&](std::size_t i){return std::atan2(l[i+1][1]-l[i][1],l[i+1][0]-l[i][0]);};
        const bool at_start=seg==0 && u<=0,at_end=seg+2==l.size() && u>=1;
        if(best<=s.line_match_m && !at_start && !at_end && std::cos(dir(seg)-a.yaw)>=cos_max) {
            Route r;r.add({a.x,a.y});
            for(std::size_t i=seg+1;i<l.size();++i) r.add(l[i]);
            const double h=dir(l.size()-2);r.add({l.back()[0]+std::cos(h)*1000,l.back()[1]+std::sin(h)*1000});
            out.emplace_back(std::move(r),int(li));
            continue;
        }
        // Heading into it: its start ahead along the heading line.
        const double ex=l[0][0]-a.x,ey=l[0][1]-a.y,ahead=ex*c+ey*sn,lateral=std::abs(-ex*sn+ey*c);
        if(ahead>=0 && ahead<=s.line_ahead_m && lateral<=s.line_match_m && std::cos(dir(0)-a.yaw)>=cos_max) {
            Route r;r.add({a.x,a.y});
            for(const auto& q:l) r.add(q);
            const double h=dir(l.size()-2);r.add({l.back()[0]+std::cos(h)*1000,l.back()[1]+std::sin(h)*1000});
            out.emplace_back(std::move(r),int(li));
        }
    }
    return out;
}
} // namespace detail

inline Prediction predict(const std::vector<Actor>& actors,const PredictContext& c,const PredictSettings& s) {
    Prediction out;
    out.stamp_s=c.stamp_s;out.dt_s=s.dt_s>0?s.dt_s:.25;out.horizon_s=std::max(0.0,s.horizon_s);out.predictor=s.predictor;
    out.grow_along_m=s.grow_along_m;out.grow_side_m=s.grow_side_m;out.margin_s=s.margin_s;out.margin_per_s=s.margin_per_s;
    out.actors=actors;
    const int steps=int(std::floor(out.horizon_s/out.dt_s+1e-9));
    // The zone's circle.
    double zx=0,zy=0,zr=-1;
    if(c.zone && !c.zone->empty()) {
        double x0=INFINITY,y0=INFINITY,x1=-INFINITY,y1=-INFINITY;
        for(const auto& q:*c.zone) {x0=std::min(x0,q[0]);y0=std::min(y0,q[1]);x1=std::max(x1,q[0]);y1=std::max(y1,q[1]);}
        zx=(x0+x1)/2;zy=(y0+y1)/2;zr=std::hypot(x1-x0,y1-y0)/2;
    }
    const auto zone_distance=[&](const Actor& a) {
        double d=INFINITY;
        if(c.zone) for(const auto& q:*c.zone) d=std::min(d,std::hypot(q[0]-a.x,q[1]-a.y));
        return d;
    };
    const auto launch_s=[&](double t) {
        const double a=s.launch_mps2,vmax=s.launch_max_mps,tv=vmax/a;
        return t<=tv?.5*a*t*t:.5*a*tv*tv+vmax*(t-tv);
    };
    const auto boxes=[&](const detail::Route& r,auto&& distance) {
        std::vector<BoxAt> b;b.reserve(std::size_t(steps)+1);
        for(int k=0;k<=steps;++k) {
            const double t=k*out.dt_s;const auto q=r.at(distance(t));
            b.push_back({float(t),float(q[0]),float(q[1]),float(q[2])});
        }
        return b;
    };
    char why[112];
    for(const auto& a:actors) {
        // Another level.
        if(std::isfinite(a.z) && std::isfinite(a.height) && std::isfinite(c.ego_z)) {
            const double ahead=std::isfinite(c.ego_x) && std::isfinite(c.ego_yaw)?(a.x-c.ego_x)*std::cos(c.ego_yaw)+(a.y-c.ego_y)*std::sin(c.ego_yaw):0.0;
            if(std::abs(a.z-a.height/2-(c.ego_z+std::tan(std::isfinite(c.grade)?c.grade:0.0)*ahead))>4) continue;
        }
        const double speed=std::isfinite(a.speed)?std::max(0.0,a.speed):0.0;
        const bool stopped=speed<s.stopped_mps;
        const bool yielding=std::find(c.yielding.begin(),c.yielding.end(),a.front?a.front:a.id)!=c.yielding.end();
        const bool parked=a.kind==ParkedKind;
        const double zone_d=zr>=0?zone_distance(a):0.0;
        // Queued behind another standing vehicle (not of its own combination): no launch.
        const auto held=[&] {
            if(!(s.held_gap_m>0)) return false;
            const double c0=std::cos(a.yaw),s0=std::sin(a.yaw);
            for(const auto& b:actors) {
                if(b.id==a.id || b.front==a.id || (a.front && b.id==a.front) || (std::isfinite(b.speed) && b.speed>=s.stopped_mps)) continue;
                const double dx=b.x-a.x,dy=b.y-a.y,ahead=dx*c0+dy*s0,side=std::abs(-dx*s0+dy*c0);
                if(ahead>0 && ahead-a.length/2-b.length/2<=s.held_gap_m && side<=std::max(a.width,b.width)) return true;
            }
            return false;
        };
        const bool launch=stopped && !parked && !yielding && (zr<0 || zone_d-a.length/2<=s.waiting_m) && !held();
        // Out of reach of the zone within the horizon.
        if(zr>=0) {
            const double reach=stopped?(launch?launch_s(out.horizon_s):0.0):speed*out.horizon_s;
            if(std::hypot(a.x-zx,a.y-zy)-std::hypot(a.length,a.width)/2-s.grow_along_m-reach>zr) continue;
        }
        if(stopped || parked || yielding) {
            Hypothesis h{a.id,Source::Standing,yielding,"",{}};
            if(yielding) h.why="yields to the truck";
            else if(parked) h.why="parked";
            else {std::snprintf(why,sizeof why,"standing %.1f s",a.stopped_s);h.why=why;}
            h.boxes=boxes(detail::straight(a.x,a.y,a.yaw),[](double){return 0.0;});
            out.hypotheses.push_back(std::move(h));
            if(!launch) continue;
        }
        const auto distance=[&](double t) {return stopped?launch_s(t):speed*t;};
        // Braking (moving only): on at its deceleration to a stop, then standing there.
        const double brake=!stopped && s.braking_mps2>0 && std::isfinite(a.accel) && a.accel<-s.braking_mps2?-a.accel:0.0;
        const auto braking=[&](double t) {const double ts=speed/brake;return t<ts?speed*t-.5*brake*t*t:.5*speed*ts;};
        std::vector<std::pair<detail::Route,int>> paths;
        const bool intent=s.predictor=="intent";
        if((s.predictor=="line" || intent) && c.lines && a.kind!=TrailerKind) paths=detail::branches(a,*c.lines,s);
        // The intent predictor: the branches on the vehicle's planned curves (the header's rule).
        bool planned=false;
        if(intent && !paths.empty() && c.line_tags && c.planned) {
            const auto it=c.planned->find(a.front?a.front:a.id);
            if(it!=c.planned->end()) {
                std::vector<std::pair<detail::Route,int>> kept;
                for(auto& p:paths) {
                    if(std::size_t(p.second)>=c.line_tags->size()) continue;
                    const auto& tag=(*c.line_tags)[std::size_t(p.second)];
                    for(const auto& q:it->second) if(q.prefab==tag.prefab && q.curve==tag.curve) {kept.push_back(p);break;}
                }
                if(!kept.empty()) {paths=std::move(kept);planned=true;}
            }
        }
        if(paths.empty()) {
            Hypothesis h{a.id,Source::Velocity,false,stopped?"launch from standing":"heading",{}};
            h.boxes=boxes(detail::straight(a.x,a.y,a.yaw),distance);
            out.hypotheses.push_back(std::move(h));
            if(brake>0) {
                Hypothesis b{a.id,Source::Velocity,false,"braking to a stop",{}};
                b.boxes=boxes(detail::straight(a.x,a.y,a.yaw),braking);
                out.hypotheses.push_back(std::move(b));
            }
            continue;
        }
        const Source source=planned?Source::Intent:Source::Line;
        for(const auto& [route,line]:paths) {
            char tag[48]="";
            if(planned) {const auto& q=(*c.line_tags)[std::size_t(line)];std::snprintf(tag,sizeof tag," (prefab %llx curve %d)",(unsigned long long)q.prefab,q.curve);}
            std::snprintf(why,sizeof why,"%s%sline %d%s",planned?"intent: ":"",stopped?"launch along ":"",line,tag);
            Hypothesis h{a.id,source,false,why,{}};
            h.boxes=boxes(route,distance);
            out.hypotheses.push_back(std::move(h));
            if(brake>0) {
                std::snprintf(why,sizeof why,"%sbraking to a stop along line %d%s",planned?"intent: ":"",line,tag);
                Hypothesis b{a.id,source,false,why,{}};
                b.boxes=boxes(route,braking);
                out.hypotheses.push_back(std::move(b));
            }
        }
    }
    return out;
}

// How long each vehicle has been below stopped_mps (its combination's front's speed for a trailer).
// update() every decision step with the traffic; an id not seen for forget_s goes.
class StandingTracker {
public:
    void update(double t,const std::vector<TrafficObject>& objects,double stopped_mps=.5,double forget_s=5) {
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
