#pragma once
// Whether to give way at a junction ahead on the followed lane (docs/39, the planner's entry decision, P2-5c),
// and the turn signal for a junction's turn. Inputs: the lane file's junction and conflict events
// (contract C3; world.hpp's Junction, Conflict), the traffic ground truth (World::objects; the parked
// ones, World::parked, are not traffic) and the game's traffic lights (join_conflict_signals). A
// function of the world model, the settings and the previous tick's decision, as signal_stop.hpp. No
// ROS here.
//
// Which conflicts: within range_m (150 m) ahead of the front bumper, of a junction whose stop position
// (Junction::stop_s: its stop_line_s, else before its first conflict point, else its s, where the path
// enters the prefab) the front bumper
// has not passed. Once the bumper is past it the truck is committed to that junction: none of its
// conflicts stops the truck again (a yield held for it ends too). A conflict belongs to the junction of
// its prefab whose span (s to s_end, match_m either side) holds it; one without such a junction has no
// stop position and is not watched. Skipped: a motorway merge (an acceleration lane, two motorway
// lanes joining; no stop: speed and a lane change, the lane_end event's matter): a merge in a junction
// that turns less than merge_straight_deg (20 degrees) either way, through which the path winds less
// than merge_winding_deg (45 degrees: the sum of the lane's heading changes, 2 m apart), and that has a
// turn signal span on the path (an acceleration lane's: left in right-hand traffic) or a zone of
// merge_long_m (30 m) radius or more. docs/39 has the first condition only; on the map (2026-12-01,
// map_lane_provider's self-test lanes and four junctions, 116 merges) it also takes a route straight
// through a roundabout (turn 0, winding 120 to 176 degrees) and a minor road straight across a main
// road where the main road's turn merges into the exit (turn 0, winding 0, no turn signal, radius 12.8
// to 22.8 m, the other flow 10 or 11 over our 6). The motorway merges there: acceleration lanes (winding
// 14 to 16 degrees, a left turn signal, radius 39.3 m) and equal-priority lane merges (radius 33.8 to
// 60.7 m).
// Per other flow of a conflict:
//   its priority below own_priority: the truck goes first; not watched.
//   above: the truck gives way when the intervals below overlap.
//   equal: the truck gives way when they overlap and the other arrives first (it enters the zone
//     before the truck). Its stopped vehicles are not counted (waiting for the truck, or for one
//     that came first): two that both wait would never go.
//     At a junction with a give way sign facing the path (Junction::give_way_sign, contract C4) an
//     equal flow counts as above (P2-8): the truck gives way when they overlap, whoever arrives first,
//     and that flow's stopped vehicles near the zone count as below. A stop sign alone does not change
//     this (stop_sign.hpp: the truck stops first, then this rule decides).
//   its traffic light red or red-amber (a fresh state, SemaphoreState not older than stale_s): the
//     flow is empty.
// The zone: the conflict point +- radius_m / 2 along each path (the record's radius, given for the
// path curve; taken for the other flow too).
//   The truck's interval: from its front bumper reaching the zone's start to its rear end (gap_rear_m
//     behind (x, y): 15 m with a trailer, 3 m without, the planner's lane change rear; the trailer's
//     real length is not published) leaving the zone's end, along a speed profile (YieldProfile):
//     from the current speed, accelerating at launch_mps2 (0.8 m/s^2, also from standstill) up to the
//     cruise speed (the set speed, or the current speed when higher), and slowing on drive_speed's
//     curve speed rule (lateral_accel_mps2 2, curve_decel_mps2 0.45: parameters.hpp's defaults) to the
//     junction's passing speed sqrt(lateral_accel_mps2 / the largest |curvature| over the junction's
//     span, 10 m mean) while the truck's reference point is in the junction. With junction_speed_cap
//     (the planner's yield_junction_speed_cap; the launcher sets it with drive_speed's
//     junction_speed_cap) the passing speed is at most drive_speed's junction cap too
//     (control/junction_speed.hpp: max(8 km/h, sqrt(1.0 R)), R the lane's unblended radius over the
//     span, spans under 30 m only), which is the profile drive_speed then drives: the same span, the
//     same reference point, the same 0.45 m/s^2 before it. R here is the lane file's; a wide turn
//     (drive_speed's junction_paths) drives a larger radius and so passes no slower than this assumes.
//     Without it the old model (the curve rule alone).
//   The other's: each vehicle within lateral_m (2.5 m) of the flow's approach line (extended straight
//     past the conflict point by extend_m, for one that straddles it), heading within heading_deg (30
//     degrees) of it and on the truck's level. Its distance left to the conflict point and its speed
//     (held) give when its front reaches the zone's start and its rear end leaves the zone's end. An
//     AI trailer is no flow of its own: it moves with its tractor (combination_of; the tractor's
//     speed), and the combination's rear end counts the trailers behind each box. Stopped (below
//     stopped_mps 0.5 m/s): farther than waiting_m (15 m) from the zone it waits and is ignored, as is
//     any stopped vehicle of a flow with a traffic light whose state is not known (it waits at the
//     light); nearer, it enters as if it started now at other_launch_mps2 (1.5 m/s^2). A vehicle in
//     the truck's own lane before the zone (going its way, nearer its centre than the approach line)
//     is the truck's own flow and not counted.
//   Overlap: [truck in - margin_s, truck out + margin_s] against [other in, other out] (margin_s 2 s).
// The decision, junctions in the order of their stop positions: the first with a conflict to give way
// at is the stop, at its stop position. A new yield that needs more than decel_mps2 (2.5 m/s^2:
// v^2 / (2 d), d the distance from the front bumper to the stop position less stop_margin_m, as
// SignalStop's amber and unknown rules) is not taken: the truck goes through, as SignalStop's "too
// close to stop" (a vehicle that comes anyway is left to the emergency branch and the ACC). A yield
// once taken holds while the overlap lasts and release_s (0.5 s) after it went (a vehicle at the edge
// of the margins does not flip it every tick); then it is released and the junction is decided anew
// every tick, until the bumper passes its stop position.
// Traffic unknown (2026-12-01): with the traffic older than traffic_stale_s (0.5 s; World::traffic_age_s,
// planner yield_traffic_stale_s) a flow the truck would have to check (priority not below ours, not
// emptied by a fresh red or red-amber light) counts as one to give way to, reason "traffic unknown"
// (no vehicle, no intervals): a stale traffic is no empty road. The same rules as above: a new one
// that needs more than decel_mps2 is not taken ("too close to stop"), one taken holds. It is released
// as soon as fresh traffic arrives and the rule above says go (no release_s: nothing was seen to
// clear).
// The turn signal (junction_blinker): from the front bumper being max(before_m, before_s * speed)
// before a blinker span's start until the truck's reference point (x, y: the drive axle) passes the
// span's end. before_m 30 m (docs/39: about 3 s at town speed), before_s 3 s (P1-8): 30 m alone was
// 1.3 s at 85 km/h before an exit (the 2026-12-01 drive's replay); 3 s there is 71 m. JunctionSignal
// holds a span's signal once on until that end, so a truck slowing down (the lead shrinks with the
// speed) does not turn it off and on again.
// Stop positions: Junction::stop_s(), the same function for the yield and the stop sign
// (stop_sign.hpp): the stop line, else before the first conflict point (world.hpp's
// junction_conflict_stops, P1-8), else the prefab entry.
#include "control/junction_speed.hpp"
#include "planning/signal_stop.hpp"
#include "planning/world.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace planning {

struct YieldSettings {
    double range_m=150,margin_s=2;
    double lateral_m=2.5,heading_deg=30,extend_m=20;
    double stopped_mps=.5,waiting_m=15,other_launch_mps2=1.5;
    double launch_mps2=.8,lateral_accel_mps2=2,curve_decel_mps2=.45;
    double merge_straight_deg=20,merge_winding_deg=45,merge_long_m=30;
    double decel_mps2=2.5,stop_margin_m=2;
    double release_s=.5,stale_s=.5;
    // The traffic (World::traffic_age_s) older than this is unknown: the header's last rule.
    double traffic_stale_s=.5;
    double match_m=1;
    // yield_side_stop_lines: a junction on a lane file beside is the same stop within this distance,
    // m (stop position to stop position, plan view), as SignalStopSettings::side_match_m.
    double side_match_m=25;
    // drive_speed's junction speed cap in the passing speed (the header's rule); off: the old model.
    bool junction_speed_cap=false;
    JunctionCapSettings junction_cap;
};

struct YieldDecision {
    bool stop=false;
    bool junction=false;            // a junction with a conflict watched (the fields below are its)
    double s=NAN;                   // its stop position (provider arc length)
    uint64_t prefab_uid=0;
    double distance_m=NAN;          // front bumper to the stop position
    std::string reason;             // why, short; "" without a junction
    // The vehicle given way to (its combination's front vehicle) and the two intervals (s from now)
    // that overlap; 0 and NaN without a yield (also while clearing).
    uint64_t vehicle=0;
    double ours_in=NAN,ours_out=NAN,theirs_in=NAN,theirs_out=NAN;
    double clear_since=NAN;         // a held yield whose overlap went: since when (World::t)
    bool traffic_unknown=false;     // the yield is for a flow whose traffic is unknown (stale)
};

// The truck's motion ahead for the timing: positions are its displacement from now (m). From v0,
// accelerating at accel up to cruise; before curve_from slowing on a curve_decel ramp to v_curve,
// held through curve_to.
struct YieldProfile {
    double v0=0,accel=.8,cruise=INFINITY;
    double curve_from=INFINITY,curve_to=-INFINITY,v_curve=INFINITY,curve_decel=.45;
    double cap(double x) const {
        double c=cruise;
        if(x<curve_from) c=std::min(c,std::sqrt(v_curve*v_curve+2*curve_decel*(curve_from-x)));
        else if(x<=curve_to) c=std::min(c,v_curve);
        return c;
    }
    // Seconds to cover d (0 for d <= 0), in steps of 0.5 m (each at constant acceleration).
    double time_to(double d) const {
        double t=0,v=std::max(0.0,v0),x=0;
        while(x<d) {
            const double dx=std::min(.5,d-x);
            const double next=std::min(std::sqrt(v*v+2*accel*dx),cap(x+dx));
            const double mean=(v+next)/2;
            if(!(mean>1e-9)) return INFINITY;
            t+=dx/mean;v=next;x+=dx;
        }
        return t;
    }
};

// (x, y) against a line towards its last point, extended straight past it by extend_m: the length
// left along the line to its last point (negative past it), the distance from the line and the
// line's heading there.
struct OnApproach {double left=NAN,d=INFINITY,heading=0;};
inline OnApproach on_approach(const std::vector<std::array<double,2>>& line,double x,double y,double extend_m) {
    OnApproach out;
    if(line.size()<2) return out;
    double total=0;
    for(size_t i=0;i+1<line.size();++i) total+=std::hypot(line[i+1][0]-line[i][0],line[i+1][1]-line[i][1]);
    double along=0;
    for(size_t i=0;i+1<line.size();++i) {
        const double dx=line[i+1][0]-line[i][0],dy=line[i+1][1]-line[i][1],length=std::hypot(dx,dy);
        if(!(length>0)) continue;
        const bool last=i+2==line.size();
        const double t=std::clamp(((x-line[i][0])*dx+(y-line[i][1])*dy)/(length*length),0.0,last?1+extend_m/length:1.0);
        const double d=std::hypot(x-line[i][0]-t*dx,y-line[i][1]-t*dy);
        if(d<out.d) {out.d=d;out.left=total-(along+t*length);out.heading=std::atan2(dy,dx);}
        along+=length;
    }
    return out;
}

// The turn signal for a junction's turn (-1 left, 1 right, 0 none): the first blinker span, in path
// order, from when the front bumper is max(before_m, before_s * speed) before its start until the
// truck's reference point passes its end. span: that span, when given.
inline int junction_blinker(const World& w,double before_m=30,double before_s=3,JunctionBlinker* span=nullptr) {
    const double front=w.path_s+w.gap_front_m;
    const double lead=std::max(before_m,before_s*(std::isfinite(w.speed)?std::max(0.0,w.speed):0.0));
    for(const auto& j:w.junctions)
        for(const auto& b:j.blinkers)
            if(front>=b.s-lead && w.path_s<=b.s_end) {
                if(span) *span=b;
                return b.side;
            }
    return 0;
}

// junction_blinker with the hold: a span whose signal went on keeps it until the reference point
// passes its end (the span found again in the lane file by its ends and side within match_m: a new
// path from the provider moves s and drops the hold), then the window rule decides again. update()
// once per tick (Context::begin).
struct JunctionSignal {
    double before_m=30,before_s=3,match_m=1;
    int side=0;JunctionBlinker span;
    int update(const World& w) {
        if(side!=0)
            for(const auto& j:w.junctions)
                for(const auto& b:j.blinkers)
                    if(b.side==side && std::abs(b.s-span.s)<=match_m && std::abs(b.s_end-span.s_end)<=match_m && w.path_s<=b.s_end) {
                        span=b;
                        // A span nearer in path order whose window is open comes first.
                        JunctionBlinker first;
                        if(const int other=junction_blinker(w,before_m,before_s,&first);other!=0 && first.s<b.s-match_m) {side=other;span=first;}
                        return side;
                    }
        side=junction_blinker(w,before_m,before_s,&span);
        return side;
    }
};

namespace yield_detail {
// The traffic as the yield sees it, once per decision: per object its combination's front vehicle
// (the tractor of an AI trailer, combination_of), that vehicle's speed, the length of the boxes towed
// behind it and whether it is parked; and where it is against the truck's lane (for the own flow).
struct Box {
    const Object* o=nullptr;
    uint64_t front=0;double speed=0,behind=0;
    double lane_s=NAN,lane_d=INFINITY;bool lane_along=false;   // on the followed lane (provider s), going its way
};
inline std::vector<Box> boxes(const World& w) {
    std::vector<Box> out;
    std::unordered_map<uint64_t,size_t> index;
    for(size_t i=0;i<w.objects.size();++i) index.emplace(w.objects[i].id,i);
    std::vector<double> behind(w.objects.size(),0.0);
    for(const auto& o:w.objects) {
        uint64_t up=o.towed_by;
        for(int link=0;up && link<8;++link) {
            const auto it=index.find(up);
            if(it==index.end()) break;
            behind[it->second]+=o.length;up=w.objects[it->second].towed_by;
        }
    }
    const auto parked=[&w](uint64_t id) {return std::find(w.parked.begin(),w.parked.end(),id)!=w.parked.end();};
    const LanePath* lane=w.lane && w.lane->points.size()>=2?&*w.lane:nullptr;
    const double ego=lane?lane->project(w.x,w.y).s:0;
    for(size_t i=0;i<w.objects.size();++i) {
        const auto& o=w.objects[i];
        const uint64_t front=combination_of(w.objects,o.id);
        if(parked(o.id) || parked(front)) continue;
        Box b;b.o=&o;b.front=front;b.behind=behind[i];
        const auto it=index.find(front);
        b.speed=std::max(0.0,it!=index.end()?w.objects[it->second].speed:o.speed);
        if(lane) {
            const auto p=lane->project(o.x,o.y,std::max(0.0,ego-200),ego+400);
            if(p.segment+1<lane->points.size()) {
                const auto& A=lane->points[p.segment];const auto& B=lane->points[p.segment+1];
                b.lane_s=lane->start_s+p.s;b.lane_d=p.d;
                b.lane_along=std::cos(o.yaw-std::atan2(B.y-A.y,B.x-A.x))>std::cos(30*std::numbers::pi/180);
            }
        }
        out.push_back(b);
    }
    return out;
}

// A combination's interval at a conflict: the distance of its first box's front to the zone's start
// and of its last box's rear end past the zone's end, and its speed.
struct Group {double in=INFINITY,out=-INFINITY,speed=0;};

// The first vehicle of a flow whose interval overlaps the truck's (ours_in, ours_out) with margin_s;
// equal: the flow's priority is the truck's (first come). Writes the intervals into d.
inline bool flow_overlaps(const World& w,const YieldSettings& s,const Conflict& c,const ConflictFlow& f,bool equal,
                          const std::vector<Box>& traffic,double ours_in,double ours_out,YieldDecision& d) {
    const double r=c.radius_m,zone_start=c.s-r/2;
    const bool light_known=f.signal && f.signal_known && w.semaphores_age_s<=s.stale_s;
    const double heading_limit=std::cos(s.heading_deg*std::numbers::pi/180);
    std::unordered_map<uint64_t,Group> groups;
    for(const auto& b:traffic) {
        const auto& o=*b.o;
        if(other_level(o,w.z,w.grade,c.s-w.path_s)) continue;
        const auto p=on_approach(f.approach,o.x,o.y,s.extend_m);
        if(!(p.d<=s.lateral_m) || std::cos(o.yaw-p.heading)<=heading_limit) continue;
        // The truck's own flow: in its lane before the zone, nearer the lane than the approach line.
        if(b.lane_along && w.lane && b.lane_d<=w.lane->width/2 && b.lane_d<p.d && b.lane_s<zone_start) continue;
        auto& g=groups[b.front];
        g.in=std::min(g.in,p.left-r/2-o.length/2);
        g.out=std::max(g.out,p.left+r/2+o.length/2+b.behind);
        g.speed=b.speed;
    }
    for(const auto& [id,g]:groups) {
        if(g.out<=0) continue;                                   // out of the zone already
        double in,out;
        if(g.speed<s.stopped_mps) {
            if(equal || g.in>s.waiting_m || (f.signal && !light_known)) continue;   // waiting
            in=g.in>0?std::sqrt(2*g.in/s.other_launch_mps2):0;out=std::sqrt(2*g.out/s.other_launch_mps2);
        } else {in=std::max(0.0,g.in)/g.speed;out=g.out/g.speed;}
        if(equal && !(in<ours_in)) continue;                    // the truck arrives first
        if(ours_in-s.margin_s<out && in<ours_out+s.margin_s) {
            d.vehicle=id;d.ours_in=ours_in;d.ours_out=ours_out;d.theirs_in=in;d.theirs_out=out;
            return true;
        }
    }
    return false;
}

// The junction's passing speed on the followed lane (the curve speed rule), infinite when straight.
inline double passing_speed(const LanePath& lane,const Junction& j,double lateral_accel) {
    double k=0;
    for(double s=j.s;s<=j.s_end;s+=2) k=std::max(k,std::abs(lane.curvature(s-lane.start_s,10)));
    k=std::max(k,std::abs(lane.curvature(j.s_end-lane.start_s,10)));
    return k>1e-6?std::sqrt(lateral_accel/k):INFINITY;
}
// The passing speed of the yield's profile: the curve rule's, with junction_speed_cap also drive_speed's
// junction cap (control/junction_speed.hpp) on the lane's unblended radius over the span.
inline double passing_speed(const LanePath& lane,const Junction& j,const YieldSettings& s) {
    const double v=passing_speed(lane,j,s.lateral_accel_mps2);
    if(!s.junction_speed_cap) return v;
    return std::min(v,junction_cap(junction_radius(lane,j.s-lane.start_s,j.s_end-lane.start_s),s.junction_cap));
}

// How much the followed lane winds through the junction: the sum of its heading changes 2 m apart
// over the junction's span, degrees.
inline double winding_deg(const LanePath& lane,const Junction& j) {
    double total=0,previous=NAN;
    for(double s=j.s;s<=j.s_end+1e-9;s+=2) {
        const double h=lane.heading(s-lane.start_s);
        if(std::isfinite(previous)) total+=std::abs(h-previous);
        previous=h;
    }
    return total*180/std::numbers::pi;
}
// A motorway merge (not a stop; the header's rule): a merge in a junction that turns little, through
// which the path winds little (a roundabout straight through turns 0 but winds), with a turn signal
// span on the path or a long zone.
inline bool on_ramp_merge(const LanePath& lane,const Junction& j,const Conflict& c,const YieldSettings& s) {
    return c.kind=="merge" && std::abs(j.turn_deg)<s.merge_straight_deg && (!j.blinkers.empty() || c.radius_m>=s.merge_long_m) &&
           winding_deg(lane,j)<s.merge_winding_deg;
}
} // namespace yield_detail

inline YieldDecision junction_yield(const World& w,const YieldSettings& s,const YieldDecision& previous) {
    YieldDecision out;
    if(!w.lane || w.lane->points.size()<2 || w.conflicts.empty()) return out;
    const auto& lane=*w.lane;
    const double front=w.path_s+w.gap_front_m,rear=w.path_s-w.gap_rear_m,v=std::max(0.0,w.speed);
    std::vector<const Junction*> order;
    for(const auto& j:w.junctions) order.push_back(&j);
    std::stable_sort(order.begin(),order.end(),[](const Junction* a,const Junction* b) {return a->stop_s()<b->stop_s();});
    std::vector<yield_detail::Box> traffic;bool traffic_read=false;
    const bool traffic_known=w.traffic_age_s<=s.traffic_stale_s;
    std::optional<YieldDecision> first;   // the nearest junction watched, for a go
    for(const auto* j:order) {
        const double stop=j->stop_s();
        if(front>stop) continue;                                 // committed
        YieldDecision d;
        d.junction=true;d.s=stop;d.prefab_uid=j->prefab_uid;d.distance_m=stop-front;
        YieldProfile profile;
        profile.v0=v;profile.accel=s.launch_mps2;profile.curve_decel=s.curve_decel_mps2;
        // The cruise speed: the set speed, or the speed when higher; none (no cap) standing without one.
        const double cruise=std::max(w.set_speed,v);
        profile.cruise=cruise>.5?cruise:INFINITY;
        profile.curve_from=j->s-w.path_s;profile.curve_to=j->s_end-w.path_s;
        // Junctions beyond range have no conflict watched: the passing speed is not needed there.
        profile.v_curve=j->s-s.match_m-front>s.range_m?INFINITY:yield_detail::passing_speed(lane,*j,s);
        // watched: a conflict of this junction in range; yielding: a flow not below the truck's
        // priority (the reason for a go is then "clear", else "our priority"); wants: one overlaps.
        bool watched=false,yielding=false,wants=false;
        for(const auto& c:w.conflicts) {
            if(wants) break;
            if(c.prefab_uid!=j->prefab_uid || c.s<j->s-s.match_m || c.s>j->s_end+s.match_m) continue;
            if(c.s-front>s.range_m) continue;
            if(yield_detail::on_ramp_merge(lane,*j,c,s)) continue;
            const double zone_in=c.s-c.radius_m/2,zone_out=c.s+c.radius_m/2;
            if(zone_out-rear<=0) continue;                       // the truck is through
            watched=true;
            const double ours_in=profile.time_to(zone_in-front),ours_out=profile.time_to(zone_out-rear);
            for(const auto& f:c.others) {
                if(f.priority<c.own_priority) continue;
                yielding=true;
                if(f.signal && f.signal_known && w.semaphores_age_s<=s.stale_s &&
                   (f.signal_state==signal_state::red || f.signal_state==signal_state::amber_to_green)) continue;
                if(!traffic_known) {d.reason="traffic unknown";d.traffic_unknown=true;wants=true;break;}
                if(!traffic_read) {traffic=yield_detail::boxes(w);traffic_read=true;}
                // A give way sign: an equal flow has priority over the truck (the header's rule).
                const bool equal=f.priority==c.own_priority,first_come=equal && !j->give_way_sign;
                if(yield_detail::flow_overlaps(w,s,c,f,first_come,traffic,ours_in,ours_out,d)) {
                    d.reason=first_come?"a vehicle that arrives first, equal priority "+std::to_string(f.priority):
                             equal?"a vehicle with equal priority "+std::to_string(f.priority)+" (give way sign)":
                             "a vehicle with priority "+std::to_string(f.priority)+" over our "+std::to_string(c.own_priority);
                    wants=true;break;
                }
            }
        }
        if(!watched) continue;
        const bool held=previous.stop && previous.prefab_uid==j->prefab_uid && std::abs(previous.s-stop)<s.match_m;
        if(wants) {
            if(!held) {
                const double margin=d.distance_m-s.stop_margin_m;
                const double decel=margin>0?v*v/(2*margin):v<.1?0:INFINITY;
                if(decel>s.decel_mps2) {
                    d.reason="too close to stop";d.vehicle=0;d.ours_in=d.ours_out=d.theirs_in=d.theirs_out=NAN;d.traffic_unknown=false;
                    if(!first) first=d;
                    continue;
                }
            }
            d.stop=true;
            return d;
        }
        // A held yield for unknown traffic is released at once: nothing was seen to clear.
        if(held && !previous.traffic_unknown) {
            d.clear_since=std::isfinite(previous.clear_since)?previous.clear_since:w.t;
            if(w.t-d.clear_since<s.release_s) {d.stop=true;d.reason="clearing";return d;}
            d.clear_since=NAN;
        }
        d.reason=yielding?"clear":"our priority";
        if(!first) first=d;
    }
    return first?*first:out;
}

// The decided yield on the lane files beside the followed one, by signal_stop.hpp's side_stop_lines
// rule: a junction of the same prefab whose stop position, in plan view, is the nearest of that
// prefab's to the decided one and within side_match_m of it. Empty without a stop.
inline std::vector<SideStopLine> yield_side_stop_lines(const World& w,const YieldDecision& d,const YieldSettings& settings) {
    std::vector<SideStopLine> out;
    if(!d.stop || !w.lane || !std::isfinite(d.s)) return out;
    const auto line=w.lane->at(d.s-w.lane->start_s);
    for(const int side:{-1,1}) {
        const auto& lane=w.side(side);
        if(!lane || lane->path_id==w.lane->path_id) continue;
        double nearest=INFINITY,best_s=NAN;
        for(const auto& j:w.side_junctions(side)) {
            if(j.prefab_uid!=d.prefab_uid || !std::isfinite(j.stop_s())) continue;
            const auto p=lane->at(j.stop_s()-lane->start_s);
            const double distance=std::hypot(p.x-line.x,p.y-line.y);
            if(distance<nearest) {nearest=distance;best_s=j.stop_s();}
        }
        if(nearest<=settings.side_match_m) out.push_back({uint64_t(lane->path_id),best_s,side,0});
    }
    return out;
}

} // namespace planning
