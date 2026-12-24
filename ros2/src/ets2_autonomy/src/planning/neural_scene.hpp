#pragma once
// The scene the trajectory policies read (the samples' scene without "future", apps/sim/python/traj_policy.py,
// apps/learn/mppi): the ego frame, x forward from the drive axle, y left. sim_city's samples and policy
// calls and the planner's neural policy child build it here from the planner's Context and the caller's ego, lanes,
// objects and their past.
#include "control/junction_speed.hpp"
#include "control/truck_rig.hpp"
#include "control/speed_limit_preview.hpp"
#include "perception/local_map.hpp"
#include "planning/behavior.hpp"
#include "planning/low_speed_zone.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <map>
#include <numbers>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace planning::scene {

inline double round_to(double v,double step) {return std::round(v/step)*step;}
// The curve speeds difference the headings of route points 2 m apart: 1 cm steps moved a 70 km/h bend by 2 m/s.
inline constexpr double position_step_m=1e-4;
// JSON has no NaN or infinity (nlohmann writes them as null): every number of the scene is finite.
inline double finite_or(double v,double fallback) {return std::isfinite(v)?v:fallback;}

// The ego at the drive axle (ROS world) and its state. steer: the front wheel angle (rad); speed_limit:
// the game's (m/s, 0 none, not finite unknown); lever: the turn signal (-1, 0, 1); trailer: the hitch
// behind the drive axle, the trailer's wheelbase (0: no trailer) and its length. z: the road's height
// there, grade: its grade (rad, uphill positive), both NaN unknown. lift_axle_down: the tractor's lift
// axle is down (kinematic_axles.hpp's lift_axle_down), which picks the policy's rig model ("tag_axle").
// The speed rule drive_speed drives by (the scene's ego "limit_rule" and "style"): for a speed limit l the
// speed min(max(0, l (1 + limit_tolerance) - limit_margin_mps), limit_max_mps) (speed_limit_preview.hpp's
// limit_target, autopilot.hpp's top speed; limit_max_mps not finite: none), reached ahead at limit_decel_mps2;
// the curve rule's lateral acceleration and deceleration (driving_style.hpp at the rig's mass, the trailer's
// or the solo value). NaN: unknown, the policy's own.
struct SpeedRule {
    double limit_tolerance=0,limit_margin_mps=0,limit_max_mps=INFINITY,limit_decel_mps2=NAN;
    double curve_lateral_mps2=NAN,curve_decel_mps2=NAN;
};
struct Ego {
    double t=0,x=0,y=0,yaw=0,v=0,a=0,yaw_rate=0,hitch=0,steer=0,set_speed=0,speed_limit=NAN;
    double z=NAN,grade=NAN;
    int lever=0;
    double trailer_c_m=0,trailer_l2_m=0,trailer_length_m=0;
    bool lift_axle_down=false;
    SpeedRule rule;
    control::TrailerLink lead,tail;
    double second_hitch=NAN;
    // Keep the rear corner and clearance beside it inside both the route and the obstacle field.
    double tail_extent_m() const {
        return tail.wheelbase_m>0?trailer_c_m+trailer_l2_m+tail.hitch_offset_m+tail.rear_m+tail.half_width_m:0;
    }
};
// The speed the rule keeps for limit limit_mps (> 0).
inline double limit_speed(double limit_mps,const SpeedRule& r) {
    return std::min(std::max(0.0,limit_mps*(1+r.limit_tolerance)-r.limit_margin_mps),r.limit_max_mps);
}
// A lane centre line (ROS world points about 2 m apart): rel 0 the followed chain, -1/1 the lanes beside it.
struct Lane {
    std::string id;std::optional<int> rel;bool on_route=false,junction=false;double width_m=0;
    std::vector<std::array<double,2>> pts;
};
// kind: 0 car, 1 truck or bus; z: the height of the road under it (NaN unknown: the ego's level).
struct Object {double x=0,y=0,yaw=0,v=0,length=0,width=0,a=0;int kind=0;uint64_t id=0;double z=NAN;uint8_t blinker_state=128;};
struct Seen {uint64_t id=0;double x=0,y=0,yaw=0,v=0;};
using Past=std::deque<std::pair<double,std::vector<Seen>>>;
// level_dz_m: an object whose road is farther than this from the ego's road carried along its grade is
// on another level (an overpass, or the road under a bridge) and not in the scene (lane_gap.hpp's rule).
// curve_ahead_m, curve_step_m, curve_window_m: drive_speed's curve speed rule's reach, step and curvature window
// (control/curve_speed.hpp as session.cpp calls it).
struct Settings {
    double route_behind_m=20,route_ahead_m=120,route_step_m=2;
    double curve_ahead_m=700,curve_step_m=5,curve_window_m=10;
    double lane_radius_m=80,object_radius_m=80,junction_m=150;
    double past_step_s=.5,past_s=1,past_match_s=.011;   // a past snapshot within past_match_s of each step
    double level_dz_m=other_level_m;
    double curve_observation_mps2=INFINITY;
};
// The reach the trajectory policies drive with (the planner's neural policy child, sim_city with a trajectory
// policy): the route line far enough ahead for the plan's horizon at motorway speed. The defaults above
// are the training samples' reach.
inline Settings policy_settings() {
    Settings s;
    s.route_ahead_m=260;s.lane_radius_m=s.route_ahead_m;s.object_radius_m=200;s.junction_m=260;s.past_s=2;
    s.curve_observation_mps2=1.5;  // Include bends relevant to v3 even with a faster game style.
    return s;
}

// The policy steers the reference tractor of the tag axle's state; its answer's steering for this truck
// follows the same curvature.
inline void steer_for_rig(nlohmann::json& answer,const control::RigModel& rig,bool tag_axle_down) {
    const auto reference=control::rig_model_for_tag_axle(tag_axle_down);
    const auto controls=answer.find("controls");
    if(rig.wheelbase_m==reference.wheelbase_m || controls==answer.end() || !controls->is_object()) return;
    const auto steer=controls->find("steer");
    if(steer==controls->end() || !steer->is_array()) return;
    for(auto& value:*steer) if(value.is_number()) value=control::same_curvature(value.get<double>(),reference,rig);
}

// route: the planner's followed lane and the drive axle's s on it (route_s, the lane's own s); axle_s and
// front_s: the drive axle's and the front bumper's s on the provider's path (the events' s).
inline nlohmann::json build(const Context& c,const Ego& ego,const LanePath& route,double route_s,double axle_s,double front_s,
                            const std::vector<Lane>& lanes,const std::vector<Object>& objects,const Past& past,const Settings& settings) {
    const auto& w=c.w;
    const double cy=std::cos(ego.yaw),sy=std::sin(ego.yaw);
    const auto local=[&](double x,double y) {return std::array<double,2>{round_to((x-ego.x)*cy+(y-ego.y)*sy,position_step_m),round_to(-(x-ego.x)*sy+(y-ego.y)*cy,position_step_m)};};
    const auto heading=[&](double yaw) {return round_to(std::remainder(yaw-ego.yaw,2*std::numbers::pi),.001);};
    nlohmann::json scene;
    scene["v"]=2;
    scene["t"]=round_to(finite_or(ego.t,0),.01);
    const auto fsm=c.fsm.state();
    const char* state=fsm==LaneChangeFsm::Signal?"signal":fsm==LaneChangeFsm::WaitGap?"wait_gap":fsm==LaneChangeFsm::Execute?"execute":"none";
    const int side=std::string(state)=="none"?0:c.fsm.side();
    scene["ego"]={{"v",round_to(finite_or(ego.v,0),.01)},{"a",round_to(finite_or(ego.a,0),.01)},{"yaw_rate",round_to(finite_or(ego.yaw_rate,0),.0001)},
                  {"hitch",round_to(finite_or(ego.hitch,0),.0001)},{"steer",round_to(finite_or(ego.steer,0),.0001)},{"set_speed",finite_or(ego.set_speed,0)},
                  {"speed_limit",finite_or(ego.speed_limit,-1.0)},{"lever",ego.lever},{"lane_change",{{"state",state},{"side",side}}},
                  {"tag_axle",ego.lift_axle_down?"lowered":"raised"},
                  {"trailer",{{"c_m",finite_or(ego.trailer_c_m,0)},{"l2_m",finite_or(ego.trailer_l2_m,0)},{"length_m",finite_or(ego.trailer_length_m,0)}}}};
    const bool two=ego.tail.wheelbase_m>0 && std::isfinite(ego.second_hitch);
    if(two || ego.lead.half_width_m>0) {
        // Body limits are signed distances from each kingpin. The B-double's first box
        // starts behind its kingpin, above a longer, narrower chassis.
        const auto bounds=[](const auto& link) {
            return nlohmann::json{{"front_m",link.front_m},{"rear_m",link.rear_m},{"half_width_m",link.half_width_m}};
        };
        auto& t=scene["ego"]["trailer"];
        t.update(bounds(ego.lead));
        if(ego.lead.chassis.half_width_m>0) t["chassis"]=bounds(ego.lead.chassis);
        if(two) {
            auto& tail=t["second"]=bounds(ego.tail);
            tail["c_m"]=ego.tail.hitch_offset_m;tail["l2_m"]=ego.tail.wheelbase_m;
            tail["hitch"]=round_to(ego.second_hitch,.0001);
        }
    }
    {
        const auto& r=ego.rule;
        nlohmann::json rule={{"tolerance",round_to(finite_or(r.limit_tolerance,0),1e-4)},{"margin_mps",round_to(finite_or(r.limit_margin_mps,0),1e-4)}};
        if(std::isfinite(r.limit_max_mps) && r.limit_max_mps>0) rule["max_mps"]=round_to(r.limit_max_mps,1e-4);
        if(std::isfinite(r.limit_decel_mps2) && r.limit_decel_mps2>0) rule["deceleration_mps2"]=round_to(r.limit_decel_mps2,1e-4);
        scene["ego"]["limit_rule"]=std::move(rule);
        auto style=nlohmann::json::object();
        if(std::isfinite(r.curve_lateral_mps2) && r.curve_lateral_mps2>0) style["curve_lateral_mps2"]=round_to(r.curve_lateral_mps2,1e-4);
        if(std::isfinite(r.curve_decel_mps2) && r.curve_decel_mps2>0) style["curve_deceleration_mps2"]=round_to(r.curve_decel_mps2,1e-4);
        scene["ego"]["style"]=std::move(style);
    }
    const auto finite_point=[](const std::array<double,2>& p) {return std::isfinite(p[0]) && std::isfinite(p[1]);};
    auto path=nlohmann::json::array();
    const double behind=std::max(settings.route_behind_m,std::ceil(ego.tail_extent_m()/settings.route_step_m)*settings.route_step_m);
    const double step=settings.route_step_m,phase=std::ceil((route_s-behind)/step)*step-route_s;
    for(double d=phase;d<=settings.route_ahead_m;d+=step) {
        if(!(route_s+d>=0 && route_s+d<=route.points.back().s)) continue;
        const auto p=route.at(route_s+d);
        if(const auto q=local(p.x,p.y);finite_point(q)) path.push_back(q);
    }
    scene["route"]=std::move(path);
    // The followed lane's curves to drive_speed's curve reach, past the route line too: every curve_step_m from the
    // drive axle, the distance and the lane's |curvature| (1/m) over curve_window_m, where the curve rule's speed
    // sqrt(curve_lateral_mps2 / |curvature|) is below the set speed (with no curve_lateral_mps2, every bend).
    {
        auto curves=nlohmann::json::array();
        const double end=std::min(route_s+settings.curve_ahead_m,route.points.back().s);
        const double a_lat=std::min(ego.rule.curve_lateral_mps2,settings.curve_observation_mps2);
        for(double s=std::floor(route_s/settings.curve_step_m)*settings.curve_step_m;s<=end && settings.curve_step_m>0;s+=settings.curve_step_m) {
            const double k=std::abs(route.curvature(s,settings.curve_window_m));
            if(!(k>1e-6)) continue;
            if(std::isfinite(a_lat) && a_lat>0 && !(std::sqrt(a_lat/k)<finite_or(ego.set_speed,0))) continue;
            curves.push_back({std::max(0.,round_to(s-route_s,.1)),round_to(k,1e-5)});
        }
        scene["curves"]=std::move(curves);
    }
    {
        auto out=nlohmann::json::array();
        for(const auto& lane:lanes) {
            auto pts=nlohmann::json::array();
            for(const auto& p:lane.pts) if(std::hypot(p[0]-ego.x,p[1]-ego.y)<=settings.lane_radius_m) pts.push_back(local(p[0],p[1]));
            if(pts.empty()) continue;
            out.push_back({{"id",lane.id},{"rel",lane.rel?nlohmann::json(*lane.rel):nlohmann::json()},{"on_route",lane.on_route},
                           {"kind",lane.junction?"junction":"road"},{"width_m",round_to(finite_or(lane.width_m,0),.01)},{"speed_limit",-1.0},{"pts",std::move(pts)}});
        }
        scene["lanes"]=std::move(out);
    }
    std::set<uint64_t> listed;
    auto rows=nlohmann::json::array();
    // Keep the nine-column object rows readable by existing policies. TrafficState bits by ID, 128 unknown.
    auto blinkers=nlohmann::json::object();
    for(const auto& o:objects) {
        if(!(std::hypot(o.x-ego.x,o.y-ego.y)<=settings.object_radius_m)) continue;
        if(!std::isfinite(o.yaw) || !std::isfinite(o.v) || !std::isfinite(o.length) || !std::isfinite(o.width)) continue;
        if(other_level_at(o.z,ego.z,ego.grade,(o.x-ego.x)*cy+(o.y-ego.y)*sy,settings.level_dz_m)) continue;
        const auto p=local(o.x,o.y);
        rows.push_back({p[0],p[1],heading(o.yaw),round_to(o.v,.01),round_to(o.length,.01),round_to(o.width,.01),round_to(finite_or(o.a,0),.01),o.kind,o.id});
        blinkers[std::to_string(o.id)]=o.blinker_state;
        listed.insert(o.id);
    }
    scene["objects"]=std::move(rows);
    scene["blinker_state"]=std::move(blinkers);
    auto before=nlohmann::json::object();
    for(int k=1;k*settings.past_step_s<=settings.past_s+1e-9;++k) {
        const double dt=-k*settings.past_step_s;
        auto it=past.end();double best=settings.past_match_s;
        for(auto i=past.begin();i!=past.end();++i) {
            const double e=std::abs(i->first-(ego.t+dt));
            if(e<best) {best=e;it=i;}
        }
        if(it==past.end()) continue;
        for(const auto& s:it->second) {
            if(!listed.count(s.id) || !std::isfinite(s.yaw) || !std::isfinite(s.v)) continue;
            const auto p=local(s.x,s.y);
            if(!finite_point(p)) continue;
            before[std::to_string(s.id)].push_back({round_to(dt,.01),p[0],p[1],heading(s.yaw),round_to(s.v,.01)});
        }
    }
    scene["objects_past"]=std::move(before);
    const auto stop=c.stop_in_force();
    scene["stop"]={{"reason",stop.reason},{"distance_m",std::isfinite(stop.distance_m)?round_to(stop.distance_m,.1):-1.0}};
    auto lights=nlohmann::json::array();
    double nearest_green=INFINITY;
    for(const auto& l:w.lights) {
        const double d=l.s-front_s;
        if(!(d>=-5 && d<=250)) continue;
        lights.push_back({round_to(d,.1),l.known?int(l.state):-1,std::isfinite(l.time_remaining_s)?round_to(l.time_remaining_s,.1):-1.0});
        // A transition just after this observation leaves one policy interval
        // less than the full amber. At the crossover speed, both a stop after
        // reaction and passage before red are possible with the same margin.
        // Only the phase duration is used, never the remaining green time.
        const auto& rule=c.signal_settings;
        if(!c.signals || !l.known || l.state!=signal_state::green || !(w.semaphores_age_s<=rule.stale_s)
           || !(d>0 && d<nearest_green) || !std::isfinite(l.amber_s)) continue;
        constexpr double policy_period_s=.1;
        const double seconds=l.amber_s-policy_period_s;
        const double a=rule.red_decel_mps2*rig_brake_share(w.brake_factor);
        const double b=a*(seconds-rule.reaction_s),margin=rule.stop_margin_m;
        const double disc=b*b-4*a*margin;
        if(!(b>0 && disc>=0) || d+margin<=ego.v*seconds) continue;
        const double v=b+std::sqrt(disc);
        scene["ego"]["green_approach"]={{"distance_m",d},{"speed_mps",v},{"clear_m",v*seconds-margin}};
        nearest_green=d;
    }
    scene["lights"]=std::move(lights);
    // The followed path's speed limit events to the reach, from the last one the drive axle passed less than
    // LimitPreviewSettings::hold_m ago (drive_speed's preview holds a passed limit that long): the distance from
    // the front bumper to where the map's limit starts (negative once passed) and the limit there (m/s, 0 none).
    // The low-speed zone spans (low_speed_zone.hpp, Context::zones) on the followed lane are limits too: the
    // zone speed from a span's start to its end, where the map's limit there comes back (0 without an event
    // before it), both kept until the drive axle is hold_m past the end; a map limit inside a span is at most
    // the zone speed. The third value: 0 a map limit (the ego's limit_rule applies), 1 the zone speed (as it is).
    std::vector<std::array<double,3>> limit_rows;
    const double hold_m=LimitPreviewSettings{}.hold_m,zone_mps=c.zone_settings.speed_mps;
    const auto spans=w.lane && c.zones.path_id==w.lane->path_id && zone_mps>0?zone_speed_spans(c.zones):std::vector<std::array<double,2>>{};
    const auto in_span=[&spans](double s) {return std::any_of(spans.begin(),spans.end(),[s](const auto& z) {return s>=z[0] && s<z[1];});};
    for(const auto& e:w.speed_limits) {
        const double d=e.s-front_s;
        if(!(axle_s<e.s+hold_m && d<=settings.route_ahead_m)) continue;
        if(!in_span(e.s)) limit_rows.push_back({d,e.limit_mps,0});
        else if(e.limit_mps>0 && limit_speed(e.limit_mps,ego.rule)<zone_mps) limit_rows.push_back({d,e.limit_mps,0});
        else limit_rows.push_back({d,zone_mps,1});
    }
    for(const auto& z:spans) {
        if(!(axle_s<z[1]+hold_m) || z[0]-front_s>settings.route_ahead_m) continue;
        limit_rows.push_back({z[0]-front_s,zone_mps,1});
        if(z[1]-front_s<=settings.route_ahead_m && !in_span(z[1])) limit_rows.push_back({z[1]-front_s,finite_or(map_limit_at(w.speed_limits,NAN,z[1]),0.0),0});
    }
    std::stable_sort(limit_rows.begin(),limit_rows.end(),[](const auto& a,const auto& b) {return a[0]<b[0];});
    auto limits=nlohmann::json::array();
    for(const auto& r:limit_rows) limits.push_back({round_to(r[0],.1),round_to(r[1],.001),int(r[2])});
    scene["speed_limits"]=std::move(limits);
    // The approach to a low-speed zone starts before the reach above: the next span on the followed lane (m from
    // the front bumper to its start), its speed and the deceleration of the planner's own cap (zone_speed_cap).
    for(const auto& z:spans) if(const double d=z[0]-front_s;d>0) {
        scene["ego"]["zone_approach"]={{"distance_m",round_to(d,.1)},{"speed_mps",round_to(zone_mps,.001)},{"deceleration_mps2",c.zone_settings.approach_decel_mps2}};
        break;
    }
    // The junctions on the followed path within junction_m (the one the truck is in too): the entry's
    // distance from the drive axle, the turn (30 degrees either way), the signs and the conflict points
    // (the highest priority of their other flows; none of a motorway merge, yield_detail::on_ramp_merge, which the yield
    // passes too). end_m: the exit's distance from the drive axle. cap_mps: with the yield's junction_speed_cap (drive_speed's junction_speed_cap) the junction cap on the followed lane's radius
    // over the span (control/junction_speed.hpp at the style's settings, junction_yield.hpp's passing_speed), left
    // out without a cap.
    auto junctions=nlohmann::json::array();
    if(w.lane) {
        for(const auto& j:w.junctions) {
            if(!(j.s_end>=axle_s && j.s-axle_s<=settings.junction_m)) continue;
            auto conflicts=nlohmann::json::array();
            for(const auto& k:w.conflicts) {
                if(k.prefab_uid!=j.prefab_uid || !(k.s>=j.s-5 && k.s<=j.s_end+5)) continue;
                if(yield_detail::on_ramp_merge(*w.lane,j,k,c.yield_settings)) continue;
                const double ls=std::clamp(k.s-w.lane->start_s,0.0,w.lane->points.back().s);
                const auto p=w.lane->at(ls);const auto q=local(p.x,p.y);
                if(!finite_point(q)) continue;
                int theirs=0;for(const auto& o:k.others) theirs=std::max(theirs,o.priority);
                conflicts.push_back({round_to(k.s-axle_s,.1),q[0],q[1],k.own_priority,theirs});
            }
            nlohmann::json row={{"d_m",round_to(j.s-axle_s,.1)},{"end_m",round_to(j.s_end-axle_s,.1)},{"turn",j.turn_deg>30?"left":j.turn_deg<-30?"right":"straight"},
                                {"stop_sign",j.stop_sign},{"give_way_sign",j.give_way_sign},{"conflicts",std::move(conflicts)}};
            if(c.yield_settings.junction_speed_cap) {
                const double cap=::junction_cap(::junction_radius(*w.lane,j.s-w.lane->start_s,j.s_end-w.lane->start_s),c.yield_settings.junction_cap);
                if(std::isfinite(cap)) row["cap_mps"]=round_to(cap,.001);
            }
            junctions.push_back(std::move(row));
        }
    }
    scene["junctions"]=std::move(junctions);
    // The yield's courtesy (junction_yield.hpp's merge rule at crossings): the deceleration asked of a priority
    // vehicle now (rising with the truck's wait at the yield held), the gap and time gap it keeps to the zone and
    // how much further on it is taken to be.
    {
        const auto& ys=c.yield_settings;
        const double waited=c.yield_stop.stop && std::isfinite(c.yield_stop.waiting_since)?w.t-c.yield_stop.waiting_since:NAN;
        scene["yield_courtesy"]={{"on",ys.cross_follow},{"decel_mps2",round_to(yield_detail::courtesy_decel(ys,waited),.001)},{"gap_m",ys.follow_gap_m},
                                 {"headway_s",ys.follow_headway_s},{"lead_s",ys.margin_s},{"margin_max_s",ys.margin_max_s}};
    }
    // 정지 판단이 사용한 GPS 구간에서 목적지까지 남은 거리.
    scene["goal"]=nullptr;
    if(w.route_goal && w.route_goal->polyline.size()>=2) {
        const double d_m=route_remaining(w,ego.x,ego.y);
        const auto g=local(w.route_goal->goal[0],w.route_goal->goal[1]);
        if(std::isfinite(d_m) && finite_point(g)) scene["goal"]={{"d_m",round_to(d_m,.1)},{"x",g[0]},{"y",g[1]}};
    }
    scene["decision"]=c.decision;
    scene["teacher"]={{"want_side",c.want_side},{"yield_wait",c.yield_stop.stop}};
    return scene;
}

// RFC 4648 base64 with padding (Python's base64.b64encode).
inline std::string base64(const std::vector<uint8_t>& bytes) {
    static constexpr char digits[]="ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    out.reserve((bytes.size()+2)/3*4);
    for(size_t i=0;i<bytes.size();i+=3) {
        const size_t n=std::min<size_t>(3,bytes.size()-i);
        const uint32_t v=uint32_t(bytes[i])<<16|(n>1?uint32_t(bytes[i+1])<<8:0u)|(n>2?uint32_t(bytes[i+2]):0u);
        out+=digits[v>>18&63];out+=digits[v>>12&63];
        out+=n>1?digits[v>>6&63]:'=';
        out+=n>2?digits[v&63]:'=';
    }
    return out;
}

// The near occupancy grid (apps/learn/mppi/near.py, the scene field "near"): the local map's cells that
// overlap the ego rectangle [x_min, x_max] x [y_min, y_max] (drive axle frame), as their world-aligned
// bounding block, not resampled. Cell (i, j) of the field is map cell (i0 + i, j0 + j); bit j nx + i, most
// significant bit of each byte first, is 1 for an obstacle. x, y: the block's corner (i0, j0) cell_m in the
// ego frame; yaw: -(ego yaw).
struct NearSettings {
    double x_min=-15,x_max=50,y_min=-20,y_max=20;
    double max_grid_age_s=1;     // a grid within this long, else no field
};
inline nlohmann::json near_field(const perception::LocalObstacleMap& map,double t_s,const Ego& ego,const NearSettings& s={}) {
    const double cell=map.settings().cell_m;
    const double c=std::cos(ego.yaw),sn=std::sin(ego.yaw);
    double x_lo=INFINITY,x_hi=-INFINITY,y_lo=INFINITY,y_hi=-INFINITY;
    for(const double u:{std::min(s.x_min,-ego.tail_extent_m()),s.x_max}) for(const double v:{s.y_min,s.y_max}) {
        const double wx=ego.x+u*c-v*sn,wy=ego.y+u*sn+v*c;
        x_lo=std::min(x_lo,wx);x_hi=std::max(x_hi,wx);y_lo=std::min(y_lo,wy);y_hi=std::max(y_hi,wy);
    }
    const auto i0=int64_t(std::floor(x_lo/cell)),i1=int64_t(std::floor(x_hi/cell));
    const auto j0=int64_t(std::floor(y_lo/cell)),j1=int64_t(std::floor(y_hi/cell));
    const int64_t nx=i1-i0+1,ny=j1-j0+1;
    std::vector<uint8_t> bits(size_t((nx*ny+7)/8),0);
    map.for_each_obstacle_cell(t_s,[&](int64_t i,int64_t j) {
        if(i<i0 || i>i1 || j<j0 || j>j1) return;
        const int64_t k=(j-j0)*nx+(i-i0);
        bits[size_t(k/8)]|=uint8_t(0x80u>>(k%8));
    });
    const double ox=double(i0)*cell-ego.x,oy=double(j0)*cell-ego.y;
    const auto places=[](double v,double scale) {return std::round(v*scale)/scale;};
    return {{"cell",cell},{"x",places(ox*c+oy*sn,1e4)},{"y",places(-ox*sn+oy*c,1e4)},{"yaw",places(std::remainder(-ego.yaw,2*std::numbers::pi),1e6)},
            {"nx",nx},{"ny",ny},{"bits",base64(bits)}};
}
// The field with a grid at most max_grid_age_s old (grid_age_s infinite: none yet).
inline std::optional<nlohmann::json> near_if_fresh(const perception::LocalObstacleMap& map,double t_s,double grid_age_s,const Ego& ego,const NearSettings& s={}) {
    if(!(grid_age_s<=s.max_grid_age_s)) return std::nullopt;
    return near_field(map,t_s,ego,s);
}

// 출구의 허용 순위는 왼쪽부터 0. 음수는 왼쪽, 양수는 오른쪽이다.
// 직전 차로 증감으로 현재 순위를 입구에 대응할 수 없으면 추정하지 않는다.
inline void exit_requirement(nlohmann::json& data,const World& w) {
    if(!w.lane) return;
    for(const auto& e:w.route) {
        const double ahead=e.deadline_s()-w.path_s;
        if(ahead<0 || e.lanes_ok.empty()) continue;
        if(e.lane<0 || !route_lanes_hold(*w.lane,w.path_s,e.s)) return;
        int target=e.lanes_ok.front();
        for(int k:e.lanes_ok) if(std::abs(k-e.lane)<std::abs(target-e.lane)) target=k;
        data["exit_need"]={{"delta",target-e.lane},{"distance_m",ahead}};
        return;
    }
}

// 한 차로 파일에는 여러 갈림길이 들어간다. 같은 교차로를 지나는 이웃 차로의
// lanes_ok를 입구 순위와 대조하여 그 다음 분기의 요구를 앞 구간에 적용하지 않는다.
// 정책이 그 차로에서 출구 쪽으로 옮기기 시작할 거리에 추월할 시간을 더한 것보다 먼 출구는 아직 그 차로를 떠날 이유가 아니다.
inline constexpr double exit_lane_s=45,exit_far_m=1500,pass_s=20;
inline double on_route_until(const World& w,const LanePath& lane,const std::vector<Junction>& junctions) {
    const LanePath::RouteNeed* next=nullptr;
    for(const auto& need:lane.route_needs) if(!need.lanes_ok.empty() && (!next || need.s<next->s)) next=&need;
    if(next) {
        int lanes=std::numeric_limits<int>::max();
        for(int k:next->lanes_ok) lanes=std::min(lanes,std::abs(k-next->lane));
        const double v=std::max(w.speed,w.set_speed),here=lane.start_s+lane.project(w.x,w.y).s;
        if(next->s-here>std::min(exit_far_m,exit_lane_s*lanes*v)+pass_s*v) return next->s;
    }
    double through=-INFINITY;
    for(const auto& j:junctions) {
        if(misses_exit_before(lane,j.s_end)) return through;
        int rank=lane.lane_rank;
        for(const auto& c:lane.lane_counts) {
            if(c.s>=j.s) break;
            rank=c.rank;
        }
        if(rank<0) continue;
        for(const auto* other:{&w.lane,&w.left,&w.right}) {
            if(!*other || &**other==&lane) continue;
            for(const auto& need:(*other)->route_needs) {
                if(need.lanes_ok.empty() || prefab_uid_from_hex(need.prefab)!=j.prefab_uid) continue;
                if(std::find(need.lanes_ok.begin(),need.lanes_ok.end(),rank)==need.lanes_ok.end()) return through;
                through=j.s_end;
            }
        }
    }
    return misses_exit_before(lane,INFINITY)?through:INFINITY;
}

// The game's lanes from the provider's files: a lane file's centre line every step_m from its start to its
// end and at its junction events' span ends, cut where it enters and leaves those spans (the span end in both
// pieces, so the pieces join each other and the prefab curves that end there), each piece a Lane with id
// "<prefix>:<path_id>:<piece>".
inline std::vector<Lane> lane_file_pieces(const LanePath& lane,const std::vector<Junction>& junctions,const std::string& prefix,std::optional<int> rel,
                                          bool on_route,double step_m=2,double route_end_s=INFINITY) {
    std::vector<Lane> out;
    if(lane.points.size()<2 || !(step_m>0)) return out;
    const double length=lane.points.back().s;
    const auto inside=[&](double s) {
        const double ps=lane.start_s+s;
        for(const auto& j:junctions) if(ps>=j.s && ps<=j.s_end) return true;
        return false;
    };
    std::vector<double> at;
    for(double s=0;s<length;s+=step_m) at.push_back(s);
    at.push_back(length);
    for(const auto& j:junctions)
        for(const double e:{j.s-lane.start_s,j.s_end-lane.start_s}) if(e>0 && e<length) at.push_back(e);
    std::sort(at.begin(),at.end());
    at.erase(std::unique(at.begin(),at.end(),[](double a,double b) {return b-a<1e-6;}),at.end());
    Lane piece;
    const auto start=[&](bool junction,bool connected) {
        piece=Lane{};piece.id=prefix+":"+std::to_string(lane.path_id)+":"+std::to_string(out.size());
        piece.rel=rel;piece.on_route=connected;piece.junction=junction;piece.width_m=lane.width;
    };
    for(size_t i=0;i+1<at.size();++i) {
        const double mid=.5*(at[i]+at[i+1]);
        const bool j=inside(mid),connected=on_route && lane.start_s+mid<route_end_s;
        const auto p=lane.at(at[i]);
        if(i==0) {
            start(j,connected);
            if(!j) piece.pts=lane.rear_points;
        }
        else if(j!=piece.junction || connected!=piece.on_route) {
            out.push_back(std::move(piece));
            start(j,connected);
            piece.pts.push_back({p.x,p.y});
        }
        if(i==0) piece.pts.push_back({p.x,p.y});
        const auto q=lane.at(at[i+1]);
        piece.pts.push_back({q.x,q.y});
    }
    if(piece.pts.size()>=2) out.push_back(std::move(piece));
    return out;
}

// The provider's scene file (<lane file>.scene.json): its "junction" lines, the descriptor curves inside
// prefabs, as junction lanes of width_m with id "j:<prefab>:<curve>" (no rel, not on the route).
inline std::vector<Lane> scene_file_lanes(const nlohmann::json& scene,double width_m) {
    std::vector<Lane> out;
    if(!scene.is_object() || !scene.contains("lines") || !scene.at("lines").is_array()) return out;
    for(const auto& line:scene.at("lines")) {
        if(!line.is_object() || line.value("kind","")!="junction" || !line.contains("points")) continue;
        Lane lane;
        lane.id="j:"+line.value("prefab",std::string("?"))+":"+std::to_string(line.value("curve",-1));
        lane.junction=true;lane.width_m=width_m;
        for(const auto& p:line.at("points")) if(p.is_array() && p.size()>=2 && p[0].is_number() && p[1].is_number()) lane.pts.push_back({p[0].get<double>(),p[1].get<double>()});
        if(lane.pts.size()>=2) out.push_back(std::move(lane));
    }
    return out;
}

// The game's traffic as scene objects: kind 1 for a body longer than truck_length_m (trucks, buses, the AI's
// trailers), else 0; the acceleration 0 where the traffic message has none; z the box's underside (its
// centre height less half its height, NaN unknown).
inline constexpr double truck_length_m=7.0;
inline std::vector<Object> traffic_objects(const std::vector<TrafficObject>& traffic) {
    std::vector<Object> out;
    out.reserve(traffic.size());
    for(const auto& o:traffic)
        out.push_back({o.x,o.y,o.yaw,o.speed,o.length,o.width,std::isfinite(o.accel)?o.accel:0.0,o.length>truck_length_m?1:0,o.id,o.z-o.height/2,o.blinker_state});
    return out;
}

} // namespace planning::scene
