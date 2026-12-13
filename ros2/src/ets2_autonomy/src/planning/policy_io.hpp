#pragma once
// Contract C2 (docs/38_policy_contract.md, contract_version 1): the tactical policy's observation
// (118 float32 values) and action mask, from planning::World, planning::Context and the few values
// the world model does not carry (ObservationExtras). The one implementation for the planner node
// (P3-5) and the simulator (apps/sim): no ROS, no ONNX Runtime. Change the document first, then
// this file and contract_version.
//
//   ego, 24 values (index: meaning, scale)
//     0 speed /25 m/s           1 set speed, clipped to the ceiling of 18, /25 m/s       2 time gap /3 s
//     3 lane index /3 (0 = rightmost)                     4 lanes in this direction /4
//     5 left lane exists 0/1    6 right lane exists 0/1
//     7 executor moving over (-1 left, 0, 1 right)        8 executor request waiting (-1, 0, 1)
//     9-14 state machine one-hot: Idle, Signal, WaitGap, Execute, Done, Abort
//     15 state machine side (-1, 0, 1)                    16 offset from the followed lane /4.5 m (left +)
//     17 speed limit /25 m/s (0 unknown)
//     18 set speed ceiling /25 m/s (the limit plus the tolerated excess; no limit: the cruise maximum)
//     19 side the route wants (-1, 0, 1), planning::route_side
//     20 distance to where the route wants that lane /1500 m, clipped to 1 (none: 1)
//     21 distance to the end of the followed lane /1000 m (none within 1000 m: 1)
//     22 a stop in force ahead 0/1 (Context::stop_in_force)
//     23 distance to that stop line /250 m, clipped to 1 (none: 1)
//   lead, 4 values (24-27)
//     valid 0/1, gap bumper to bumper /100 m, (lead speed - speed) /10 m/s, 1/TTC clipped to
//     [0, 2] (0: not closing)
//   vehicles: 3 lanes (followed, left, right) x (3 ahead nearest first, then 3 behind nearest
//   first) = 18 slots of 5 values, from index 28:
//     valid 0/1, centre arc length relative to the truck's reference point on that lane /100 m,
//     (its speed - speed) /10 m/s, box length /20 m, is a trailer (towed_by != 0) 0/1.
//   A semitrailer is two boxes and takes two slots. A box belongs to the lane it is nearest to
//   (centre within half the lane plus half its width), within 200 m along it, counted as
//   lane_gap and lead_selection count vehicles: going the lane's way and on the truck's level
//   (other_level). Parked vehicles are boxes like any other. A lane that does not exist, or an
//   empty slot, is all zeros.
//   A value that is not finite (an input without a value, as the paused game's speed) is missing:
//   0, and 1 (none) in the distance slots 20, 21 and 23.
//
// Actions: 0 keep, 1 change_left, 2 change_right ("the side wanted now", held until the next
// decision), 3 speed_up, 4 speed_down, 5 gap_shorter, 6 gap_longer (no lane change wanted).
#include "planning/behavior.hpp"
#include "control/lane_change_request.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace planning::policy {

// The model file's metadata (docs/38, the model file).
inline constexpr const char* contract="ets2-tactical-policy";
inline constexpr int contract_version=1;
inline constexpr double decision_period_s=1.0;

// Sizes and where each part starts.
constexpr int obs_ego=24,obs_lead=4,obs_lanes=3,obs_ahead=3,obs_behind=3,obs_slot=5;
constexpr int obs_lead_at=obs_ego,obs_vehicles_at=obs_ego+obs_lead;
constexpr int obs_size=obs_vehicles_at+obs_lanes*(obs_ahead+obs_behind)*obs_slot;
static_assert(obs_size==118,"contract C2: 118 values");

// The observation's indices (names as apps/learn/contract.py's OBS_NAMES).
struct Obs {
    static constexpr int speed=0,set_speed=1,time_gap=2,lane_index=3,lane_count=4,left_lane=5,right_lane=6,
                         executor_moving=7,executor_request=8,fsm_idle=9,fsm_signal=10,fsm_waitgap=11,fsm_execute=12,
                         fsm_done=13,fsm_abort=14,fsm_side=15,lane_offset=16,speed_limit=17,set_speed_ceiling=18,
                         route_side=19,route_distance=20,lane_end_distance=21,stop_ahead=22,stop_distance=23,
                         lead_valid=24,lead_gap=25,lead_relative_speed=26,lead_inverse_ttc=27;
    // Slot k of lane l (0 followed, 1 left, 2 right; k 0-2 ahead, 3-5 behind): its first value.
    static constexpr int slot(int lane,int k) {return obs_vehicles_at+(lane*(obs_ahead+obs_behind)+k)*obs_slot;}
};

// Scales (the divisors of the table above).
struct Scale {
    static constexpr double speed_mps=25,time_gap_s=3,lane_index=3,lane_count=4,lane_offset_m=4.5,route_m=1500,
                            lane_end_m=1000,stop_m=250,lead_gap_m=100,relative_speed_mps=10,inverse_ttc_max=2,
                            slot_distance_m=100,slot_length_m=20;
};
// A box belongs to a lane within this distance along it.
constexpr double lane_window_m=200;

enum Action:int {Keep,ChangeLeft,ChangeRight,SpeedUp,SpeedDown,GapShorter,GapLonger,ActionCount};
inline constexpr std::array<const char*,ActionCount> action_names{"keep","change_left","change_right","speed_up","speed_down","gap_shorter","gap_longer"};
// The side an action wants (-1 left, 1 right); keep and 3-6 want none.
constexpr int action_side(int action) {return action==ChangeLeft?-1:action==ChangeRight?1:0;}

// Action sets: all seven, or the lane changes only (3-6 always masked; the first model for the game).
enum class ActionSet {All,Lane};
inline std::optional<ActionSet> action_set_from(const std::string& name) {
    if(name=="all") return ActionSet::All;
    if(name=="lane") return ActionSet::Lane;
    return std::nullopt;
}

// The limits of the setting actions: set speed in 5 km/h steps down to 40 km/h and up to the
// ceiling, time gap in 0.3 s steps within 1.0-3.0 s. And the mask's wait limit: after more than
// wait_max_s in WaitGap that side is masked (docs/38, the limit of waiting).
struct SettingLimits {
    double set_speed_step_mps=5/3.6,set_speed_min_mps=40/3.6;
    double time_gap_step_s=.3,time_gap_min_s=1.0,time_gap_max_s=3.0;
    double wait_max_s=10;
};

// How long the state machine has been in WaitGap now (Context::wait_gap_since to World::t), s;
// 0 when it is not there.
inline double wait_gap_s(const Context& c) {
    return c.fsm.state()==LaneChangeFsm::WaitGap && std::isfinite(c.wait_gap_since)?std::max(0.0,c.w.t-c.wait_gap_since):0.0;
}

// The set speed's ceiling (index 18): the speed limit (m/s, 0 or NaN none) with drive_speed's
// tolerated excess (defaults.hpp speed_limit_tolerance, speed_limit_margin_mps), at most the
// cruise maximum, never under the setting minimum.
inline double set_speed_ceiling(double speed_limit_mps,double cruise_max_mps,double tolerance=.09,double margin_mps=.3,
                                double set_speed_min_mps=SettingLimits{}.set_speed_min_mps) {
    double ceiling=cruise_max_mps;
    if(std::isfinite(speed_limit_mps) && speed_limit_mps>0) ceiling=std::min(ceiling,speed_limit_mps*(1+tolerance)-margin_mps);
    return std::max(ceiling,set_speed_min_mps);
}

// What the observation needs beyond World and Context.
struct ObservationExtras {
    int lane_index=0,lane_count=1;    // index from the right (0 = rightmost), same-direction lanes
    double time_gap_s=1.3;
    double speed_limit_mps=0;         // 0: unknown or none
    double set_speed_ceiling_mps=0;
    double lane_end_m=INFINITY;       // along the followed lane from the truck; infinite: none known
    double route_range_m=1500;
};

// ---- The lane file's values for the extras (the game: map_lane_provider's files).

// Top-level lane_rank (from the left) and lane_count of the followed lane when the provider
// writes them; "lanes" events (where the rank and count change along the path: s, lane_rank or
// rank, lane_count or count) and "lane_end" events (s where the followed lane ends, merging).
struct LaneFileFacts {
    std::optional<int> rank,count;
    struct Lanes {double s;int rank,count;};
    std::vector<Lanes> lanes;
    std::vector<double> lane_end_s;
};
inline LaneFileFacts lane_file_facts(const nlohmann::json& data) {
    LaneFileFacts facts;
    if(!data.is_object()) return facts;
    const auto integer=[](const nlohmann::json& o,const char* a,const char* b)->std::optional<int> {
        for(const char* key:{a,b}) if(key && o.contains(key) && o.at(key).is_number_integer()) return o.at(key).get<int>();
        return std::nullopt;
    };
    facts.rank=integer(data,"lane_rank",nullptr);facts.count=integer(data,"lane_count",nullptr);
    if(data.contains("events") && data.at("events").is_array())
        for(const auto& e:data.at("events")) {
            if(!e.is_object() || !e.contains("s") || !e.at("s").is_number()) continue;
            const auto type=e.value("type","");
            if(type=="lanes") {
                const auto rank=integer(e,"lane_rank","rank"),count=integer(e,"lane_count","count");
                if(rank && count) facts.lanes.push_back({e.at("s").get<double>(),*rank,*count});
            } else if(type=="lane_end") facts.lane_end_s.push_back(e.at("s").get<double>());
        }
    std::sort(facts.lanes.begin(),facts.lanes.end(),[](const auto& a,const auto& b){return a.s<b.s;});
    return facts;
}

// Lane index (from the right) and count (indices 3, 4): the last "lanes" event the truck has
// passed (s at or behind path_s), else the top-level fields; a rank outside 0..count-1 counts as
// none. Without either: index 1 when a right lane exists else 0, count 1 + left + right.
struct LaneNumbers {int index=0,count=1;bool from_file=false;};
inline LaneNumbers lane_numbers(const LaneFileFacts& facts,const World& w) {
    std::optional<int> rank=facts.rank,count=facts.count;
    for(const auto& l:facts.lanes) if(l.s<=w.path_s) {rank=l.rank;count=l.count;}
    if(rank && count && *count>=1 && *rank>=0 && *rank<*count) return {*count-1-*rank,*count,true};
    return {w.right?1:0,1+(w.left?1:0)+(w.right?1:0),false};
}

// The distance along the followed lane to where it ends (index 21), m from path_s: the lane
// file's end unless the provider stopped it at its distance limit (end_reason distance_limit, or
// no end_reason at all), and the nearest lane_end event ahead. Infinite: none.
inline double lane_end_distance(const LaneFileFacts& facts,const World& w) {
    double end=INFINITY;
    if(w.lane && !w.lane->points.empty() && !w.lane_end_reason.empty() && w.lane_end_reason!="distance_limit")
        end=std::max(0.0,w.lane->start_s+w.lane->points.back().s-w.path_s);
    for(const double s:facts.lane_end_s) if(s>=w.path_s) end=std::min(end,s-w.path_s);
    return end;
}

// ---- The observation.

inline void observe(const World& w,const Context& c,const ObservationExtras& e,float* out) {
    std::fill(out,out+obs_size,0.f);
    const auto sign=[](int v) {return float(v>0)-float(v<0);};
    // The set speed as the driver (or the policy) set it, clipped to the ceiling of index 18 (when known).
    const double set_speed=e.set_speed_ceiling_mps>0?std::min(w.set_speed,e.set_speed_ceiling_mps):w.set_speed;
    out[Obs::speed]=float(w.speed/Scale::speed_mps);out[Obs::set_speed]=float(set_speed/Scale::speed_mps);
    out[Obs::time_gap]=float(e.time_gap_s/Scale::time_gap_s);
    out[Obs::lane_index]=float(e.lane_index/Scale::lane_index);out[Obs::lane_count]=float(e.lane_count/Scale::lane_count);
    out[Obs::left_lane]=w.left?1.f:0.f;out[Obs::right_lane]=w.right?1.f:0.f;
    out[Obs::executor_moving]=sign(w.change_active);out[Obs::executor_request]=sign(w.change_request);
    out[Obs::fsm_idle+std::clamp(int(c.fsm.state()),0,5)]=1.f;
    out[Obs::fsm_side]=sign(c.fsm.side());
    // The truck's place on each lane (the planner's projection, gap_problem's).
    const auto place=[&](const LanePath& lane) {return lane.project(w.x,w.y);};
    if(w.lane) out[Obs::lane_offset]=float(place(*w.lane).offset/Scale::lane_offset_m);
    out[Obs::speed_limit]=float(std::max(0.0,std::isfinite(e.speed_limit_mps)?e.speed_limit_mps:0.0)/Scale::speed_mps);
    out[Obs::set_speed_ceiling]=float(std::max(0.0,e.set_speed_ceiling_mps)/Scale::speed_mps);
    // The route: the side route_side() gives and the distance to the event it takes it from.
    const int route=route_side(w,e.route_range_m);
    out[Obs::route_side]=float(route);out[Obs::route_distance]=1.f;
    if(route!=0)
        for(const auto& r:w.route) {
            const double ahead=r.s-w.path_s;
            if(ahead<0 || ahead>e.route_range_m || r.lanes_ok.empty()) continue;
            out[Obs::route_distance]=float(std::min(1.0,ahead/Scale::route_m));
            break;
        }
    out[Obs::lane_end_distance]=std::isfinite(e.lane_end_m)?float(std::clamp(e.lane_end_m/Scale::lane_end_m,0.0,1.0)):1.f;
    const auto stop=c.stop_in_force();
    out[Obs::stop_ahead]=stop.reason!=0?1.f:0.f;
    out[Obs::stop_distance]=stop.reason!=0 && std::isfinite(stop.distance_m)?float(std::clamp(stop.distance_m/Scale::stop_m,0.0,1.0)):1.f;
    if(w.lead) {
        out[Obs::lead_valid]=1.f;out[Obs::lead_gap]=float(w.lead_gap/Scale::lead_gap_m);
        out[Obs::lead_relative_speed]=float((w.lead_speed-w.speed)/Scale::relative_speed_mps);
        const double ttc=lead_ttc(w);
        out[Obs::lead_inverse_ttc]=std::isfinite(ttc)?float(std::clamp(1/ttc,0.0,Scale::inverse_ttc_max)):0.f;
    }
    // Vehicles per lane: each box in the nearest lane that holds it.
    const LanePath* lanes[obs_lanes]={w.lane?&*w.lane:nullptr,w.left?&*w.left:nullptr,w.right?&*w.right:nullptr};
    double ego_s[obs_lanes]{};
    for(int l=0;l<obs_lanes;++l) if(lanes[l]) ego_s[l]=place(*lanes[l]).s;
    struct Seen {double rel;const TrafficObject* o;};
    std::vector<Seen> ahead[obs_lanes],behind[obs_lanes];
    for(const auto& o:w.objects) {
        int best=-1;double best_d=std::numeric_limits<double>::infinity(),rel=0;
        for(int l=0;l<obs_lanes;++l) {
            if(!lanes[l]) continue;
            const auto& lane=*lanes[l];
            const auto p=lane.project(o.x,o.y,std::max(0.0,ego_s[l]-lane_window_m),ego_s[l]+lane_window_m);
            if(!(p.d<=(lane.width+o.width)/2) || p.segment+1>=lane.points.size()) continue;
            // Going the lane's way, on the truck's level (lane_gap's rules).
            const auto& A=lane.points[p.segment];const auto& B=lane.points[p.segment+1];
            if(std::cos(o.yaw-std::atan2(B.y-A.y,B.x-A.x))<=0 || other_level(o,w.z,w.grade,p.s-ego_s[l])) continue;
            if(p.d<best_d) {best=l;best_d=p.d;rel=p.s-ego_s[l];}
        }
        if(best<0 || std::abs(rel)>lane_window_m) continue;
        (rel>=0?ahead:behind)[best].push_back({rel,&o});
    }
    for(int l=0;l<obs_lanes;++l) {
        std::sort(ahead[l].begin(),ahead[l].end(),[](const Seen& a,const Seen& b){return a.rel<b.rel;});
        std::sort(behind[l].begin(),behind[l].end(),[](const Seen& a,const Seen& b){return a.rel>b.rel;});
        const auto write=[&](const std::vector<Seen>& list,int count,int first) {
            for(int i=0;i<count && i<int(list.size());++i) {
                float* slot=out+Obs::slot(l,first+i);
                const auto& o=*list[size_t(i)].o;
                slot[0]=1.f;slot[1]=float(list[size_t(i)].rel/Scale::slot_distance_m);slot[2]=float((o.speed-w.speed)/Scale::relative_speed_mps);
                slot[3]=float(o.length/Scale::slot_length_m);slot[4]=o.towed_by?1.f:0.f;
            }
        };
        write(ahead[l],obs_ahead,0);
        write(behind[l],obs_behind,obs_ahead);
    }
    // A value that is not finite is missing: 0, and in the distance slots none, 1 (the contract's
    // rule for missing values). The game paused sends VehicleState with a NaN speed (2026-12-01
    // 11:08:27, 11:15:42, 11:21:02: the traffic and light topics stop, the vehicle state goes on), and
    // a NaN in the observation made every logit NaN ("logits not a number").
    for(int i=0;i<obs_size;++i)
        if(!std::isfinite(out[i])) out[i]=i==Obs::route_distance || i==Obs::lane_end_distance || i==Obs::stop_distance?1.f:0.f;
}

// ---- The mask.

// change_left (side -1) / change_right (1) allowed: a lane on that side; the state machine not
// moving over to the other side, nor the executor; no stop in force within signal_no_change_m
// (StopNotNear); and the gap free (gap_problem empty), or the state machine already signalling,
// waiting for a gap or moving over to that side (a change once started may go on being wanted);
// but not after more than wait_max_s waiting for the gap to that side (the change is then given
// up; once the gap is free a new one may start).
inline bool lane_change_allowed(const Context& c,int side,double wait_max_s=SettingLimits{}.wait_max_s) {
    using F=LaneChangeFsm;
    const auto& w=c.w;
    const auto state=c.fsm.state();
    // Moving over to that side already: the wish may go on (it changes nothing; the change ends).
    if(state==F::Execute && c.fsm.side()==side) return true;
    if(state==F::WaitGap && c.fsm.side()==side && wait_gap_s(c)>wait_max_s) return false;
    const auto& lane=w.side(side);
    if(!lane) return false;
    if((state==F::Execute && c.fsm.side()==-side) || w.change_active==-side) return false;
    const auto stop=c.stop_in_force();
    if(stop.reason!=0 && std::isfinite(stop.distance_m) && stop.distance_m<=c.signal_no_change_m) return false;
    const bool continuing=(state==F::Signal || state==F::WaitGap) && c.fsm.side()==side;
    return continuing || gap_problem(w,*lane).empty();
}

// mask[i] 1 when action i may be chosen: keep always; the lane changes as above (the wait limit
// limits.wait_max_s); the setting
// actions while the set speed (World::set_speed) or the time gap can still move within the
// limits; with ActionSet::Lane 3-6 always 0.
inline void action_mask(const Context& c,const ObservationExtras& e,ActionSet set,float* out,const SettingLimits& limits={}) {
    constexpr double eps=1e-6;
    out[Keep]=1.f;
    out[ChangeLeft]=lane_change_allowed(c,-1,limits.wait_max_s)?1.f:0.f;
    out[ChangeRight]=lane_change_allowed(c,1,limits.wait_max_s)?1.f:0.f;
    out[SpeedUp]=c.w.set_speed<e.set_speed_ceiling_mps-eps?1.f:0.f;
    out[SpeedDown]=c.w.set_speed>limits.set_speed_min_mps+eps?1.f:0.f;
    out[GapShorter]=e.time_gap_s>limits.time_gap_min_s+eps?1.f:0.f;
    out[GapLonger]=e.time_gap_s<limits.time_gap_max_s-eps?1.f:0.f;
    if(set==ActionSet::Lane) for(int a=SpeedUp;a<ActionCount;++a) out[a]=0.f;
}

// Two vehicles can approach the same lane from opposite sides. The other
// vehicle can still be outside every C2 slot when the signal ends. Project
// current GT motion along and across the target centreline. The two box
// intervals must overlap at the same time during the truck's manoeuvre.
// Occupants already in the lane are handled by the existing gap check.
inline bool predicted_entry(const Context& c,int side) {
    const auto& w=c.w;
    const auto& lane=w.side(side);
    if(!lane || lane->points.size()<2 || !(w.speed>0) || c.fsm.state()==LaneChangeFsm::Execute) return false;
    const double s=lane->ego_projection(w.x,w.y,NAN,0,w.yaw).s;
    const double begin=c.fsm.signal_remaining_s(w.t,side);
    const double end=begin+lane_beside_length(w,*lane,1,0)/w.speed;
    for(const auto& o:w.objects) {
        if(!(o.speed>0)) continue;
        const auto p=lane->project(o.x,o.y,std::max(0.,s-lane_window_m),s+lane_window_m);
        const double ahead=p.s-s,half=(lane->width+o.width)/2;
        if(p.d<=half || other_level(o,w.z,w.grade,ahead)) continue;
        const auto ref=lane->local(p.s);
        const double offset=-(o.x-ref.x)*std::sin(ref.heading)+(o.y-ref.y)*std::cos(ref.heading);
        const double along=o.speed*std::cos(o.yaw-ref.heading);
        const double lateral=o.speed*std::sin(o.yaw-ref.heading);
        if(!(along>0 && offset*lateral<0)) continue;
        const double from=std::max(begin,(std::abs(offset)-half)/std::abs(lateral));
        const double to=std::min(end,(std::abs(offset)+half)/std::abs(lateral));
        if(from>to) continue;
        const double a=ahead+(along-w.speed)*from,b=ahead+(along-w.speed)*to;
        if(std::min(a,b)<=w.gap_front_m+o.length/2 && std::max(a,b)>=-w.gap_rear_m-o.length/2) return true;
    }
    return false;
}

// Discretionary lane options for map simulation and shadow replay. C2 checks
// the gap at the truck. The road must also carry the route and the adjacent
// lane must stay beside us for the manoeuvre. The tree owns route and
// lane-end manoeuvres. The original C2 ONNX interface is unchanged.
inline nlohmann::json lane_option_input(const Context& c,const LaneFileFacts& facts,double time_gap,double cruise_max,
                                      bool check_entries=false) {
    const auto& w=c.w;
    const auto lanes=lane_numbers(facts,w);
    ObservationExtras extras;
    extras.lane_index=lanes.index;extras.lane_count=lanes.count;
    extras.lane_end_m=lane_end_distance(facts,w);extras.time_gap_s=time_gap;
    extras.speed_limit_mps=std::isfinite(w.speed_limit_mps)?w.speed_limit_mps:0;
    extras.set_speed_ceiling_mps=set_speed_ceiling(extras.speed_limit_mps,cruise_max);
    std::array<float,obs_size> obs{};
    std::array<float,ActionCount> mask{};
    observe(w,c,extras,obs.data());
    action_mask(c,extras,ActionSet::Lane,mask.data());
    const bool keep_right=keep_right_road(w);
    std::array<bool,3> entries{};
    for(const int action:{ChangeLeft,ChangeRight}) {
        const int side=action_side(action);
        if(!mask[action] || c.fsm.state()==LaneChangeFsm::Execute) continue;
        const auto& lane=w.side(side);
        // Use the same road extent as LaneFree / KeepRightReady. An overtake
        // needs room to come back. A lane that can fit just the first move
        // can terminate before the truck passes its lead.
        const bool returning=keep_right && side>0;
        const double beyond=returning?c.keep_right.range_m:(w.lead?w.lead_gap:0.);
        if(!lane || !route_allows(w,side,extras.route_range_m) ||
           !lane_beside_problem(w,*lane,side,returning?1:2,beyond).empty()) {mask[action]=0;continue;}
        entries[action]=predicted_entry(c,side);
        if(check_entries && entries[action]) mask[action]=0;
    }
    return {{"obs",obs},{"mask",mask},{"entries",entries},{"own",c.active_reason=="policy"},{"keep_right",keep_right}};
}

// One speed proposal per mandatory move. A route can request a side
// before its lane is visible. Wait for an actual observation on that side.
// The same scene fields feed the simulator and the optional ROS shadow.
struct SpeedPreparation {
    int observed_side=0;

    template<class ReadObservation>
    void append(nlohmann::json& scene,const Context& c,ReadObservation read,bool ahead=false) {
        const auto& w=c.w;
        const auto state=c.fsm.state();
        const bool required=c.active_reason=="route" || c.active_reason=="lane end";
        const bool pending=state==LaneChangeFsm::Signal || state==LaneChangeFsm::WaitGap;
        const int side=required && pending?c.fsm.side():0;
        auto& request=scene["preparation"];
        request["side"]=side;
        if(observed_side!=side) observed_side=0;
        if(!side || observed_side || !w.lane) return;
        if(w.side(side)) {
            const auto& target=*w.side(side);
            const double s=target.ego_projection(w.x,w.y,NAN,0,w.yaw).s;
            const double room=lane_room(*w.lane,target,s,side,600);
            if(std::isfinite(room)) request["room_m"]=room;
            request["width"]=target.width;
        } else {
            // A required lane can already be in the local graph while the
            // executor has no adjacent lane. Only prepare within one signal
            // period of its start. The executor still owns the lateral move.
            if(!ahead || !(w.speed>0) || c.active_reason!="route") return;
            const double cs=std::cos(w.yaw),sn=std::sin(w.yaw);
            const double here=w.lane->ego_projection(w.x,w.y,NAN,0,w.yaw).s;
            const nlohmann::json* target=nullptr;
            double nearest=c.fsm.min_signal_s*w.speed;
            for(const auto& lane:scene.at("lanes")) {
                if(lane.at("rel")!=side || !lane.at("on_route").get<bool>() || lane.at("pts").size()<2) continue;
                const auto& p=lane.at("pts").front();
                const double x=p[0],y=p[1];
                const auto at=w.lane->project(w.x+x*cs-y*sn,w.y+x*sn+y*cs);
                const double start=at.s-here;
                if(start>0 && start<=nearest && side*at.offset<0) {nearest=start;target=&lane;}
            }
            if(!target) return;
            request["entry_m"]=nearest;
            request["entry_lane"]=target->at("id");
            request["width"]=target->at("width_m");
        }
        request["obs"]=scene.contains("c2")?scene.at("c2").at("obs"):read();
        request["reason"]=c.active_reason;
        request["signal_remaining_s"]=c.fsm.signal_remaining_s(w.t,side);
        request["bumpers"]={w.gap_front_m,w.gap_rear_m};
        observed_side=side;
    }
};

// The action: argmax of the logits over the allowed actions (mask > 0.5; ties to the lower
// index), keep when none is allowed.
inline int choose(const float* logits,const float* mask) {
    int best=Keep;bool found=false;
    for(int a=0;a<ActionCount;++a)
        if(mask[a]>.5f && (!found || logits[a]>logits[best])) {best=a;found=true;}
    return best;
}

} // namespace planning::policy
