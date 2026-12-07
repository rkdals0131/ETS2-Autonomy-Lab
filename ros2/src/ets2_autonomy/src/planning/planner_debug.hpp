#pragma once
// The planner's reasons for recordings (P1-10): per tick every stop kind's decision and why the stop
// in force is the one it is (the others: no stop wanted, the kind off, farther), every traffic light
// on the followed lane within range with the game's state (listed or not, time remaining), what the
// junction yield looked at (junction_yield.hpp's YieldTrace: per junction its conflicts, flows and the
// vehicles timed, with when they enter and leave the zone), the barrier and the toll booth, the
// destination, the lane change wishes (the tree's, the route's, the gaps beside) and the policy's
// last decision; with the AI's exit intent looked at (P1-17), each timed vehicle's intent and the yield
// decision the other way ("yield_intent"); with C9 on the junction entry (junction_yield.hpp), the
// junction decided as a "prediction" object (its cells, the interaction) and, with
// junction_c9_compare, the decision without C9 ("yield_plain"). The node publishes one JSON object per tick (10 Hz) on /ets2/planning/debug
// (std_msgs/String). Not repeated: the decision words, the tree's node states and the state machine's
// note (BehaviorStatus on /ets2/planning/behavior) and the policy's own record (/ets2/planning/policy).
// No ROS here.
#include "planning/behavior.hpp"
#include <nlohmann/json.hpp>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>

namespace planning::debug {

inline nlohmann::json num(double v,int digits) {
    if(!std::isfinite(v)) return nullptr;
    const double f=std::pow(10.0,digits);return std::round(v*f)/f;
}
inline std::string hex(uint64_t v) {char text[20];std::snprintf(text,sizeof text,"%llx",static_cast<unsigned long long>(v));return text;}
inline const char* light_state_name(uint32_t state) {
    switch(state) {
    case signal_state::off: return "off";case signal_state::amber_to_red: return "amber";case signal_state::red: return "red";
    case signal_state::amber_to_green: return "red_amber";case signal_state::green: return "green";case signal_state::asleep: return "asleep";
    default: return "?";
    }
}
inline const char* barrier_state_name(uint32_t state) {
    switch(state) {
    case barrier_state::closing: return "closing";case barrier_state::closed: return "closed";case barrier_state::opening: return "opening";
    case barrier_state::open: return "open";default: return "unknown";
    }
}
inline const char* stop_kind(uint8_t reason) {return stop_reason::key(reason);}
// The deceleration the stop rules use (signal_stop.hpp's stop_decel_mps2: to margin m before a line
// distance m ahead at speed v, below 1 m/s to the line itself), infinite past it while moving.
inline double stop_decel(double distance,double v,double margin) {return stop_decel_mps2(v,distance,margin);}

// One stop kind's decision this tick and the verdict against the stop in force.
struct Candidate {
    uint8_t reason=0;bool on=false,present=false,stop=false;
    double s=NAN,distance_m=NAN,decel_mps2=NAN;std::string why;uint64_t prefab_uid=0;uint32_t number=0;bool keyed=false;
};
inline std::vector<Candidate> candidates(const Context& c) {
    const double v=c.w.speed;
    std::vector<Candidate> out;
    const auto& l=c.signal_stop;
    out.push_back({1,c.signals,l.light,l.stop,l.s,l.distance_m,l.decel_mps2,l.reason,l.prefab_uid,l.number,true});
    const auto& b=c.barrier_stop;
    out.push_back({2,c.barriers,b.barrier,b.stop,b.s,b.distance_m,stop_decel(b.distance_m,v,c.signal_settings.stop_margin_m),b.reason,b.prefab_uid,b.number,true});
    const auto& d=c.destination_stop;
    out.push_back({3,c.destination_stops,d.stop || !d.reason.empty(),d.stop,d.s,d.distance_m,stop_decel(d.distance_m,v,c.signal_settings.stop_margin_m),d.reason,0,0,false});
    const auto& t=c.stop_sign;
    out.push_back({5,c.stop_signs,t.junction,t.stop,t.s,t.distance_m,stop_decel(t.distance_m,v,c.stop_sign_settings.stop_margin_m),t.reason,t.prefab_uid,0,false});
    const auto& y=c.yield_stop;
    out.push_back({4,c.yields,y.junction,y.stop,y.s,y.distance_m,stop_decel(y.distance_m,v,c.yield_settings.stop_margin_m),y.reason,y.prefab_uid,0,false});
    const auto& o=c.obstacle_stop;
    out.push_back({stop_reason::obstacle,c.obstacles && o.acts,o.stop,o.stop,o.s,o.distance_m,stop_decel(o.distance_m,v,c.signal_settings.stop_margin_m),
                   o.acts || !o.stop?o.reason:o.reason+" (shown only: "+o.shown_why+")",0,0,false});
    return out;
}
// Why a kind's stop is or is not the one in force: "in force", "no stop", "off (shown only)", or
// "farther than <kind>" / "same line as <kind>" (the kind taken first at one line stays).
inline std::string verdict(const Candidate& k,const Context::Stop& chosen) {
    if(!k.stop) return "no stop";
    if(!k.on) return "off (shown only)";
    if(chosen.reason==k.reason) return "in force";
    if(!std::isfinite(k.s)) return "no line";
    return std::string(std::isfinite(chosen.s) && k.s==chosen.s?"same line as ":"farther than ")+stop_kind(chosen.reason);
}

// The junctions the yield looked at, but not those without any conflict of theirs (no conflict event in
// their span: nothing to give way to there, "not watched"); their count goes to *quiet.
inline nlohmann::json yield_json(const YieldTrace& trace,size_t* quiet=nullptr) {
    nlohmann::json junctions=nlohmann::json::array();
    if(quiet) *quiet=0;
    for(const auto& j:trace.junctions) {
        if(j.conflicts.empty()) {if(quiet) ++*quiet;continue;}
        nlohmann::json conflicts=nlohmann::json::array();
        for(const auto& c:j.conflicts) {
            nlohmann::json conflict={{"s",num(c.s,1)},{"kind",c.kind},{"radius_m",num(c.radius_m,1)},{"own_priority",c.own_priority}};
            if(!c.skip.empty()) conflict["skip"]=c.skip;
            if(std::isfinite(c.ours_in)) conflict["ours_s"]={num(c.ours_in,2),num(c.ours_out,2)};
            nlohmann::json flows=nlohmann::json::array();
            for(const auto& f:c.flows) {
                nlohmann::json flow={{"priority",f.priority}};
                if(f.curve>=0) flow["curve"]=f.curve;   // the lane file's others[].curve (P1-17)
                if(f.signal) {
                    nlohmann::json light={{"prefab",hex(f.signal_prefab_uid)},{"number",f.signal_number},{"known",f.signal_known}};
                    if(f.signal_known) light["state"]=light_state_name(f.signal_state);
                    flow["light"]=std::move(light);
                }
                if(!f.skip.empty()) flow["skip"]=f.skip;
                nlohmann::json vehicles=nlohmann::json::array();
                for(const auto& v:f.vehicles) {
                    nlohmann::json vehicle={{"id",v.id},{"speed",num(v.speed,2)},{"verdict",v.verdict}};
                    if(std::isfinite(v.in)) vehicle["in_s"]=num(v.in,2);
                    if(std::isfinite(v.out)) vehicle["out_s"]=num(v.out,2);
                    // The exit intent (junction_intent.hpp): the verdict, the way that gave it, why, each way's own.
                    if(!v.intent.empty()) {
                        nlohmann::json intent={{"exit",v.intent},{"why",v.intent_why},{"uid",v.intent_uid},{"position",v.intent_position}};
                        if(!v.intent_by.empty()) intent["by"]=v.intent_by;
                        if(v.intent_kept) intent["kept"]=true;
                        if(std::isfinite(v.front_m)) intent["front_m"]=num(v.front_m,1);
                        vehicle["intent"]=std::move(intent);
                    }
                    vehicles.push_back(std::move(vehicle));
                }
                if(!vehicles.empty()) flow["vehicles"]=std::move(vehicles);
                flows.push_back(std::move(flow));
            }
            if(!flows.empty()) conflict["flows"]=std::move(flows);
            conflicts.push_back(std::move(conflict));
        }
        nlohmann::json junction={{"prefab",hex(j.prefab_uid)},{"stop_s",num(j.stop_s,1)},{"distance_m",num(j.distance_m,1)},{"result",j.result}};
        if(std::isfinite(j.cruise)) junction["cruise_mps"]=num(j.cruise,2);
        if(std::isfinite(j.v_curve)) junction["passing_mps"]=num(j.v_curve,2);
        if(!conflicts.empty()) junction["conflicts"]=std::move(conflicts);
        junctions.push_back(std::move(junction));
    }
    return junctions;
}

// The "prediction" object for the junction entry (junction_yield.hpp's C9 rules): the junction decided;
// null without C9 or a junction. With every cell (its slack to the truck going now, the front of
// its vehicle to the zone's start), what C9 changed, the approach cap.
inline nlohmann::json yield_prediction_json(const YieldDecision& y,const YieldSettings& s,double t) {
    if(!s.c9 || !y.junction) return nullptr;
    nlohmann::json p={{"c9",prediction::c9_version},{"predictor",s.c9_predictor},{"plan",prediction::plan_name(y.plan)},{"what","junction "+hex(y.prefab_uid)}};
    if(y.stop) p["wait_line_s"]=num(y.s,1);
    if(std::isfinite(y.cap_mps)) p["cap_mps"]=num(y.cap_mps,2);
    if(y.approach) p["approach"]=true;
    if(!y.change.empty()) p["change"]=y.change;
    const auto cell_json=[&](size_t i) {
        const auto& c=y.cells[i];
        nlohmann::json k={{"actor",c.front},{"source",prediction::source_name(c.source)},{"right",prediction::right_name(c.right)},{"space",prediction::space_name(c.space)},
                          {"s",{num(c.s_lo,1),num(c.s_hi,1)}},{"t",{num(c.t_in,2),num(c.t_out,2)}},{"margin_s",num(c.margin_s,2)}};
        if(i<y.cell_front_m.size()) k["front_m"]=num(y.cell_front_m[i],1);
        if(i<y.cell_slack_s.size()) k["slack_s"]=num(y.cell_slack_s[i],2);
        if(c.yields) k["yields"]=true;
        return k;
    };
    if(y.deciding>=0 && size_t(y.deciding)<y.cells.size()) {
        auto k=cell_json(size_t(y.deciding));
        const bool chosen=std::isfinite(y.ego_in);
        k["ego"]={num(chosen?y.ego_in:y.ours_in,2),num(chosen?y.ego_out:y.ours_out,2)};
        k["why"]=y.reason;
        p["deciding"]=std::move(k);
    }
    p["conflicts"]=y.cells.size();p["hypotheses"]=y.cells.size();
    nlohmann::json cells=nlohmann::json::array();
    for(size_t i=0;i<y.cells.size();++i) cells.push_back(cell_json(i));
    if(!cells.empty()) p["cells"]=std::move(cells);
    const auto& ia=y.interaction;
    nlohmann::json interaction={{"phase",prediction::Interaction::phase_name(ia.phase)},{"creeps",ia.creeps}};
    if(ia.other) interaction["other"]=ia.other;
    if(ia.phase!=prediction::Interaction::None) {interaction["waited_s"]=num(ia.waited(t),1);interaction["other_standing_s"]=num(ia.other_standing(t),1);}
    if(ia.deadlocks) interaction["deadlocks"]=ia.deadlocks;
    if(!ia.why.empty() && ia.phase!=prediction::Interaction::None) interaction["why"]=ia.why;
    p["interaction"]=std::move(interaction);
    return p;
}

inline nlohmann::json planner_debug(const Context& c) {
    const auto& w=c.w;
    nlohmann::json out={{"t",num(w.t,2)},{"speed",num(w.speed,2)},{"path_s",w.lane?num(w.path_s,2):nlohmann::json(nullptr)},
                        {"acc",w.acc},{"lcc",w.lcc},{"set_speed",num(w.set_speed,2)}};
    if(w.lane) {
        nlohmann::json lane={{"path_id",w.lane->path_id},{"revision",w.lane->revision},{"start_s",num(w.lane->start_s,2)}};
        if(!w.lane_end_reason.empty()) lane["end_reason"]=w.lane_end_reason;
        out["lane"]=std::move(lane);
    } else out["lane"]=nullptr;
    out["left_path_id"]=w.left?nlohmann::json(w.left->path_id):nlohmann::json(nullptr);
    out["right_path_id"]=w.right?nlohmann::json(w.right->path_id):nlohmann::json(nullptr);
    out["traffic"]={{"age_s",num(w.traffic_age_s,2)},{"objects",w.objects.size()},{"parked",w.parked.size()}};
    out["semaphores"]={{"age_s",num(w.semaphores_age_s,2)},{"reach_m",num(w.semaphores_reach_m,0)}};
    out["gap_m"]={num(w.gap_front_m,2),num(w.gap_rear_m,2)};
    if(w.lead) out["lead"]={{"id",w.lead_id},{"gap",num(w.lead_gap,1)},{"speed",num(w.lead_speed,2)}};
    if(std::isfinite(w.speed_limit_mps)) out["speed_limit_mps"]=num(w.speed_limit_mps,2);
    // The LiDAR's blocked distance as the planner has it ("clear": none, null: no LiDAR), and the
    // obstacle stop's candidate and stop (obstacle_stop.hpp) in provider arc length.
    out["blocked_m"]=std::isinf(w.blocked_m)?nlohmann::json("clear"):num(w.blocked_m,2);
    {
        const auto& o=c.obstacle_stop;
        nlohmann::json obstacle=nlohmann::json::object();
        if(std::isfinite(o.since)) obstacle["candidate"]={{"for_s",num(w.t-o.since,2)},{"s",{num(o.lo,2),num(o.hi,2)}}};
        if(o.stop) obstacle["stop"]={{"for_s",num(w.t-o.started,2)},{"s",{num(o.obstacle_s,2),num(o.far_s,2)}},{"obstacle_m",num(o.obstacle_m,1)},
                                     {"clear_s",std::isfinite(o.clear_since)?num(w.t-o.clear_since,2):nlohmann::json(nullptr)},
                                     {"acts",o.acts},{"zone",o.zone},{"shown_why",o.shown_why}};
        if(!o.ended.empty()) obstacle["ended"]=o.ended;
        if(o.released) obstacle["released"]={{"to_s",num(o.released_s,2)},{"stood",o.stood}};
        if(!o.released_ended.empty()) obstacle["released_ended"]=o.released_ended;
        if(w.driver_throttle) obstacle["driver_throttle"]=true;
        if(!obstacle.empty()) out["obstacle"]=std::move(obstacle);
    }
    // The stop kinds and the one in force.
    const auto chosen=c.stop_in_force();
    nlohmann::json stops=nlohmann::json::array();
    for(const auto& k:candidates(c)) {
        if(!k.present) continue;
        nlohmann::json stop={{"kind",stop_kind(k.reason)},{"on",k.on},{"stop",k.stop},{"reason",k.why},{"verdict",verdict(k,chosen)}};
        if(std::isfinite(k.s)) stop["s"]=num(k.s,2);
        if(std::isfinite(k.distance_m)) stop["distance_m"]=num(k.distance_m,1);
        if(!std::isnan(k.decel_mps2)) stop["decel_mps2"]=std::isinf(k.decel_mps2)?nlohmann::json("inf"):num(k.decel_mps2,2);
        if(k.prefab_uid) stop["prefab"]=hex(k.prefab_uid);
        if(k.keyed) stop["number"]=k.number;
        if(k.reason==1) {stop["listed"]=c.signal_stop.listed;if(c.signal_stop.held_in_green) stop["held_in_green"]=true;if(c.signal_stop.go_in_green) stop["go_in_green"]=true;}
        if(k.reason==2) {
            stop["state"]=barrier_state_name(c.barrier_stop.state);
            if(!c.barrier_stop.semaphore_type.empty()) stop["semaphore_type"]=c.barrier_stop.semaphore_type;
            if(c.barrier_stop.go_held) stop["go_held"]=true;
            if(c.barrier_stop.gate) {stop["gate"]=true;stop["gate_xy"]={num(c.barrier_stop.x,2),num(c.barrier_stop.y,2)};}
        }
        if(k.reason==3) {
            stop["goal_m"]=num(c.destination_stop.goal_m,1);stop["remaining_m"]=num(c.destination_stop.remaining_m,1);
            if(c.destination_stop.arrived) stop["arrived"]=true;
            if(c.destination_stop.route_gone) stop["route_gone"]=true;   // kept after the game's route ended (P1-16)
        }
        if(k.reason==5 && std::isfinite(c.stop_sign.still_since)) stop["still_s"]=num(w.t-c.stop_sign.still_since,1);
        if(k.reason==4) {
            const auto& y=c.yield_stop;
            if(y.vehicle) {stop["vehicle"]=y.vehicle;stop["ours_s"]={num(y.ours_in,2),num(y.ours_out,2)};stop["theirs_s"]={num(y.theirs_in,2),num(y.theirs_out,2)};}
            if(y.traffic_unknown) stop["traffic_unknown"]=true;
            if(c.yield_settings.c9) {stop["plan"]=prediction::plan_name(y.plan);if(std::isfinite(y.cap_mps)) stop["cap_mps"]=num(y.cap_mps,2);}
            if(std::isfinite(y.clear_since)) stop["clear_s"]=num(w.t-y.clear_since,1);
        }
        stops.push_back(std::move(stop));
    }
    out["stops"]=std::move(stops);
    out["stop_in_force"]=chosen.reason?nlohmann::json(stop_kind(chosen.reason)):nlohmann::json(nullptr);
    // The traffic lights on the followed lane from passed_m behind the front bumper to range_m ahead.
    nlohmann::json lights=nlohmann::json::array();
    if(w.lane) {
        const double front=w.path_s+w.gap_front_m;
        for(const auto& light:w.lights) {
            const double ahead=light.s-front;
            if(ahead<-c.signal_settings.passed_m || ahead>c.signal_settings.range_m) continue;
            nlohmann::json entry={{"prefab",hex(light.prefab_uid)},{"number",light.number},{"s",num(light.s,1)},{"distance_m",num(ahead,1)},{"in_list",light.known}};
            if(light.known) {entry["state"]=light_state_name(light.state);entry["remaining_s"]=num(light.time_remaining_s,1);}
            if(!light.semaphore_type.empty()) entry["type"]=light.semaphore_type;
            lights.push_back(std::move(entry));
        }
    }
    if(!lights.empty()) out["lights"]=std::move(lights);
    // The junction yield's look (with trace): the junctions with conflicts, and how many without.
    if(!c.yield_trace.junctions.empty()) {
        size_t quiet=0;
        auto junctions=yield_json(c.yield_trace,&quiet);
        if(!junctions.empty()) out["junctions"]=std::move(junctions);
        if(quiet) out["junctions_without_conflicts"]=quiet;
    }
    if(!c.yield_trace.traffic_known) out["yield_traffic_unknown"]=true;
    // C9 on the junction entry: the junction decided, the speed cap given, the decision without C9.
    if(c.yield_settings.c9) {
        out["prediction"]=yield_prediction_json(c.yield_stop,c.yield_settings,w.t);
        const double cap=c.speed_cap();
        out["speed_cap_mps"]=std::isfinite(cap)?num(cap,2):nlohmann::json(nullptr);
        if(c.yield_compare && (c.yield_plain.junction || c.yield_stop.junction)) {
            const auto& o=c.yield_plain;
            nlohmann::json plain={{"stop",o.stop},{"reason",o.reason},{"differs",o.stop!=c.yield_stop.stop}};
            if(o.junction) plain["prefab"]=hex(o.prefab_uid);
            if(o.vehicle) plain["vehicle"]=o.vehicle;
            out["yield_plain"]=std::move(plain);
        }
    }
    // The AI's exit intent in the yield (P1-17): the mode, whether this tick's traffic carried intent, and
    // the decision the other way (shadow: with the intent; on: without it) when a junction is watched.
    if(c.yield_settings.intent!=YieldSettings::Intent::Off) {
        nlohmann::json intent={{"mode",intent_use_name(c.yield_settings.intent)},{"match",intent_match_name(c.yield_settings.intent_match)},
                               {"available",w.intents_known},{"vehicles",w.intents.size()}};
        const auto& o=c.yield_other;
        if(o.junction || c.yield_stop.junction) {
            nlohmann::json other={{"stop",o.stop},{"reason",o.reason}};
            if(o.junction) other["prefab"]=hex(o.prefab_uid);
            if(o.vehicle) other["vehicle"]=o.vehicle;
            if(!o.intent.empty()) other["intent"]=o.intent;
            intent[c.yield_settings.intent==YieldSettings::Intent::On?"without_intent":"with_intent"]=std::move(other);
            intent["differs"]=o.stop!=c.yield_stop.stop;
        }
        if(c.yield_stop.stop && !c.yield_stop.intent.empty()) intent["given_way_to"]=c.yield_stop.intent;
        out["yield_intent"]=std::move(intent);
    }
    // The manual toll booth's payment.
    if(c.toll.current || !c.toll.status.empty()) {
        nlohmann::json toll={{"presses",c.toll.presses},{"tries",c.toll.tries},{"paid",c.toll.paid}};
        if(!c.toll.status.empty()) toll["status"]=c.toll.status;
        if(c.toll.current) toll["prefab"]=hex(c.toll.prefab_uid);
        out["toll"]=std::move(toll);
    }
    // The lane change: the tree's wish and its reason, the state machine, the route's side, the gaps
    // beside (gap_problem: "" free), the lever, drive_speed's own and the policy.
    nlohmann::json change={{"want_side",c.want_side},{"fsm",{{"state",LaneChangeFsm::names[size_t(c.fsm.state())]},{"side",c.fsm.side()}}}};
    if(!c.want_reason.empty()) change["want_reason"]=c.want_reason;
    if(!c.active_reason.empty() && c.fsm.state()!=LaneChangeFsm::Idle) change["active_reason"]=c.active_reason;
    if(const int side=route_side(w)) change["route_side"]=side;
    for(const auto& e:w.route) if(e.s-w.path_s>=0) {
        change["route_event"]={{"s",num(e.s,1)},{"distance_m",num(e.s-w.path_s,1)},{"lanes_ok",e.lanes_ok},{"lane",e.lane}};
        break;
    }
    nlohmann::json gaps=nlohmann::json::object();
    for(const int side:{-1,1}) {
        const auto& lane=w.side(side);
        gaps[side<0?"left":"right"]=lane?nlohmann::json(gap_problem(w,*lane)):nlohmann::json(nullptr);
    }
    change["gaps"]=std::move(gaps);
    change["lever"]={{"side",w.signal},{"by",w.signal_by},{"cancelled",w.signal_cancelled}};
    if(w.change_request || w.change_active || w.change_interrupted)
        change["drive_speed"]={{"request",w.change_request},{"active",w.change_active},{"interrupted",w.change_interrupted}};
    if(std::isfinite(c.slow.since)) change["slow_lead_s"]=num(w.t-c.slow.since,1);
    if(std::isfinite(c.keep_right.since)) change["keep_right_s"]=num(w.t-c.keep_right.since,1);
    if(c.junction_side) change["junction_signal"]=c.junction_side;
    if(c.policy!="off") change["policy"]={{"mode",c.policy},{"side",c.policy_side},{"ready",c.policy_ready}};
    out["lane_change"]=std::move(change);
    return out;
}

} // namespace planning::debug
