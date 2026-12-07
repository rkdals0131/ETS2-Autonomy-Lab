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
std::vector<Candidate> candidates(const Context& c);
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
nlohmann::json yield_json(const YieldTrace& trace,size_t* quiet=nullptr);

// The "prediction" object for the junction entry (junction_yield.hpp's C9 rules): the junction decided;
// null without C9 or a junction. With every cell (its slack to the truck going now, the front of
// its vehicle to the zone's start), what C9 changed, the approach cap.
nlohmann::json yield_prediction_json(const YieldDecision& y,const YieldSettings& s,double t);

nlohmann::json planner_debug(const Context& c);

} // namespace planning::debug
