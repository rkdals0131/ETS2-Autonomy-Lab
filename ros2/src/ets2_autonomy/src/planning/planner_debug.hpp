#pragma once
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


nlohmann::json planner_debug(const Context& c);

} // namespace planning::debug
