#pragma once
// Kinematic bicycle reference of a multi-axle truck. Front: the steering axle. Rear: the
// grounded non-steering axles, a grounded lift axle weighted kLiftAxleWeight. The weight
// is measured (docs/29, 2026-10-20): on the Scania S 6x2 with the tag axle down, the yaw
// response matched an effective wheelbase of 3.68 m against 3.805 m to the middle of the
// drive and tag axles, i.e. the rear point sits 40 % of the way from drive to tag axle.
// With the tag axle raised the yaw response matched the drive axle (3.158 m).
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <stdexcept>

struct AxleWheel {double x;bool steerable,liftable;};   // x forward of base_link, m

struct KinematicAxles {
    double front_x,rear_x;   // forward of base_link, m
    double wheelbase() const {return front_x-rear_x;}
};

constexpr double kLiftAxleWeight=.675;

// grounded: wheel index -> touches the ground. A liftable wheel without a state counts
// as raised; a fixed axle counts as grounded.
inline KinematicAxles kinematic_axles(const std::map<uint32_t,AxleWheel>& wheels,const std::map<uint32_t,bool>& grounded) {
    double front=-INFINITY;
    std::map<long long,std::pair<double,double>> axles;   // mm key -> (x, weight)
    for(const auto& [index,w]:wheels) {
        if(w.steerable && !w.liftable) {front=std::max(front,w.x);continue;}
        if(w.steerable) continue;
        const auto state=grounded.find(index);
        const bool down=w.liftable?(state!=grounded.end() && state->second):true;
        if(!down) continue;
        auto& axle=axles[std::llround(w.x*1000)];
        axle.first=w.x;axle.second=std::max(axle.second,w.liftable?kLiftAxleWeight:1.0);
    }
    double sum=0,weight=0;
    for(const auto& [key,axle]:axles) {sum+=axle.first*axle.second;weight+=axle.second;}
    if(!std::isfinite(front) || weight<=0) throw std::runtime_error("Truck axle geometry is unavailable");
    return {front,sum/weight};
}

// Whether a liftable non-steering axle is down. lift: wheel index -> the SDK's truck.wheel.lift (0 lowered,
// 1 raised); a wheel without it is judged by its ground contact.
inline bool lift_axle_down(const std::map<uint32_t,AxleWheel>& wheels,const std::map<uint32_t,bool>& grounded,const std::map<uint32_t,double>& lift={}) {
    for(const auto& [index,w]:wheels) {
        if(!w.liftable || w.steerable) continue;
        if(const auto l=lift.find(index);l!=lift.end() && std::isfinite(l->second)) {if(l->second<.5) return true;continue;}
        if(const auto g=grounded.find(index);g!=grounded.end() && g->second) return true;
    }
    return false;
}

// The relay's /ets2/sensors/config (its "vehicle" "wheels": index, position_base_m, steerable, liftable): the
// wheels and the foremost steering wheel's x. Throws on a copy without them.
struct AxleConfig {double front_axle=0;std::map<uint32_t,AxleWheel> wheels;};
inline AxleConfig axle_config(const nlohmann::json& data) {
    AxleConfig out;
    for(const auto& w:data.at("vehicle").at("wheels")) {
        const AxleWheel wheel{w.at("position_base_m").at(0).template get<double>(),w.value("steerable",false),w.value("liftable",false)};
        if(!std::isfinite(wheel.x)) throw std::runtime_error("nonfinite wheel position");
        out.wheels[w.at("index").template get<uint32_t>()]=wheel;
        if(wheel.steerable) out.front_axle=std::max(out.front_axle,wheel.x);
    }
    if(!std::isfinite(out.front_axle) || out.front_axle<=0) throw std::runtime_error("no steering axle");
    return out;
}
