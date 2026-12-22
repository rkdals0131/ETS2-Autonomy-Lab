#pragma once
// The truck's powertrain for the ACC (ACC_Controller.h AccPowertrain) from the relay's /ets2/sensors/config:
// "vehicle" "powertrain" (forward_ratios, differential_ratio, retarder_steps) and the driven wheels' radius.
#include "ACC_Controller.h"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <optional>

// None without a usable set: the ACC keeps the powertrain it has.
inline std::optional<ets2::AccPowertrain> acc_powertrain(const nlohmann::json& config) {
    try {
        const auto& vehicle=config.at("vehicle");const auto& p=vehicle.at("powertrain");
        ets2::AccPowertrain out;
        const auto& ratios=p.at("forward_ratios");
        if(!ratios.is_array() || ratios.empty() || ratios.size()>size_t(ets2::acc_gears_max)) return std::nullopt;
        std::fill(std::begin(out.ratio),std::end(out.ratio),0.0);
        out.gears=int32_t(ratios.size());
        for(size_t i=0;i<ratios.size();++i) {
            out.ratio[i]=ratios[i].get<double>();
            if(!(out.ratio[i]>.1 && out.ratio[i]<100)) return std::nullopt;
        }
        out.differential=p.at("differential_ratio").get<double>();
        out.retarder_steps=std::clamp(p.value("retarder_steps",0),0,ets2::acc_retarder_steps_max);
        double sum=0;int n=0;
        for(const auto& w:vehicle.at("wheels")) if(!w.value("steerable",false) && !w.value("liftable",false)) {sum+=w.at("radius_m").get<double>();++n;}
        if(!n) return std::nullopt;
        out.wheel_radius_m=sum/n;
        if(!(out.differential>.5 && out.differential<20 && out.wheel_radius_m>.2 && out.wheel_radius_m<1)) return std::nullopt;
        return out;
    } catch(const nlohmann::json::exception&) {return std::nullopt;}
}
