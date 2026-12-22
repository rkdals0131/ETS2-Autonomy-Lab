#pragma once
// The tractor's kinematic model and bodies for the truck in the game: the measured models for the reference
// tractor (rig_model.hpp), else one from its axles (kinematic_axles.hpp), fifth wheel and bounding box; and the
// trailer's effective wheelbase learnt while driving.
#include "control/kinematic_axles.hpp"
#include "control/rig_model.hpp"
#include <nlohmann/json.hpp>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace control {

// The relay's /ets2/vehicle/boxes: least x, y, z, then most, SCS axes (x right, y up, z back) about the model origin, m.
using VehicleBox=std::array<double,6>;
struct VehicleBoxes {std::optional<VehicleBox> truck;std::vector<VehicleBox> trailers;};
inline VehicleBoxes vehicle_boxes(const nlohmann::json& data) {
    VehicleBoxes out;
    if(const auto t=data.find("truck");t!=data.end() && t->is_array()) out.truck=t->get<VehicleBox>();
    if(const auto t=data.find("trailers");t!=data.end() && t->is_array()) for(const auto& b:*t) out.trailers.push_back(b.get<VehicleBox>());
    return out;
}

struct TruckGeometry {
    AxleConfig axles;
    double base_origin_behind_model_m=std::numeric_limits<double>::quiet_NaN();   // base_link behind the model origin
    std::string id;
};
inline TruckGeometry truck_geometry(const nlohmann::json& config) {
    TruckGeometry out{axle_config(config)};
    const auto& vehicle=config.at("vehicle");
    out.id=vehicle.value("truck_id","");
    if(const auto o=vehicle.find("base_origin_model_m");o!=vehicle.end() && o->is_array() && o->size()==3) out.base_origin_behind_model_m=o->at(2).get<double>();
    return out;
}

inline constexpr double kReferenceFrontAxleM=3.158;
// The reference tractor's axles: one fixed axle at base_link and its front axle's place.
inline bool reference_tractor(const std::map<uint32_t,AxleWheel>& wheels) {
    bool front=false;
    for(const auto& [index,w]:wheels) {
        if(w.liftable) {if(w.steerable) return false;continue;}
        if(w.steerable) {if(std::abs(w.x-kReferenceFrontAxleM)>.03) return false;front=true;}
        else if(std::abs(w.x)>.03) return false;
    }
    return front;
}
inline int axle_count(const std::map<uint32_t,AxleWheel>& wheels) {
    std::map<long long,int> places;
    for(const auto& [index,w]:wheels) ++places[std::llround(w.x*100)];
    return int(places.size());
}

// hook_base_x: the fifth wheel ahead of base_link (NaN unknown).
inline RigModel truck_rig(const TruckGeometry& truck,const std::map<uint32_t,bool>& grounded,const std::map<uint32_t,double>& lift,
                          double hook_base_x,const std::optional<VehicleBox>& box={}) {
    const auto& wheels=truck.axles.wheels;
    if(wheels.empty()) return {};
    if(reference_tractor(wheels)) return rig_model_for_tag_axle(lift_axle_down(wheels,grounded,lift));
    const auto axles=kinematic_axles(wheels,grounded);
    RigModel m;
    m.wheelbase_m=axles.wheelbase();m.wheelbase_per_rad2=0;
    m.rear_point_behind_base_m=-axles.rear_x;
    const double hook=std::isfinite(hook_base_x)?hook_base_x:-RigModel{}.fifth_wheel_behind_base_m();
    m.hitch_offset_m=-hook-m.rear_point_behind_base_m;
    double last=0;
    for(const auto& [index,w]:wheels) last=std::min(last,w.x);
    const RigModel reference;
    m.front_m=axles.front_x+reference.front_m-kReferenceFrontAxleM;
    m.cab_back_m=axles.front_x+reference.cab_back_m-kReferenceFrontAxleM;
    m.rear_m=-last+.7;
    if(box && std::isfinite(truck.base_origin_behind_model_m)) {
        m.front_m=truck.base_origin_behind_model_m-(*box)[2];
        m.rear_m=(*box)[5]-truck.base_origin_behind_model_m;
    }
    return m;
}

// The applied steering that gives one model's rear point the path curvature another has at `applied`.
inline double same_curvature(double applied,const RigModel& from,const RigModel& to) {
    if(from.wheelbase_m==to.wheelbase_m && from.wheelbase_per_rad2==to.wheelbase_per_rad2 && from.front_per_unit==to.front_per_unit) return applied;
    return to.front_for_curvature(from.curvature(applied*from.front_per_unit))/to.front_per_unit;
}

// L2 of the kinematic rig (rig_model.hpp) from the motion: the trailer's turn against the path integral of
// v sin(hitch) - c r cos(hitch) over half-second stretches, least squares with slow forgetting. Steered trailer
// axles put it well ahead of the middle of the axles.
class TrailerWheelbase {
public:
    void reset() {*this={};}
    // t: simulation time, s; hitch_offset_m: RigModel's c.
    void update(double t,double speed,double tractor_yaw,double trailer_yaw,double hitch_offset_m) {
        const double dt=t-t_;
        const bool follows=std::isfinite(t_) && dt>0 && dt<=.3 && std::isfinite(speed+tractor_yaw+trailer_yaw+hitch_offset_m);
        if(dt==0) return;
        if(follows) {
            const double turn=std::remainder(tractor_yaw-tractor_,2*std::numbers::pi),follow=std::remainder(trailer_yaw-trailer_,2*std::numbers::pi);
            const double hitch=std::remainder(tractor_-trailer_+(turn-follow)/2,2*std::numbers::pi);
            path_+=(speed+speed_)/2*dt*std::sin(hitch)-hitch_offset_m*std::cos(hitch)*turn;
            turned_+=follow;span_+=dt;
            if(span_>=.5) {
                if(std::abs(turned_)>=.01) {
                    const double length=path_/turned_;
                    if(length>2 && length<25) {
                        constexpr double keep=.998;
                        xy_=keep*xy_+turned_*path_;xx_=keep*xx_+turned_*turned_;
                        const double fit=xy_/xx_;
                        if(xx_>=.03 && !(std::abs(fit-value_)<=.3)) value_=fit;
                    }
                }
                path_=turned_=span_=0;
            }
        } else path_=turned_=span_=0;
        t_=t;speed_=speed;tractor_=tractor_yaw;trailer_=trailer_yaw;
    }
    // NaN until about 40 degrees of turning; then changed only by more than 0.3 m, since a changed model makes the yard mode plan again.
    double value() const {return value_;}
private:
    static constexpr double unknown=std::numeric_limits<double>::quiet_NaN();
    double t_=unknown,speed_=0,tractor_=0,trailer_=0,path_=0,turned_=0,span_=0,xy_=0,xx_=0,value_=unknown;
};

}  // namespace control
