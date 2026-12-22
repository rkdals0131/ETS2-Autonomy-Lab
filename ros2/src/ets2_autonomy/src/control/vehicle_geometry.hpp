#pragma once
// The rig in the game from the relay's latched messages, one copy per node: /ets2/sensors/config,
// /ets2/vehicle/boxes, /ets2/vehicle/configuration, with the trailer's wheelbase learnt from /ets2/vehicle/trailers.
#include "control/rig_configuration.hpp"
#include "control/truck_rig.hpp"
#include <string>

namespace control {

class VehicleGeometry {
public:
    TruckGeometry truck;
    VehicleBoxes boxes;
    ets2_msgs::msg::VehicleConfiguration::SharedPtr configuration;
    std::map<uint32_t,bool> grounded;
    std::map<uint32_t,double> lift;

    void set_configuration(ets2_msgs::msg::VehicleConfiguration::SharedPtr m) {
        std::string trailers;
        for(const auto& t:m->trailers) trailers+=t.id+'/'+t.cargo_accessory_id+';';
        if(trailers!=trailers_) {trailers_=std::move(trailers);wheelbase_.reset();}
        configuration=std::move(m);
    }
    void follow(const ets2_msgs::msg::TrailerState& state,double speed,double tractor_yaw) {
        const auto chain=connected_trailers(state,tractor_yaw);
        if(chain.pose_count!=1) return;
        wheelbase_.update(state.header.stamp.sec+state.header.stamp.nanosec*1e-9,speed,tractor_yaw,chain.poses[0]->yaw_rad,truck_model().hitch_offset_m);
    }
    double learnt_wheelbase() const {return wheelbase_.value();}
    RigModel truck_model() const {
        return truck_rig(truck,grounded,lift,configuration && configuration->hook_available?configuration->hook_base_m[0]:NAN,boxes.truck);
    }
    // rear_reference_m: the last trailer's parking check point behind its origin (JobTarget), NaN unknown.
    RigModel model(double rear_reference_m=NAN) const {
        auto m=truck_model();
        return configuration?configured_rig(std::move(m),*configuration,rear_reference_m,boxes.trailers,wheelbase_.value()):m;
    }
    // The rear reach beyond the standard semitrailer's, m.
    double trailer_extension_m() const {return std::max(0.0,model().trailer_rear_behind_base_m()-RigModel{}.trailer_rear_behind_base_m());}
private:
    TrailerWheelbase wheelbase_;
    std::string trailers_;
};

}  // namespace control
