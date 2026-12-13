#pragma once

#include "control/rig_model.hpp"
#include <ets2_msgs/msg/trailer_state.hpp>
#include <ets2_msgs/msg/vehicle_configuration.hpp>
#include <limits>

namespace control {

struct ConnectedTrailers {
    std::optional<bool> coupled;
    std::array<const ets2_msgs::msg::TrailerStatus*,kMaxRigTrailers> poses{};
    std::size_t count=0,pose_count=0;
    double hitch_rad=std::numeric_limits<double>::quiet_NaN();
    FollowingHitches following_hitches{};

    ConnectedTrailers() {following_hitches.fill(std::numeric_limits<double>::quiet_NaN());}
};

inline ConnectedTrailers connected_trailers(const ets2_msgs::msg::TrailerState& state,double tractor_yaw) {
    ConnectedTrailers out;
    for(const auto& t:state.trailers) {
        if(!t.connected_available) continue;
        if(t.index==0) out.coupled=bool(t.connected);
        if(!t.connected || t.index>=out.poses.size()) continue;
        out.count=std::max(out.count,std::size_t(t.index)+1);
        if(t.pose_available && std::isfinite(t.yaw_rad)) out.poses[t.index]=&t;
    }
    double upstream_yaw=tractor_yaw;
    for(std::size_t i=0;i<out.count && out.poses[i];++i) {
        const double yaw=out.poses[i]->yaw_rad;
        (i==0?out.hitch_rad:out.following_hitches[i-1])=std::remainder(upstream_yaw-yaw,2*std::numbers::pi);
        upstream_yaw=yaw;
        ++out.pose_count;
    }
    return out;
}

inline RigModel configured_rig(RigModel model,const ets2_msgs::msg::VehicleConfiguration& config,
                               double rear_reference_m=std::numeric_limits<double>::quiet_NaN()) {
    const ets2_msgs::msg::TrailerConfiguration* first=nullptr;
    const ets2_msgs::msg::TrailerConfiguration* last=nullptr;
    for(const auto& t:config.trailers) {
        if(t.index==0) first=&t;
        else if(t.index==1) last=&t;
        else return model;
    }
    if(!first) return model;
    if(!last) {
        if(first->hook_available && std::isfinite(rear_reference_m) && std::isfinite(first->hook_position_m[0]))
            model.park_ref_behind_kingpin_m=first->hook_position_m[0]+rear_reference_m;
        return model;
    }

    const auto lead=scs_box_trailer_shape(first->id,first->chain_type);
    const auto tail=scs_box_trailer_shape(last->id,last->chain_type);
    if(!lead || !lead->next_hook_behind_origin_m || !tail) return model;
    const auto link=[](const ets2_msgs::msg::TrailerConfiguration& t,const BoxTrailerShape& shape)
        ->std::optional<TrailerLink> {
        const double pin=t.hook_position_m[0];
        if(!t.hook_available || !std::isfinite(pin)) return std::nullopt;
        double sum=0;std::size_t wheels=0;
        for(std::size_t i=0;i<t.wheel_x_m.size() && i<t.wheel_simulated.size() && i<t.wheel_steerable.size();++i) {
            if(t.wheel_simulated[i] && !t.wheel_steerable[i] && std::isfinite(t.wheel_x_m[i])) {sum+=t.wheel_x_m[i];++wheels;}
        }
        if(wheels==0 || pin<=sum/double(wheels)) return std::nullopt;
        const auto& body=shape.body;
        auto chassis=shape.chassis;
        chassis.front_m-=pin;chassis.rear_m+=pin;
        return TrailerLink{0,pin-sum/double(wheels),body.front_m-pin,body.rear_m+pin,body.half_width_m,chassis};
    };
    const auto a=link(*first,*lead);
    auto b=link(*last,*tail);
    if(!a || !b) return model;
    if(config.hook_available && std::isfinite(config.hook_base_m[0]))
        model.hitch_offset_m=-config.hook_base_m[0]-model.rear_point_behind_base_m;
    model.trailer_wheelbase_m=a->wheelbase_m;
    model.trailer_front_m=a->front_m;model.trailer_rear_m=a->rear_m;model.trailer_half_width_m=a->half_width_m;
    model.trailer_chassis=a->chassis;
    b->hitch_offset_m=first->hook_position_m[0]-a->wheelbase_m+*lead->next_hook_behind_origin_m;
    model.following_trailers={*b};
    model.park_ref_behind_kingpin_m=last->hook_position_m[0]+(std::isfinite(rear_reference_m)?rear_reference_m:kBoxTrailerCheckPointBehindOriginM);
    return model;
}

}  // namespace control
