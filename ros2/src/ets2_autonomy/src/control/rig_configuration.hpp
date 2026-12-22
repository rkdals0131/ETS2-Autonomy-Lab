#pragma once

#include "control/truck_rig.hpp"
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

// ETS2 1.62.3.3: a lowloader whose axles all steer (scs_lowloader.ch_4_ext) turned about a point 0.64 of the
// way from its kingpin to the middle of its axles.
inline constexpr double kSteeredTrailerWheelbase=.64;
inline std::optional<double> trailer_wheelbase(const ets2_msgs::msg::TrailerConfiguration& t) {
    if(!t.hook_available || !std::isfinite(t.hook_position_m[0])) return std::nullopt;
    double fixed=0,all=0;int nf=0,na=0;
    for(std::size_t i=0;i<t.wheel_x_m.size();++i) {
        if(!std::isfinite(t.wheel_x_m[i]) || (i<t.wheel_simulated.size() && !t.wheel_simulated[i])) continue;
        all+=t.wheel_x_m[i];++na;
        if(!(i<t.wheel_steerable.size() && t.wheel_steerable[i])) {fixed+=t.wheel_x_m[i];++nf;}
    }
    if(!na) return std::nullopt;
    const double length=nf?t.hook_position_m[0]-fixed/nf:kSteeredTrailerWheelbase*(t.hook_position_m[0]-all/na);
    return length>1?std::optional(length):std::nullopt;
}

// boxes: each trailer's (/ets2/vehicle/boxes); learnt_wheelbase_m: TrailerWheelbase's, NaN not yet known.
inline RigModel configured_rig(RigModel model,const ets2_msgs::msg::VehicleConfiguration& config,
                               double rear_reference_m=std::numeric_limits<double>::quiet_NaN(),std::span<const VehicleBox> boxes={},
                               double learnt_wheelbase_m=std::numeric_limits<double>::quiet_NaN()) {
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
        // The measured model stays for a trailer with the reference one's axles.
        if(const auto length=trailer_wheelbase(*first);length && std::abs(*length-model.trailer_wheelbase_m)>.1) model.trailer_wheelbase_m=*length;
        if(std::isfinite(learnt_wheelbase_m) && std::abs(learnt_wheelbase_m-model.trailer_wheelbase_m)>.3) model.trailer_wheelbase_m=learnt_wheelbase_m;
        if(boxes.size()==1 && first->hook_available && std::isfinite(first->hook_position_m[0])) {
            const auto& b=boxes[0];const double pin=first->hook_position_m[0];
            model.trailer_front_m=-b[2]-pin;model.trailer_rear_m=pin+b[5];
            model.trailer_half_width_m=std::max({model.trailer_half_width_m,-b[0],b[3]});
        }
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
