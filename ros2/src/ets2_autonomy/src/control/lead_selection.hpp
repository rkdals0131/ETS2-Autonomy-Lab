#pragma once
// The vehicle ACC follows, from the traffic (drive_speed; GT today): the nearest one ahead in the
// truck's path, going its way, on its level (lane_gap.hpp's other_level). The path is the lane
// when the truck is on it (lane distances from the lane's progress, the rear point; a vehicle
// counts when it is within half the lane plus half its own width of the lane centre or of the
// truck, which is off the centre while merging), else the straight line of the truck's heading
// from base_link with the lane's width (3.5 m without a lane): human steering owns the direction,
// so ACC does not brake because the LCC path ends or the driver changes lanes.
// The planner reads the nearest bumper gap from AssistState and has no lead
// logic of its own. An AI trailer is a box of its own in the traffic (core 0.65.0): following a
// semi, the lead is the trailer, whose rear is 11-14 m nearer than the tractor's. No ROS here.
#include "cut_in.hpp"
#include "lane_gap.hpp"
#include "path_following.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

struct LeadView {
    const LanePath* lane=nullptr;  // the lane in use (its width), or none
    bool along_lane=false;         // the truck is on it: along the lane from its progress
    double lane_offset=0;          // the truck's offset from the lane (LateralController's)
    double x=0,y=0,yaw=0,z=0;      // ego base_link (ROS world)
    double grade=NAN;              // rad, NaN unknown
    bool entering=false;           // the truck is changing into the lane: its traffic counts from the start
    const cut_in::History* history=nullptr;double t=0;  // vehicles about to enter the lane count (cut_in.hpp); none: not
};

struct LeadSelection {
    std::optional<uint64_t> id;                                // the lead, none
    double gap=std::numeric_limits<double>::infinity();         // the ACC's gap (MPC: bumper to bumper)
    double ahead=std::numeric_limits<double>::infinity();       // its rear bumper from the reference point
    double speed=0;
    // The lead's combination (combination_of: a trailer's tractor), 0 for none or the lane end:
    // the lead moving from a tractor to its trailer is the same vehicle to LeadTracker.
    uint64_t combination=0;
    // The nearest vehicle ahead in the path whether or not it is the lead (a virtual car in from may
    // be nearer): drive_speed's debug record (drive_debug.hpp). Same gap as gap, none without one.
    std::optional<uint64_t> vehicle_id;
    double vehicle_gap=std::numeric_limits<double>::infinity(),vehicle_speed=0;
};

inline LeadSelection select_lead(const std::vector<TrafficObject>& actors,const LeadView& view,double front_offset,LeadSelection from={}) {
    auto out=from;
    // A retained path can be a whole lane away. Its traffic must not mask the
    // vehicle in the truck's swept width while the lane reference catches up.
    const bool displaced=view.along_lane && std::abs(view.lane_offset)>view.lane->width/2;
    for(const auto& actor:actors) {
        double ahead=0,heading=view.yaw,speed=actor.speed;
        bool in_path=false;
        const double swept=((displaced?2.55:view.lane?view.lane->width:3.5)+actor.width)/2;
        if(!view.along_lane || displaced) {
            // Human steering owns the current direction. Do not brake
            // because the original LCC path ends or the driver changes lane.
            const auto dx=actor.x-view.x,dy=actor.y-view.y;
            ahead=dx*std::cos(view.yaw)+dy*std::sin(view.yaw);heading=view.yaw;
            in_path=std::abs(-dx*std::sin(view.yaw)+dy*std::cos(view.yaw))<=swept;
        }
        if(view.along_lane && !in_path) {
            const auto& lane=*view.lane;
            const auto p=lane.project(actor.x,actor.y,lane.progress);
            const auto a=lane.points[p.segment],b=lane.points[p.segment+1];
            ahead=p.s-lane.progress;heading=std::atan2(b.y-a.y,b.x-a.x);
            // Beside the lane centre or the truck (off the centre while merging). p.offset is from
            // the polyline, lane_offset from the smoothed lane: they differ by under 2 cm on 1.5 m
            // points down to a 15 m radius, against the (width + actor width)/2 bound.
            // A vehicle beside the truck in the lane it is changing into is not one to follow.
            const bool in_front=ahead-actor.length/2>front_offset,lane_counts=!displaced || (view.entering && in_front);
            in_path=std::abs(p.offset-view.lane_offset)<=swept || (lane_counts && p.d<=(lane.width+actor.width)/2);
            if(!in_path && lane_counts && in_front && view.history && cut_in::entering(lane,p,actor,*view.history,view.t)) {
                in_path=true;speed*=std::cos(actor.yaw-heading);
            }
        }
        if(ahead<=0 || !in_path || std::cos(actor.yaw-heading)<=0 || other_level(actor,view.z,view.grade,ahead)) continue;
        const auto gap=ahead-actor.length/2;
        const auto bumper_gap=gap-front_offset;
        if(bumper_gap<out.gap) {out.gap=bumper_gap;out.id=actor.id;out.speed=speed;out.ahead=gap;out.combination=combination_of(actors,actor.id);}
        if(bumper_gap<out.vehicle_gap) {out.vehicle_gap=bumper_gap;out.vehicle_id=actor.id;out.vehicle_speed=speed;}
    }
    return out;
}
