#include "planning/obstacle_stop.hpp"

namespace planning {

ObstacleStopDecision obstacle_stop(const World& w,const ObstacleStopSettings& s,const ObstacleStopDecision& previous,const ZoneMap& zones,double barrier_s,
                                   const perception::LocalObstacleMap* near_map) {
    ObstacleStopDecision out=previous;
    out.reason.clear();out.ended.clear();out.released_ended.clear();out.distance_m=out.obstacle_m=NAN;
    if(!w.lane) return out;
    const auto& lane=*w.lane;
    // A stop's end keeps the candidate (a farther obstacle may be one already) and the release.
    const auto end=[&out](std::string why) {
        ObstacleStopDecision next;
        next.ended=std::move(why);next.lidar_seen=out.lidar_seen;next.path_id=out.path_id;
        next.since=out.since;next.lo=out.lo;next.hi=out.hi;
        next.released=out.released;next.stood=out.stood;next.released_s=out.released_s;next.released_x=out.released_x;next.released_y=out.released_y;
        out=std::move(next);
    };
    const auto place=[&](double at) {
        const auto p=lane.at(at-lane.start_s);
        out.x=p.x;out.y=p.y;out.path_id=lane.path_id;
    };
    const auto release=[&](double farthest) {
        out.released=true;out.stood=false;out.released_s=farthest+s.still_m;
        const auto p=lane.at(farthest-lane.start_s);
        out.released_x=p.x;out.released_y=p.y;
    };
    const auto unrelease=[&out](std::string why) {out.released=false;out.stood=false;out.released_s=out.released_x=out.released_y=NAN;out.released_ended=std::move(why);};
    const auto held=[&] {
        if(!near_map) return false;
        const double step=near_map->settings().cell_m,from=out.obstacle_s-lane.start_s-s.bumper_m,to=out.far_s-lane.start_s+s.still_m;
        for(double at=from;at<=to;at+=step) {
            const auto p=lane.local(at);
            for(double d=-s.half_width_m;d<=s.half_width_m;d+=step)
                if(near_map->held(p.x-d*std::sin(p.heading),p.y+d*std::cos(p.heading))) return true;
        }
        return false;
    };
    if(out.path_id!=lane.path_id) {
        out.since=NAN;
        if(out.stop) {
            const auto p=lane.project(out.x,out.y);
            if(p.d>s.rejoin_m) end("the obstacle is not on the new lane");
            else {
                const double shift=lane.start_s+p.s-out.obstacle_s;
                out.obstacle_s+=shift;out.far_s+=shift;out.path_id=lane.path_id;
            }
        }
        if(out.released) {
            const auto p=lane.project(out.released_x,out.released_y);
            if(p.d>s.rejoin_m) unrelease("the released obstacle is not on the new lane");
            else out.released_s=lane.start_s+p.s+s.still_m;
        }
        out.path_id=lane.path_id;
    }
    const double t=w.t,front=w.path_s+w.gap_front_m,b=w.blocked_m,v=std::max(0.0,w.speed);
    if(out.released) {
        if(front>out.released_s) unrelease("the front bumper is past the released obstacle");
        else if(v<s.stand_mps) out.stood=true;
        else if(out.stood && v>s.move_mps) unrelease("the truck stopped and moves again");
    }
    const bool lidar=!std::isnan(b);
    if(lidar) out.lidar_seen=t;
    const double at=std::isfinite(b)?w.path_s+b:NAN;
    const bool ahead=std::isfinite(at) && at>=front-s.bumper_m && !(at>=barrier_s);
    if(!ahead) out.since=NAN;
    else if(std::isfinite(out.since) && std::max(out.hi,at)-std::min(out.lo,at)<=s.still_m) {out.lo=std::min(out.lo,at);out.hi=std::max(out.hi,at);}
    else {out.since=t;out.lo=out.hi=at;}
    char text[160];
    if(out.stop) {
        const bool there=ahead && at<=out.far_s+s.still_m;
        if(there) {
            out.seen=t;out.clear_since=NAN;
            if(at<out.obstacle_s) {
                // A nearer return takes effect immediately. Beyond the same spatial
                // span used to associate candidate returns, it is a different stop.
                // Don't let the old, distant return hold or release the closer one.
                if(out.far_s-at>s.still_m) out.far_s=at;
                out.obstacle_s=at;place(at);
            }
        } else if(!lidar || held()) out.clear_since=NAN;
        else if(std::isnan(out.clear_since)) out.clear_since=t;
        if(w.driver_throttle) {const double farthest=out.far_s;end("the driver's throttle");release(farthest);}
        else if(front>out.far_s+s.still_m) end("the front bumper is past the obstacle");
        else if(!lidar && t-out.lidar_seen>=s.unknown_s) {
            std::snprintf(text,sizeof text,"no LiDAR for %.1f s",t-out.lidar_seen);end(text);
        } else if(std::isfinite(out.clear_since) && t-out.clear_since>=s.clear_s) {
            std::snprintf(text,sizeof text,"the lane clear for %.1f s",t-out.clear_since);end(text);
        }
    }
    if(!out.stop && std::isfinite(out.since) && t-out.since>=s.confirm_s && !(out.released && out.lo<=out.released_s)) {
        if(w.driver_throttle) release(out.hi);
        else {
            out.stop=true;out.started=out.seen=t;out.clear_since=NAN;out.acts=false;
            out.obstacle_s=out.lo;out.far_s=out.hi;place(out.lo);
        }
    }
    if(out.stop) {
        out.s=out.obstacle_s-s.line_before_m;out.distance_m=out.s-front;out.obstacle_m=out.obstacle_s-front;
        out.reason="obstacle on the lane";
        if(!out.acts) {
            const auto zone=zone_at(zones,zones.path_id==lane.path_id?out.obstacle_s:NAN,out.x,out.y);
            const double decel=stop_decel_mps2(v,out.distance_m,s.stop_margin_m);
            out.zone=zone?zone.what:"";
            if(!(decel<=s.max_decel_mps2)) {std::snprintf(text,sizeof text,"needs %.1f m/s^2, above %.1f",decel,s.max_decel_mps2);out.shown_why=text;}
            else {out.acts=true;out.shown_why.clear();}
        }
    } else {out.acts=false;out.zone.clear();out.shown_why.clear();}
    return out;
}

} // namespace planning
