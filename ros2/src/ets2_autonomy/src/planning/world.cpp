#include "planning/world.hpp"

namespace planning {

namespace {
// The barrier entry of found's prefab whose arm crosses (px, py), the nearest pivot first; found itself
// when its arm crosses there or it has no place or yaw to tell; found when none does.
const SemaphoreEntry* crossing_arm(const SemaphoreEntry* found,const std::vector<SemaphoreEntry>& entries,double px,double py,
                                   const perception::BarrierArm& arm) {
    if(!std::isfinite(found->x) || !std::isfinite(found->y) || !std::isfinite(found->yaw)) return found;
    if(perception::arm_crosses(found->x,found->y,found->yaw,px,py,arm)) return found;
    const SemaphoreEntry* best=found;double nearest=INFINITY;
    for(const auto& e:entries) {
        if(e.kind!=2 || e.prefab_uid!=found->prefab_uid || !perception::arm_crosses(e.x,e.y,e.yaw,px,py,arm)) continue;
        const double a=perception::arm_across(e.x,e.y,e.yaw,px,py,arm.along_m);
        if(a<nearest) {nearest=a;best=&e;}
    }
    return best;
}
}

void join_barriers(std::vector<Barrier>& barriers,const std::vector<SemaphoreEntry>& entries,const std::optional<LanePath>& lane,double match_m,
                   const perception::BarrierArm& arm) {
    for(auto& barrier:barriers) {
        barrier.known=false;barrier.state=4;barrier.entry_near_m=INFINITY;
        const SemaphoreEntry* found=nullptr;
        for(const auto& e:entries) if(e.kind==2 && e.prefab_uid==barrier.prefab_uid && e.number==barrier.number) {found=&e;break;}
        const bool on_lane=lane && lane->points.size()>=2;
        if(found && on_lane && found->prefab_uid!=0) {
            const auto p=lane->at((std::isfinite(barrier.s_locator)?barrier.s_locator:barrier.s)-lane->start_s);
            const SemaphoreEntry* crossing=crossing_arm(found,entries,p.x,p.y,arm);
            if(crossing!=found) {
                found=crossing;barrier.number=found->number;barrier.semaphore_type.clear();
                for(const auto& b:barrier.booths) if(b.number==found->number) {barrier.semaphore_type=b.semaphore_type;break;}
            }
        }
        if(!found && on_lane) {
            const double at=std::isfinite(barrier.s_locator)?barrier.s_locator:barrier.s;
            const auto p=lane->at(at-lane->start_s);
            double nearest=INFINITY;
            for(const auto& e:entries) {
                if(e.kind!=2 || !std::isfinite(e.x) || !std::isfinite(e.y)) continue;
                const double distance=std::hypot(e.x-p.x,e.y-p.y);
                if(e.state<=3) barrier.entry_near_m=std::min(barrier.entry_near_m,distance);
                if(e.prefab_uid==0 && distance<=match_m && distance<nearest) {nearest=distance;found=&e;}
            }
        }
        if(found) {barrier.known=true;barrier.state=found->state;barrier.entry_near_m=INFINITY;}
    }
}

void add_gate_barriers(std::vector<Barrier>& barriers,const std::vector<SemaphoreEntry>& entries,const std::optional<LanePath>& lane,
                              double match_m,const GateMatch& gate) {
    std::erase_if(barriers,[](const Barrier& b) {return b.gate;});
    if(!lane || lane->points.size()<2) return;
    const size_t from_lane=barriers.size();
    const auto joined=[&](const SemaphoreEntry& e) {
        for(size_t i=0;i<from_lane;++i) {
            const auto& b=barriers[i];
            if(e.prefab_uid!=0) {if(e.prefab_uid==b.prefab_uid) return true;continue;}
            const auto p=lane->at((std::isfinite(b.s_locator)?b.s_locator:b.s)-lane->start_s);
            if(std::hypot(e.x-p.x,e.y-p.y)<=match_m) return true;
        }
        return false;
    };
    for(const auto& e:entries) {
        if(e.kind!=2 || e.state>3 || !std::isfinite(e.x) || !std::isfinite(e.y) || !std::isfinite(e.yaw) || joined(e)) continue;
        const auto p=lane->project(e.x,e.y);
        if(!(p.s>0 && p.s<lane->points.back().s) || p.d>lane->width/2+gate.side_m) continue;
        if(std::abs(std::cos(e.yaw-lane->heading(p.s)))<std::cos(gate.heading_rad)) continue;
        Barrier b;
        b.s=b.s_locator=lane->start_s+p.s;b.prefab_uid=e.prefab_uid;b.number=e.number;
        b.known=true;b.state=e.state;b.gate=true;b.x=e.x;b.y=e.y;
        barriers.push_back(std::move(b));
    }
}

std::optional<Junction> junction_event(const nlohmann::json& e) {
    if(json_string(e,"type")!="junction") return std::nullopt;
    const double s=json_number(e,"s"),s_end=json_number(e,"s_end");
    const auto uid=prefab_uid_from_hex(json_string(e,"prefab"));
    if(!std::isfinite(s) || !std::isfinite(s_end) || !uid) return std::nullopt;
    Junction j;
    j.s=s;j.s_end=s_end;j.prefab_uid=*uid;
    if(const double turn=json_number(e,"turn_deg");std::isfinite(turn)) j.turn_deg=turn;
    j.priority=int(json_integer(e,"priority"));
    j.stop_line_s=json_number(e,"stop_line_s");
    const auto flag=[&e](const char* key) {return e.contains(key) && e.at(key).is_boolean() && e.at(key).get<bool>();};
    j.stop_sign=flag("stop_sign");j.give_way_sign=flag("give_way_sign");
    if(e.contains("blinkers") && e.at("blinkers").is_array())
        for(const auto& b:e.at("blinkers")) {
            const double from=json_number(b,"s"),to=json_number(b,"s_end");
            const auto side=json_string(b,"side");
            if(std::isfinite(from) && std::isfinite(to) && (side=="left" || side=="right")) j.blinkers.push_back({from,to,side=="left"?-1:1});
        }
    return j;
}

std::optional<Conflict> conflict_event(const nlohmann::json& e) {
    if(json_string(e,"type")!="conflict") return std::nullopt;
    const double s=json_number(e,"s");
    const auto uid=prefab_uid_from_hex(json_string(e,"prefab"));
    if(!std::isfinite(s) || !uid) return std::nullopt;
    Conflict c;
    c.s=s;c.prefab_uid=*uid;c.kind=json_string(e,"kind");
    if(const double r=json_number(e,"radius_m");std::isfinite(r) && r>0) c.radius_m=r;
    c.own_priority=int(json_integer(e,"own_priority"));
    if(e.contains("others") && e.at("others").is_array())
        for(const auto& o:e.at("others")) {
            if(!o.is_object()) continue;
            ConflictFlow f;
            f.priority=int(json_integer(o,"priority"));
            if(o.contains("signal") && o.at("signal").is_object()) {
                const auto& k=o.at("signal");
                const auto key=prefab_uid_from_hex(json_string(k,"prefab"));
                const long long number=json_integer(k,"semaphore",-1);
                if(key && number>=0) {f.signal=true;f.signal_prefab_uid=*key;f.signal_number=uint32_t(number);}
            }
            bool valid=o.contains("approach") && o.at("approach").is_array();
            if(valid)
                for(const auto& p:o.at("approach")) {
                    if(!p.is_array() || p.size()<2 || !p[0].is_number() || !p[1].is_number()) {valid=false;break;}
                    const double x=p[0].get<double>(),y=p[1].get<double>();
                    if(!std::isfinite(x) || !std::isfinite(y)) {valid=false;break;}
                    f.approach.push_back({x,y});
                }
            f.curve=int(json_integer(o,"curve",-1));
            if(f.curve<0) f.curve=-1;
            if(const double m=json_number(o,"in_prefab_m");std::isfinite(m) && m>=0) f.in_prefab_m=m;
            if(valid && f.approach.size()>=2) c.others.push_back(std::move(f));
        }
    return c;
}

void junction_conflict_stops(std::vector<Junction>& junctions,const std::vector<Conflict>& conflicts,const LanePath& lane,
                                    const JunctionStopSettings& s) {
    for(auto& j:junctions) {
        j.conflict_stop_s=NAN;
        if(std::isfinite(j.stop_line_s) || lane.points.size()<2) continue;
        const Conflict* first=nullptr;
        std::vector<const ConflictFlow*> flows;
        for(const auto& c:conflicts) {
            if(c.prefab_uid!=j.prefab_uid || c.s<j.s-s.match_m || c.s>j.s_end+s.match_m) continue;
            if(!first || c.s<first->s) first=&c;
            for(const auto& f:c.others) flows.push_back(&f);
        }
        if(!first) continue;
        const double clearance=(std::isfinite(s.other_half_width_m)?s.other_half_width_m:lane.width/2)+s.side_margin_m;
        // A front corner within the clearance of a flow's centre line with the bumper at provider s at.
        const auto near_flow=[&](double at) {
            const auto p=lane.at(at-lane.start_s),b=lane.at(at-s.heading_m-lane.start_s);
            double h=std::atan2(p.y-b.y,p.x-b.x);
            if(!(std::hypot(p.y-b.y,p.x-b.x)>.1)) h=lane.heading(at-lane.start_s);
            for(const double side:{-1.0,1.0}) {
                const double x=p.x-side*s.truck_half_width_m*std::sin(h),y=p.y+side*s.truck_half_width_m*std::cos(h);
                for(const auto* f:flows) if(polyline_distance(f->approach,x,y)<clearance) return true;
            }
            return false;
        };
        double stop=first->s-first->radius_m/2;
        while(stop>j.s && near_flow(stop)) stop-=s.step_m;
        stop=std::min(stop,first->s-first->radius_m-s.zone_standoff_m);
        j.conflict_stop_s=std::max(j.s,stop);
    }
}

std::optional<RouteGoal> route_goal_from_json(const nlohmann::json& data) {
    if(!data.is_object() || data.contains("unavailable") || !data.contains("polyline") || !data.at("polyline").is_array()) return std::nullopt;
    RouteGoal route;
    for(const auto& p:data.at("polyline")) {
        if(!p.is_array() || p.size()<2 || !p[0].is_number() || !p[1].is_number()) return std::nullopt;
        route.polyline.push_back({p[0].get<double>(),p[1].get<double>()});
    }
    if(route.polyline.size()<2) return std::nullopt;
    route.goal=route.polyline.back();
    if(data.contains("goal")) {
        const auto& g=data.at("goal");
        if(g.is_array() && g.size()>=2 && g[0].is_number() && g[1].is_number()) route.goal={g[0].get<double>(),g[1].get<double>()};
    }
    return route;
}

std::optional<LimitAhead> limit_ahead(const World& w,const LimitPreviewSettings& settings,double lead_m,double unknown_m) {
    const double front=w.path_s+w.gap_front_m;
    const bool known=std::isfinite(w.speed_limit_mps) && w.speed_limit_mps>0;
    const double game=known?limit_target(w.speed_limit_mps,settings):0;
    std::optional<LimitAhead> out;double lowest=INFINITY;
    for(const auto& e:w.speed_limits) {
        const double to=e.s-settings.sdk_lead_m-front;
        if(!(to>0) || !(e.limit_mps>0) || (known && !(e.limit_mps<w.speed_limit_mps-.1))) continue;
        const double target=limit_target(e.limit_mps,settings);
        if(to>(known?(game*game-target*target)/(2*settings.deceleration_mps2)+lead_m:unknown_m)) continue;
        const double cap=std::sqrt(target*target+2*settings.deceleration_mps2*to);
        if(cap<lowest) {lowest=cap;out=LimitAhead{e.limit_mps,e.s,e.s-front};}
    }
    return out;
}

} // namespace planning
