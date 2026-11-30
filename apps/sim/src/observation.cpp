#include "observation.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace sim {

void observe(const planning::World& w,const planning::Context& c,const ObservationExtras& e,float* out) {
    std::fill(out,out+obs_size,0.f);
    const auto sign=[](int v) {return float(v>0)-float(v<0);};
    out[0]=float(w.speed/25);out[1]=float(w.set_speed/25);out[2]=float(e.time_gap_s/3);
    out[3]=float(e.lane_index/3.0);out[4]=float(e.lane_count/4.0);
    out[5]=w.left?1.f:0.f;out[6]=w.right?1.f:0.f;
    out[7]=sign(w.change_active);out[8]=sign(w.change_request);
    out[9+std::clamp(int(c.fsm.state()),0,5)]=1.f;
    out[15]=sign(c.fsm.side());
    // The truck's place on each lane (the planner's projection, gap_problem's).
    const auto place=[&](const LanePath& lane) {return lane.project(w.x,w.y);};
    if(w.lane) out[16]=float(place(*w.lane).offset/4.5);
    out[17]=float(std::max(0.0,e.speed_limit_mps)/25);
    out[18]=float(std::max(0.0,e.set_speed_ceiling_mps)/25);
    // The route: the side route_side() gives and the distance to the event it takes it from.
    const int route=planning::route_side(w,e.route_range_m);
    out[19]=float(route);out[20]=1.f;
    if(route!=0)
        for(const auto& r:w.route) {
            const double ahead=r.s-w.path_s;
            if(ahead<0 || ahead>e.route_range_m || r.lanes_ok.empty()) continue;
            out[20]=float(std::min(1.0,ahead/1500));
            break;
        }
    out[21]=std::isfinite(e.lane_end_m)?float(std::clamp(e.lane_end_m/1000,0.0,1.0)):1.f;
    const auto stop=c.stop_in_force();
    out[22]=stop.reason!=0?1.f:0.f;
    out[23]=stop.reason!=0 && std::isfinite(stop.distance_m)?float(std::clamp(stop.distance_m/250,0.0,1.0)):1.f;
    if(w.lead) {
        float* lead=out+obs_lead_at;
        lead[0]=1.f;lead[1]=float(w.lead_gap/100);lead[2]=float((w.lead_speed-w.speed)/10);
        const double ttc=planning::lead_ttc(w);
        lead[3]=std::isfinite(ttc)?float(std::clamp(1/ttc,0.0,2.0)):0.f;
    }
    // Vehicles per lane.
    const LanePath* lanes[obs_lanes]={w.lane?&*w.lane:nullptr,w.left?&*w.left:nullptr,w.right?&*w.right:nullptr};
    double ego_s[obs_lanes]{};
    for(int l=0;l<obs_lanes;++l) if(lanes[l]) ego_s[l]=place(*lanes[l]).s;
    struct Seen {double rel;const TrafficObject* o;};
    std::vector<Seen> ahead[obs_lanes],behind[obs_lanes];
    for(const auto& o:w.objects) {
        int best=-1;double best_d=std::numeric_limits<double>::infinity(),rel=0;
        for(int l=0;l<obs_lanes;++l) {
            if(!lanes[l]) continue;
            const auto p=lanes[l]->project(o.x,o.y,std::max(0.0,ego_s[l]-200),ego_s[l]+200);
            if(p.d<=(lanes[l]->width+o.width)/2 && p.d<best_d) {best=l;best_d=p.d;rel=p.s-ego_s[l];}
        }
        if(best<0 || std::abs(rel)>200) continue;
        (rel>=0?ahead:behind)[best].push_back({rel,&o});
    }
    for(int l=0;l<obs_lanes;++l) {
        std::sort(ahead[l].begin(),ahead[l].end(),[](const Seen& a,const Seen& b){return a.rel<b.rel;});
        std::sort(behind[l].begin(),behind[l].end(),[](const Seen& a,const Seen& b){return a.rel>b.rel;});
        const auto write=[&](const std::vector<Seen>& list,int count,int first_slot) {
            for(int i=0;i<count && i<int(list.size());++i) {
                float* slot=out+obs_vehicles_at+(first_slot+i)*obs_slot;
                const auto& o=*list[size_t(i)].o;
                slot[0]=1.f;slot[1]=float(list[size_t(i)].rel/100);slot[2]=float((o.speed-w.speed)/10);
                slot[3]=float(o.length/20);slot[4]=o.towed_by?1.f:0.f;
            }
        };
        write(ahead[l],obs_ahead,l*(obs_ahead+obs_behind));
        write(behind[l],obs_behind,l*(obs_ahead+obs_behind)+obs_ahead);
    }
}

} // namespace sim
