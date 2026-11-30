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
    if(w.lead) {
        out[17]=1.f;out[18]=float(w.lead_gap/100);out[19]=float((w.lead_speed-w.speed)/10);
        const double ttc=planning::lead_ttc(w);
        out[20]=std::isfinite(ttc)?float(std::clamp(1/ttc,0.0,2.0)):0.f;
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
