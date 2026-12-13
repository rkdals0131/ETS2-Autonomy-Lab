#include "traffic.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace sim {

static double following_accel(const IdmParams& p,double v,double gap,double v_lead,double free) {
    if(!std::isfinite(gap)) return std::max(-9.0,p.a*free);
    const double desired=p.s0+std::max(0.0,v*p.T+v*(v-v_lead)/(2*std::sqrt(p.a*p.b)));
    const double ratio=desired/std::max(gap,.1);
    return std::max(-9.0,p.a*(free-ratio*ratio));
}

double idm_accel(const IdmParams& p,double v,double gap,double v_lead) {
    return following_accel(p,v,gap,v_lead,1-std::pow(std::max(0.0,v)/p.v0,4));
}

void Traffic::reset(const Road* road,const Params& params,uint64_t seed) {
    road_=road;params_=params;rng_.seed(seed*0xD1B54A32D192ED03ull+3);
    agents.clear();next_id_=1;spawn_timer_=0;lane_changes=0;order_.clear();
    replay_id_=0;replay_s_=0;speeds_.clear();
}

void Traffic::replay_lead(const Agent& lead,const std::vector<double>& future_mps) {
    replay_id_=lead.id;replay_s_=0;
    speeds_.assign(1,lead.v);
    speeds_.insert(speeds_.end(),future_mps.begin(),future_mps.end());
}

uint32_t Traffic::occupied(const Agent& a) const {
    uint32_t mask=0;
    const double limit=(lane_width+a.width)/2-.5;
    for(int k=0;k<road_->lanes();++k) {
        const double c=Road::center(k);
        if(std::abs(a.d-c)<limit || std::abs(a.d_rear-c)<limit) mask|=1u<<k;
    }
    return mask;
}

uint32_t Traffic::considered(const Agent& a) const {
    return (1u<<a.lane)|(a.target>=0?1u<<a.target:0u)|occupied(a);
}

void Traffic::make_vehicle(Agent& a,bool semi,double length,double trailer_length,bool* van) {
    auto uniform=[&](const double* r) {return std::uniform_real_distribution<double>(r[0],r[1])(rng_);};
    a.semi=semi;a.id=next_id_++;
    if(semi) {
        a.trailer_id=next_id_++;
        a.tractor_length=length>0?length:uniform(params_.tractor_length);
        a.trailer_length=trailer_length>0?trailer_length:uniform(params_.trailer_length);
        // The trailer's front about 2.7 m behind the tractor's front bumper (cab and gap); its
        // front overlaps the tractor's rear chassis, as in the game's boxes.
        a.trailer_front=std::uniform_real_distribution<double>(2.5,3.0)(rng_);
        a.length=a.trailer_front+a.trailer_length;a.width=2.55;
        a.idm={30,uniform(params_.truck_time_gap_s),3,.6,1.5};
        a.politeness=std::uniform_real_distribution<double>(.3,.6)(rng_);a.threshold=.2;
    } else {
        // A van (only for drawn vehicles, van given): a longer box and a slower desired speed.
        const bool is_van=van && std::bernoulli_distribution(std::clamp(params_.van_share,0.0,1.0))(rng_);
        if(van) *van=is_van;
        a.length=length>0?length:uniform(is_van?params_.van_length:params_.car_length);a.width=is_van?2.0:1.9;
        a.idm={30,std::uniform_real_distribution<double>(1.0,1.6)(rng_),2,1.5,2};
        a.politeness=std::uniform_real_distribution<double>(.1,.5)(rng_);a.threshold=.1;
    }
    a.change_duration=uniform(params_.change_duration_s);
    a.mobil_timer=std::uniform_real_distribution<double>(0,1)(rng_);
}

void Traffic::enter(Agent& a) {
    // Keep fill's draws and vehicle poses paired across response models.
    a.idm.T*=params_.headway_scale;
    agents.push_back(a);
}

Agent& Traffic::add(int lane,double s,double v,double v0,bool semi,double length,double trailer_length) {
    Agent a;make_vehicle(a,semi,length,trailer_length);
    a.lane=lane;a.s=s;a.d=a.d_rear=Road::center(lane);a.v=v;a.idm.v0=std::max(1.0,v0);
    enter(a);
    return agents.back();
}

namespace {
double draw_v0(std::mt19937_64& rng,const double* kmh) {return std::uniform_real_distribution<double>(kmh[0],kmh[1])(rng)/3.6;}
}

// Solve IDM's dynamic gap for the highest initial follower speed.
static void fit_speed(Agent& car,double leader_rear,double leader_speed) {
    const auto& p=car.idm;
    const double kappa=2*std::sqrt(p.a*p.b);
    const double q=kappa*p.T-leader_speed;
    const double room=std::max(0.,leader_rear-car.s-p.s0);
    car.v=std::min(car.v,.5*(std::sqrt(q*q+4*kappa*room)-q));
}

void Traffic::place_follower(const Agent& ego,const Follower& f) {
    if(!(f.length_m>0 && f.speed_mps>=0 && std::isfinite(f.length_m+f.gap_m+f.speed_mps)))
        throw std::runtime_error("invalid observed follower");
    const double front=ego.s-ego.length-f.gap_m;
    double rear=front-f.length_m,speed=f.speed_mps;
    std::erase_if(agents,[&](const Agent& a) {
        return a.lane==ego.lane && a.s<ego.s && a.s>rear-a.idm.s0;
    });
    if(params_.fit_followers) {
        // fill inserted the remaining traffic from front to back. The
        // observed speed stays measured, refit only the cars behind it.
        for(auto& car:agents) if(car.lane==ego.lane && car.s<rear) {
            fit_speed(car,rear,speed);
            rear=car.s-car.length;speed=car.v;
        }
    }
    const auto* range=f.heavy?params_.truck_v0_kmh:params_.car_v0_kmh;
    const double v0=std::max(f.speed_mps,(range[0]+range[1])/(2*3.6));
    // C7 contains the observed front box, without a tow link. Retain its
    // length rather than inferring a second body from the heavy class.
    auto& car=add(ego.lane,front,f.speed_mps,v0,false,f.length_m);
    if(f.heavy) {
        const double gap=std::uniform_real_distribution<double>(params_.truck_time_gap_s[0],params_.truck_time_gap_s[1])(rng_);
        car.idm={v0,gap*params_.headway_scale,3,.6,1.5};
        car.width=2.55;
    }
}

void Traffic::fill(const Agent& ego) {
    const double from=ego.s-params_.bubble_back_m,to=ego.s+params_.bubble_front_m;
    const double mean=1000/std::max(.1,params_.density_per_km_lane);
    const uint32_t occupied_lanes=occupied(ego);
    for(int k=0;k<road_->lanes();++k) {
        const bool own=(occupied_lanes>>k)&1u;
        double leader_rear=ego.s-ego.length,leader_speed=ego.v;
        double s=to;
        while(true) {
            const bool semi=std::bernoulli_distribution(params_.truck_share)(rng_) && !(road_->lanes()>=3 && k>params_.truck_max_lane);
            double v0=draw_v0(rng_,semi?params_.truck_v0_kmh:params_.car_v0_kmh);
            Agent a;bool van=false;make_vehicle(a,semi,0,0,&van);
            if(van) v0*=params_.van_v0_scale;
            a.lane=k;a.d=a.d_rear=Road::center(k);a.idm.v0=v0;a.v=v0*.95;
            s-=a.length+a.idm.s0+a.v*a.idm.T+std::exponential_distribution<double>(1/std::max(1.0,mean-a.length-a.v*a.idm.T))(rng_);
            if(s<from) break;
            // Clear of the ego: its lane from 25 m behind its rear to 40 m ahead, the others beside it.
            const double lo=ego.s-ego.length-(own?25:6),hi=ego.s+(own?40:6);
            if(s>lo && s-a.length<hi) {--next_id_;if(semi) --next_id_;continue;}
            a.s=s;enter(a);
            if(params_.fit_followers && own && s<=lo) {
                // fill proceeds front to back. An observed slow truck can
                // otherwise be struck before the first decision. Bound v
                // by IDM's dynamic gap at the drawn position. Keep desired
                // speeds, poses and the random stream paired with normal fill.
                auto& car=agents.back();
                fit_speed(car,leader_rear,leader_speed);
                leader_rear=s-car.length;leader_speed=car.v;
            }
        }
    }
}

bool Traffic::spawn_one(int lane,const Agent& ego) {
    const bool semi=std::bernoulli_distribution(params_.truck_share)(rng_) && !(road_->lanes()>=3 && lane>params_.truck_max_lane);
    double v0=draw_v0(rng_,semi?params_.truck_v0_kmh:params_.car_v0_kmh);
    Agent a;bool van=false;make_vehicle(a,semi,0,0,&van);
    if(van) v0*=params_.van_v0_scale;
    const bool behind=v0>ego.v+.5;
    a.lane=lane;a.d=a.d_rear=Road::center(lane);a.idm.v0=v0;a.v=v0;
    a.s=behind?ego.s-params_.bubble_back_m+a.length+5:ego.s+params_.bubble_front_m-5;
    // Room in the lane: the time gap to the vehicle ahead and from the one behind.
    for(const auto& o:agents) {
        if(!((occupied(o)>>lane)&1u)) continue;
        if(o.s>=a.s) {
            const double gap=o.s-o.length-a.s;
            if(gap<a.idm.s0+a.v*a.idm.T+5) {if(gap<10) {next_id_-=semi?2:1;return false;} a.v=std::min(a.v,o.v);}
        } else {
            const double gap=a.s-a.length-o.s;
            if(gap<o.idm.s0+o.v*o.idm.T+5) {next_id_-=semi?2:1;return false;}
        }
    }
    enter(a);
    return true;
}

Traffic::Effects Traffic::step(double dt,const Agent* ego) {
    Effects effects;
    // Everyone by front s.
    order_.clear();
    for(const auto& a:agents) order_.push_back(&a);
    if(ego) order_.push_back(ego);
    std::sort(order_.begin(),order_.end(),[](const Agent* a,const Agent* b){return a->s<b->s || (a->s==b->s && a->id<b->id);});
    std::vector<uint32_t> occ(order_.size());
    for(size_t i=0;i<order_.size();++i) occ[i]=occupied(*order_[i]);
    const auto index_of=[&](double s) {return size_t(std::lower_bound(order_.begin(),order_.end(),s,[](const Agent* a,double v){return a->s<v;})-order_.begin());};
    // The nearest vehicle with its front ahead of s (behind s) in any lane of mask, other than self.
    const auto leader=[&](uint32_t mask,double s,const Agent* self,const Agent* skip=nullptr)->const Agent* {
        for(size_t j=index_of(s);j<order_.size() && order_[j]->s<s+400;++j)
            if(order_[j]!=self && order_[j]!=skip && order_[j]->s>s && (occ[j]&mask)) return order_[j];
        return nullptr;
    };
    const auto follower=[&](uint32_t mask,double s,const Agent* self)->const Agent* {
        for(size_t j=index_of(s);j-->0 && order_[j]->s>s-400;)
            if(order_[j]!=self && (occ[j]&mask)) return order_[j];
        return nullptr;
    };
    // The C7 lead can be just about to stop or to pull away. Interpolate
    // its reference speed at the end of the step. After the last available
    // sample IDM takes over with that speed as its desired speed.
    double target=0;
    if(replay_id_) {
        const double end=.5*double(speeds_.size()-1);
        if(replay_s_>=end) replay_id_=0;
        else {
            replay_s_=std::min(end,replay_s_+dt);
            const double k=2*replay_s_;
            const auto i=static_cast<size_t>(k);
            target=i+1<speeds_.size()?speeds_[i]+(k-double(i))*(speeds_[i+1]-speeds_[i]):speeds_.back();
        }
    }
    const auto accel=[&](const Agent& c,const Agent* l) {
        if(replay_id_ && c.id==replay_id_ && !c.ego) {
            const double free=std::min(1.,(target-c.v)/(dt*c.idm.a));
            return following_accel(c.idm,c.v,l?l->s-l->length-c.s:INFINITY,l?l->v:0,free);
        }
        return l?idm_accel(c.idm,c.v,l->s-l->length-c.s,l->v):idm_accel(c.idm,c.v,INFINITY,0);
    };
    // IDM.
    for(auto& c:agents) {
        if(replay_id_ && c.id==replay_id_) c.idm.v0=std::max(1.,target);
        const auto mask=considered(c);
        const auto* first=leader(mask,c.s,&c);
        c.a=accel(c,first);
        if(ego && first==ego && c.a<0) {
            const double without=accel(c,leader(mask,c.s,&c,ego));
            const auto decel=[&](double a) {return std::clamp(-a,0.,c.v/dt);};
            const double extra=std::max(0.,decel(c.a)-decel(without));
            effects.speed_loss_mps+=extra*dt;
            effects.peak_mps2=std::max(effects.peak_mps2,extra);
        }
    }
    // MOBIL, about once a second per vehicle.
    const int lanes=road_->lanes();
    for(auto& c:agents) {
        c.cooldown-=dt;c.mobil_timer-=dt;
        if(c.target>=0 || c.cooldown>0 || c.mobil_timer>0) continue;
        c.mobil_timer=1;
        int best=-1;double best_margin=0;
        const Agent* old_leader=leader(1u<<c.lane,c.s,&c);
        const Agent* old_follower=follower(1u<<c.lane,c.s,&c);
        for(const int dir:{1,-1}) {
            const int k=c.lane+dir;
            if(k<0 || k>=lanes || (c.semi && lanes>=3 && k>params_.truck_max_lane)) continue;
            const Agent* l=leader(1u<<k,c.s,&c);
            const Agent* f=follower(1u<<k,c.s,&c);
            if(l && l->s-l->length-c.s<2) continue;
            if(f && c.s-c.length-f->s<2) continue;
            // Not into the lane the ego signals for or moves to, within 20 m of it.
            if(ego && ego->target==k && c.s>ego->s-ego->length-20 && c.s-c.length<ego->s+20) continue;
            const double a_new=accel(c,l);
            if(a_new<-params_.b_safe) continue;
            // Asymmetric (European) MOBIL: to the left, the new follower's loss counts; to the
            // right, the old follower's gain. A slow vehicle does not pull out to let others by.
            double others=0;
            if(f) {
                const double af=idm_accel(f->idm,f->v,c.s-c.length-f->s,c.v);
                if(af<-(f->ego?params_.ego_b_safe:params_.b_safe)) continue;
                if(dir>0) others+=af-f->a;
            }
            if(dir<0 && old_follower) {
                const double ao=old_leader?idm_accel(old_follower->idm,old_follower->v,old_leader->s-old_leader->length-old_follower->s,old_leader->v)
                                          :idm_accel(old_follower->idm,old_follower->v,INFINITY,0);
                others+=ao-old_follower->a;
            }
            const double margin=a_new-c.a+c.politeness*others-(c.threshold+(dir>0?c.bias_right:-c.bias_right));
            if(margin>best_margin) {best_margin=margin;best=k;}
        }
        if(best>=0) {c.target=best;c.change_from=c.d;c.change_t=0;++lane_changes;}
    }
    // Motion.
    for(auto& c:agents) {
        c.v=std::max(0.0,c.v+c.a*dt);
        if(c.at_reset) {
            effects.delay_s+=dt*std::max(0.0,1-c.v/c.idm.v0);
            effects.vehicle_s+=dt;
        }
        if(c.target>=0) {
            c.change_t+=dt;
            const double u=std::min(1.0,c.change_t/c.change_duration),to=Road::center(c.target);
            const double shape=u*u*u*(10-15*u+6*u*u),rate=30*u*u*(1-u)*(1-u)/c.change_duration;
            c.d=c.change_from+(to-c.change_from)*shape;c.d_rate=(to-c.change_from)*rate;
            if(u>=1) {c.lane=c.target;c.target=-1;c.d=to;c.d_rate=0;c.cooldown=4;}
        }
        c.d_rear=c.d;
        c.s+=c.v*dt/std::max(.5,1-road_->ref(c.s).curvature*c.d);
    }
    if(!ego) return effects;
    // The bubble: drop vehicles that left it, refill lanes short of the density at the edges.
    const double from=ego->s-params_.bubble_back_m-50,to=ego->s+params_.bubble_front_m+50;
    std::erase_if(agents,[&](const Agent& a){return a.s<from || a.s-a.length>to || a.s>road_->length()-50;});
    spawn_timer_-=dt;
    if(!params_.spawn || spawn_timer_>0) return effects;
    spawn_timer_=.5;
    const auto wanted=int(std::lround(params_.density_per_km_lane*(params_.bubble_back_m+params_.bubble_front_m)/1000));
    for(int k=0;k<lanes;++k) {
        int count=0;
        for(const auto& a:agents) count+=a.lane==k;
        if(count<wanted) spawn_one(k,*ego);
    }
    return effects;
}

void Traffic::objects(double s0,double s1,std::vector<TrafficObject>& out,std::vector<std::array<double,2>>* frenet) const {
    const auto box=[&](uint64_t id,const Agent& a,double centre,double length,double width,uint64_t towed_by) {
        const auto p=road_->point(centre,a.d);
        const double yaw=road_->ref(centre).heading+std::atan2(a.d_rate,std::max(1.0,a.v));
        TrafficObject o{id,p[0],p[1],yaw,a.v,length,width};
        o.towed_by=towed_by;
        out.push_back(o);
        if(frenet) frenet->push_back({centre,a.d});
    };
    for(const auto& a:agents) {
        if(a.s<s0 || a.s-a.length>s1) continue;
        if(a.semi) {
            box(a.id,a,a.s-a.tractor_length/2,a.tractor_length,2.5,0);
            box(a.trailer_id,a,a.s-a.trailer_front-a.trailer_length/2,a.trailer_length,a.width,a.id);
        } else box(a.id,a,a.s-a.length/2,a.length,a.width,0);
    }
}

} // namespace sim
