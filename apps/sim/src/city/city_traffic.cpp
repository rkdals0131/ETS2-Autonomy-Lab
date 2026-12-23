#include "city/city_traffic.hpp"
#include "city/box.hpp"
#include "planning/junction_yield.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <cstdio>
#include <cstdlib>
#include <set>
#include <stdexcept>

namespace city {

double travel_time(double d,double v,double a,double vmax) {
    if(d<=0) return 0;
    v=std::max(0.0,v);
    if(vmax<=v || a<=0) return v>.05?d/v:INFINITY;
    const double t1=(vmax-v)/a,d1=v*t1+a*t1*t1/2;
    if(d<=d1) return (-v+std::sqrt(v*v+2*a*d))/a;
    return t1+(d-d1)/vmax;
}

void CityTraffic::reset(const Graph* graph,const Signals* signals,const TrafficParams& params,uint64_t seed) {
    // ETS2_CITY_DEBUG=<id>:<t>: one vehicle's following printed for 6 s from t (a debugging aid).
#ifdef _WIN32
    {char* value=nullptr;size_t size=0;
     if(_dupenv_s(&value,&size,"ETS2_CITY_DEBUG")==0 && value) {sscanf_s(value,"%llu:%lf",&debug_id_,&debug_from_);free(value);}}
#endif
    g_=graph;sig_=signals;p_=params;rng_.seed(seed*0xD1B54A32D192ED03ull+17);
    yielding_=assertive_=p_;
    yielding_.ego_yield_margin_s=3.;yielding_.merge_headway_s=4.;yielding_.sweep_margin_s=1.5;
    yielding_.stop_short=yielding_.ego_shift=yielding_.yield_to_swept=true;
    assertive_.ego_yield_margin_s=.4;assertive_.merge_headway_s=.3;assertive_.sweep_margin_s=0.;
    assertive_.stop_short=assertive_.ego_shift=assertive_.yield_to_swept=false;
    assertive_.wait_force_s=3.;
    vehicles.clear();next_id_=1;t_=0;steps_=0;boundary_time_=-1;
    spawned=despawned=forced_goes=red_passes=ai_contacts=injected=injected_gone=0;contacts_.clear();contact_list.clear();
    ego_releases=short_stops=0;
    const auto& lanes=g_->lanes;
    occ_.assign(lanes.size(),{});occ_lanes_.clear();
    approaches_.assign(lanes.size(),{});approach_lanes_.clear();
    vcurve_.assign(lanes.size(),{});entry_history_=0;
    for(size_t i=0;i<lanes.size();++i) {
        const auto& lane=lanes[i];
        for(int entry=-1;entry<int(lane.entries.size());++entry) {
            auto& curve=vcurve_[i].emplace_back();
            if(entry>=0) entry_history_=std::max(entry_history_,lane.entries[entry].path.size());
            for(double s=0;s<=lane.length+2.5;s+=2.5) {
                const double low=std::max(0.0,s-3),high=std::min(lane.length,s+3);
                const double h1=g_->heading(int(i),low,entry),h2=g_->heading(int(i),high,entry);
                const double span=high-low;
                const double kappa=span>1?std::abs(std::remainder(h2-h1,2*std::numbers::pi))/span:0;
                curve.push_back(float(kappa>1e-4?std::min(40.0,std::sqrt(p_.lateral_accel_mps2/kappa)):40.0));
            }
        }
    }
    // S47: the game's AI keeps off roads whose traffic lane type is no_vehicles (C1 class); a prefab curve is
    // for the AI when one of its next lanes is (or it has none).
    ai_lane_.assign(lanes.size(),1);
    for(size_t i=0;i<lanes.size();++i) if(!lanes[i].junction && lanes[i].cls=="no_vehicles") ai_lane_[i]=0;
    for(bool changed=true;changed;) {
        changed=false;
        for(size_t i=0;i<lanes.size();++i) {
            if(!lanes[i].junction || !ai_lane_[i] || lanes[i].next.empty()) continue;
            bool any=false;
            for(const int n:lanes[i].next) any|=ai_lane_[size_t(n)]!=0;
            if(!any) {ai_lane_[i]=0;changed=true;}
        }
    }
    spawn_rate_.clear();
    for(const int e:g_->entries)
        spawn_rate_.push_back(ai_lane_[size_t(e)]?(lanes[size_t(e)].route_item?p_.spawn_per_hour_route:p_.spawn_per_hour_branch)/3600:0.0);
}

double CityTraffic::curve_speed(int lane,double s,int entry) const {
    const auto& v=vcurve_[size_t(lane)][entry+1];
    if(v.empty()) return 40;
    const size_t i=size_t(std::clamp(s/2.5,0.0,double(v.size()-1)));
    return v[i];
}

double CityTraffic::along(const std::vector<int>& plan,double s,int lane,double s_lane) const {
    double base=-s;
    for(const int l:plan) {
        if(l==lane) return base+s_lane;
        base+=g_->lanes[size_t(l)].length;
    }
    return NAN;
}

void CityTraffic::assign_style(Vehicle& v) {
    if(p_.ai_style=="mixed") {
        const double u=std::uniform_real_distribution<double>(0,1)(rng_);
        v.style=u<.3?AiStyle::Yielding:u<.7?AiStyle::Normal:AiStyle::Assertive;
    } else if(p_.ai_style=="yielding") v.style=AiStyle::Yielding;
    else if(p_.ai_style=="assertive") v.style=AiStyle::Assertive;
    if(v.style==AiStyle::Yielding) v.idm.T*=1.25;
    if(v.style==AiStyle::Assertive) {v.idm.T=.8;v.idm.a=2.2;}
}

Vehicle CityTraffic::make_vehicle(int lane,double s) {
    Vehicle v;
    v.id=next_id_++;
    const double r=std::uniform_real_distribution<double>(0,1)(rng_);
    auto between=[&](const double* range) {return std::uniform_real_distribution<double>(range[0],range[1])(rng_);};
    if(r<p_.bus_share) {v.kind=2;v.length=between(p_.bus_length);v.width=2.5;}
    else if(r<p_.bus_share+p_.van_share) {v.kind=1;v.length=between(p_.van_length);v.width=2.1;}
    else {v.kind=0;v.length=between(p_.car_length);v.width=1.85;}
    const double factor=between(p_.v0_factor),type=v.kind==2?.9:1.0;
    v.v0=p_.speed_limit_kmh/3.6*factor*type;
    if(p_.road_speed) v.road_factor=factor*type;
    v.idm={v.v0,v.kind==2?1.8:std::uniform_real_distribution<double>(1.0,1.6)(rng_),2.0,v.kind==2?1.0:1.5,2.0};
    assign_style(v);
    v.plan={lane};v.s=s;
    v.v=std::min(desired_speed(v,lane),curve_speed(lane,s))*.8;
    extend_plan(v);
    return v;
}

int CityTraffic::choose_next(int lane,bool any_road) {
    std::vector<int> next;
    for(const int n:g_->lanes[size_t(lane)].next) if(any_road || ai_lane_[size_t(n)]) next.push_back(n);
    if(next.empty()) return -1;     // the end of the strip, or only no_vehicles roads on: gone at the lane's end
    if(next.size()==1) return next[0];
    double total=0;std::vector<double> w;
    for(const int n:next) {const auto& l=g_->lanes[size_t(n)];w.push_back(l.junction && std::abs(l.turn_deg)>20?1.0:3.0);total+=w.back();}
    double r=std::uniform_real_distribution<double>(0,total)(rng_);
    for(size_t i=0;i<next.size();++i) {if(r<w[i]) return next[i];r-=w[i];}
    return next.back();
}

void CityTraffic::extend_plan(Vehicle& v) {
    double ahead=-v.s;
    for(const int l:v.plan) ahead+=g_->lanes[size_t(l)].length;
    while(ahead<p_.lookahead_m && v.plan.size()<64) {
        const int n=choose_next(v.plan.back(),v.injected);
        if(n<0) break;
        v.plan.push_back(n);ahead+=g_->lanes[size_t(n)].length;
    }
}

void CityTraffic::build_obstacles() {
    obstacles_.clear();
    by_x_.clear();
    for(int i=0;i<int(vehicles.size());++i) {
        const auto& v=vehicles[size_t(i)];const auto b=box(v);
        obstacles_.push_back({b.x,b.y,b.z,b.yaw,v.length,v.width,v.v});
    }
#ifdef ETS2_SIM_TRAFFIC_INDEX
    for(int i=0;i<int(vehicles.size());++i) by_x_.push_back(i);
    std::sort(by_x_.begin(),by_x_.end(),[&](int a,int b){return obstacles_[size_t(a)].x<obstacles_[size_t(b)].x;});
#endif
}

const std::vector<int>& CityTraffic::nearby(double x,double y,double radius) const {
    nearby_.clear();
    auto i=std::lower_bound(by_x_.begin(),by_x_.end(),-radius,[&](int k,double lo){return obstacles_[size_t(k)].x-x<lo;});
    for(;i!=by_x_.end();++i) {
        const auto& o=obstacles_[size_t(*i)];
        if(o.x-x>radius) break;
        if(std::abs(o.y-y)<=radius) nearby_.push_back(*i);
    }
    // Equal gaps keep the first vehicle. Contact reports also use vehicle order.
    std::sort(nearby_.begin(),nearby_.end());
    return nearby_;
}

void CityTraffic::build_occupancy(const std::vector<Mover>& ego) {
    for(const int lane:occ_lanes_) occ_[size_t(lane)].clear();
    occ_lanes_.clear();
    const auto put=[&](int lane,const Occ& o) {
        auto& list=occ_[size_t(lane)];
        if(list.empty()) occ_lanes_.push_back(lane);
        list.push_back(o);
    };
    const auto add=[&](int mover,int lane,double s,double length,double v,const std::vector<int>& back) {
        if(lane<0) return;
        put(lane,{s-length,s,v,mover});
        double rear=s-length;   // the rear's s on the lane walked back to
        for(const int b:back) {
            if(rear>=0) break;
            const double L=g_->lanes[size_t(b)].length;
            put(b,{L+rear,L,v,mover});
            rear+=L;
        }
    };
    for(int i=0;i<int(vehicles.size());++i) {const auto& v=vehicles[size_t(i)];add(i,v.plan[0],v.s,v.length,v.v,v.back);}
    for(int i=0;i<int(ego.size());++i) {const auto& m=ego[size_t(i)];if(!m.plan.empty()) add(-1-i,m.plan[0],m.s,m.length,m.v,m.back);}
    for(const int lane:occ_lanes_) {auto& o=occ_[size_t(lane)];std::sort(o.begin(),o.end(),[](const Occ& a,const Occ& b){return a.front<b.front;});}
}

void CityTraffic::build_approaches(const std::vector<Mover>& ego) {
    constexpr double ahead_m=60;
    for(const int lane:approach_lanes_) approaches_[size_t(lane)].clear();
    approach_lanes_.clear();
    const auto put=[&](int lane,int mover,double to) {
        if(!g_->lanes[size_t(lane)].junction) return;
        auto& list=approaches_[size_t(lane)];
        if(list.empty()) approach_lanes_.push_back(lane);
        list.push_back({mover,to});
    };
    const auto add=[&](int mover,const std::vector<int>& plan,const std::vector<int>& back,double s,double length) {
        double to=-s;
        for(const int lane:plan) {
            if(to>ahead_m) break;
            put(lane,mover,to);to+=g_->lanes[size_t(lane)].length;
        }
        to=-s;
        for(const int lane:back) {
            if(to<-length) break;
            to-=g_->lanes[size_t(lane)].length;put(lane,mover,to);
        }
    };
    for(int i=0;i<int(vehicles.size());++i) {const auto& v=vehicles[size_t(i)];add(i,v.plan,v.back,v.s,v.length);}
    for(int i=0;i<int(ego.size());++i) {const auto& m=ego[size_t(i)];if(!m.plan.empty()) add(-1-i,m.plan,m.back,m.s,m.length);}
}

double CityTraffic::follow_through_junction(const Vehicle& v,int self,const std::vector<Mover>& ego,bool& ego_first) const {
    ego_first=false;
    double accel=INFINITY,base=-v.s;
    const double look=std::max(30.0,v.v*v.v/(2*2.0)+10);
    const auto time_to=[&](double d,double speed) {return travel_time(d,speed,speed<p_.stopped_mps?p_.launch_mps2:1.0,std::max(speed,8.0));};
    for(const int lane:v.plan) {
        if(base>look) break;
        const auto& own=g_->lanes[size_t(lane)];
        if(own.junction) for(const int ci:g_->conflicts_of[size_t(lane)]) {
            const auto& c=g_->conflicts[size_t(ci)];
            const bool a=c.a==lane,merge=c.kind==Conflict::Merge;
            const double in=base+(a?c.a_in:c.b_in),point=base+(a?c.sa:c.sb);
            if(in>look || base+(a?c.a_out:c.b_out)<0) continue;
            for(const auto& q:approaches_[size_t(a?c.b:c.a)]) {
                if(q.mover==self) continue;
                const auto* w=q.mover>=0?&vehicles[size_t(q.mover)]:nullptr;
                const auto* e=w?nullptr:&ego[size_t(-1-q.mover)];
                const double speed=w?w->v:e->v,length=w?w->length:e->length;
                const uint64_t id=w?w->id:e->id;
                const double other_in=q.to+(a?c.b_in:c.a_in),other_point=q.to+(a?c.sb:c.sa);
                const double clear=(merge?other_in:q.to+(a?c.b_out:c.a_out))+length;
                if(clear<0 && !merge) continue;
                const auto& front=g_->lanes[size_t(w?w->plan.front():e->plan.front())];
                if(other_in>0) {
                    if(!(front.junction && front.item==own.item) && !(w && w->committed_prefab==own.item)) continue;
                    if(speed<p_.stopped_mps && (other_in>(w?3:p_.ego_far_m) || (w && w->standing))) continue;
                }
                if(in<=0 && other_in<=0) {
                    if(!merge || std::pair(point,v.id)<std::pair(other_point,id)) continue;
                } else if(in<=0) continue;
                else if(other_in>0 && std::pair(time_to(in,v.v),v.id)<std::pair(time_to(other_in,speed),id)) continue;
                double given;
                if(in<=0) given=sim::idm_accel(v.idm,v.v,std::max(.1,point-other_point-length),speed);
                else {
                    const double d=std::max(.1,in-p_.stop_margin_m),t=time_to(clear,speed)+(merge?v.idm.T:.5);
                    given=2*d>v.v*t?2*(d-v.v*t)/(t*t):-v.v*v.v/(2*d);
                }
                if(given<accel) {accel=given;ego_first=!w;}
            }
        }
        base+=own.length;
    }
    return accel;
}

bool CityTraffic::free_at(int lane,double s,double length) const {
    for(const auto& o:occ_[size_t(lane)]) if(o.front>s-length-6 && o.rear<s+6) return false;
    return true;
}

void CityTraffic::populate(const std::vector<Mover>& ego) {
    build_occupancy(ego);
    std::vector<std::array<double,2>> ego_xy;
    for(const auto& m:ego) {
        if(!m.plan.empty()) {const auto p=g_->at(m.plan[0],m.s);ego_xy.push_back({p.x,p.y});}
        for(const auto& b:m.boxes) ego_xy.push_back({b[0],b[1]});
    }
    for(int lane=0;lane<int(g_->lanes.size());++lane) {
        const auto& l=g_->lanes[size_t(lane)];
        if(l.junction || l.length<15 || !ai_lane_[size_t(lane)]) continue;
        std::poisson_distribution<int> count(p_.density_per_km*l.length/1000);
        const int n=count(rng_);
        for(int k=0;k<n;++k) {
            const double s=std::uniform_real_distribution<double>(8,l.length)(rng_);
            const auto p=g_->at(lane,s);
            if(p_.entry_radius_m>0 && !ego.empty() && !ego.front().boxes.empty()) {
                const auto& b=ego.front().boxes.front();
                if(std::hypot(p.x-b[0],p.y-b[1])>p_.entry_radius_m) continue;
            }
            bool near_ego=false;
            for(const auto& e:ego_xy) if(std::hypot(p.x-e[0],p.y-e[1])<p_.keep_clear_m) near_ego=true;
            if(near_ego || !free_at(lane,s,6)) continue;
            auto v=make_vehicle(lane,s);
            if(!admit(v)) {--next_id_;continue;}
            vehicles.push_back(std::move(v));
            ++spawned;
            build_occupancy(ego);
        }
    }
}

// A new vehicle only with room ahead along its plan (the lanes after a short entry curve too), at a
// speed it can follow its leader with.
bool CityTraffic::admit(Vehicle& v) const {
    double gap,speed;leader(v,-1000000,gap,speed);
    if(gap<10) return false;
    if(std::isfinite(gap)) v.v=std::min(v.v,std::max(speed,(gap-8)/1.5));
    return true;
}

void CityTraffic::leader(const Vehicle& v,int self,double& gap,double& speed,int* who) const {
    gap=INFINITY;speed=0;
    double base=-v.s;
    for(size_t idx=0;idx<v.plan.size();++idx) {
        const int lane=v.plan[idx];
        if(base>p_.lookahead_m) break;
        const auto consider=[&](double rear,double front,double sp,int mover) {
            if(mover==self) return;
            if(idx==0 && front<=v.s+.01) return;           // behind (or the vehicle itself)
            const double gp=std::max(.1,base+rear);
            if(gp<gap) {gap=gp;speed=sp;if(who) *who=mover;}
        };
        for(const auto& o:occ_[size_t(lane)]) consider(o.rear,o.front,o.v,o.mover);
        // Lanes that start where this one starts (a split) or end where it ends (a merge): their
        // vehicles near that shared end are in this lane too. S47: the merge also on the lane the vehicle
        // is on (drive4-road2: an AI on a merging curve did not see the ego on the other one).
        const auto& L=g_->lanes[size_t(lane)];
        if(idx>0) {
            for(const int p:L.prev) for(const int sib:g_->lanes[size_t(p)].next) {
                if(sib==lane) continue;
                for(const auto& o:occ_[size_t(sib)]) if(o.rear<12) consider(o.rear,o.front,o.v,o.mover);
            }
        }
        {
            for(const int n:L.next) for(const int sib:g_->lanes[size_t(n)].prev) {
                if(sib==lane) continue;
                const double Ls=g_->lanes[size_t(sib)].length;
                for(const auto& o:occ_[size_t(sib)]) if(o.front>Ls-12) consider(L.length-(Ls-o.rear),L.length-(Ls-o.front),o.v,o.mover);
            }
        }
        base+=g_->lanes[size_t(lane)].length;
    }
}

// Any AI box in the vehicle's way along its plan in the next corridor_m, whatever lane it is on: its
// centre within half the two widths (plus 0.2 m) of the path and heading within 45 degrees of it.
// Catches what the lane bookkeeping does not see (curves that overlap where they split or join, a long
// vehicle's rear on lanes it left). Crossing traffic (more than 45 degrees) is the right of way's to
// handle. S47: the ego's boxes by overlap with the path, whatever their heading (ego_in_path), and its
// predicted ones too while the vehicle gives way at a merge ahead (Vehicle::merge_ahead).
void CityTraffic::corridor(const Vehicle& v,int self,double& gap,double& speed,int* source) const {
    constexpr double corridor_m=30,step=2;
    const auto front=on_plan(v,0,v.s);
    {
        const double look=std::max(p_.ego_look_m,v.v*v.v/(2*2.0)+10);
        double sp;bool predicted=false;
        const double d=ego_in_path(v,0,look,v.merge_ahead && effective(v).yield_to_swept,sp,&predicted);
        if(d<gap) {gap=std::max(.1,d);speed=sp;if(source) *source=predicted?3:2;}
    }
#ifdef ETS2_SIM_TRAFFIC_INDEX
    const auto& close=nearby(front.x,front.y,corridor_m+10);
    if(close.empty() || (close.size()==1 && close.front()==self)) return;
#endif
    // The path ahead, sampled (the vehicle's shift in its lane included).
    auto& path=corridor_path_;
    path.clear();
    {
        double base=-v.s;size_t idx=0;
        for(double d=0;d<=corridor_m;d+=step) {
            while(idx<v.plan.size() && base+g_->lanes[size_t(v.plan[idx])].length<d) {base+=g_->lanes[size_t(v.plan[idx])].length;++idx;}
            if(idx>=v.plan.size()) break;
            auto p=on_plan(v,int(idx),d-base);
            p.x-=v.shift*std::sin(p.yaw);p.y+=v.shift*std::cos(p.yaw);
            path.push_back(p);
        }
    }
    if(path.size()<2) return;
#ifdef ETS2_SIM_TRAFFIC_INDEX
    for(const int k:close) {
#else
    for(int k=0;k<int(obstacles_.size());++k) {
#endif
        if(k==self) continue;
        const auto& o=obstacles_[size_t(k)];
#ifndef ETS2_SIM_TRAFFIC_INDEX
        if(std::abs(o.x-front.x)>corridor_m+10 || std::abs(o.y-front.y)>corridor_m+10) continue;
#endif
        if(std::isfinite(o.z) && std::abs(o.z-front.z)>p_.level_dz_m) continue;
        double best=1e9;size_t at=0;
        for(size_t i=0;i<path.size();++i) {const double d=std::hypot(o.x-path[i].x,o.y-path[i].y);if(d<best) {best=d;at=i;}}
        if(at==0) {
            // Behind or beside the front: ahead only when it projects forward of the front point.
            const double c=std::cos(path[0].yaw),sn=std::sin(path[0].yaw);
            if((o.x-front.x)*c+(o.y-front.y)*sn<0) continue;
        }
        if(best>(v.width+o.width)/2+.2) continue;
        if(std::abs(std::remainder(o.yaw-path[at].yaw,2*std::numbers::pi))>std::numbers::pi/4) continue;
        const double along=at*step-o.length/2;
        if(along<-.5) continue;   // overlapping already: the lane bookkeeping's to sort out
        const double gp=std::max(.1,along);
        if(gp<gap) {gap=gp;speed=o.v;if(source) *source=0;}
    }
}

double CityTraffic::ego_in_path(const Vehicle& v,double from,double to,bool swept,double& speed,bool* predicted,double pad) const {
    const auto& params=effective(v);
    speed=0;
    if(predicted) *predicted=false;
    if(!ego_ || ego_reach_.empty() || v.plan.empty()) return INFINITY;
    constexpr double step=2;
    const auto front=on_plan(v,0,v.s);
    bool near=false;
    for(const auto& r:ego_reach_) near|=r.r>0 && std::hypot(r.x-front.x,r.y-front.y)<r.r+to+5;
    if(!near) return INFINITY;
    // The vehicle's times at a point: front in, rear out (from a stop as a waiting vehicle starts).
    const double launch=v.v<p_.stopped_mps?p_.launch_mps2:1.0,vmax=std::max(v.v,std::min(desired_speed(v,v.plan.front()),8.0));
    // An ego queued behind this vehicle on its lanes follows it: its predicted boxes are its own business.
    std::vector<char> follows(ego_->size(),0);
    for(size_t k=0;k<ego_->size();++k) {
        const auto& m=(*ego_)[k];
        if(m.plan.empty()) continue;
        const double behind=along(m.plan,m.s,v.plan[0],v.s);
        follows[k]=std::isfinite(behind) && behind>0;
    }
    double base=-v.s;size_t idx=0;
    for(double a=std::max(0.0,from);a<to;a+=step) {
        const double d=a+step/2;
        while(idx<v.plan.size() && base+g_->lanes[size_t(v.plan[idx])].length<d) {base+=g_->lanes[size_t(v.plan[idx])].length;++idx;}
        if(idx>=v.plan.size()) break;
        auto p=on_plan(v,int(idx),d-base);
        p.x-=v.shift*std::sin(p.yaw);p.y+=v.shift*std::cos(p.yaw);
        const Box P{p.x,p.y,p.yaw,step+.1,v.width+pad};
        const double t_in=travel_time(a,v.v,launch,vmax),t_out=travel_time(a+step+v.length,v.v,launch,vmax);
        for(size_t k=0;k<ego_->size();++k) {
            const auto& m=(*ego_)[k];const auto& r=ego_reach_[k];
            if(r.r<=0 || std::hypot(r.x-p.x,r.y-p.y)>r.r+step+v.width) continue;
            if(std::isfinite(m.z) && std::abs(m.z-p.z)>p_.level_dz_m) continue;
            for(const auto& b:m.boxes) if(overlap(P,{b[0],b[1],b[2],b[3],b[4]})) {speed=std::max(0.0,m.v*std::cos(b[2]-p.yaw));return a;}
            if(!swept || follows[k] || (p_.ego_game_timing && m.v<p_.ego_still_mps)) continue;
            for(const auto& b:m.swept) {
                // Across the path: the vehicle there within sweep_margin_s of the box. Along it (within 30
                // degrees: a merge, a turn into the ego's road): the vehicle must be there merge_headway_s
                // before the ego or sweep_margin_s after it. A place to stop short of (speed 0).
                const bool along_path=std::cos(b[2]-p.yaw)>std::cos(std::numbers::pi/6);
                const bool meets=along_path?(t_in>b[5]-params.merge_headway_s && t_in<b[5]+params.sweep_margin_s)
                                           :(t_in<b[5]+params.sweep_margin_s && t_out>b[5]-params.sweep_margin_s);
                if(meets && overlap(P,{b[0],b[1],b[2],b[3],b[4]})) {speed=0;if(predicted) *predicted=true;return a;}
            }
        }
    }
    return INFINITY;
}

double CityTraffic::ego_path_in_way(const Vehicle& v,double to) const {
    if(!ego_ || path_reach_.empty() || v.plan.empty() || !(to>0)) return INFINITY;
    constexpr double step=2;
    const auto front=on_plan(v,0,v.s);
    bool near=false;
    for(const auto& r:path_reach_) near|=r.r>0 && std::hypot(r.x-front.x,r.y-front.y)<r.r+to+5;
    if(!near) return INFINITY;
    // An ego queued behind this vehicle on its lanes: its path runs along this vehicle's own.
    std::vector<char> follows(ego_->size(),0);
    for(size_t k=0;k<ego_->size();++k) {
        const auto& m=(*ego_)[k];
        if(m.plan.empty()) continue;
        const double behind=along(m.plan,m.s,v.plan[0],v.s);
        follows[k]=std::isfinite(behind) && behind>0;
    }
    const double parallel=std::cos(p_.short_parallel_deg*std::numbers::pi/180);
    double base=-v.s;size_t idx=0;
    for(double a=0;a<to;a+=step) {
        const double d=a+step/2;
        while(idx<v.plan.size() && base+g_->lanes[size_t(v.plan[idx])].length<d) {base+=g_->lanes[size_t(v.plan[idx])].length;++idx;}
        if(idx>=v.plan.size()) break;
        auto p=on_plan(v,int(idx),d-base);
        p.x-=v.shift*std::sin(p.yaw);p.y+=v.shift*std::cos(p.yaw);
        const Box P{p.x,p.y,p.yaw,step+.1,v.width+2*p_.short_clear_m},Pp{p.x,p.y,p.yaw,step+.1,v.width+2*p_.short_pass_m};
        for(size_t k=0;k<ego_->size();++k) {
            const auto& m=(*ego_)[k];const auto& r=path_reach_[k];
            if(follows[k] || r.r<=0 || std::hypot(r.x-p.x,r.y-p.y)>r.r+step+v.width+2*p_.short_clear_m) continue;
            if(std::isfinite(m.z) && std::abs(m.z-p.z)>p_.level_dz_m) continue;
            for(const auto& b:m.path)
                if(overlap(std::abs(std::cos(b[2]-p.yaw))<parallel?P:Pp,{b[0],b[1],b[2],b[3],b[4]})) return a;
        }
    }
    return INFINITY;
}

// A hold's stop line (d_entry ahead) moved back to the first point of the way to it the ego's path covers, when
// the vehicle can stop there at short_decel_mps2 (or stands): a driver waiting for a truck to turn keeps out of
// the space the turn takes.
double CityTraffic::short_of_ego(Vehicle& v,double d_entry) {
    v.short_of_ego=false;
    if(!effective(v).stop_short || !(p_.ego_path_m>0) || !(d_entry>0)) return d_entry;
    const double a=ego_path_in_way(v,d_entry);
    if(!(a<d_entry)) return d_entry;
    const double need=v.v*v.v/(2*std::max(.1,a-p_.stop_margin_m));
    if(v.v>=p_.stopped_mps && need>p_.short_decel_mps2) return d_entry;
    v.short_of_ego=true;
    return a;
}

// A lane of the plan within 60 m that ends where a lane of no lower priority ends (a merge, a lane drop,
// a turn into a road): the vehicle gives way there.
bool CityTraffic::merging(const Vehicle& v) const {
    double base=-v.s;
    for(size_t i=0;i<v.plan.size() && base<60;++i) {
        const int l=v.plan[i];const auto& L=g_->lanes[size_t(l)];
        for(const int ci:g_->conflicts_of[size_t(l)]) {
            const auto& c=g_->conflicts[size_t(ci)];
            if(c.kind!=Conflict::Merge) continue;
            if(g_->lanes[size_t(c.a==l?c.b:c.a)].effective_priority>=L.effective_priority) return true;
        }
        for(const int n:L.next) for(const int sib:g_->lanes[size_t(n)].prev)
            if(sib!=l && g_->lanes[size_t(sib)].effective_priority>=L.effective_priority) return true;
        base+=L.length;
    }
    return false;
}

double CityTraffic::shift_for_ego(const Vehicle& v) const {
    if(!effective(v).ego_shift || !ego_ || ego_reach_.empty() || v.plan.empty()) return 0;
    const auto& L=g_->lanes[size_t(v.plan[0])];
    const double room=std::min(1.0,(L.width-v.width)/2-.05);
    if(room<.05) return 0;
    const auto front=on_plan(v,0,v.s);
    bool near=false;
    for(const auto& r:ego_reach_) near|=r.r>0 && std::hypot(r.x-front.x,r.y-front.y)<r.r+45;
    if(!near) return 0;
    // The lane's centre from the vehicle's rear to 40 m ahead of its front, every 2 m.
    std::vector<Pose> path;
    {
        double base=-v.s;size_t idx=0;
        for(double d=-v.length;d<=40;d+=2) {
            if(d<0) {path.push_back(on_plan(v,0,v.s+d));continue;}
            while(idx<v.plan.size() && base+g_->lanes[size_t(v.plan[idx])].length<d) {base+=g_->lanes[size_t(v.plan[idx])].length;++idx;}
            if(idx>=v.plan.size()) break;
            path.push_back(on_plan(v,int(idx),d-base));
        }
    }
    const double band=v.width/2+p_.shift_clear_m;
    double need[2]{0,0};   // move right (the box on the left), move left
    const auto nearest=[&](double x,double y)->const Pose* {
        const Pose* best=nullptr;double bd=1e9;
        for(const auto& q:path) {const double d=std::hypot(x-q.x,y-q.y);if(d<bd) {bd=d;best=&q;}}
        return best;
    };
    for(size_t k=0;k<ego_->size();++k) {
        const auto& m=(*ego_)[k];
        if(ego_reach_[k].r<=0) continue;
        if(std::isfinite(m.z) && std::abs(m.z-front.z)>p_.level_dz_m) continue;
        for(const auto& b:m.boxes) {
            const Pose* q=nearest(b[0],b[1]);
            if(!q || std::cos(b[2]-q->yaw)>-.5) continue;          // oncoming boxes only
            const double c_lat=-(b[0]-q->x)*std::sin(q->yaw)+(b[1]-q->y)*std::cos(q->yaw);
            const int side=c_lat>0?0:1;                              // the box's side of the lane
            const double c=std::cos(b[2]),n=std::sin(b[2]);
            for(const double e:{-1.0,1.0}) for(double t=-b[3]/2;t<=b[3]/2+1e-9;t+=1) {
                const double px=b[0]+t*c-e*b[4]/2*n,py=b[1]+t*n+e*b[4]/2*c;
                const Pose* r=nearest(px,py);
                const double lon=(px-r->x)*std::cos(r->yaw)+(py-r->y)*std::sin(r->yaw);
                if(std::abs(lon)>1.5) continue;
                const double lat=-(px-r->x)*std::sin(r->yaw)+(py-r->y)*std::cos(r->yaw);
                const double into=band-(side==0?lat:-lat);
                if(into>0) need[side]=std::max(need[side],into);
            }
        }
    }
    if(need[0]>0 && need[1]>0) return 0;
    if(need[0]>0) return -std::min(room,need[0]);
    if(need[1]>0) return std::min(room,need[1]);
    return 0;
}

double CityTraffic::desired_speed(const Vehicle& v,int lane) const {
    if(v.road_factor>0) {
        const double speed=g_->lanes[size_t(lane)].speed_mps;
        if(speed>0) return speed*v.road_factor;
    }
    return v.v0;
}

double CityTraffic::free_speed(const Vehicle& v) const {
    double v0=desired_speed(v,v.plan.front());
    double base=-v.s;size_t idx=0;
    for(double d=0;d<=45;d+=5) {
        while(idx<v.plan.size() && base+g_->lanes[size_t(v.plan[idx])].length<d) {base+=g_->lanes[size_t(v.plan[idx])].length;++idx;}
        if(idx>=v.plan.size()) break;
        // Reuse the curve braking preview for a slower road ahead.
        double vc=curve_speed(v.plan[idx],d-base,entry_of(v,int(idx)));
        if(idx && v.road_factor>0) vc=std::min(vc,desired_speed(v,v.plan[idx]));
        v0=std::min(v0,std::sqrt(vc*vc+2*1.5*d));
    }
    return std::max(1.0,v0);
}

double CityTraffic::decide_stop(Vehicle& v,int self,const std::vector<Mover>& ego) {
    const auto& lanes=g_->lanes;
    // The first prefab entry ahead not committed to: plan index k.
    double base=-v.s;int k=-1;
    for(size_t i=0;i<v.plan.size();++i) {
        const auto& l=lanes[size_t(v.plan[i])];
        const bool entry=l.junction && (i==0?false:(!lanes[size_t(v.plan[i-1])].junction || lanes[size_t(v.plan[i-1])].item!=l.item));
        if(entry && l.item!=v.committed_prefab) {k=int(i);break;}
        base+=l.length;
        if(base>90) break;
    }
    const std::string held=v.why;
    v.why.clear();v.short_of_ego=false;
    if(k<0) return INFINITY;
    const double d_entry=along(v.plan,v.s,v.plan[size_t(k)],0);
    if(!(d_entry>-.5) || d_entry>90) return INFINITY;
    const uint64_t item=lanes[size_t(v.plan[size_t(k)])].item;
    std::vector<int> chain;
    for(size_t i=size_t(k);i<v.plan.size() && lanes[size_t(v.plan[i])].junction && lanes[size_t(v.plan[i])].item==item;++i) chain.push_back(v.plan[i]);
    const double brake_need=v.v*v.v/(2*std::max(.1,d_entry-p_.stop_margin_m));
    // ---- Traffic light.
    int signal=-1;
    for(const int l:chain) if(lanes[size_t(l)].signal>=0) {signal=lanes[size_t(l)].signal;break;}
    if(signal>=0 && !g_->signals[signal].barrier) {
        const auto now=sig_->at(signal,t_);
        if(Signals::stop_state(now.state) || now.state==Signals::AmberToRed) {
            const bool amber=now.state==Signals::AmberToRed;
            if(v.waiting || brake_need<=(amber?p_.amber_decel_mps2:6.0)) {v.why=amber?"amber":"red";return d_entry;}
            if(!amber) ++red_passes;
        }
    }
    // ---- S47: the ego in the path through the prefab (README "AI 규칙과 충돌 원인 (S47)"). Its boxes now always; the
    // area it sweeps in the next 3 s too unless this vehicle has right of way over the ego's lanes here (the
    // ego still before the prefab on a lane of lower priority through it, or at its red): the ego's own
    // mistakes stay its own. No forced go into the truck. Held short of the truck's path (short_of_ego); a
    // standing ego's predicted boxes are not looked at (ego_in_path, TrafficParams::ego_game_timing).
    const double end=along(v.plan,v.s,chain.back(),lanes[size_t(chain.back())].length)+4;
    {
        bool swept=effective(v).yield_to_swept;
        for(const auto& e:ego) {
            if(e.plan.empty() || (lanes[size_t(e.plan[0])].junction && lanes[size_t(e.plan[0])].item==item)) continue;
            for(const int o:e.plan) {
                const auto& lo=lanes[size_t(o)];
                if(!lo.junction || lo.item!=item) continue;
                const bool ego_red=lo.signal>=0 && lo.signal!=signal && Signals::stop_state(sig_->at(lo.signal,t_).state);
                for(const int j:chain) for(const int ci:g_->conflicts_of[size_t(j)]) {
                    const auto& c=g_->conflicts[size_t(ci)];
                    if((c.a==j?c.b:c.a)!=o) continue;
                    if(ego_red || lanes[size_t(j)].effective_priority>lo.effective_priority) swept=false;
                }
            }
        }
        double sp;
        if(std::isfinite(end) && std::isfinite(ego_in_path(v,std::max(0.0,d_entry),end,swept,sp)) && (v.waiting || brake_need<=6.0)) {
            v.why="ego";return short_of_ego(v,d_entry);
        }
    }
    // ---- Right of way.
    bool ego_not_coming=false;
    const double vmax_in=std::min(desired_speed(v,v.plan.front()),8.0);
    const double t_self_launch=v.v<p_.stopped_mps?p_.launch_mps2:1.0;
    for(const int j:chain) {
        for(const int ci:g_->conflicts_of[size_t(j)]) {
            const auto& c=g_->conflicts[size_t(ci)];
            const int o=c.a==j?c.b:c.a;
            const double sj=c.a==j?c.sa:c.sb,so=c.a==j?c.sb:c.sa;
            if(std::find(chain.begin(),chain.end(),o)!=chain.end()) continue;
            const int pj=lanes[size_t(j)].effective_priority,po=lanes[size_t(o)].effective_priority;
            // A flow of lower priority still counts with the vehicles already in the prefab (past
            // their stop line): nobody drives into a vehicle crossing in front of it.
            const bool lower=po<pj;
            if(lanes[size_t(o)].signal>=0 && lanes[size_t(o)].signal!=signal && Signals::stop_state(sig_->at(lanes[size_t(o)].signal,t_).state)) continue;
            const double r=c.radius/2;
            const double in=along(v.plan,v.s,j,sj-r),out=along(v.plan,v.s,j,sj+r)+v.length;
            const double t_in=travel_time(in,v.v,t_self_launch,vmax_in),t_out=travel_time(out,v.v,t_self_launch,vmax_in);
            const auto zone=g_->at(o,so);
            const auto check=[&](const std::vector<int>& plan,double s,double speed,double length,bool waiting,uint64_t id,const Mover* ego_mover)->bool {
                const double d_in=along(plan,s,o,so-r);
                if(!std::isfinite(d_in)) return false;
                // Of a lower flow only who is already in the prefab, or comes too fast to stop before
                // the zone (more than 2.5 m/s^2): right of way is not taken from someone who cannot give it.
                if(lower && !(lanes[size_t(plan[0])].junction && lanes[size_t(plan[0])].item==item) &&
                   !(speed>2 && d_in>0 && speed*speed/(2*d_in)>2.5)) return false;
                const double d_out=along(plan,s,o,so+r)+length;
                if(d_out<0) return false;
                double o_in,o_out,margin=p_.yield_margin_s;
                if(ego_mover && p_.ego_game_timing) {
                    // The ego as game 1.62.3.3 times the player (TrafficParams::ego_game_timing).
                    if(speed<p_.ego_still_mps && d_in>p_.ego_far_m) {ego_not_coming=true;return false;}
                    if(std::isfinite(ego_mover->a) && ego_mover->a<-p_.ego_braking_mps2) {
                        o_in=d_in<=0?0:speed>0?d_in/speed:INFINITY;o_out=d_out<=0?0:speed>0?d_out/speed:INFINITY;
                    } else {
                        const double vmax=std::max(speed,p_.ego_vmax_mps);
                        o_in=travel_time(d_in,speed,p_.ego_accel_mps2,vmax);o_out=travel_time(d_out,speed,p_.ego_accel_mps2,vmax);
                    }
                    margin=effective(v).ego_yield_margin_s;
                } else {
                    double launch=1.0;
                    if(speed<p_.stopped_mps) {
                        if(d_in>p_.waiting_far_m || (waiting && d_in>3)) return false;
                        launch=p_.launch_mps2;
                    }
                    const double vmax=std::max(speed,8.0);
                    o_in=travel_time(d_in,speed,launch,vmax);o_out=travel_time(d_out,speed,launch,vmax);
                }
                if(!lower && po==pj && !(o_in<t_in)) return false;
                if(o_in<t_out+margin && t_in<o_out+margin) {v.why="yield "+std::to_string(id);return true;}
                return false;
            };
            for(int m=0;m<int(vehicles.size());++m) {
                if(m==self) continue;
                const auto& w=vehicles[size_t(m)];
                const auto p=on_plan(w,0,w.s);
                if(std::hypot(p.x-zone.x,p.y-zone.y)>140) continue;
                // S47: queued behind this vehicle on its lanes: it cannot reach the zone first (drive2 and
                // drive4-road2 stood: a queue's head gave way to the vehicle behind it).
                const double behind=along(w.plan,w.s,v.plan[0],v.s);
                if(std::isfinite(behind) && behind>0) continue;
                // S47: holding at its stop line short of the zone, and started waiting after this vehicle
                // (or this one is not waiting): it does not come. Who waited first goes first.
                if(w.waiting && std::isfinite(w.stop_dist) && (!v.waiting || (v.wait_since>=0 && w.wait_since>v.wait_since))) {
                    const double w_in=along(w.plan,w.s,o,so-r);
                    if(std::isfinite(w_in) && w.stop_dist<w_in) continue;
                }
                if(check(w.plan,w.s,w.v,w.length,w.waiting,w.id,nullptr)) goto yield;
            }
            for(const auto& e:ego) {
                if(e.plan.empty()) continue;
                const double behind=along(e.plan,e.s,v.plan[0],v.s);
                if(std::isfinite(behind) && behind>0) continue;
                if(check(e.plan,e.s,e.v,e.length,e.waiting,0,&e)) goto yield;
            }
        }
    }
    // A hold for the ego given up because it stopped coming (ego_game_timing); counted when it is given up.
    if(ego_not_coming && (held=="yield 0" || held=="released")) {
        if(held=="yield 0") ++ego_releases;
        v.why="released";
    }
    return INFINITY;
yield:
    // Too close to stop: it goes (and the conflict is the other's to solve).
    if(!v.waiting && brake_need>4.5) {v.why.clear();return INFINITY;}
    if(v.waiting && v.wait_since>=0 && t_-v.wait_since>effective(v).wait_force_s && (p_.ego_force || v.why!="yield 0")) {++forced_goes;v.why="forced";v.forced=true;v.committed_prefab=item;return INFINITY;}
    return short_of_ego(v,d_entry);
}

// Thin a spatial Poisson process to just the flow crossing a moving boundary. Back-projecting
// a free vehicle by one decision tick includes cars overtaken by the truck, without inserting
// another full population on every new road. The inner traffic still follows IDM and signals.
void CityTraffic::boundary_flow(double t,const std::vector<Mover>& ego) {
    const auto& b=ego.front().boxes.front();
    const double dt=t-boundary_time_,x=b[0],y=b[1],r=p_.entry_radius_m;
    if(boundary_time_>=0 && dt>0 && p_.density_per_km>0) {
        bool occupied=false;
        for(const auto& hit:g_->near(x,y,r)) {
            const int lane=hit.lane;
            const auto& l=g_->lanes[size_t(lane)];
            if(l.junction || !ai_lane_[size_t(lane)] || l.length<=0) continue;
            const double speed=p_.road_speed && l.speed_mps>0?l.speed_mps:p_.speed_limit_kmh/3.6;
            const int draws=std::poisson_distribution<int>(p_.density_per_km*l.length/1000)(rng_);
            for(int k=0;k<draws;++k) {
                const double s=std::uniform_real_distribution<double>(0,l.length)(rng_);
                const auto a=g_->at(lane,s);
                const double d=std::hypot(a.x-x,a.y-y);
                if(d>r || d<p_.spawn_clear_m) continue;
                const double travel=dt*std::min(speed,curve_speed(lane,s));
                if(std::hypot(a.x-travel*std::cos(a.yaw)-boundary_x_,
                              a.y-travel*std::sin(a.yaw)-boundary_y_)<=r) continue;
                if(!occupied) {build_occupancy(ego);occupied=true;}
                auto v=make_vehicle(lane,s);
                if(!free_at(lane,s,v.length+8) || !admit(v)) {--next_id_;continue;}
                vehicles.push_back(std::move(v));++spawned;
                occupied=false;
            }
        }
    }
    boundary_x_=x;boundary_y_=y;boundary_time_=t;
}

void CityTraffic::step(double dt,double t,const std::vector<Mover>& ego) {
    t_=t;++steps_;
    ego_=&ego;
    // A circle around each ego mover's boxes, the predicted ones too (the quick test of ego_in_path).
    ego_reach_.clear();path_reach_.clear();
    for(const auto& m:ego) {
        double sx=0,sy=0;int n=0;
        for(const auto& b:m.boxes) {sx+=b[0];sy+=b[1];++n;}
        for(const auto& b:m.swept) {sx+=b[0];sy+=b[1];++n;}
        Reach r{0,0,-1};
        if(n>0) {
            r.x=sx/n;r.y=sy/n;r.r=0;
            for(const auto& b:m.boxes) r.r=std::max(r.r,std::hypot(b[0]-r.x,b[1]-r.y)+std::hypot(b[3],b[4])/2);
            for(const auto& b:m.swept) r.r=std::max(r.r,std::hypot(b[0]-r.x,b[1]-r.y)+std::hypot(b[3],b[4])/2);
        }
        ego_reach_.push_back(r);
        // Around its path's boxes (ego_path_in_way's quick test).
        Reach q{0,0,-1};
        if(!m.path.empty()) {
            for(const auto& b:m.path) {q.x+=b[0];q.y+=b[1];}
            q.x/=double(m.path.size());q.y/=double(m.path.size());q.r=0;
            for(const auto& b:m.path) q.r=std::max(q.r,std::hypot(b[0]-q.x,b[1]-q.y)+std::hypot(b[3],b[4])/2);
        }
        path_reach_.push_back(q);
    }

    build_occupancy(ego);
    build_approaches(ego);
    build_obstacles();
    const bool decide=steps_%5==1;
    for(int i=0;i<int(vehicles.size());++i) {
        auto& v=vehicles[size_t(i)];
        if(decide) {
            const bool was_short=v.short_of_ego;
            const double d=decide_stop(v,i,ego);
            if(v.short_of_ego && !was_short) ++short_stops;
            const bool hold=std::isfinite(d);
            // The time held for right of way (or the ego): from the hold's start, kept over a brief release
            // while still stopped (S47: drive2's head lost it at each green), not counting a light's hold.
            const bool light=hold && (v.why=="red" || v.why=="amber");
            if(hold && !light && v.wait_since<0) v.wait_since=t_;
            if(light || (!hold && v.v>p_.stopped_mps)) v.wait_since=-1;
            v.waiting=hold;
            v.stop_dist=d;
            v.merge_ahead=merging(v);
            v.shift_target=shift_for_ego(v);
        } else if(std::isfinite(v.stop_dist)) v.stop_dist-=v.v*dt;
        if(v.standing) {v.a=0;v.v=0;v.for_ego=0;continue;}
        // S51: what gives the gap when that is the ego (bookkeeping, metrics.json's ai_for_ego).
        int who=0,source=-1;
        double gap,speed;leader(v,i,gap,speed,&who);
        const double lane_gap=gap;
        corridor(v,i,gap,speed,&source);
        v.for_ego=source>=0?source:who<0?1:0;
        if(debug_id_ && v.id==debug_id_ && t_>debug_from_ && t_<debug_from_+6) {
            std::printf("dbg t %.2f id %llu plan",t_,(unsigned long long)v.id);
            for(size_t k=0;k<std::min<size_t>(4,v.plan.size());++k) std::printf(" %s",g_->lanes[size_t(v.plan[k])].id.c_str());
            std::printf(" back %s s %.2f v %.2f lane_gap %.2f gap %.2f lead_v %.2f stop %.2f\n",v.back.empty()?"-":g_->lanes[size_t(v.back[0])].id.c_str(),v.s,v.v,lane_gap,gap,speed,v.stop_dist);
        }
        // Unlike a red light the toll stop belongs to the arm inside
        // the prefab, including after the AI has committed to the entry.
        double gate_s=-v.s;
        for(const int id:v.plan) {
            const auto& lane=g_->lanes[id];
            if(lane.signal_lane==id && lane.signal>=0 && g_->signals[lane.signal].barrier &&
               sig_->at(lane.signal,t_).state==Signals::BarrierClosed) {
                const double d=gate_s+lane.signal_s;
                if(d>=0 && d-p_.stop_margin_m<gap) {gap=std::max(.1,d-p_.stop_margin_m);speed=0;v.for_ego=0;}
            }
            gate_s+=lane.length;
            if(gate_s>150) break;
        }
        if(std::isfinite(v.stop_dist)) {
            const double d=v.stop_dist-p_.stop_margin_m;
            if(d<gap) {gap=std::max(.1,d);speed=0;v.for_ego=v.why=="ego"?4:v.why=="yield 0"?5:0;}
        }
        auto idm=v.idm;idm.v0=free_speed(v);
        v.a=sim::idm_accel(idm,v.v,gap,speed);
        // A ring of vehicles each waiting for the next is broken by the one that has stood longest.
        bool ego_first;
        const double give=follow_through_junction(v,i,ego,ego_first);
        const bool blocked=v.v<p_.stopped_mps && give<=0;
        if(!blocked) v.blocked_since=-1;
        else if(v.blocked_since<0) v.blocked_since=t_;
        if(give<v.a && !(blocked && t_-v.blocked_since>p_.wait_force_s)) {
            v.a=std::max(give,-6.0);
            if(ego_first) v.for_ego=5;
        }
    }
    for(auto& v:vehicles) {
        if(v.standing) {v.v=0;v.a=0;continue;}
        v.v=std::max(0.0,v.v+v.a*dt);
        v.s+=v.v*dt;
        v.shift+=std::clamp(v.shift_target-v.shift,-p_.shift_rate_mps*dt,p_.shift_rate_mps*dt);
        while(!v.plan.empty() && v.s>g_->lanes[size_t(v.plan[0])].length) {
            v.s-=g_->lanes[size_t(v.plan[0])].length;v.back.insert(v.back.begin(),v.plan[0]);v.plan.erase(v.plan.begin());
            // Keep the approach to a multi-part entry under the rear as well.
            if(v.back.size()>6+entry_history_) v.back.pop_back();
        }
        if(v.plan.empty()) continue;
        const auto& l=g_->lanes[size_t(v.plan[0])];
        // Committed once in a prefab; free again on a road.
        if(l.junction) {v.committed_prefab=l.item;v.forced=false;}
        else if(!v.forced) v.committed_prefab=0;
        extend_plan(v);
    }
    // S51: an injected vehicle that leaves the lanes is counted apart (spawned / despawned stay the traffic's).
    long long gone_injected=0;
    for(const auto& v:vehicles) if(v.plan.empty() && v.injected) ++gone_injected;
    const auto before=vehicles.size();
    const auto* centre=p_.entry_radius_m>0 && !ego.empty() && !ego.front().boxes.empty()?&ego.front().boxes.front():nullptr;
    vehicles.erase(std::remove_if(vehicles.begin(),vehicles.end(),[&](const Vehicle& v){
        if(v.plan.empty()) return true;
        if(!centre || !decide || v.injected) return false;
        const auto a=on_plan(v,0,v.s);
        return std::hypot(a.x-(*centre)[0],a.y-(*centre)[1])>p_.exit_radius_m;
    }),vehicles.end());
    despawned+=(long long)(before-vehicles.size())-gone_injected;injected_gone+=gone_injected;
    // Entries.
    if(p_.spawn) {
        // The occupancy after the moves above, built before the first spawn test needs it (no spawn before then).
        bool occupancy=false;
        for(size_t e=0;e<g_->entries.size();++e) {
            if(std::uniform_real_distribution<double>(0,1)(rng_)>=spawn_rate_[e]*dt) continue;
            const int lane=g_->entries[e];
            // Not next to the ego (TrafficParams::spawn_clear_m).
            const auto& start=g_->lanes[size_t(lane)].points.front();
            if(centre && std::hypot(start.x-(*centre)[0],start.y-(*centre)[1])>p_.entry_radius_m) continue;
            bool near_ego=false;
            for(const auto& m:ego) for(const auto& b:m.boxes) near_ego|=std::hypot(b[0]-start.x,b[1]-start.y)<p_.spawn_clear_m;
            if(near_ego) continue;
            if(!occupancy) {build_occupancy(ego);occupancy=true;}
            auto v=make_vehicle(lane,0);
            v.s=std::min(v.length,g_->lanes[size_t(lane)].length);
            if(!free_at(lane,v.s,v.length+8) || !admit(v)) {--next_id_;continue;}
            vehicles.push_back(std::move(v));++spawned;
        }
    }
    if(centre && decide && p_.spawn) boundary_flow(t,ego);
    if(decide) count_contacts();
    ego_=nullptr;ego_reach_.clear();path_reach_.clear();
}

Injection parse_injection(const std::string& text) {
    Injection in;
    const auto numbers=[](const std::string& v) {
        std::vector<double> out;size_t at=0;
        while(at<=v.size()) {
            const size_t comma=v.find(',',at);
            out.push_back(std::stod(v.substr(at,comma==std::string::npos?std::string::npos:comma-at)));
            if(comma==std::string::npos) break;
            at=comma+1;
        }
        return out;
    };
    size_t at=0;
    while(at<text.size()) {
        size_t end=text.find(';',at);if(end==std::string::npos) end=text.size();
        const std::string part=text.substr(at,end-at);at=end+1;
        if(part.empty()) continue;
        const size_t eq=part.find('=');
        if(eq==std::string::npos) throw std::runtime_error("injection: '"+part+"' is not key=value");
        const std::string k=part.substr(0,eq),v=part.substr(eq+1);
        try {
            if(k=="name") in.name=v;
            else if(k=="lane") in.lane=v;
            else if(k=="back") in.back_m=std::stod(v);
            else if(k=="s") in.s=std::stod(v);
            else if(k=="pos") {const auto n=numbers(v);if(n.size()<2) throw std::runtime_error("pos needs x,y[,heading]");in.x=n[0];in.y=n[1];if(n.size()>2) in.heading_deg=n[2];}
            else if(k=="at" && v=="toll_pass") in.after_toll=true;
            else if(k=="at") in.at_s=std::stod(v);
            else if(k=="near") {const auto n=numbers(v);if(n.size()!=3) throw std::runtime_error("near needs x,y,m");in.near_x=n[0];in.near_y=n[1];in.near_m=n[2];}
            else if(k=="delay") in.delay_s=std::stod(v);
            else if(k=="wait") in.wait_s=std::stod(v);
            else if(k=="speed") in.speed_kmh=std::stod(v);
            else if(k=="initial") {
                in.initial_kmh=std::stod(v);
                if(!std::isfinite(in.initial_kmh) || in.initial_kmh<0) throw std::runtime_error("invalid initial speed");
            }
            else if(k=="kind") {if(v=="car") in.kind=0;else if(v=="van") in.kind=1;else if(v=="bus") in.kind=2;else throw std::runtime_error("kind is car, van or bus");}
            else if(k=="length") in.length_m=std::stod(v);
            else if(k=="stand") in.standing=v=="1" || v=="true";
            else throw std::runtime_error("unknown key");
        } catch(const std::runtime_error& e) {throw std::runtime_error("injection '"+text+"': "+k+": "+e.what());}
        catch(const std::exception&) {throw std::runtime_error("injection '"+text+"': bad value for "+k);}
    }
    if(in.lane.empty() && !(std::isfinite(in.x) && std::isfinite(in.y))) throw std::runtime_error("injection '"+text+"': needs lane= or pos=");
    if(!in.after_toll && !std::isfinite(in.at_s) && !std::isfinite(in.near_m)) throw std::runtime_error("injection '"+text+"': needs at= or near=");
    if(in.name.empty()) in.name=text;
    return in;
}

bool CityTraffic::inject(const Injection& spec,uint64_t id,const std::vector<Mover>& ego,std::string* error) {
    const auto fail=[&](const std::string& e) {if(error) *error=e;return false;};
    Vehicle v;
    std::vector<int> chain;double s=0;
    if(!spec.lane.empty()) {
        const int target=g_->find(spec.lane);
        if(target<0) return fail("no lane "+spec.lane);
        chain={target};
        if(std::isfinite(spec.back_m)) {
            s=g_->lanes[size_t(target)].length-spec.back_m;
            // Back over the lanes before it (the first of prev; a junction lane only when there is no road).
            while(s<0) {
                const auto& prev=g_->lanes[size_t(chain.front())].prev;
                if(prev.empty()) {s=0;break;}
                int pick=prev.front();
                for(const int q:prev) if(!g_->lanes[size_t(q)].junction) {pick=q;break;}
                chain.insert(chain.begin(),pick);s+=g_->lanes[size_t(pick)].length;
            }
        } else s=std::isfinite(spec.s)?std::clamp(spec.s,0.0,g_->lanes[size_t(target)].length):0.0;
    } else {
        const double heading=std::isfinite(spec.heading_deg)?spec.heading_deg*std::numbers::pi/180:NAN;
        Graph::Hit best;
        for(const auto& h:g_->near(spec.x,spec.y,8)) {
            if(std::isfinite(heading) && std::abs(std::remainder(h.heading-heading,2*std::numbers::pi))>std::numbers::pi/4) continue;
            if(h.d<best.d) best=h;
        }
        if(best.lane<0) return fail("no lane near the injection's place");
        chain={best.lane};s=best.s;
        if(best.entry>=0) {
            const auto& e=g_->lanes[best.lane].entries[best.entry];
            for(int i=e.part-1;i>=0;--i) v.back.push_back(e.path[i]);
            v.back.push_back(e.from);
            chain.assign(e.path.begin()+e.part,e.path.end());
        }
    }
    v.id=id;v.kind=spec.kind;v.injected=true;v.standing=spec.standing;
    v.length=std::isfinite(spec.length_m)?spec.length_m:spec.kind==2?11.0:spec.kind==1?6.0:4.4;
    v.width=spec.kind==2?2.5:spec.kind==1?2.1:1.85;
    v.v0=std::max(.5,spec.speed_kmh/3.6);
    v.idm={v.v0,spec.kind==2?1.8:1.3,2.0,spec.kind==2?1.0:1.5,2.0};
    v.plan=chain;v.s=std::max(s,std::min(v.length,g_->lanes[size_t(chain.front())].length));
    v.v=spec.standing?0.0:std::min(v.v0,curve_speed(chain.front(),v.s,entry_of(v,0)));
    extend_plan(v);
    // Room: no vehicle (or the ego) within its length and 8 m ahead, nor its box on the ego's.
    build_occupancy(ego);
    if(!free_at(chain.front(),v.s,v.length+2)) return fail("no room");
    {
        double gap,speed;leader(v,-1000000,gap,speed);
        if(gap<6) return fail("no room");
        if(std::isfinite(gap) && !spec.standing) v.v=std::min(v.v,std::max(speed,(gap-6)/1.5));
    }
    // For replay the first speed is measured. Leave curve and lead responses
    // to the following decision, without changing the initial observation.
    if(!spec.standing && std::isfinite(spec.initial_kmh)) v.v=spec.initial_kmh/3.6;
    const auto b=box(v);
    for(const auto& m:ego) for(const auto& e:m.boxes)
        if(overlap({b.x,b.y,b.yaw,v.length+2,v.width+1},{e[0],e[1],e[2],e[3],e[4]})) return fail("on the ego");
    assign_style(v);
    vehicles.push_back(std::move(v));
    ++injected;
    return true;
}

// Pick the connection by the actual incoming lane and planned branch. Nearest
// geometry would exchange the paths of two vehicles entering the same prefab.
int CityTraffic::entry_of(const Vehicle& v,int index) const {
    const auto& entries=g_->lanes[v.lane_at(index)].entries;
    for(int k=0;k<int(entries.size());++k) {
        const auto& e=entries[k];
        const int first=index-e.part;
        if(first-1 < -int(v.back.size()) || v.lane_at(first-1)!=e.from) continue;
        int j=0;
        while(j<int(e.path.size()) && first+j<int(v.plan.size()) && v.lane_at(first+j)==e.path[j]) ++j;
        if(j==int(e.path.size()) || first+j==int(v.plan.size())) return k;
    }
    return -1;
}

Pose CityTraffic::on_plan(const Vehicle& v,int index,double s) const {
    while(s<0 && index>-int(v.back.size())) {
        --index;
        s+=g_->lanes[v.lane_at(index)].length;
    }
    return g_->at(v.lane_at(index),s,entry_of(v,index));
}

Pose CityTraffic::box(const Vehicle& v) const {
    const auto front=on_plan(v,0,v.s);
    const Pose rear=on_plan(v,0,v.s-v.length);
    Pose out;
    out.x=(front.x+rear.x)/2;out.y=(front.y+rear.y)/2;out.z=front.z;
    out.yaw=std::hypot(front.x-rear.x,front.y-rear.y)>.5?std::atan2(front.y-rear.y,front.x-rear.x):front.yaw;
    if(v.shift!=0) {out.x-=v.shift*std::sin(out.yaw);out.y+=v.shift*std::cos(out.yaw);}
    return out;
}

// AI의 확정된 교차로 진행 방향을 나타낸다. 차로 안에서 잠깐 비키는 동작에는 켜지 않는다.
// 진입 예고 거리는 자차와 같고, 같은 교차로를 이루는 여러 곡선은 한 번의 회전으로 센다.
uint8_t CityTraffic::blinker_state(const Vehicle& v) const {
    if(v.standing) return 0;
    const planning::JunctionSignal timing;
    const double lead=std::max(timing.before_m,timing.before_s*v.v);
    double ahead=-v.s;
    for(size_t i=0;i<v.plan.size() && ahead<=lead;++i) {
        const auto& lane=g_->lanes[size_t(v.plan[i])];
        if(!lane.junction) {ahead+=lane.length;continue;}
        double turn=0;
        if(i==0) for(int previous:v.back) {
            const auto& part=g_->lanes[size_t(previous)];
            if(!part.junction || part.item!=lane.item) break;
            turn+=part.turn_deg;
        }
        for(size_t k=i;k<v.plan.size();++k) {
            const auto& part=g_->lanes[size_t(v.plan[k])];
            if(!part.junction || part.item!=lane.item) break;
            turn+=part.turn_deg;
        }
        return turn>=planning::junction_straight_deg?1:turn<=-planning::junction_straight_deg?2:0;
    }
    return 0;
}

void CityTraffic::objects(double x,double y,double radius,std::vector<TrafficObject>& out) const {
    for(const auto& v:vehicles) {
        const auto b=box(v);
        if(std::hypot(b.x-x,b.y-y)>radius) continue;
        // 그래프의 z는 차체 아래 노면이다. 높이 차감 후에도 그 높이를 쓰도록 한다.
        out.push_back({v.id,b.x,b.y,b.yaw,v.v,v.length,v.width,b.z,0,0,v.a,v.standing,blinker_state(v)});
    }
}

void CityTraffic::count_contacts() {
    std::vector<std::pair<uint64_t,uint64_t>> now;
#ifdef ETS2_SIM_TRAFFIC_INDEX
    // Vehicles have moved and some have entered or left since the corridor checks.
    build_obstacles();
    const auto& boxes=obstacles_;
    for(size_t i=0;i<vehicles.size();++i) for(const int k:nearby(boxes[i].x,boxes[i].y,14)) {
        const size_t j=size_t(k);
        if(j<=i) continue;
#else
    std::vector<Pose> boxes;boxes.reserve(vehicles.size());
    for(const auto& v:vehicles) boxes.push_back(box(v));
    for(size_t i=0;i<vehicles.size();++i) for(size_t j=i+1;j<vehicles.size();++j) {
#endif
        if(std::hypot(boxes[i].x-boxes[j].x,boxes[i].y-boxes[j].y)>14) continue;
        if(std::abs(boxes[i].z-boxes[j].z)>p_.level_dz_m) continue;   // S47: an overpass
        const Box a{boxes[i].x,boxes[i].y,boxes[i].yaw,vehicles[i].length,vehicles[i].width};
        const Box b{boxes[j].x,boxes[j].y,boxes[j].yaw,vehicles[j].length,vehicles[j].width};
        if(!overlap(a,b)) continue;
        const auto key=std::minmax(vehicles[i].id,vehicles[j].id);
        now.push_back(key);
        if(std::find(contacts_.begin(),contacts_.end(),key)==contacts_.end()) {
            ++ai_contacts;
            if(contact_list.size()<40) {
                const auto lane_of=[&](const Vehicle& v) {return g_->lanes[size_t(v.plan[0])].id;};
                contact_list.push_back({t_,vehicles[i].id,vehicles[j].id,(boxes[i].x+boxes[j].x)/2,(boxes[i].y+boxes[j].y)/2,lane_of(vehicles[i]),lane_of(vehicles[j]),
                                        vehicles[i].why,vehicles[j].why});
            }
        }
    }
    contacts_=std::move(now);
}

} // namespace city
