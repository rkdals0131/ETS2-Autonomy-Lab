#include "city/city_traffic.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <cstdio>
#include <cstdlib>
#include <set>

namespace city {

namespace {
// Oriented boxes overlap (separating axis test), as sim.cpp's.
struct Box {double x,y,yaw,length,width;};
bool overlap(const Box& a,const Box& b) {
    const double ax[2][2]{{std::cos(a.yaw),std::sin(a.yaw)},{-std::sin(a.yaw),std::cos(a.yaw)}};
    const double bx[2][2]{{std::cos(b.yaw),std::sin(b.yaw)},{-std::sin(b.yaw),std::cos(b.yaw)}};
    const double dx=b.x-a.x,dy=b.y-a.y;
    const double* axes[4]{ax[0],ax[1],bx[0],bx[1]};
    for(const double* n:axes) {
        const double ra=a.length/2*std::abs(ax[0][0]*n[0]+ax[0][1]*n[1])+a.width/2*std::abs(ax[1][0]*n[0]+ax[1][1]*n[1]);
        const double rb=b.length/2*std::abs(bx[0][0]*n[0]+bx[0][1]*n[1])+b.width/2*std::abs(bx[1][0]*n[0]+bx[1][1]*n[1]);
        if(std::abs(dx*n[0]+dy*n[1])>ra+rb) return false;
    }
    return true;
}
} // namespace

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
    vehicles.clear();next_id_=1;t_=0;steps_=0;
    spawned=despawned=forced_goes=red_passes=ai_contacts=0;contacts_.clear();contact_list.clear();
    const auto& lanes=g_->lanes;
    occ_.assign(lanes.size(),{});
    vcurve_.assign(lanes.size(),{});
    for(size_t i=0;i<lanes.size();++i) {
        const auto& lane=lanes[i];
        for(double s=0;s<=lane.length+2.5;s+=2.5) {
            const double w=3;
            const double h1=g_->heading(int(i),std::max(0.0,s-w)),h2=g_->heading(int(i),std::min(lane.length,s+w));
            const double span=std::min(lane.length,s+w)-std::max(0.0,s-w);
            const double kappa=span>1?std::abs(std::remainder(h2-h1,2*std::numbers::pi))/span:0;
            vcurve_[i].push_back(float(kappa>1e-4?std::min(40.0,std::sqrt(p_.lateral_accel_mps2/kappa)):40.0));
        }
    }
    spawn_rate_.clear();
    for(const int e:g_->entries) spawn_rate_.push_back((lanes[size_t(e)].route_item?p_.spawn_per_hour_route:p_.spawn_per_hour_branch)/3600);
}

double CityTraffic::curve_speed(int lane,double s) const {
    const auto& v=vcurve_[size_t(lane)];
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

Vehicle CityTraffic::make_vehicle(int lane,double s) {
    Vehicle v;
    v.id=next_id_++;
    const double r=std::uniform_real_distribution<double>(0,1)(rng_);
    auto between=[&](const double* range) {return std::uniform_real_distribution<double>(range[0],range[1])(rng_);};
    if(r<p_.bus_share) {v.kind=2;v.length=between(p_.bus_length);v.width=2.5;}
    else if(r<p_.bus_share+p_.van_share) {v.kind=1;v.length=between(p_.van_length);v.width=2.1;}
    else {v.kind=0;v.length=between(p_.car_length);v.width=1.85;}
    v.v0=p_.speed_limit_kmh/3.6*between(p_.v0_factor)*(v.kind==2?.9:1.0);
    v.idm={v.v0,v.kind==2?1.8:std::uniform_real_distribution<double>(1.0,1.6)(rng_),2.0,v.kind==2?1.0:1.5,2.0};
    v.plan={lane};v.s=s;
    v.v=std::min(v.v0,double(curve_speed(lane,s)))*.8;
    extend_plan(v);
    return v;
}

int CityTraffic::choose_next(int lane) {
    const auto& next=g_->lanes[size_t(lane)].next;
    if(next.empty()) return -1;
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
        const int n=choose_next(v.plan.back());
        if(n<0) break;
        v.plan.push_back(n);ahead+=g_->lanes[size_t(n)].length;
    }
}

void CityTraffic::build_occupancy(const std::vector<Mover>& ego) {
    for(auto& o:occ_) o.clear();
    const auto add=[&](int mover,int lane,double s,double length,double v,const std::vector<int>& back) {
        if(lane<0) return;
        occ_[size_t(lane)].push_back({s-length,s,v,mover});
        double rear=s-length;   // the rear's s on the lane walked back to
        for(const int b:back) {
            if(rear>=0) break;
            const double L=g_->lanes[size_t(b)].length;
            occ_[size_t(b)].push_back({L+rear,L,v,mover});
            rear+=L;
        }
    };
    for(int i=0;i<int(vehicles.size());++i) {const auto& v=vehicles[size_t(i)];add(i,v.plan[0],v.s,v.length,v.v,v.back);}
    for(int i=0;i<int(ego.size());++i) {const auto& m=ego[size_t(i)];if(!m.plan.empty()) add(-1-i,m.plan[0],m.s,m.length,m.v,m.back);}
    for(auto& o:occ_) std::sort(o.begin(),o.end(),[](const Occ& a,const Occ& b){return a.front<b.front;});
}

bool CityTraffic::free_at(int lane,double s,double length) const {
    for(const auto& o:occ_[size_t(lane)]) if(o.front>s-length-6 && o.rear<s+6) return false;
    return true;
}

void CityTraffic::populate(const std::vector<Mover>& ego) {
    build_occupancy(ego);
    std::vector<std::array<double,2>> ego_xy;
    for(const auto& m:ego) if(!m.plan.empty()) {const auto p=g_->at(m.plan[0],m.s);ego_xy.push_back({p.x,p.y});}
    for(int lane=0;lane<int(g_->lanes.size());++lane) {
        const auto& l=g_->lanes[size_t(lane)];
        if(l.junction || l.length<15) continue;
        std::poisson_distribution<int> count(p_.density_per_km*l.length/1000);
        const int n=count(rng_);
        for(int k=0;k<n;++k) {
            const double s=std::uniform_real_distribution<double>(8,l.length)(rng_);
            const auto p=g_->at(lane,s);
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

void CityTraffic::leader(const Vehicle& v,int self,double& gap,double& speed) const {
    gap=INFINITY;speed=0;
    double base=-v.s;
    for(size_t idx=0;idx<v.plan.size();++idx) {
        const int lane=v.plan[idx];
        if(base>p_.lookahead_m) break;
        const auto consider=[&](double rear,double front,double sp,int mover) {
            if(mover==self) return;
            if(idx==0 && front<=v.s+.01) return;           // behind (or the vehicle itself)
            const double gp=std::max(.1,base+rear);
            if(gp<gap) {gap=gp;speed=sp;}
        };
        for(const auto& o:occ_[size_t(lane)]) consider(o.rear,o.front,o.v,o.mover);
        // Lanes that start where this one starts (a split) or end where it ends (a merge): their
        // vehicles near that shared end are in this lane too.
        if(idx>0) {
            const auto& L=g_->lanes[size_t(lane)];
            for(const int p:L.prev) for(const int sib:g_->lanes[size_t(p)].next) {
                if(sib==lane) continue;
                for(const auto& o:occ_[size_t(sib)]) if(o.rear<12) consider(o.rear,o.front,o.v,o.mover);
            }
            for(const int n:L.next) for(const int sib:g_->lanes[size_t(n)].prev) {
                if(sib==lane) continue;
                const double Ls=g_->lanes[size_t(sib)].length;
                for(const auto& o:occ_[size_t(sib)]) if(o.front>Ls-12) consider(L.length-(Ls-o.rear),L.length-(Ls-o.front),o.v,o.mover);
            }
        }
        base+=g_->lanes[size_t(lane)].length;
    }
}

// Any box (AI or ego) in the vehicle's way along its plan in the next corridor_m, whatever lane it is
// on: its centre within half the two widths (plus 0.2 m) of the path and heading within 45 degrees of
// it. Catches what the lane bookkeeping does not see (curves that overlap where they split or join,
// a long vehicle's rear on lanes it left). Crossing traffic (more than 45 degrees) is the right of
// way's to handle.
void CityTraffic::corridor(const Vehicle& v,int self,double& gap,double& speed) const {
    constexpr double corridor_m=30,step=2;
    const auto front=g_->at(v.plan[0],v.s);
    // The path ahead, sampled.
    std::vector<Pose> path;
    {
        double base=-v.s;size_t idx=0;
        for(double d=0;d<=corridor_m;d+=step) {
            while(idx<v.plan.size() && base+g_->lanes[size_t(v.plan[idx])].length<d) {base+=g_->lanes[size_t(v.plan[idx])].length;++idx;}
            if(idx>=v.plan.size()) break;
            path.push_back(g_->at(v.plan[idx],d-base));
        }
    }
    if(path.size()<2) return;
    for(size_t k=0;k<obstacles_.size();++k) {
        const auto& o=obstacles_[k];
        if(o.mover==self) continue;
        if(std::abs(o.x-front.x)>corridor_m+10 || std::abs(o.y-front.y)>corridor_m+10) continue;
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
        if(gp<gap) {gap=gp;speed=o.v;}
    }
}

double CityTraffic::free_speed(const Vehicle& v) const {
    double v0=v.v0;
    double base=-v.s;size_t idx=0;
    for(double d=0;d<=45;d+=5) {
        while(idx<v.plan.size() && base+g_->lanes[size_t(v.plan[idx])].length<d) {base+=g_->lanes[size_t(v.plan[idx])].length;++idx;}
        if(idx>=v.plan.size()) break;
        const double vc=curve_speed(v.plan[idx],d-base);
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
    v.why.clear();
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
    if(signal>=0) {
        const auto now=sig_->at(signal,t_);
        if(Signals::stop_state(now.state) || now.state==Signals::AmberToRed) {
            const bool amber=now.state==Signals::AmberToRed;
            if(v.waiting || brake_need<=(amber?p_.amber_decel_mps2:6.0)) {v.why=amber?"amber":"red";return d_entry;}
            if(!amber) ++red_passes;
        }
    }
    // ---- Right of way.
    const double vmax_in=std::min(v.v0,8.0);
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
            const auto check=[&](const std::vector<int>& plan,double s,double speed,double length,bool waiting,uint64_t id)->bool {
                const double d_in=along(plan,s,o,so-r);
                if(!std::isfinite(d_in)) return false;
                // Of a lower flow only who is already in the prefab, or comes too fast to stop before
                // the zone (more than 2.5 m/s^2): right of way is not taken from someone who cannot give it.
                if(lower && !(lanes[size_t(plan[0])].junction && lanes[size_t(plan[0])].item==item) &&
                   !(speed>2 && d_in>0 && speed*speed/(2*d_in)>2.5)) return false;
                const double d_out=along(plan,s,o,so+r)+length;
                if(d_out<0) return false;
                double launch=1.0;
                if(speed<p_.stopped_mps) {
                    if(d_in>p_.waiting_far_m || (waiting && d_in>3)) return false;
                    launch=p_.launch_mps2;
                }
                const double vmax=std::max(speed,8.0);
                const double o_in=travel_time(d_in,speed,launch,vmax),o_out=travel_time(d_out,speed,launch,vmax);
                if(!lower && po==pj && !(o_in<t_in)) return false;
                if(o_in<t_out+p_.yield_margin_s && t_in<o_out+p_.yield_margin_s) {v.why="yield "+std::to_string(id);return true;}
                return false;
            };
            for(int m=0;m<int(vehicles.size());++m) {
                if(m==self) continue;
                const auto& w=vehicles[size_t(m)];
                const auto p=g_->at(w.plan[0],w.s);
                if(std::hypot(p.x-zone.x,p.y-zone.y)>140) continue;
                if(check(w.plan,w.s,w.v,w.length,w.waiting,w.id)) goto yield;
            }
            for(const auto& e:ego) if(!e.plan.empty() && check(e.plan,e.s,e.v,e.length,e.waiting,0)) goto yield;
        }
    }
    return INFINITY;
yield:
    // Too close to stop: it goes (and the conflict is the other's to solve).
    if(!v.waiting && brake_need>4.5) {v.why.clear();return INFINITY;}
    if(v.waiting && v.wait_since>=0 && t_-v.wait_since>p_.wait_force_s) {++forced_goes;v.why="forced";v.forced=true;v.committed_prefab=item;return INFINITY;}
    return d_entry;
}

void CityTraffic::step(double dt,double t,const std::vector<Mover>& ego) {
    t_=t;++steps_;
    build_occupancy(ego);
    obstacles_.clear();
    for(int i=0;i<int(vehicles.size());++i) {
        const auto& v=vehicles[size_t(i)];const auto b=box(v);
        obstacles_.push_back({b.x,b.y,b.yaw,v.length,v.width,v.v,i});
    }
    for(int i=0;i<int(ego.size());++i) for(const auto& b:ego[size_t(i)].boxes) obstacles_.push_back({b[0],b[1],b[2],b[3],b[4],ego[size_t(i)].v,-1-i});
    const bool decide=steps_%5==1;
    for(int i=0;i<int(vehicles.size());++i) {
        auto& v=vehicles[size_t(i)];
        if(decide) {
            const double d=decide_stop(v,i,ego);
            const bool hold=std::isfinite(d);
            if(hold && !v.waiting) v.wait_since=t_;
            if(!hold) v.wait_since=-1;
            v.waiting=hold;
            v.stop_dist=d;
        } else if(std::isfinite(v.stop_dist)) v.stop_dist-=v.v*dt;
        double gap,speed;leader(v,i,gap,speed);
        const double lane_gap=gap;
        corridor(v,i,gap,speed);
        if(debug_id_ && v.id==debug_id_ && t_>debug_from_ && t_<debug_from_+6) {
            std::printf("dbg t %.2f id %llu plan",t_,(unsigned long long)v.id);
            for(size_t k=0;k<std::min<size_t>(4,v.plan.size());++k) std::printf(" %s",g_->lanes[size_t(v.plan[k])].id.c_str());
            std::printf(" back %s s %.2f v %.2f lane_gap %.2f gap %.2f lead_v %.2f stop %.2f\n",v.back.empty()?"-":g_->lanes[size_t(v.back[0])].id.c_str(),v.s,v.v,lane_gap,gap,speed,v.stop_dist);
        }
        if(std::isfinite(v.stop_dist)) {
            const double d=v.stop_dist-p_.stop_margin_m;
            if(d<gap) {gap=std::max(.1,d);speed=0;}
        }
        auto idm=v.idm;idm.v0=free_speed(v);
        v.a=sim::idm_accel(idm,v.v,gap,speed);
    }
    for(auto& v:vehicles) {
        v.v=std::max(0.0,v.v+v.a*dt);
        v.s+=v.v*dt;
        while(!v.plan.empty() && v.s>g_->lanes[size_t(v.plan[0])].length) {
            v.s-=g_->lanes[size_t(v.plan[0])].length;v.back.insert(v.back.begin(),v.plan[0]);v.plan.erase(v.plan.begin());
            if(v.back.size()>6) v.back.pop_back();
        }
        if(v.plan.empty()) continue;
        const auto& l=g_->lanes[size_t(v.plan[0])];
        // Committed once in a prefab; free again on a road.
        if(l.junction) {v.committed_prefab=l.item;v.forced=false;}
        else if(!v.forced) v.committed_prefab=0;
        extend_plan(v);
    }
    const auto before=vehicles.size();
    vehicles.erase(std::remove_if(vehicles.begin(),vehicles.end(),[](const Vehicle& v){return v.plan.empty();}),vehicles.end());
    despawned+=(long long)(before-vehicles.size());
    // Entries.
    if(p_.spawn) {
        build_occupancy(ego);
        for(size_t e=0;e<g_->entries.size();++e) {
            if(std::uniform_real_distribution<double>(0,1)(rng_)>=spawn_rate_[e]*dt) continue;
            const int lane=g_->entries[e];
            // Not next to the ego (TrafficParams::spawn_clear_m).
            const auto& start=g_->lanes[size_t(lane)].points.front();
            bool near_ego=false;
            for(const auto& m:ego) for(const auto& b:m.boxes) near_ego|=std::hypot(b[0]-start.x,b[1]-start.y)<p_.spawn_clear_m;
            if(near_ego) continue;
            auto v=make_vehicle(lane,0);
            v.s=std::min(v.length,g_->lanes[size_t(lane)].length);
            if(!free_at(lane,v.s,v.length+8) || !admit(v)) {--next_id_;continue;}
            vehicles.push_back(std::move(v));++spawned;
        }
    }
    if(decide) count_contacts();
}

Pose CityTraffic::rear_pose(int lane,double r,const std::vector<int>& back) const {
    for(const int b:back) {
        if(r>=0) break;
        lane=b;r+=g_->lanes[size_t(b)].length;
    }
    return g_->at(lane,r);
}

Pose CityTraffic::box(const Vehicle& v) const {
    const auto front=g_->at(v.plan[0],v.s);
    const Pose rear=rear_pose(v.plan[0],v.s-v.length,v.back);
    Pose out;
    out.x=(front.x+rear.x)/2;out.y=(front.y+rear.y)/2;out.z=front.z;
    out.yaw=std::hypot(front.x-rear.x,front.y-rear.y)>.5?std::atan2(front.y-rear.y,front.x-rear.x):front.yaw;
    return out;
}

void CityTraffic::objects(double x,double y,double radius,std::vector<TrafficObject>& out) const {
    for(const auto& v:vehicles) {
        const auto b=box(v);
        if(std::hypot(b.x-x,b.y-y)>radius) continue;
        out.push_back({v.id,b.x,b.y,b.yaw,v.v,v.length,v.width});
    }
}

void CityTraffic::count_contacts() {
    std::vector<std::pair<uint64_t,uint64_t>> now;
    std::vector<Pose> boxes;boxes.reserve(vehicles.size());
    for(const auto& v:vehicles) boxes.push_back(box(v));
    for(size_t i=0;i<vehicles.size();++i) for(size_t j=i+1;j<vehicles.size();++j) {
        if(std::hypot(boxes[i].x-boxes[j].x,boxes[i].y-boxes[j].y)>14) continue;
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
