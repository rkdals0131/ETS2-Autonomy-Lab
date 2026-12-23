#include "city/recorded_traffic.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <fstream>
#include <numbers>
#include <stdexcept>

namespace city {

namespace {
constexpr double step_m=.5;
constexpr double standing_mps=.3;
// SUMO Krauss 추종 모형의 기본값: tau, decel, accel, emergencyDecel.
constexpr double reaction_s=1,decel_mps2=4.5,accel_mps2=2.6,emergency_mps2=9;
constexpr double min_gap_m=1;
constexpr double signal_s=3,entry_s=3;
constexpr double limit_reach_m=30;
}

RecordedTraffic::RecordedTraffic(const std::string& file) {
    std::ifstream in(file);
    if(!in) throw std::runtime_error("Cannot open recorded traffic "+file);
    const auto data=nlohmann::json::parse(in);
    duration_=data.at("duration_s").get<double>();
    auto tracks=std::make_shared<std::vector<Track>>();
    std::set<uint64_t> ids;
    for(const auto& e:data.at("tracks")) {
        const auto& size=e.at("size");
        Track track{e.at("id"),e.at("group"),e.at("towed_by"),e.at("parked"),size.at(0),size.at(1),size.at(2),{}};
        for(const auto& r:e.at("samples")) {
            if(r.size()!=8) throw std::runtime_error("Recorded traffic needs t, x, y, z, yaw, v, a and blinker");
            const Sample s{r[0],r[1],r[2],r[3],r[4],r[5],r[6].is_null()?NAN:r[6].get<double>(),r[7]};
            if(!track.samples.empty() && s.t<=track.samples.back().t) throw std::runtime_error("Recorded traffic times must increase");
            track.samples.push_back(s);
        }
        if(track.samples.empty()) throw std::runtime_error("Recorded track without samples");
        ids.insert(track.id);
        tracks->push_back(std::move(track));
    }
    if(data.contains("speed_limits")) for(const auto& r:data.at("speed_limits"))
        limits_.push_back({r.at(0),r.at(1),r.at(2),r.at(3).is_null()?NAN:r.at(3).get<double>()});
    vehicles=ids.size();
    tracks_=std::move(tracks);
}

RecordedTraffic::Sample RecordedTraffic::at(const Track& track,double t) {
    const auto& s=track.samples;
    const auto next=std::lower_bound(s.begin(),s.end(),t,[](const Sample& q,double value) {return q.t<value;});
    if(next==s.begin()) return s.front();
    if(next==s.end()) return s.back();
    const auto& a=*(next-1);const auto& b=*next;
    const double u=(t-a.t)/(b.t-a.t);
    return {t,std::lerp(a.x,b.x,u),std::lerp(a.y,b.y,u),std::lerp(a.z,b.z,u),
            a.yaw+u*std::remainder(b.yaw-a.yaw,2*std::numbers::pi),std::lerp(a.v,b.v,u),std::lerp(a.a,b.a,u),a.blinker};
}

double RecordedTraffic::delay(uint64_t group) const {
    const auto it=late_.find(group);
    return it==late_.end()?0:it->second.delay;
}

std::vector<RecordedTraffic::Obstacle> RecordedTraffic::obstacles(const Track& track,const Sample& now,const Truck& truck,bool late) const {
    std::vector<Obstacle> result;
    const auto add=[&](const Box& b,double v,double z) {
        const double reach=(now.v+v)*(reaction_s+now.v/decel_mps2)+min_gap_m;
        if(std::abs(z-now.z)>other_level_m || std::hypot(b.x-now.x,b.y-now.y)>reach+track.length+b.length) return;
        result.push_back({b,v});
    };
    for(const auto& b:truck.boxes) add(b,truck.v,truck.z);
    for(size_t i=0;i<objects_.size();++i) {
        const auto& other=(*tracks_)[active_[i]];
        if(other.group==track.group || (!late && !late_.contains(other.group))) continue;
        const auto& o=objects_[i];
        // 서로 길이 겹친 두 차는 앞에 있는 쪽이 먼저 간다. 연결 차량은 맨 앞 차로 견준다.
        const auto lead=std::find_if(objects_.begin(),objects_.end(),[&](const TrafficObject& q) {return q.id==other.group;});
        const auto& head=lead==objects_.end()?o:*lead;
        if((head.x-now.x)*std::cos(now.yaw)+(head.y-now.y)*std::sin(now.yaw)<0) continue;
        add({o.x,o.y,o.yaw,o.length,o.width},o.speed,o.z);
    }
    return result;
}

// 기록대로 계속 가면 상대의 속도까지 줄이기 전에 부딪치는지 본다. 상대는 지금 속도와 방향을 유지한다고 본다.
bool RecordedTraffic::meets(const Track& track,const Sample& now,double t,const std::vector<Obstacle>& obstacles) const {
    for(const auto& o:obstacles) {
        const double closing=now.v-std::max(0.,o.v*std::cos(o.box.yaw-now.yaw));
        const double horizon=reaction_s/2+std::max(0.,closing)/decel_mps2;
        for(double ahead=0;ahead<=horizon;ahead+=.1) {
            const auto p=at(track,t+ahead);
            Box other=o.box;
            other.x+=o.v*ahead*std::cos(o.box.yaw);other.y+=o.v*ahead*std::sin(o.box.yaw);
            if(overlap({p.x,p.y,p.yaw,track.length,track.width},other)) return true;
        }
    }
    return false;
}

// 기록된 경로를 따라 차체가 막히는 곳까지의 거리에서 멈출 수 있는 속도.
double RecordedTraffic::safe_speed(const Track& track,const Sample& now,double t,const std::vector<Obstacle>& obstacles) const {
    if(obstacles.empty()) return INFINITY;
    const double reach=now.v*reaction_s+now.v*now.v/(2*decel_mps2)+min_gap_m;
    double travelled=0,checked=-1;
    Sample last=now;
    auto next=std::upper_bound(track.samples.begin(),track.samples.end(),t,[](double value,const Sample& q) {return value<q.t;});
    for(;;) {
        if(checked<0 || travelled-checked>=step_m) {
            checked=travelled;
            double safe=INFINITY;
            for(const auto& o:obstacles) {
                if(!overlap({last.x,last.y,last.yaw,track.length,track.width},o.box)) continue;
                const double lead=std::max(0.,o.v*std::cos(o.box.yaw-last.yaw)),gap=std::max(0.,travelled-min_gap_m);
                const double b=decel_mps2*reaction_s;
                safe=std::min(safe,std::sqrt(b*b+lead*lead+2*decel_mps2*gap)-b);
            }
            if(std::isfinite(safe)) return safe;
        }
        if(next==track.samples.end() || travelled>reach) return INFINITY;
        travelled+=std::hypot(next->x-last.x,next->y-last.y);
        last=*next++;
    }
}

// 기록에서 곧 깜빡이를 켜고 트럭의 앞길로 들어올 때, 트럭 뒤로 들어가는 데 필요한 감속도. 필요 없으면 0.
double RecordedTraffic::give_way(const Track& track,double t,double v,const Truck& truck) const {
    const auto& s=track.samples;
    const auto after=[&](double time) {return std::lower_bound(s.begin(),s.end(),time,[](const Sample& q,double value) {return q.t<value;});};
    const auto first=after(t),signal=std::find_if(first,after(t+signal_s),[](const Sample& q) {return q.blinker==1 || q.blinker==2;});
    if(v<=standing_mps || signal==after(t+signal_s)) return 0;
    double length=0;
    for(const auto& other:*tracks_) if(other.group==track.group && at(other,t).t==t) length+=other.length;
    const double ahead=truck.v*(signal_s+entry_s);
    double travelled=0;
    Sample last=at(track,t);
    for(auto next=first,end=after(signal->t+entry_s);next!=end;last=*next++) {
        travelled+=std::hypot(next->x-last.x,next->y-last.y);
        if(std::abs(next->z-truck.z)>other_level_m) continue;
        // 트럭의 앞이 이 자리에 닿는 때와 뒤가 벗어나는 때.
        double reached=INFINITY,left=0;
        for(const auto& b:truck.boxes) {
            const double c=std::cos(b.yaw),n=std::sin(b.yaw);
            if(!overlap({next->x,next->y,next->yaw,track.length,track.width},{b.x+c*ahead/2,b.y+n*ahead/2,b.yaw,b.length+ahead,b.width})) continue;
            const double front=(next->x-b.x)*c+(next->y-b.y)*n+track.length/2;
            const double speed=std::max(truck.v,.01);
            reached=std::min(reached,(front-length-min_gap_m-b.length/2)/speed);
            left=std::max(left,(front+min_gap_m+b.length/2)/speed);
        }
        if(!std::isfinite(reached)) continue;
        const double arrival=travelled/v;
        if(arrival<reached || arrival>=left) return 0;
        const double brake=2*(v*left-travelled)/(left*left);
        return brake*left>v?v*v/(2*std::max(travelled,.1)):brake;
    }
    return 0;
}

void RecordedTraffic::advance(const Track& track,double t,double dt,const Truck& truck) {
    const auto found=late_.find(track.group);
    const bool late=found!=late_.end();
    const double from=t-(late?found->second.delay:0);
    const auto now=at(track,from);
    double safe=INFINITY;
    if(now.v>standing_mps) {
        const auto blocking=obstacles(track,now,truck,late);
        if(late || meets(track,now,from,blocking)) safe=safe_speed(track,now,from,blocking);
    }
    const double before=late?found->second.v:now.v,brake=give_way(track,from,before,truck);
    if(brake>0) safe=std::min(safe,std::max(0.,before-brake*dt));
    if(!late && safe>=now.v) return;
    auto& p=late?found->second:late_[track.group];
    double to=from+dt;
    if(now.v>standing_mps) {
        const double v=std::max({0.,before-emergency_mps2*dt,std::min({now.v,before+accel_mps2*dt,safe})});
        p.a=(v-before)/dt;p.v=v;
        to=from+dt*v/now.v;
    } else {
        p.a=0;p.v=now.v;
        for(auto s=std::upper_bound(track.samples.begin(),track.samples.end(),from,[](double value,const Sample& q) {return value<q.t;});
            s!=track.samples.end() && s->v<=standing_mps && to<t+dt;++s) to=std::clamp(s->t,to,t+dt);
    }
    p.delay=t+dt-to;
    if(p.delay<1e-9) {late_.erase(track.group);return;}
    delayed.insert(track.group);
    max_delay_s=std::max(max_delay_s,p.delay);
}

void RecordedTraffic::place(double t,const Truck& truck) {
    objects_.clear();active_.clear();
    for(size_t i=0;i<tracks_->size();++i) {
        const auto& track=(*tracks_)[i];
        const auto p=late_.find(track.group);
        const double when=t-(p==late_.end()?0:p->second.delay);
        const bool visible=when>=track.samples.front().t && when<=track.samples.back().t;
        if(!visible) {shown_[i]=false;continue;}
        if(hidden_[i]) continue;
        const auto s=at(track,when);
        if(!shown_[i]) {
            const Box body{s.x,s.y,s.yaw,track.length,track.width};
            if(std::abs(s.z-truck.z)<=other_level_m && std::any_of(truck.boxes.begin(),truck.boxes.end(),[&](const Box& b) {return overlap(body,b);})) {
                hidden_[i]=true;++dropped;
                continue;
            }
            shown_[i]=true;
        }
        const bool late=p!=late_.end();
        objects_.push_back({track.id,s.x,s.y,s.yaw,late?p->second.v:s.v,track.length,track.width,s.z,track.height,
                            track.towed_by,late?p->second.a:s.a,track.parked,s.blinker});
        active_.push_back(i);
    }
}

void RecordedTraffic::start(const Truck& truck) {
    if(!tracks_) return;
    limits_passed_=0;
    late_.clear();delayed.clear();max_delay_s=0;dropped=0;
    shown_.assign(tracks_->size(),false);hidden_.assign(tracks_->size(),false);
    pass_limits(truck);
    place(0,truck);
}

// 기록된 트럭의 제한 속도가 바뀐 자리를 재생하는 트럭이 지나면 그 값으로 바꾼다.
void RecordedTraffic::pass_limits(const Truck& truck) {
    for(;limits_passed_<limits_.size();++limits_passed_) {
        const auto& next=limits_[limits_passed_];
        const double dx=truck.boxes.front().x-next.x,dy=truck.boxes.front().y-next.y;
        if(limits_passed_ && (std::hypot(dx,dy)>limit_reach_m || dx*std::cos(next.yaw)+dy*std::sin(next.yaw)<0)) return;
    }
}

std::optional<double> RecordedTraffic::speed_limit_mps() const {
    if(!limits_passed_) return std::nullopt;
    return limits_[limits_passed_-1].mps;
}

void RecordedTraffic::step(double t,double dt,const Truck& truck) {
    if(!tracks_) return;
    pass_limits(truck);
    for(const size_t i:active_) {
        const auto& track=(*tracks_)[i];
        if(track.id==track.group && !track.parked) advance(track,t,dt,truck);
    }
    place(t+dt,truck);
}

} // namespace city
