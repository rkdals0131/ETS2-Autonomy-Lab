#include "v3_observation.hpp"
#include "planning/mppi_world.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <utility>

namespace v3 {
namespace {
using Json=nlohmann::json;
namespace road=planning::mppi_world;
using road::Pt;
using road::kInf;
using road::kPi;

// 선택 필드의 기본값은 v3_obs.observe와 같다. 누락된 배열은 비어 있다.
const Json& field(const Json& obj,const std::string& key) {
    static const Json empty;
    auto it=obj.find(key);
    return it==obj.end()?empty:*it;
}
double number(const Json& obj,const char* key,double fallback=0.) {
    const auto& v=field(obj,key);
    return v.is_number()?v.get<double>():fallback;
}
bool flag(const Json& obj,const char* key) {
    const auto& v=field(obj,key);
    return v.is_boolean()?v.get<bool>():v.is_number() && v.get<double>()!=0;
}
template<size_t N,class... Values> void put(float (&row)[N],Values... values) {
    static_assert(sizeof...(values)<=N);
    size_t i=0;
    ((row[i++]=float(values)),...);
}
double sq(double v) {return v*v;}
double positive(double x,double otherwise) {return x>0?x:otherwise;}
double zero(const Json& v) {return v.is_number()?v.get<double>():0.;}

Frame frame(const Json& scene) {
    const auto& p=field(scene,"pose");
    const auto& ego=field(scene,"ego");
    return {number(scene,"t"),p.empty()?0.:p.at(0).get<double>(),p.empty()?0.:p.at(1).get<double>(),
            p.empty()?0.:p.at(2).get<double>(),number(scene,"stamp_s",NAN),
            {number(ego,"v"),number(ego,"a"),number(ego,"yaw_rate"),number(ego,"steer"),
             number(ego,"accel_cmd"),number(ego,"lever")},{}};
}

struct Local {
    const Frame& origin;
    double c=std::cos(origin.yaw),s=std::sin(origin.yaw);
    Pt position(double x,double y) const {
        x-=origin.x;y-=origin.y;
        return {x*c+y*s,-x*s+y*c};
    }
    double heading(double d) const {return road::py_mod(d-origin.yaw+kPi,2*kPi)-kPi;}
    Pt transform(const Frame& old,double x,double y) const {
        const double a=std::cos(old.yaw),b=std::sin(old.yaw);
        return position(old.x+a*x-b*y,old.y+b*x+a*y);
    }
};

void rig(const Json& ego,Observation& out) {
    const auto& size=field(ego,"size");
    const double f=number(size,"front_m",5.2),r=number(size,"rear_m",1.);
    put(out.rig_bodies[0],(f-r)/2,0,1,0,(f+r)/2,number(size,"width_m",2.5)/2,0,0,0,1);
    double x=0,y=0,dx=1,dy=0,yaw=0;
    const Json* link=&field(ego,"trailer");
    for(int i:{1,3}) {
        const double length=number(*link,"l2_m");
        if(length<=0) break;
        const double c=number(*link,"c_m"),h=number(*link,"hitch",number(ego,"hitch"));
        x-=c*dx;y-=c*dy;yaw-=h;
        dx=std::cos(yaw);dy=std::sin(yaw);
        const auto box=[&](int j,const Json& b){
            if(!b.is_object()) return;
            const auto front=number(b,"front_m",1.2),back=number(b,"rear_m",number(b,"length_m")-front);
            const auto width=number(b,"half_width_m",number(b,"width_m",2.55)/2);
            put(out.rig_bodies[j],x+(front-back)/2*dx,y+(front-back)/2*dy,dx,dy,(front+back)/2,width,c,length,h,1);
        };
        box(i,*link);box(2,field(*link,"chassis"));
        x-=length*dx;y-=length*dy;link=&field(*link,"second");
    }
    for(int i=0;i<4;++i) {
        const auto& b=out.rig_bodies[i];
        put(out.poses[1+i],b[0],b[1],std::atan2(b[3],b[2]));
    }
}

Frame tracked(const Json& scene) {
    auto now=frame(scene);
    for(const auto& r:field(scene,"objects")) if(r.size()>=9 && r[8].is_number())
        now.objects.push_back({r[8].get<int64_t>(),r[0],r[1],r[2],zero(r[3]),zero(r[6])});
    return now;
}

// 저장된 정책과 교사의 궤적도 각 행의 실제 시각으로 보간한다.
void previous_plan(const Local& local,const Frame& old,const std::vector<std::array<double,5>>& path,Observation& out) {
    std::vector<double> yaw;
    for(const auto& p:path) yaw.push_back(p[3]);
    yaw=road::unwrap(yaw);
    size_t j=0;
    for(int i=0;i<16;++i) {
        const double t=(i+1)*.5+local.origin.t-old.t;
        if(t<path.front()[0] || t>path.back()[0]) continue;
        while(j+1<path.size() && path[j+1][0]<=t) ++j;
        const auto at=[&](int k) {
            const auto value=[&](size_t n){return k==3?yaw[n]:path[n][k];};
            if(j+1==path.size()) return value(j);
            return value(j)+(value(j+1)-value(j))/(path[j+1][0]-path[j][0])*(t-path[j][0]);
        };
        const auto [x,y]=local.transform(old,at(1),at(2));
        const double h=at(3)+(old.yaw-local.origin.yaw);
        put(out.prev_plan[i],x,y,std::cos(h),std::sin(h),at(4));
        out.prev_valid[i]=1;
    }
}

void neighbours(const Json& scene,const Local& local,const Frame* const* history,Observation& out,Details& details,bool road_input) {
    struct Item {const Json* row;double edge,range;};
    std::vector<Item> nearby;
    for(const auto& row:field(scene,"objects")) {
        if(row.size()<9 || !row[7].is_number() || !row[8].is_number()) continue;
        const int kind=row[7];
        if(kind<0 || kind>4) continue;
        const double x=row[0],y=row[1];
        nearby.push_back({&row,std::hypot(std::max({-40.-x,0.,x-120.}),std::max(0.,std::abs(y)-40.)),std::hypot(x,y)});
    }
    std::stable_sort(nearby.begin(),nearby.end(),[](const Item& a,const Item& b){
        return std::tie(a.edge,a.range)<std::tie(b.edge,b.range);
    });
    if(nearby.size()>32 && road_input) {
        // 32대를 넘길 때만 진행 경로 부근을 먼저 두고 각 그룹의 기존 순서를 유지한다.
        std::stable_partition(nearby.begin(),nearby.end(),[&](const Item& item){
            const auto& r=*item.row;
            const double x=r[0],y=r[1];
            double best=kInf;
            const float* at=out.corridor[0];
            for(auto& p:out.corridor) {
                const double d=sq(x-p[0])+sq(y-p[1]);
                if(d<best) {best=d;at=p;}
            }
            const double dx=x-at[0],dy=y-at[1],s=at[4]+dx*at[2]+dy*at[3];
            return s>=-15 && s<=200 && std::abs(dy*at[2]-dx*at[3])<=6;
        });
    }
    if(nearby.size()>32) nearby.resize(32);
    details.count=int64_t(nearby.size());
    for(size_t i=0;i<nearby.size();++i) {
        const auto& row=*nearby[i].row;
        auto& h=out.agents[i];
        const int64_t id=row[8];
        const auto key=std::to_string(id);
        details.ids[i]=id;
        for(int j=0;j<4;++j) if(const auto* old=history[j]) {
            for(const auto& obj:old->objects) if(obj.id==id) {
                const auto [x,y]=local.transform(*old,obj.x,obj.y);
                const double yaw=local.heading(old->yaw+obj.yaw);
                put(h[j],x,y,std::cos(yaw),std::sin(yaw),obj.speed,obj.acceleration,1);
            }
        }
        for(const auto& p:field(field(scene,"objects_past"),key)) {
            const double age=2*p[0].get<double>();
            const int j=int(std::nearbyint(age))+4;
            if(j>=0 && j<4 && std::abs(age-(j-4))<.01 && p[4].is_number()) {
                const double yaw=p[3];
                put(h[j],zero(p[1]),zero(p[2]),std::cos(yaw),std::sin(yaw),zero(p[4]));
                h[j][6]=1;
            }
        }
        const double x=row[0],y=row[1],yaw=row[2];
        put(h[4],x,y,std::cos(yaw),std::sin(yaw),std::max(0.,zero(row[3])),zero(row[6]),1);
        for(int j=0;j<5;++j) for(int k=0;k<2;++k) {
            h[j][7+k]=h[j][2+k]*h[j][4];
            if(j>0 && h[j-1][6] && h[j][6]) h[j][9+k]=(h[j][2+k]-h[j-1][2+k])*2;
        }
        auto& a=out.agent_attr[i];
        put(a,zero(row[4]),zero(row[5]));
        a[2+row[7].get<int>()]=1;
        const auto& value=field(field(scene,"blinker_state"),key);
        const int blink=value.is_number()?value.get<int>():128;
        a[8]=blink==128;a[9]=blink==0;a[10]=(blink&1)!=0;a[11]=(blink&2)!=0;
        put(out.poses[5+i],x,y,yaw);
    }
}

struct Roads {
    struct Junction {double start,end,cap;};
    std::vector<Pt> route;
    std::vector<double> station;
    std::vector<std::vector<Pt>> lanes;
    std::vector<road::LaneInfo> info;
    struct Limit {double d,v;bool zone;};
    std::vector<Limit> limits;
    std::vector<std::pair<double,double>> curves,exit_curves;
    std::vector<Junction> caps;

    explicit Roads(const Json& scene) {
        for(const auto& p:field(scene,"route")) route.push_back({p[0],p[1]});
        if(route.size()<2) route={{0,0},{260,0}};
        station.resize(route.size());
        double nearest=sq(route[0][0])+sq(route[0][1]),start=0.;
        for(size_t i=1;i<route.size();++i) {
            const auto [x,y]=route[i-1];
            const double ex=route[i][0]-x,ey=route[i][1]-y,length=std::sqrt(sq(ex)+sq(ey));
            station[i]=station[i-1]+length;
            if(!(length>0)) continue;
            const double u=std::clamp(-(x*ex+y*ey)/sq(length),0.,1.),d=sq(x+u*ex)+sq(y+u*ey);
            if(d<nearest) {nearest=d;start=station[i-1]+u*length;}
        }
        for(auto& d:station) d-=start;
        for(const auto& lane:field(scene,"lanes")) {
            auto& pts=lanes.emplace_back();
            const auto& points=lane.at("pts");
            pts.reserve(points.size());
            for(const auto& p:points) pts.push_back({p[0],p[1]});
            info.push_back({positive(number(lane,"width_m"),3.5),flag(lane,"on_route"),field(lane,"kind")=="junction"});
        }
        for(const auto& row:field(scene,"speed_limits")) limits.push_back({row[0],row[1],row.size()>2 && row[2]==1});
        std::sort(limits.begin(),limits.end(),[](const auto& a,const auto& b){
            return a.d<b.d || (a.d==b.d && a.v<b.v);
        });
        for(const auto& row:field(scene,"curves")) if(zero(row[1])>0) curves.emplace_back(row[0],row[1]);
        for(const auto& row:field(scene,"exit_curves")) if(zero(row[1])>0) exit_curves.emplace_back(row[0],row[1]);
        for(const auto& j:field(scene,"junctions")) if(number(j,"cap_mps")>0) {
            const double d=j.at("d_m");
            caps.push_back({d,number(j,"end_m",d+10),number(j,"cap_mps")});
        }
    }

    Pt point(double s) const {
        auto i=size_t(std::upper_bound(station.begin(),station.end(),s)-station.begin());
        if(!i) return route.front();
        if(i==station.size()) return route.back();
        const auto axis=[&](int k){
            return route[i-1][k]+(route[i][k]-route[i-1][k])/(station[i]-station[i-1])*(s-station[i-1]);
        };
        return {axis(0),axis(1)};
    }
    double nearest(double x,double y) const {
        double best=kInf,d=0;
        for(size_t i=0;i<route.size();++i) {
            const auto dist=sq(x-route[i][0])+sq(y-route[i][1]);
            if(dist<best) {best=dist;d=station[i];}
        }
        return d;
    }
};

void tokens(const Json& scene,const Roads& data,Observation& out) {
    struct Part {size_t lane,start,n;double range;};
    std::vector<Part> parts;
    for(size_t k=0;k<data.lanes.size();++k) {
        const auto& pts=data.lanes[k];
        for(size_t start=0;start+1<pts.size();start+=9) {
            const auto n=std::min(pts.size()-start,size_t(10));
            const auto [x,y]=pts[start+n/2];
            parts.push_back({k,start,n,std::hypot(x,y)});
        }
    }
    std::stable_sort(parts.begin(),parts.end(),[](auto a,auto b){return a.range<b.range;});
    const auto& ego=scene.at("ego");
    const auto goal=number(field(scene,"goal"),"d_m",kInf);
    const auto& lanes=field(scene,"lanes");
    const bool along=!data.limits.empty() || !field(scene,"curves").empty() || !data.caps.empty();
    for(size_t i=0;i<std::min(parts.size(),size_t(96));++i) {
        const auto& p=parts[i];
        const auto& pts=data.lanes[p.lane];
        const auto& info=data.info[p.lane];
        const auto& lane=lanes[p.lane];
        const auto limit=positive(number(lane,"speed_limit"),std::max(0.,number(ego,"speed_limit")));
        auto& attr=out.map_attr[i];
        const int rel=int(number(lane,"rel",3));
        if(rel>=-2 && rel<=2) attr[rel+2]=1;
        attr[5]=info.junction;attr[6]=flag(lane,"is_exit");attr[7]=flag(lane,"is_blocked");
        attr[8]=info.on_route;attr[9]=float(number(lane,"dist_to_mandatory_exit")/260);
        auto& m=out.map[i];
        auto& pose=out.poses[37+i];
        for(size_t k=0;k<10;++k) {
            const double u=k==9?double(p.n-1):double(k)*(double(p.n-1)/9.);
            const size_t j=std::min(size_t(u),p.n-2);
            for(size_t a=0;a<2;++a) {
                const double b=pts[p.start+j][a];
                m[k][a]=float(b+(pts[p.start+j+1][a]-b)*(u-double(j)));
                pose[a]+=m[k][a];
            }
        }
        pose[0]/=10;pose[1]/=10;
        // 지도 토큰의 미분은 float32로 저장한 뒤 계산한다. 긴 직선에서 각도 반올림
        // 한 단위가 곡률로 구한 제한 속도를 바꿀 수 있다.
        float heading[10],ds[10],correction=0,previous=0;
        for(int j=0;j<10;++j) {
            const auto delta=[&](int k){return (m[std::min(9,j+1)][k]-m[std::max(0,j-1)][k])/(j==0||j==9?1.f:2.f);};
            const float dx=delta(0),dy=delta(1);
            ds[j]=std::max(.01f,std::sqrt(dx*dx+dy*dy));
            m[j][2]=dx/ds[j];m[j][3]=dy/ds[j];
            const float h=float(std::atan2(double(dy),double(dx)));
            constexpr auto pi=float(kPi);
            if(j && std::abs(h-previous)>=pi) {
                const auto d=h-previous;
                float u=std::fmod(d+pi,2*pi);
                if(u<0) u+=2*pi;
                u-=pi;
                if(u==-pi && d>0) u=pi;
                correction+=u-d;
            }
            previous=h;
            heading[j]=h+correction;
        }
        pose[2]=heading[5];
        for(int j=0;j<10;++j) {
            auto& row=m[j];
            const float dh=(heading[std::min(9,j+1)]-heading[std::max(0,j-1)])/(j==0||j==9?1.f:2.f);
            row[4]=float(info.width_m);row[5]=float(limit);
            row[6]=std::min(100.f,std::sqrt(1.5f/std::max(.00015f,std::abs(dh)/ds[j])));
            row[8]=float(number(ego,"set_speed"));row[9]=info.on_route;
            const double s=along?data.nearest(row[0],row[1]):std::sqrt(row[0]*row[0]+row[1]*row[1]);
            for(const auto& l:data.limits) if(s>=l.d) row[5]=float(std::max(0.,l.v));
            for(const auto& [d,k]:data.curves) if(std::abs(s-d)<=2.5) row[6]=std::min(row[6],float(std::sqrt(1.5/k)));
            for(const auto& jct:data.caps) if(s>=jct.start && s<=jct.end) row[7]=float(jct.cap);
            // 진행 거리 배열은 경로에 투영하면 double, 직선거리이면 float32다.
            // 빼기 전에 자료형이 달라지면 FP16 반올림 경계에서 다른 후보를 고를 수 있다.
            if(std::isfinite(goal)) row[10]=along?float(std::clamp((goal-s)/260,0.,1.)):
                                               std::clamp((float(goal)-float(s))/260.f,0.f,1.f);
        }
    }
}

void signals(const Json& scene,const Roads& data,Observation& out) {
    int index=0;
    const auto add=[&](int kind,Pt xy,double distance)->float* {
        if(index==24) return nullptr;
        auto& row=out.signals[index];
        put(row,xy[0],xy[1],distance);
        put(out.poses[133+index],xy[0],xy[1]);
        out.signal_type[index++]=float(kind);
        return row;
    };
    const auto light=[&](int kind,Pt xy,double distance,int state){
        constexpr std::array codes{-1,0,1,2,4,8,32};
        if(auto* row=add(kind,xy,distance)) {
            const auto it=std::find(codes.begin(),codes.end(),state);
            row[3+(it==codes.end()?0:it-codes.begin())]=1;
        }
    };
    const auto& goal=field(scene,"goal");
    if(goal.contains("d_m")) {
        const double d=goal.at("d_m");
        add(4,goal.contains("x") && goal.contains("y")?Pt{goal.at("x"),goal.at("y")}:data.point(d),d);
    }
    for(const auto& l:field(scene,"lights")) if(zero(l[0])>=0)
        light(1,data.point(zero(l[0])+5.2),l[0],l[1]);
    for(const auto& j:field(scene,"junctions")) {
        const double d=j.at("d_m");
        const auto stop=flag(j,"stop_sign"),yield=flag(j,"give_way_sign");
        if(stop || yield) if(auto* row=add(2,data.point(d),d)) {row[10]=stop;row[11]=yield;}
        for(const auto& c:field(j,"conflicts")) if(auto* row=add(3,{c[1],c[2]},c[3])) row[3]=c[4];
    }
    for(const auto& s:field(scene,"semaphores")) light(5,{s[0],s[1]},0,s[4]);
}

// road_teacher.project는 float32 거리로 가장 가까운 1 m 기준점을 찾은 다음
// 그 점의 접선으로 투영할 때 원본 double 좌표를 사용한다.
struct Projector {
    const road::PathStations& path;
    struct Point {float x,y,norm;double c,s;};
    std::array<Point,291> points;

    explicit Projector(const road::PathStations& pf):path(pf) {
        for(size_t i=0;i<points.size();++i) {
            const float x=float(path.xy[i][0]),y=float(path.xy[i][1]);
            points[i]={x,y,x*x+y*y,std::cos(pf.h[i]),std::sin(pf.h[i])};
        }
    }

    std::array<double,4> operator()(Pt p) const {
        const auto x=float(p[0]),y=float(p[1]),norm=x*x+y*y;
        size_t i=0;
        float best=std::numeric_limits<float>::infinity();
        for(size_t j=0;j<points.size();++j) {
            const auto& q=points[j];
            const float d=std::max(0.f,std::fma(-2*y,q.y,-2*x*q.x)+norm+q.norm);
            if(d<best) {best=d;i=j;}
        }
        const auto& q=points[i];
        const double dx=p[0]-path.xy[i][0],dy=p[1]-path.xy[i][1];
        return {path.s[i]+q.c*dx+q.s*dy,q.c*dy-q.s*dx,q.c,q.s};
    }
};

// 채점기가 실제 차체에 적용하는 고정 외곽선. 예측 궤적을 사용하지 않는다.
double measured_edge(const Json& ego,const Projector& project,const road::Stations& st) {
    double edge=0;
    const auto box=[&](double pin,double yaw,double front,double rear,double width){
        const auto c=std::cos(yaw),s=std::sin(yaw);
        for(double x:{-rear,front}) for(double y:{-width,width}) {
            const auto [along,d,dx,dy]=project({pin+c*x-s*y,s*x+c*y});
            const int j=std::clamp(int(std::nearbyint(along-project.path.s.front())),0,290);
            edge=std::max({edge,d-st.edge_left[j],st.edge_right[j]-d});
        }
    };
    box(0,0,5.2,1.,1.25);
    const auto& trailer=field(ego,"trailer");
    if(number(trailer,"l2_m")>0 && number(trailer,"length_m")>0) {
        // scorer.trailer_of는 scene.tensorize에 저장된 정규화된 float32를 복원한다.
        const double pin=-double(float(number(trailer,"c_m")/10))*10;
        const double length=double(float(number(trailer,"length_m")/20))*20;
        box(pin,-float(number(ego,"hitch")),1.2,length-1.2,2.55/2);
    }
    return edge;
}

// Speeds the longitudinal rules may drive ahead, from the same scene as the
// driver. The scorer and its training data keep the posted limit and 1.5 m/s².
void cruise_preview(const Json& ego,const Roads& data,road::Params params,Cruise& out) {
    const auto& rule=field(ego,"limit_rule");
    const double tolerance=number(rule,"tolerance"),margin=number(rule,"margin_mps");
    const double top=positive(number(rule,"max_mps"),kInf);
    const double decel=positive(number(rule,"deceleration_mps2"),params.preview_decel);
    const auto limit=[&](double v,bool zone) {
        if(!(v>0)) return kInf;
        return zone?v:std::clamp(v*(1+tolerance)-margin,0.,top);
    };
    params.lat_accel_max=positive(number(field(ego,"style"),"curve_lateral_mps2"),params.lat_accel_max);
    // Stations fixed to the road, between the route's points. Sliding along
    // with the truck, the same bend would measure differently every frame.
    const double phase=data.station.front()+.5,first=phase+std::ceil(-30-phase);
    const auto path=road::path_stations(data.route,-first,260,1);
    const auto speeds=road::curve_speeds(path.h.data(),path.h.size(),number(ego,"set_speed"),params);
    const auto curve=[&](double x) {
        const double at=std::clamp(x-path.s.front(),0.,double(speeds.size()-1));
        const auto i=std::min(size_t(at),speeds.size()-2);
        return speeds[i]+(speeds[i+1]-speeds[i])*(at-double(i));
    };
    const auto& zone=field(ego,"zone_approach");
    const double zone_start=number(zone,"distance_m",kInf),zone_speed=number(zone,"speed_mps"),zone_decel=number(zone,"deceleration_mps2");
    const auto& green=field(ego,"green_approach");
    const double to_clear=number(green,"distance_m",kInf)-number(green,"clear_m");
    const double crossing=number(green,"speed_mps",kInf);
    for(int j=0;j<7;++j) {
        const double x=j*std::max(3.,number(ego,"v"));
        double target=curve(x),current=limit(number(ego,"speed_limit"),false);
        for(const auto& l:data.limits) {
            const double v=limit(l.v,l.zone);
            if(l.d<=x) current=v;
            else target=std::min(target,std::sqrt(sq(v)+2*decel*(l.d-x)));
        }
        target=std::min(target,current);
        if(std::isfinite(zone_start)) target=std::min(target,std::sqrt(sq(zone_speed)+2*zone_decel*std::max(0.,zone_start-x)));
        for(const auto* bends:{&data.curves,&data.exit_curves}) for(const auto& [d,k]:*bends) if(d>=x)
            target=std::min(target,std::sqrt(params.lat_accel_max/k+2*params.preview_decel*(d-x)));
        for(const auto& c:data.caps) if(c.end>=x)
            target=std::min(target,std::sqrt(sq(c.cap)+2*params.preview_decel*std::max(0.,c.start-x)));
        if(crossing>0 && std::isfinite(to_clear))
            target=std::min(target,std::sqrt(sq(crossing)+2*1.5*std::max(0.,to_clear-x)));
        out.speeds[j]=float(target);
    }
    out.road_limit=float(number(ego,"speed_limit",-1.));
    out.headway=float(positive(number(ego,"following_time_s"),1.3));
}

void corridor(const Json& scene,const Roads& data,Observation& out,Details& details,Cruise* cruise) {
    const auto& ego=scene.at("ego");
    const double speed=number(ego,"v"),set=number(ego,"set_speed");
    const bool route=field(scene,"route").size()>=2;
    const auto pf=route?road::path_stations(data.route,30,260,1):road::path_stations({{0,0},{1,0}},30,260,1);
    const Projector project(pf);
    road::Params params;
    params.preview_decel=positive(number(field(ego,"style"),"curve_deceleration_mps2"),1.);
    const auto lanes=road::build_lanes(data.lanes,params,data.info);
    size_t count=0;
    for(const auto& pts:lanes.dense_xy) count+=pts.size();
    std::vector<float> q(4*count);
    size_t col=0;
    for(const auto& pts:lanes.dense_xy) for(const auto& pt:pts) {
        const auto projected=project(pt);
        for(size_t k=0;k<4;++k) q[count*k+col]=float(projected[k]);
        ++col;
    }
    auto st=road::build_stations(lanes,data.info,pf.s.data(),pf.h.data(),pf.s.size(),q.data(),count,set,-1.,params);
    const auto& exit=field(scene,"exit_need");
    st.exit_delta=number(exit,"delta");
    st.exit_distance_m=number(exit,"distance_m",-1.);
    details.measured_edge=measured_edge(ego,project,st);
    const auto& stop=field(scene,"stop");
    const double reason=number(stop,"reason"),gap=number(stop,"distance_m",-1.);
    double red=kInf,goal=number(field(scene,"goal"),"d_m",kInf);
    for(const auto& light:field(scene,"lights")) {
        const double d=light[0];
        const int state=light[1];
        const double room=speed<1.?d:d-.6*speed-2;
        const bool amber=state==1 && ((room>0 && speed*speed<=5*room) || speed<.1);
        if(d>=0 && (state==2 || state==4 || amber)) red=std::min(red,d);
    }
    if(gap>=0 && (reason==1 || reason==2 || reason==4 || reason==5 || reason==6)) red=std::min(red,gap);
    if(gap>=0 && reason==3) goal=std::min(goal,gap);
    const double line=std::min(red,goal);
    // v3_teacher.speed_profile의 제한을 적용한다. 과속에서 회복하는 동안에도
    // 완화 전 속도 상한을 별도 열에 남겨 진행도 점수가 달라지지 않게 한다.
    const auto& s=pf.s;
    if(cruise) cruise_preview(ego,data,params,*cruise);
    auto cap=st.v_ref;
    double posted=number(ego,"speed_limit",-1.);
    double end=0.;
    size_t limit=0;
    for(size_t i=0;i<s.size();++i) {
        while(limit<data.limits.size() && data.limits[limit].d-2<=s[i]) posted=data.limits[limit++].v;
        cap[i]=std::min({set,positive(posted,kInf),cap[i]});
        if(st.covered[i]) end=std::max(end,s[i]);
    }
    const double decel=params.preview_decel;
    for(const auto& [d,k]:data.curves) {
        if(d>=0 && d<=s.back()) {
            const auto i=size_t(std::nearbyint(d-s.front()));
            cap[i]=std::min(cap[i],std::sqrt(1.5/k));
        } else if(d>s.back()) cap.back()=std::min(cap.back(),std::sqrt(1.5/k+2*decel*(d-s.back())));
    }
    for(const auto& j:data.caps) for(size_t i=0;i<s.size();++i)
        if(s[i]>=j.start && s[i]<=j.end) cap[i]=std::min(cap[i],j.cap);
    double reach=kInf;
    constexpr double stop_decel=1.5,dv=stop_decel*.4;
    for(size_t i=s.size();i-->0;) {
        const auto offset=2*decel*s[i];
        reach=std::min(reach,sq(cap[i])+offset);
        const auto stop_speed=std::sqrt(sq(dv)+2*stop_decel*std::max(0.,line-s[i]-2))-dv;
        cap[i]=std::min({cap[i],std::sqrt(std::max(0.,reach-offset)),stop_speed});
    }
    double recovery=std::max(decel,positive(number(field(ego,"limit_rule"),"deceleration_mps2"),1.));
    if(speed>cap[30]) for(size_t i=31;i<s.size();++i) {
        if(cap[i]<cap[i-1]-1e-6 && (i+1==s.size() || cap[i]<=cap[i+1]+1e-6))
            recovery=std::max(recovery,std::min(stop_decel,(sq(speed)-sq(cap[i]))/(2*s[i])));
    }
    for(size_t i=0;i<s.size();++i) {
        const auto floor=std::sqrt(std::max(sq(speed)-2*recovery*std::max(0.,s[i]),0.));
        const auto allowed=speed>cap[30]?std::max(cap[i],floor):cap[i];
        const auto& p=project.points[i];
        put(out.corridor[i],pf.xy[i][0],pf.xy[i][1],p.c,p.s,s[i],st.width[i],st.edge_left[i],st.edge_right[i],
            std::isfinite(st.left[i])?st.left[i]:0.,std::isfinite(st.right[i])?st.right[i]:0.,
            st.own_on[i],st.left_on[i],st.right_on[i],allowed,st.covered[i],cap[i]);
    }
    put(out.corridor_meta,route?std::min(end,pf.length_given):0.,std::min(1e4,line),std::min(1e4,goal),speed,std::min(1e4,red),st.exit_delta,st.exit_distance_m);
}
} // namespace

bool History::follows(double time) const {
    return !frames_.empty() && time>frames_.back().t && time-frames_.back().t<=2.;
}

void History::set_plan(const Json& scene,const Json& path) {
    reference_=frame(scene);
    plan_.clear();
    for(const auto& row:path) plan_.push_back({row.at(0),row.at(1),row.at(2),row.at(3),row.at(4)});
}

void History::remember(const Json& scene,const Json& path,const Json& accel) {
    auto now=tracked(scene);
    if(!follows(now.t)) frames_.clear();
    frames_.push_back(std::move(now));
    if(frames_.size()>21) frames_.pop_front();
    set_plan(scene,path);
    requests_.assign(accel.begin(),accel.end());
}

void History::observe(const Json& input,Observation& out,Details& details,Cruise* cruise) {
    History history;
    for(const auto& old:input.at("previous")) history.frames_.push_back(tracked(old));
    const auto& plan=input.at("plan");
    if(!plan.is_null()) history.set_plan(plan.at(0),plan.at(1));
    history.pack(input.at("scene"),out,details,input.at("road_input"),cruise);
}

void History::pack(const Json& scene,Observation& out,Details& details,bool road_input,Cruise* cruise) const {
    const auto now=frame(scene);
    const Local local{now};
    const Frame* history[5]={nullptr,nullptr,nullptr,nullptr,&now};
    const bool recorded=std::isfinite(now.stamp);
    if(recorded || follows(now.t)) {
        for(const auto& old:frames_) {
            const double age=recorded?std::nearbyint(now.stamp*2)-std::nearbyint(old.stamp*2):2*(now.t-old.t);
            if(!(age>.9 && age<4.1)) continue;
            const auto j=4-int(std::nearbyint(age));
            if(std::abs(age-(4-j))<.1) history[j]=&old;
        }
    }
    if(!plan_.empty() && (frames_.empty() || recorded || follows(now.t)))
        previous_plan(local,reference_,plan_,out);
    for(size_t i=0;i<5;++i) if(const auto* h=history[i]) {
        const auto [x,y]=local.position(h->x,h->y);
        const auto& e=h->ego;
        put(out.ego_hist[i],x,y,local.heading(h->yaw),e[0],e[1],e[2],e[3],e[4],e[5],1);
    }
    rig(scene.at("ego"),out);
    const Roads data(scene);
    if(road_input) corridor(scene,data,out,details,cruise);
    if(cruise) {
        const double age=(now.t-reference_.t)*10;
        const auto i=size_t(std::max(age,0.));
        cruise->request=float(age>0 && age<=3.5 && i+1<requests_.size()?
            requests_[i]+(requests_[i+1]-requests_[i])*(age-double(i)):number(scene.at("ego"),"a"));
    }
    neighbours(scene,local,history,out,details,road_input);
    tokens(scene,data,out);
    signals(scene,data,out);
}
} // namespace v3
