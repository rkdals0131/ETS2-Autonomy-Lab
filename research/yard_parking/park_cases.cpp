// 주차 경우마다 실제 야드 지도와 계획기로 경로를 만들고, 추종기와 실측 특성 모형으로 끝까지 몰아 본다.
// park_cases <야드 폴더> <경우 파일> <시작 번호> <간격>
// 경우 한 줄: 야드파일 자리 저상(0/1) 입구번호, 입구가 -1이면 이어서 x y yaw hitch
#include "planning/yard_library.hpp"
#include "planning/yard_session.hpp"
#include "control/virtual_eps.hpp"
#include "control/yard_follow.hpp"
#include "rig_plant.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
#include <sstream>
using namespace planning;
namespace {
control::RigModel rig(bool low) {
    control::RigModel m;m.wheelbase_m=4.569;m.wheelbase_per_rad2=0;m.rear_point_behind_base_m=.67;m.hitch_offset_m=-.344;m.front_m=5.478;m.rear_m=2.152;m.cab_back_m=3.09;
    if(low) {m.trailer_wheelbase_m=10.304;m.trailer_front_m=.910;m.trailer_rear_m=m.park_ref_behind_kingpin_m=19.2925;m.trailer_half_width_m=1.275;}
    return m;
}
struct Drive {bool ok=false;std::string why;double lon=0,lat=0,yaw=0,pen=0,max_lat=0,time=0;int cusps=0;};
Drive drive(const control::Trajectory& t,const control::RigModel& model,const YardStart& st,const YardWorld& w,const YardSpot& spot) {
    Drive r;const auto steering=rig_plant::SteerPlant::measured();control::YardFollower f(model);
    auto s=control::state_from_base(st.x_m,st.y_m,st.yaw_rad,st.hitch_rad,model);
    const auto text=f.set(t);if(!text.empty()) {r.why="refused: "+text;return r;}
    double applied=st.front_rad/model.front_per_unit,v=0,next=.003,command=0,shift=0;int gear=1;VirtualEps eps;control::Pedals pedals{0,.3};rig_plant::PedalPlant plant;
    for(long n=0;n<60*900;++n) {
        const double now=double(n)/60;r.time=now;
        for(;next<=now;next+=.02) {
            const auto b=control::base_pose(s,model);control::YardFollowInput in;
            in.t_s=next;in.x_m=b.x;in.y_m=b.y;in.yaw_rad=b.yaw;in.hitch_rad=s.hitch;in.speed_mps=v;in.steer_applied=applied;in.gear=gear;
            const auto o=f.update(in);r.cusps=o.cusps;if(o.phase==control::YardPhase::Drive) r.max_lat=std::max(r.max_lat,std::abs(o.lateral_m));
            if(o.phase==control::YardPhase::Done || o.phase==control::YardPhase::Replan) {
                const auto p=control::park_point_pose(s,model);const double ux=std::cos(spot.yaw),uy=std::sin(spot.yaw);
                r.lon=(p.x-spot.x)*ux+(p.y-spot.y)*uy;r.lat=-(p.x-spot.x)*uy+(p.y-spot.y)*ux;r.yaw=control::trailer_yaw_error(s,model,spot.yaw);
                r.ok=o.phase==control::YardPhase::Done;if(!r.ok) r.why=std::string("replan: ")+control::to_string(o.reason);return r;
            }
            command=eps.command(o.steer_unit,0,applied,v,.02,{});pedals={o.throttle,o.brake};
            if(o.phase==control::YardPhase::ChangeGear && o.standing && gear!=o.direction) {shift+=.02;if(shift>=.6) {gear=o.direction;shift=0;}} else shift=0;
        }
        applied=steering.step(applied,command,v,1.0/60,model.applied_max);
        const double vm=plant.step(v,1.0/60,pedals.throttle,pedals.brake,gear);
        if(std::abs(vm)>1e-9) control::rig_step(s,vm>0?1:-1,model.front_per_unit*applied,std::abs(vm)/60,model,true);
        if(n%6==0) r.pen=std::max(r.pen,YardPlanner::penetration(s,model,true,w));
    }
    r.why="time limit";return r;
}
} // namespace
int main(int n,char** a) try {
    if(n!=5) throw std::runtime_error("park_cases <야드 폴더> <경우 파일> <시작 번호> <간격>");
    YardLibrary lib;
    if(!lib.load(a[1])) throw std::runtime_error("야드 목록을 읽지 못했습니다");
    std::ifstream cases(a[2]);std::string line;std::cout.precision(5);
    for(int k=0;std::getline(cases,line);++k) {
        if(k%std::stoi(a[4])!=std::stoi(a[3])) continue;
        std::istringstream in(line);std::string file;int spot=0,low=0,entrance=-1;
        if(!(in>>file>>spot>>low>>entrance)) continue;
        const auto& yards=lib.yards();
        const auto yard=std::find_if(yards.begin(),yards.end(),[&](const auto& y) {return y.file==file;});
        const auto map=yard==yards.end()?nullptr:lib.map(int(yard-yards.begin()));
        const YardSpot* target=nullptr;
        if(map) for(const auto& s:map->spots) if(s.index==spot) target=&s;
        std::cout<<k<<" "<<line<<" | ";
        if(!target) {std::cout<<"야드나 자리가 없음"<<std::endl;continue;}
        const auto model=rig(low!=0);YardStart start;
        if(entrance>=0) start=yard_start_at_entrance(map->entrances.at(size_t(entrance)),model);
        else in>>start.x_m>>start.y_m>>start.yaw_rad>>start.hitch_rad;
        const YardSessionSettings settings;
        const auto s0=control::state_from_base(start.x_m,start.y_m,start.yaw_rad,start.hitch_rad,model);
        const auto b=control::base_pose(s0,model);
        YardWorldExtras extras;extras.keep_free.push_back({b.x,b.y,b.yaw,model.front_m,model.rear_m,model.half_width_m});
        control::visit_trailers(s0,model,[&](std::size_t,const control::RigPose& p,const control::TrailerLink& l) {
            extras.keep_free.push_back({p.x,p.y,p.yaw,l.front_m,l.rear_m,l.half_width_m});return true;
        });
        const auto world=std::make_shared<YardWorld>(build_yard_world(build_yard_grid(*map,settings.grid),*map,*target,false,0,settings.world,extras));
        YardPlanner planner(model,settings.planner);
        planner.prepare(world,{YardMode::Park,target->x,target->y,target->yaw});
        const double goal=planner.goal_depth(),held=YardPlanner::penetration(s0,model,true,*world);
        if(goal>0 || held>0) {std::cout<<"막힘 목표 "<<goal<<" 출발 "<<held<<std::endl;continue;}
        const auto began=std::chrono::steady_clock::now();
        const auto r=planner.plan(start);
        const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count();
        Drive d;
        if(r.ok) d=drive(r.trajectory,model,start,*world,*target);
        std::cout<<(!r.ok?"경로 없음":!d.ok?"주행 실패":d.pen>=.1?"닿음":"됨")<<" ms "<<ms<<" 전환 "<<r.cusps<<" 길이 "<<r.length_m
                 <<" 닿은 깊이 "<<d.pen<<" 옆 "<<d.lat<<" 앞뒤 "<<d.lon<<" "<<(r.ok?d.why:r.why)<<std::endl;
    }
} catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
