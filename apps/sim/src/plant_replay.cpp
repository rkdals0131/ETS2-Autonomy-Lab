// MCAP에서 결합한 SDK 상태와 수신 명령을 재생한다. 구간 안에서는 실측 차량 응답을 주입하지 않는다.
#include "city/truck_plant.hpp"
#include "control/acc_mass_prior.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iomanip>
#include <iostream>

namespace {
using Json=nlohmann::json;
struct Frame {
    int epoch,gear,display;
    int64_t stamp;
    double clutch,v,rpm,torque,x,y,yaw,hitch,applied,gas,brake,grade,mass,steer;
    int ret;
    bool trailer,lowered,sdk_input;
    int reverse_presses,up_presses;
    sim::Pedals u;
    explicit Frame(const Json& r) {
        epoch=r.at("epoch");stamp=r.at("stamp");clutch=r.at("clutch");
        gear=r.at("gear");display=r.value("display",gear);v=r.at("v");rpm=r.at("rpm");torque=r.at("torque");
        x=r.at("x");y=r.at("y");yaw=r.at("yaw");hitch=r.at("hitch");applied=r.at("applied");
        gas=r.at("gas");brake=r.at("pedal");ret=r.at("retarder");grade=r.at("grade");
        trailer=r.at("trailer");lowered=r.at("lowered");
        const auto& job=r.at("job");
        std::optional<AccCargo> cargo;
        if(!job.empty()) cargo=AccCargo{job.at("active"),job.at("loaded"),job.at("kg"),job.at("unit")};
        mass=acc_mass_prior(trailer?0.:INFINITY,cargo).kg;
        // ACC uses zero as "unknown". Powertrain needs the CitySim default in kg.
        if(mass==0) mass=trailer?20300.:acc_truck_alone_kg;
        const auto& c=r.at("u");
        steer=c.at("steer");u={c.at("throttle"),c.at("brake"),c.at("ret"),c.at("motor")};
        // SDK input is upstream of the pedal actuators but downstream of
        // manual override. Effective pedals and steering remain targets.
        sdk_input=r.contains("inputs");
        if(sdk_input) {
            const auto& axes=r.at("inputs");
            u.throttle=axes.at(1);u.brake=axes.at(2);
            if(r.at("tm").get<double>()>0 || r.at("bm").get<double>()>0) {
                u.retarder=0;u.engine_brake=false;
            }
            if(r.at("sm").get<double>()!=0 || !(c.at("axes").get<int>()&1)) steer=axes.at(0);
        }
        reverse_presses=c.at("reverse");up_presses=c.at("up");
    }
};

struct Rollout {
    city::TruckPlant tractor;
    sim::Powertrain power;
    double v=0,a=0;
    int64_t start=0;
    int reverse_presses=0,up_presses=0;

    void reset(const Frame& f) {
        start=f.stamp;
        v=std::abs(f.v);
        tractor.configure(f.trailer,f.lowered,0,.02);
        tractor.applied=f.applied;tractor.x=f.x;tractor.y=f.y;tractor.yaw=f.yaw;tractor.hitch=f.hitch;
        power.reset(v,f.gear,f.mass,f.trailer,f.lowered,0,.02);
        power.gear=f.gear;power.reverse=(f.gear?f.gear:f.display)<0;
        if(!f.gear) power.select_launch_gear(f.display);
        reverse_presses=f.reverse_presses;up_presses=f.up_presses;
        power.launch=f.clutch>.8 && f.gear!=0 && f.gas>0 && sim::Powertrain::shaft_rpm(v,f.gear)<f.rpm;
        // A replay window starting in motion is already past initial clutch take-up.
        if(power.launch && v>.1) power.slip_s=.4;
        power.rpm=f.rpm;power.torque=f.torque;
        power.applied={f.gas,f.brake,f.ret};
        power.braking=power.service(v,f.brake);
    }

    void advance(const Frame& command,const Frame& road,double dt,std::ostream& output) {
        // 방향 전환은 기록된 기어 버튼 누름 횟수를 따른다. 다음 프레임의 실측 기어는 읽지 않는다.
        const bool reverse=command.reverse_presses>reverse_presses ||
            (power.reverse && command.up_presses<=up_presses);
        reverse_presses=command.reverse_presses;up_presses=command.up_presses;
        if(power.reverse!=reverse) {power.reverse=reverse;power.next_gear=power.gear=0;}
        const int sign=reverse?-1:1;
        const double before=v;
        power.advance(v,a,command.u,sign*road.grade,dt);
        tractor.step(command.steer,sign*(before+v)*.5,dt);
        output<<','<<tractor.applied<<','<<tractor.yaw_rate<<','<<tractor.hitch<<','<<sign*v<<','<<sign*a
              <<','<<power.gear<<','<<power.rpm;
    }
};
} // namespace

int main(int argc,char** argv) try {
    if(argc!=3 && argc!=4) throw std::runtime_error("plant_replay frames.jsonl plant.csv [seconds]");
    const double horizon=argc==4?std::stod(argv[3]):3.;
    std::ifstream input(argv[1]);
    if(!input) throw std::runtime_error("상태 파일을 열 수 없습니다");
    std::ofstream output(argv[2]);
    output.exceptions(std::ios::badbit|std::ios::failbit);
    output<<std::setprecision(14)<<"stamp,elapsed,mass,steer,throttle,brake,ret,motor";
    for(const auto* mode:{"step","roll"})
        for(const auto* field:{"applied","omega","hitch","v","a","gear","rpm"}) output<<','<<mode<<'_'<<field;
    output<<",roll_sdk\n";
    Rollout step,roll;
    std::optional<Frame> prev,delivered;
    std::string line;
    while(std::getline(input,line)) {
        const Frame f(Json::parse(line));
        if(!prev || f.epoch!=prev->epoch || f.trailer!=prev->trailer || f.lowered!=prev->lowered ||
           f.stamp<=prev->stamp || f.stamp-prev->stamp>200000000) {
            roll.reset(f);
            delivered=prev=f;
            continue;
        }
        // 60 Hz SDK에서 180프레임은 2.99988초다. 가장 가까운 프레임까지 오차를 포함한 뒤 초기화한다.
        const double dt=double(f.stamp-prev->stamp)*1e-9;
        const double elapsed=double(f.stamp-roll.start)*1e-9;
        // The SDK input already includes delivery latency.
        Frame control=*delivered;
        if(prev->sdk_input) control.u=prev->u;
        control.reverse_presses=prev->reverse_presses;
        control.up_presses=prev->up_presses;
        const auto& u=control.u;
        output<<f.stamp<<','<<elapsed<<','<<f.mass<<','<<delivered->steer<<','<<u.throttle<<','<<u.brake<<','<<u.retarder<<','<<u.engine_brake;
        step.reset(*prev);
        // 수신은 이미 sequence로 정렬됐다. 적용까지 한 물리 프레임만 늦춘다.
        for(auto* state:{&step,&roll}) state->advance(control,*prev,dt,output);
        output<<','<<(roll.power.reverse?-1:1)*roll.power.acceleration.value()<<'\n';
        if(elapsed>=horizon-1./120) roll.reset(f);
        delivered=prev;prev=f;
    }
    output.close();
    return 0;
} catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
