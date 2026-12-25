// 비교 대상인 drive/command와 debug는 이 실행 파일에 전달하지 않는다.
#include "control/drive_files.hpp"
#include "control/truck_rig.hpp"
#include "control/acc_mass_prior.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>

namespace {
using Json=nlohmann::json;
namespace fs=std::filesystem;

struct Replay {
    fs::path folder;
    control::DriveCore core;
    control::DriveFiles lanes;
    planning::ZoneDetourRunner zone{control::RigModel{}};
    std::ifstream grid,answers;
    Json header;
    std::vector<int8_t> cells;
    neural::State policy;
    int answer=-1,epoch=-1;
    int64_t previous=0;
    std::optional<uint32_t> activate;
    std::optional<int> signal;
    double signal_time=-INFINITY;
    AxleConfig axles;
    std::vector<TrafficObject> actors;
    prediction::PlannedPaths planned;
    std::vector<planning::SemaphoreEntry> signals;
    double signals_time=-INFINITY;

    Replay(const fs::path& source,const fs::path& scratch)
        :folder(scratch),lanes((folder/"lane.json").string()),grid(source/"near.bin",std::ios::binary),
         answers(source/"answers.jsonl") {
        if(!grid || !answers) throw std::runtime_error("격자나 정책 응답을 열 수 없습니다");
        next_header();
    }
    void next_header() {
        std::string line;
        header=std::getline(grid,line)?Json::parse(line):Json();
    }
    void integrate(double t) {
        while(header.is_array() && header.at(0).get<double>()<=t) {
            perception::GridFrame g;
            g.nx=header.at(1);g.ny=header.at(2);
            g.origin_x=header.at(3);g.origin_y=header.at(4);g.yaw=header.at(5);g.cell=header.at(6);
            g.ego_x=header.at(7);g.ego_y=header.at(8);
            cells.resize(size_t(g.nx)*g.ny);
            if(!grid.read(reinterpret_cast<char*>(cells.data()),std::streamsize(cells.size())))
                throw std::runtime_error("기록의 근거리 격자가 중간에 끝났습니다");
            g.cells=cells;
            zone.on_grid(g,header.at(0));
            next_header();
        }
    }

    void update(const std::string& event,double t,const Json& r) {
        if(event=="map") {
            const auto side=r.at(0).get<std::string>();
            const auto path=folder/(side=="main"?"lane.json":side=="left"?"lane.left.json":side=="right"?"lane.right.json":"lane.scene.json");
            if(r.at(1).is_null()) fs::remove(path);
            else {
                std::ofstream f(path,std::ios::binary);
                f.exceptions(std::ios::badbit|std::ios::failbit);
                f<<r.at(1);f.close();
            }
        } else if(event=="config") axles=axle_config({{"vehicle",{{"wheels",r}}}});
        else if(event=="activate") activate=r.get<uint32_t>();
        else if(event=="turn_signal") {signal=r.get<int>();signal_time=t;}
        else if(event=="intents") {
            std::vector<planning::AiIntent> intents;
            for(const auto& a:r) {
                auto& v=intents.emplace_back();v.id=a.at(0);
                for(const auto& p:a.at(1)) v.segments.push_back({p.at(0),p.at(1).is_null()?NAN:p.at(1).get<double>(),p.at(2),p.at(3),p.at(4),p.at(5),p.at(6)});
                for(const auto& s:a.at(2)) v.slots.push_back({s.at(0),s.at(1)});
            }
            planned=prediction::planned_paths(intents);
        } else if(event=="signals") {
            signals.clear();signals_time=t;
            for(const auto& s:r) {
                auto& e=signals.emplace_back();
                e.prefab_uid=s.at(0);e.number=s.at(1);e.state=s.at(2);
            }
        }
        else if(event=="stop") {
            // 이전 녹화의 양보선은 현재 판단이 가속도 상한으로 다시 계산한다.
            if(r.at(2)==stop_reason::yield) {
                core.stop_points.receive({},t);
                return;
            }
            core.stop_points.receive({r.at(0),r.at(1).is_null()?NAN:r.at(1).get<double>(),r.at(2),r.at(3),r.at(4),
                r.at(5).get<std::vector<uint64_t>>(),r.at(6).get<std::vector<double>>()},t);
        }
    }

    Json tick(double t,const Json& r,const char* mode,bool historical) {
        integrate(t);
        const int next=r.at(mode);
        while(answer<next) {
            std::string line;
            if(!std::getline(answers,line)) throw std::runtime_error("장면에 대응하는 응답이 없습니다");
            ++answer;
            if(answer==next) policy.receive(Json::parse(line));
        }
        actors.clear();
        for(const auto& v:r.at("actors")) actors.push_back({v.at(0),v.at(1),v.at(2),v.at(3),v.at(4),v.at(5),v.at(6),
            v.at(7),v.at(8),v.at(9),v.at(10).is_null()?NAN:v.at(10).get<double>(),v.at(11)});
        control::DriveInput in(policy,actors);
        in.replay_pre_546c216=historical;
        in.axes=r.at("axes");in.direct=true;in.pilot_mode=true;in.paths_on=in.conflicts_on=in.make_room_on=true;
        in.planned=&planned;if(t-signals_time<=.5) in.signals=&signals;
        in.settings.engage="autopilot";in.settings.speed_offset_percent=9;
        in.map=&lanes;
        in.signal_t=in.zone_t=t;
        // The neural policy gate says zone_detour for both a protective hold and a manoeuvre.
        Json detour;
        in.zone=[this,&detour](const control::RigModel& rig,const planning::ZoneRunnerInput& input) {
            zone.set_model(rig);
            auto result=zone.step(input);
            if(result.call!=planning::ZoneCall::None || result.drive)
                detour={{"call",planning::to_string(result.call)},{"barrier_stop",input.barrier_stop},
                        {"trajectory_ready",result.drive.has_value()}};
            // bag에는 작업자 완료 시각이 없다. 다음 tick에서 결과를 받을 수 있게 여기서 기다린다.
            zone.wait_for_pending();
            return result;
        };
        in.speed=r.at("v");in.acceleration=r.at("a");in.engine_rpm=r.at("rpm");
        in.ego_x=r.at("x");in.ego_y=r.at("y");in.ego_z=r.at("z");in.ego_yaw=r.at("yaw");
        in.gear=r.at("gear");in.gear_known=true;in.displayed_gear=r.at("display").get<int>();
        in.parking_brake=r.at("parking").get<bool>();in.air_pressure_psi=r.at("air");
        if(r.at("limit").is_number()) in.speed_limit=r.at("limit");
        in.throttle_applied=r.at("gas");in.brake_applied=r.at("pedal");in.retarder_applied=r.at("retarder");
        in.steering_applied=r.at("applied");in.actuation_valid=true;
        in.steering_manual=r.at("sm");in.throttle_manual=r.at("tm");in.brake_manual=r.at("bm");
        const bool left=r.at("left"),right=r.at("right");
        in.lever=left && right?2:left?-1:right?1:0;
        if(t-signal_time<=1) in.wanted_signal=signal;
        in.activate_requests=activate;
        std::map<uint32_t,bool> grounded;
        std::map<uint32_t,double> lift;
        for(uint32_t i=0;i<r.at("ground").size();++i) grounded[i]=r.at("ground").at(i);
        for(uint32_t i=0;i<r.at("lift").size();++i) lift[i]=r.at("lift").at(i);
        in.axles=kinematic_axles(axles.wheels,grounded);
        in.rig=control::truck_rig({axles},grounded,lift,NAN);
        in.trailer=r.at("trailer");in.hitch=r.at("hitch");
        const auto& job=r.at("job");
        in.mass_prior_kg=acc_mass_prior(in.trailer?0.:INFINITY,AccCargo{job.at("active"),job.at("loaded"),job.at("kg"),job.at("unit")}).kg;
        const int64_t ns=r.at("sent"),capture=r.at("capture"),started=r.at("start");
        if(epoch!=r.at("epoch").get<int>()) {
            epoch=r.at("epoch");previous=started;
            // gt_drive_node는 무장 확인을 기다리기 전에 차로를 찾는다.
            const auto pose=r.value("engage",std::array<double,3>{in.ego_x,in.ego_y,in.ego_yaw});
            std::tie(core.lane,core.lane_side)=lanes.find(pose[0]+in.axles.rear_x*std::cos(pose[2]),
                pose[1]+in.axles.rear_x*std::sin(pose[2]),pose[2],core.lane_problem);
            core.begin();
        }
        in.now=control::DriveInput::Clock::time_point(std::chrono::duration_cast<control::DriveInput::Clock::duration>(std::chrono::nanoseconds(ns)));
        // 당시 drive_speed는 주기 시작 시각으로 ACC를 호출하고 송신 직전에 정책 나이를 계산했다.
        in.t=double(capture-started)*1e-9;in.dt=double(capture-previous)*1e-9;previous=capture;
        auto o=core.tick(in);
        if(o.zone_ended) zone.detour_ended(*o.zone_ended);
        const auto& u=o.command;
        auto& prediction=o.debug.prediction;
        if(prediction.is_object()) prediction.erase("cost_ms");
        return {{"seq",r.at("seq")},{"why",neural::why_name(o.why)},{"policy",o.debug.neural},
                {"joined",o.direct_target},{"request",o.request},{"lane",core.lane?core.lane->path_id:0},
                {"vehicle",o.debug.vehicle_id.value_or(0)},{"vehicle_gap",o.debug.vehicle_gap},
                {"lead",drive_debug::lead_name(o.debug.lead)},{"gap",o.lead.valid?o.lead.gap_m:NAN},
                {"plan",o.junction.plan},{"prediction",prediction},{"progress",o.debug.provider_s},
                {"set",o.pilot.mps},{"mode",o.acc.mode},{"a_des",o.acc.a_des_mps2},{"grade",o.grade},
                {"steer",u.steering},{"throttle",u.throttle},{"brake",u.brake},{"ret",u.retarder_step},{"motor",u.engine_brake},
                {"zone",o.debug.zone_hold_m},{"detour",detour},{"obstacle",core.stop_points.active() && core.stop_points.stop().reason==stop_reason::obstacle},
                {"release",o.release},{"marker",answer},{"delivery_diff",r.at("delivered")!=r.at("logged")}};
    }
};
} // namespace

int main(int argc,char** argv) try {
    const bool historical=argc==6 && std::string(argv[5])=="--pre-546c216";
    if(argc!=5 && !historical) throw std::runtime_error("drive_replay input scratch output logged|delivered [--pre-546c216]");
    std::ifstream input(fs::path(argv[1])/"drive.jsonl");
    if(!input) throw std::runtime_error("관측 파일을 열 수 없습니다");
    if(!fs::create_directory(argv[2])) throw std::runtime_error("차로 스냅샷에는 새 폴더가 필요합니다");
    Replay replay(argv[1],argv[2]);
    std::ofstream output(argv[3],std::ios::binary);
    output.exceptions(std::ios::badbit|std::ios::failbit);
    std::string line;
    while(std::getline(input,line)) {
        const auto event=Json::parse(line);
        const auto type=event.at(0).get<std::string>();
        if(type=="tick") output<<replay.tick(event.at(1),event.at(2),argv[4],historical).dump()<<'\n';
        else replay.update(type,event.at(1),event.at(2));
    }
    output.close();
    return 0;
} catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
