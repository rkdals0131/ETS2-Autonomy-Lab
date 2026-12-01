// sim_city: one closed loop episode of the city simulator (P3-3a, README section on the city simulator).
//   sim_city --graph <C1 lane graph> [--junctions <provider --dump-junction JSON>] [--signals <plans>]
//            --provider <map_lane_provider.dll> --game <game folder> [--dotnet <dotnet.exe>]
//            --out <folder> [--seconds 900] [--seed 1] [--start x,y,heading_deg] [--goal x,y]
//            [--set-speed 60] [--density 10] [--spawn-route 420] [--spawn-branch 180] [--no-traffic]
//            [--no-samples] [--no-goal] [--ai-speed 50] [--virtual-lead-range 0 (> 0: also drop the virtual leads beyond it, the P3-3a workaround)]
//            [--yield-intent off|shadow|on (the AI's exit intent in the junction yield, P1-17)] [--intent-match auto|uid|position] [--intent-no-uid]
//            [--planner-debug] [--complete-prefabs (the dump's curves the strip left out, e.g. a roundabout's exits)]
// Writes <out>/metrics.json, episode.jsonl (for python/city_render.py), decisions.jsonl, samples.jsonl
// and the provider's lane files under <out>/work.
#include "city/city_sim.hpp"
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace {
std::vector<double> numbers(const std::string& text) {
    std::vector<double> out;std::stringstream s(text);std::string part;
    while(std::getline(s,part,',')) out.push_back(std::stod(part));
    return out;
}
} // namespace

int main(int argc,char** argv) {
    try {
        city::CityConfig cfg;
        std::map<std::string,std::string> opt;
        for(int i=1;i<argc;++i) {
            std::string a=argv[i];
            if(a.rfind("--",0)!=0) throw std::runtime_error("Unexpected argument "+a);
            static const std::vector<std::string> flags{"--no-traffic","--no-samples","--no-goal","--no-taps","--intent-no-uid","--planner-debug","--complete-prefabs"};
            if(std::find(flags.begin(),flags.end(),a)!=flags.end()) {opt[a]="1";continue;}
            if(i+1>=argc) throw std::runtime_error("Missing value for "+a);
            opt[a]=argv[++i];
        }
        const auto get=[&](const char* k,const std::string& fallback="") {auto it=opt.find(k);return it==opt.end()?fallback:it->second;};
        cfg.graph_file=get("--graph");
        if(cfg.graph_file.empty()) throw std::runtime_error("--graph <lane graph file> is required");
        cfg.junction_dump=get("--junctions");cfg.signal_plans=get("--signals");
        std::string game_env;
#ifdef _WIN32
        {char* value=nullptr;size_t size=0;if(_dupenv_s(&value,&size,"ETS2_DIR")==0 && value) {game_env=value;free(value);}}
#else
        if(const char* value=std::getenv("ETS2_DIR")) game_env=value;
#endif
        cfg.provider_dll=get("--provider");cfg.game_dir=get("--game",game_env);
        cfg.dotnet=get("--dotnet","research/tools/dotnet10/dotnet.exe");
        cfg.static_lane_file=get("--lane-file");cfg.route_file=get("--route");
        cfg.out_dir=get("--out");
        if(cfg.out_dir.empty()) throw std::runtime_error("--out <folder> is required");
        cfg.work_dir=(std::filesystem::path(cfg.out_dir)/"work").string();
        cfg.episode_s=std::stod(get("--seconds","900"));
        cfg.seed=std::stoull(get("--seed","1"));
        cfg.set_speed_kmh=std::stod(get("--set-speed","60"));
        cfg.start_speed_kmh=std::stod(get("--start-speed","30"));
        if(opt.count("--start")) {const auto v=numbers(opt["--start"]);cfg.start_x=v.at(0);cfg.start_y=v.at(1);if(v.size()>2) cfg.start_heading_deg=v[2];}
        if(opt.count("--goal")) {const auto v=numbers(opt["--goal"]);cfg.goal_x=v.at(0);cfg.goal_y=v.at(1);}
        cfg.goal_back_m=std::stod(get("--goal-back","60"));
        cfg.traffic=!opt.count("--no-traffic");cfg.samples=!opt.count("--no-samples");cfg.route_goal=!opt.count("--no-goal");cfg.driver_taps=!opt.count("--no-taps");
        cfg.traffic_params.density_per_km=std::stod(get("--density","10"));
        cfg.traffic_params.spawn_per_hour_route=std::stod(get("--spawn-route","420"));
        cfg.traffic_params.spawn_per_hour_branch=std::stod(get("--spawn-branch","180"));
        cfg.traffic_params.speed_limit_kmh=std::stod(get("--ai-speed","50"));
        cfg.log_radius_m=std::stod(get("--log-radius","160"));
        cfg.virtual_lead_range_m=std::stod(get("--virtual-lead-range","0"));
        cfg.yield_intent=get("--yield-intent","off");cfg.intent_match=get("--intent-match","auto");cfg.intent_uid=!opt.count("--intent-no-uid");
        cfg.planner_debug=opt.count("--planner-debug")>0;cfg.complete_prefabs=opt.count("--complete-prefabs")>0;
        // The provider runs as a child process: absolute paths.
        for(auto* path:{&cfg.dotnet,&cfg.provider_dll,&cfg.route_file,&cfg.work_dir})
            if(!path->empty()) *path=std::filesystem::absolute(*path).string();
        if(cfg.static_lane_file.empty() && (cfg.provider_dll.empty() || cfg.game_dir.empty()))
            throw std::runtime_error("--provider <map_lane_provider.dll> and --game <folder> are required (or --lane-file)");
        city::CitySim sim(cfg);
        std::cout<<"Graph: "<<sim.graph().lanes.size()<<" lanes, "<<sim.graph().conflicts.size()<<" conflicts ("<<sim.graph().dump_prefabs<<" prefabs from the dump, "
                 <<sim.graph().geometric_conflicts<<" geometric), "<<sim.graph().signals.size()<<" signals"<<std::endl;
        sim.reset();
        std::cout<<"Start: ("<<std::fixed<<std::setprecision(1)<<sim.ego().x<<", "<<sim.ego().y<<"), "<<sim.traffic().vehicles.size()<<" AI vehicles"<<std::defaultfloat<<std::endl;
        double next_print=0;
        while(sim.step()) {
            if(sim.time()>=next_print) {
                next_print+=30;
                const auto e=sim.ego();
                std::cout<<"t "<<std::setw(5)<<std::lround(sim.time())<<" s  "<<std::fixed<<std::setprecision(1)<<std::setw(5)<<e.v*3.6<<" km/h  dist "<<std::setw(6)<<sim.metrics().distance_m
                         <<" m  ai "<<sim.traffic().vehicles.size()<<"  "<<sim.decision()<<std::defaultfloat<<std::endl;
            }
        }
        sim.finish();
        const auto& m=sim.metrics();
        std::cout<<"End: "<<m.end_reason<<" at "<<std::fixed<<std::setprecision(1)<<m.sim_s<<" s, "<<m.distance_m<<" m, "<<m.stops.size()<<" stops, "<<m.collisions<<" collisions, "
                 <<m.red_violations<<" red crossings, "<<m.driver_taps<<" driver taps, "<<m.stack_resumes<<" stack resumes, "<<m.launch_blocks<<" launch blocks, "<<m.acc_emergencies<<" ACC emergencies; "<<m.wall_s<<" s wall, "<<m.realtime_factor()<<"x real time"<<std::endl;
        for(const auto& s:m.stops) std::cout<<"  stop t "<<s.t<<" s for "<<s.duration<<" s: "<<s.cause<<(s.detail.empty()?"":" - "+s.detail)<<std::endl;
        return 0;
    } catch(const std::exception& e) {
        std::cerr<<"sim_city: "<<e.what()<<std::endl;
        return 1;
    }
}
