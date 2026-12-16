// sim_city: one closed loop episode of the city simulator (README section on the city simulator).
//   sim_city --graph <C1 lane graph> [--junctions <provider --dump-junction JSON>] [--signals <plans>]
//            --provider <map_lane_provider.dll> --game <game folder> [--dotnet <dotnet.exe>]
//            --out <folder> [--seconds 900] [--seed 1] [--start x,y,heading_deg] [--goal x,y]
//            [--start-speed 30] [--start-offset-m 0] [--set-speed 60] [--density 10] [--spawn-route 420] [--spawn-branch 180] [--no-traffic]
//            [--no-samples] [--no-goal] [--ai-speed 50|map] [--ai-style normal|yielding|assertive|mixed]
//            [--traffic-window entry_m,exit_m] [--virtual-lead-range 0 (> 0: also drop the virtual leads beyond it)]
//            [--yield-intent off|shadow|on (the AI's exit intent in the junction yield)] [--intent-match auto|uid|position] [--intent-no-uid]
//            [--planner-debug] [--complete-prefabs (the dump's curves the strip left out, e.g. a roundabout's exits)]
//            [--rig solo|single|single-lowered] [--mass-kg kg] [--start-gear SDK] [--actuation-delay-ms 0] [--policy-latency-ms 0]
//            [--lateral drive|snap (drive_speed's lateral chain on the measured plant, the default; snap: the drive
//             axle on the lane)] [--junction-paths (drive_speed's wide turns)] [--overtake confirm|auto]
//            [--lane-departure-s 1] [--max-standing-s 0 (> 0 ends the episode standing that long)] [--sample-every 0.5] [--future-step 0.1] [--future-s 8] [--past-step 0.5] [--past-s 1]
//            [--route-ahead 120] [--lane-radius 80] [--object-radius 80] (the scenes' route line ahead, lanes and objects;
//             with --traj-policy 250, 150, 120: planning/mppi_scene.hpp policy_settings)
//            [--map-name <name> (samples.meta.json; default the graph file's stem)] [--commit <sha> (default git rev-parse HEAD)]
//            [--commit-dirty 0|1 (with --commit: the tree had changes to tracked files)]
//            [--provider-pipe <name> (a resident provider, map_lane_provider --follow --snapshot - --serve <name>, in place of a child)]
//            [--inject "<spec>" (repeatable: an AI vehicle put on the lanes at a set time, city_traffic.hpp Injection:
//             lane=<C1 id>;back=<m>|s=<m> or pos=<x>,<y>[,<heading_deg>]; at=<s> or near=<x>,<y>,<m>; delay=<s>; speed=<km/h>;
//             kind=car|van|bus; length=<m>; stand=1; name=<text>; it may drive no_vehicles roads)]
//            [--turn-conflicts (drive_speed's turn_conflicts)]
//            [--turn-predictor velocity|line|intent (drive_speed's turn_predictor; default L3's)]
//            [--junction-c9 (the planner's junction_c9: the junction entry on C9 and its speed cap)]
//            [--inside-yield-decel 3 (C9's inside_yield_decel_mps2, m/s^2; 0 off; default L3's)]
//            [--first-yield-decel 1 (C9's first_yield_decel_mps2, m/s^2; 0 off; default L3's)]
//            [--make-room (reverse along the driven path when the AI waits in front at a turn)]
//            [--ai-ego-timing game|s47 (the AI times the truck for right of way as game 1.62.3.3 times the player;
//             s47: as an AI vehicle)] [--ai-ego-far-m 5] [--ai-ego-accel 0.7] [--ai-ego-margin-s 2] [--ai-move-aside 1 (0: no move
//             aside for an oncoming truck)] [--ai-stop-short 1 (an AI hold stops short of the truck's path ahead; 0 at
//             its stop line)] [--ai-ego-force 1 (0: an AI waiting for the truck never gives up, as the game)]
//            [--ai-merge-headway-s 3] [--ai-ego-path-m 60] [--ai-short-decel 3] [--ai-short-clear 0.5] [--ai-short-parallel-deg 25] [--ai-short-pass 0] (city_traffic.hpp TrafficParams, README "AI 규칙" 9 and 10)
//            [--traj-policy "<command line>" (an external trajectory drives the truck, CityConfig::traj_policy)] [--traj-no-lever]
//            [--ets2-parity] [--no-driver-taps] [--direct-control (the answers' controls drive the truck, CityConfig::direct_control)]
// Writes <out>/metrics.json, episode.jsonl (for python/city_render.py), decisions.jsonl, samples.jsonl (contract
// C7 v2) with samples.meta.json and the provider's lane files under <out>/work.
#include "city/city_sim.hpp"
#include "planning/mppi_scene.hpp"
#include <algorithm>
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
            static const std::vector<std::string> flags{"--no-traffic","--no-samples","--no-goal","--no-taps","--no-driver-taps","--intent-no-uid","--planner-debug","--complete-prefabs","--junction-paths",
                                                        "--turn-conflicts","--junction-c9","--make-room","--traj-no-lever","--ets2-parity","--direct-control","--traj-yaw"};
            if(std::find(flags.begin(),flags.end(),a)!=flags.end()) {opt[a]="1";continue;}
            if(i+1>=argc) throw std::runtime_error("Missing value for "+a);
            if(a=="--inject") {cfg.injections.push_back(city::parse_injection(argv[++i]));continue;}
            opt[a]=argv[++i];
        }
        // 프리셋은 저장된 실험 계획의 예전 지연 설정과 궤적 추종 옵션보다 우선한다.
        cfg.ets2_parity=opt.count("--ets2-parity")>0;
        if(cfg.ets2_parity) {
            opt["--direct-control"]="1";opt["--sample-every"]="0.1";
            opt["--policy-latency-ms"]="48";opt["--actuation-delay-ms"]="18";
            opt["--no-driver-taps"]="1";opt.erase("--traj-yaw");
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
        const auto rig=get("--rig","single");
        if(rig!="solo" && rig!="single" && rig!="single-lowered") throw std::runtime_error("--rig solo|single|single-lowered");
        cfg.trailer=rig!="solo";cfg.tag_down=rig=="single-lowered";
        cfg.start_gear=std::stoi(get("--start-gear","0"));
        cfg.rig_mass_kg=std::stod(get("--mass-kg","0"));
        cfg.actuation_delay_ms=std::stod(get("--actuation-delay-ms","0"));
        cfg.policy_latency_ms=std::stod(get("--policy-latency-ms","0"));
        cfg.start_speed_kmh=std::stod(get("--start-speed","30"));
        cfg.start_offset_m=std::stod(get("--start-offset-m","0"));
        if(opt.count("--start")) {const auto v=numbers(opt["--start"]);cfg.start_x=v.at(0);cfg.start_y=v.at(1);if(v.size()>2) cfg.start_heading_deg=v[2];}
        if(opt.count("--goal")) {const auto v=numbers(opt["--goal"]);cfg.goal_x=v.at(0);cfg.goal_y=v.at(1);}
        cfg.goal_back_m=std::stod(get("--goal-back","60"));
        cfg.traffic=!opt.count("--no-traffic");cfg.samples=!opt.count("--no-samples");cfg.route_goal=!opt.count("--no-goal");cfg.driver_taps=!opt.count("--no-taps") && !opt.count("--no-driver-taps");
        cfg.traffic_params.density_per_km=std::stod(get("--density","10"));
        cfg.traffic_params.spawn_per_hour_route=std::stod(get("--spawn-route","420"));
        cfg.traffic_params.spawn_per_hour_branch=std::stod(get("--spawn-branch","180"));
        if(opt.count("--traffic-window")) {
            const auto r=numbers(opt["--traffic-window"]);
            if(r.size()!=2 || !(r[0]>cfg.traffic_params.spawn_clear_m && r[1]>=r[0] && std::isfinite(r[1])))
                throw std::runtime_error("--traffic-window requires spawn_clear_m < entry_m <= exit_m");
            cfg.traffic_params.entry_radius_m=r[0];
            cfg.traffic_params.exit_radius_m=r[1];
        }
        const auto style=get("--ai-style","normal");
        if(style!="normal" && style!="yielding" && style!="assertive" && style!="mixed")
            throw std::runtime_error("--ai-style requires normal, yielding, assertive or mixed");
        cfg.traffic_params.ai_style=style;
        const auto ai_speed=get("--ai-speed","50");
        if(ai_speed=="map") cfg.traffic_params.road_speed=true;
        else cfg.traffic_params.speed_limit_kmh=std::stod(ai_speed);
        cfg.log_radius_m=std::stod(get("--log-radius","160"));
        cfg.virtual_lead_range_m=std::stod(get("--virtual-lead-range","0"));
        cfg.yield_intent=get("--yield-intent","off");cfg.intent_match=get("--intent-match","auto");cfg.intent_uid=!opt.count("--intent-no-uid");
        cfg.planner_debug=opt.count("--planner-debug")>0;cfg.complete_prefabs=opt.count("--complete-prefabs")>0;
        cfg.lateral=get("--lateral","drive");cfg.junction_paths=opt.count("--junction-paths")>0;cfg.turn_conflicts=opt.count("--turn-conflicts")>0;cfg.overtake_policy=get("--overtake","confirm");
        cfg.lane_departure_s=std::stod(get("--lane-departure-s","1"));
        cfg.turn_predictor=get("--turn-predictor");cfg.junction_c9=opt.count("--junction-c9")>0;cfg.make_room=opt.count("--make-room")>0;if(opt.count("--inside-yield-decel")) cfg.inside_yield_decel=std::stod(opt.at("--inside-yield-decel"));
        if(opt.count("--first-yield-decel")) cfg.first_yield_decel=std::stod(opt.at("--first-yield-decel"));
        if(!cfg.turn_predictor.empty() && cfg.turn_predictor!="velocity" && cfg.turn_predictor!="line" && cfg.turn_predictor!="intent")
            throw std::runtime_error("--turn-predictor is velocity, line or intent");
        {
            auto& tp=cfg.traffic_params;
            const auto timing=get("--ai-ego-timing","game");
            if(timing!="game" && timing!="s47") throw std::runtime_error("--ai-ego-timing is game or s47");
            tp.ego_game_timing=timing=="game";
            tp.ego_far_m=std::stod(get("--ai-ego-far-m",std::to_string(tp.ego_far_m)));
            tp.ego_accel_mps2=std::stod(get("--ai-ego-accel",std::to_string(tp.ego_accel_mps2)));
            tp.ego_yield_margin_s=std::stod(get("--ai-ego-margin-s",std::to_string(tp.ego_yield_margin_s)));
            tp.ego_shift=std::stoi(get("--ai-move-aside",tp.ego_shift?"1":"0"))!=0;
            tp.stop_short=std::stoi(get("--ai-stop-short",tp.stop_short?"1":"0"))!=0;
            tp.ego_force=std::stoi(get("--ai-ego-force",tp.ego_force?"1":"0"))!=0;
            tp.merge_headway_s=std::stod(get("--ai-merge-headway-s",std::to_string(tp.merge_headway_s)));
            if(!(std::isfinite(tp.merge_headway_s) && tp.merge_headway_s>=0)) throw std::runtime_error("invalid --ai-merge-headway-s");
            tp.ego_path_m=std::stod(get("--ai-ego-path-m",std::to_string(tp.ego_path_m)));
            tp.short_decel_mps2=std::stod(get("--ai-short-decel",std::to_string(tp.short_decel_mps2)));
            tp.short_clear_m=std::stod(get("--ai-short-clear",std::to_string(tp.short_clear_m)));
            tp.short_parallel_deg=std::stod(get("--ai-short-parallel-deg",std::to_string(tp.short_parallel_deg)));
            tp.short_pass_m=std::stod(get("--ai-short-pass",std::to_string(tp.short_pass_m)));
        }
        cfg.max_standing_s=std::stod(get("--max-standing-s","0"));
        cfg.sample_every_s=std::stod(get("--sample-every",opt.count("--direct-control")?"0.1":"0.5"));cfg.sample_step_s=std::stod(get("--future-step","0.1"));cfg.sample_future_s=std::stod(get("--future-s","8"));
        cfg.sample_past_step_s=std::stod(get("--past-step","0.5"));
        {
            // A trajectory policy drives with the planner MPPI child's reach, the samples with theirs.
            const auto reach=opt.count("--traj-policy")?planning::scene::policy_settings():planning::scene::Settings{};
            cfg.sample_past_s=std::stod(get("--past-s",std::to_string(reach.past_s)));
            cfg.sample_junction_m=reach.junction_m;
            cfg.sample_route_ahead_m=std::stod(get("--route-ahead",std::to_string(reach.route_ahead_m)));
            cfg.sample_lane_radius_m=std::stod(get("--lane-radius",std::to_string(reach.lane_radius_m)));
            cfg.sample_radius_m=std::stod(get("--object-radius",std::to_string(reach.object_radius_m)));
        }
        if(!(cfg.sample_every_s>0) || !(cfg.sample_step_s>0) || !(cfg.sample_future_s>0) || !(cfg.sample_past_step_s>0) || !(cfg.sample_past_s>=0))
            throw std::runtime_error("sample spacings must be positive");
        cfg.map_name=get("--map-name");cfg.commit=get("--commit");cfg.commit_dirty=get("--commit-dirty","0")=="1";
        cfg.provider_pipe=get("--provider-pipe");
        cfg.traj_policy=get("--traj-policy");cfg.traj_lever=!opt.count("--traj-no-lever");cfg.direct_control=opt.count("--direct-control")>0;
        cfg.traj_yaw=opt.count("--traj-yaw")>0;
        // The provider runs as a child process: absolute paths.
        for(auto* path:{&cfg.dotnet,&cfg.provider_dll,&cfg.route_file,&cfg.work_dir})
            if(!path->empty()) *path=std::filesystem::absolute(*path).string();
        if(cfg.static_lane_file.empty() && cfg.provider_pipe.empty() && (cfg.provider_dll.empty() || cfg.game_dir.empty()))
            throw std::runtime_error("--provider <map_lane_provider.dll> and --game <folder> are required (or --lane-file, --provider-pipe)");
        city::CitySim sim(cfg);
        std::cout<<"제어 "<<cfg.control_mode()<<" / 주기 "<<cfg.sample_every_s<<" s / 정책 지연 "<<cfg.policy_latency_ms
                 <<" ms / 명령 지연 "<<cfg.actuation_delay_ms<<" ms / 차량 "<<rig<<" / 운전자 가속 입력 "
                 <<(cfg.driver_taps?"켜짐":"꺼짐")<<std::endl;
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
        {
            const auto& l=m.lateral;
            double sq=0,worst=0;for(const float v:l.error_m) {sq+=double(v)*v;worst=std::max(worst,double(v));}
            std::cout<<"Lateral ("<<cfg.lateral<<"): error rms "<<std::setprecision(3)<<(l.error_m.empty()?0:std::sqrt(sq/double(l.error_m.size())))<<" m, max "<<worst
                     <<" m; tractor out of lane max "<<l.tractor_out_max_m<<" m; trailer out of lane max "<<l.trailer_lane_junction_max_m<<" m in junctions, "<<l.trailer_lane_road_max_m
                     <<" m on roads, off every lane max "<<l.trailer_graph_max_m<<" m ("<<std::setprecision(1)<<l.trailer_graph_s<<" s over 0.3 m); lane changes "<<l.changes_started<<" started, "
                     <<l.changes_done<<" done, "<<l.changes_interrupted<<" interrupted; "<<m.samples_written<<" samples"<<std::endl;
        }
        for(const auto& s:m.stops) std::cout<<"  stop t "<<s.t<<" s for "<<s.duration<<" s: "<<s.cause<<(s.detail.empty()?"":" - "+s.detail)<<std::endl;
        std::cout<<"Time: graph load "<<std::setprecision(2)<<sim.graph_load_ms()/1000<<" s, reset "<<m.reset_ms/1000<<" s (provider start "<<m.provider_start_ms/1000
                 <<" s), loop "<<m.wall_s<<" s (control "<<m.control_ms/1000<<", traffic "<<m.traffic_ms/1000<<", planner "<<m.planner_ms/1000<<", provider "<<m.provider_ms/1000
                 <<", logs "<<m.log_ms/1000<<" of which scenes "<<m.scene_ms/1000<<" of which policy "<<m.policy_ms/1000<<", first call "<<m.policy_first_ms/1000
                 <<"), samples "<<m.samples_ms/1000<<" s"<<std::endl;
        return 0;
    } catch(const std::exception& e) {
        std::cerr<<"sim_city: "<<e.what()<<std::endl;
        return 1;
    }
}
