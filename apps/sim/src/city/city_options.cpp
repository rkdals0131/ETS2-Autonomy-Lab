#include "city/city_sim.hpp"
#include "planning/neural_scene.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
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

// 실행 파일과 DLL이 같은 명령행 설정을 해석한다.
city::CityConfig city::parse_options(int argc,const char* const* argv,bool batch) {
    city::CityConfig cfg;
    std::map<std::string,std::string> opt;
    for(int i=0;i<argc;++i) {
        std::string a=argv[i];
        if(a.rfind("--",0)!=0) throw std::runtime_error("Unexpected argument "+a);
        static const std::vector<std::string> flags{"--closed-tolls","--no-traffic","--no-near-grid","--no-samples","--no-goal","--no-taps","--no-driver-taps","--intent-no-uid","--planner-debug","--complete-prefabs","--junction-paths",
                                                    "--turn-conflicts","--junction-c9","--make-room","--ets2-parity","--direct-control"};
        if(std::find(flags.begin(),flags.end(),a)!=flags.end()) {opt[a]="1";continue;}
        if(i+1>=argc) throw std::runtime_error("Missing value for "+a);
        if(a=="--inject") {cfg.injections.push_back(city::parse_injection(argv[++i]));continue;}
        opt[a]=argv[++i];
    }
    if(batch) {
        if(opt.count("--traj-policy") || opt.count("--provider-pipe"))
            throw std::invalid_argument("배치 실행에서는 외부 정책이나 지도 파이프를 지정할 수 없습니다.");
        opt["--traj-policy"]="city_vec";
        opt["--no-samples"]="1";
        cfg.in_process=true;
    }
    // 외부 정책에는 단건 실행과 도시 풀 모두 실게임의 가상 시계를 적용한다.
    cfg.ets2_parity=opt.count("--ets2-parity") || opt.count("--traj-policy");
    if(cfg.ets2_parity) {
        opt["--direct-control"]="1";opt["--sample-every"]="0.1";
        opt["--policy-latency-ms"]="48";opt["--actuation-delay-ms"]="18";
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
    if(!batch && cfg.out_dir.empty()) throw std::runtime_error("--out <folder> is required");
    cfg.work_dir=(std::filesystem::path(cfg.out_dir)/"work").string();
    cfg.episode_s=std::stod(get("--seconds","900"));
    cfg.seed=std::stoull(get("--seed","1"));
    cfg.set_speed_kmh=std::stod(get("--set-speed","60"));
    if(opt.count("--speed-offset-percent")) {
        const double percent=std::stod(opt.at("--speed-offset-percent"));
        if(!(percent>=0 && percent<=50)) throw std::invalid_argument("--speed-offset-percent must be in [0,50]");
        cfg.speed_offset_percent=percent;
    }
    const auto rig=get("--rig","single");
    if(rig!="solo" && rig!="solo-lowered" && rig!="single" && rig!="single-lowered")
        throw std::runtime_error("--rig solo|solo-lowered|single|single-lowered");
    cfg.trailer=rig.starts_with("single");cfg.tag_down=rig.ends_with("-lowered");
    cfg.start_gear=std::stoi(get("--start-gear","0"));
    cfg.rig_mass_kg=std::stod(get("--mass-kg","0"));
    cfg.actuation_delay_ms=std::stod(get("--actuation-delay-ms","0"));
    cfg.policy_latency_ms=std::stod(get("--policy-latency-ms","0"));
    cfg.start_speed_kmh=std::stod(get("--start-speed","30"));
    if(opt.count("--start-limit-kmh")) {
        const double kmh=std::stod(opt.at("--start-limit-kmh"));
        if(!(kmh>0 && std::isfinite(kmh))) throw std::invalid_argument("--start-limit-kmh needs a positive limit");
        cfg.start_limit_kmh=kmh;
    }
    cfg.start_offset_m=std::stod(get("--start-offset-m","0"));
    if(opt.count("--start")) {const auto v=numbers(opt["--start"]);cfg.start_x=v.at(0);cfg.start_y=v.at(1);if(v.size()>2) cfg.start_heading_deg=v[2];}
    if(opt.count("--start-base")) {
        const auto v=numbers(opt.at("--start-base"));
        if(opt.count("--start") || opt.count("--start-offset-m") || get("--lateral","drive")!="drive")
            throw std::invalid_argument("--start-base needs lateral drive without --start or --start-offset-m");
        if((v.size()!=4 && v.size()!=5) || !std::all_of(v.begin(),v.end(),[](double n){return std::isfinite(n);}) || std::abs(v[3])>1)
            throw std::invalid_argument("--start-base expects x,y,yaw_deg,steering_applied[,hitch_deg] with steering in [-1,1]");
        if(v.size()==5) {
            if(!cfg.trailer || std::abs(v[4])>180) throw std::invalid_argument("hitch_deg needs a trailer and a signed angle in [-180,180]");
            cfg.start_hitch_deg=v[4];
        }
        cfg.start_x=v[0];cfg.start_y=v[1];cfg.start_heading_deg=v[2];cfg.start_applied=v[3];
    }
    if(opt.count("--goal")) {const auto v=numbers(opt["--goal"]);cfg.goal_x=v.at(0);cfg.goal_y=v.at(1);}
    cfg.goal_back_m=std::stod(get("--goal-back","60"));
    cfg.closed_tolls=opt.count("--closed-tolls");
    if(opt.count("--manual-toll-delay-s")) {
        cfg.manual_toll_delay_s=std::stod(opt.at("--manual-toll-delay-s"));
        if(!cfg.closed_tolls || !std::isfinite(cfg.manual_toll_delay_s) || cfg.manual_toll_delay_s<0)
            throw std::invalid_argument("--manual-toll-delay-s requires --closed-tolls and a nonnegative delay");
    }
    cfg.static_world=get("--static-world");
    // 도시 풀의 관측에는 격자가 없어 접촉만 본다.
    cfg.near_grid=!batch && !opt.count("--no-near-grid");
    cfg.recorded_traffic=get("--recorded-traffic");
    if(!cfg.recorded_traffic.empty() && (!opt.count("--no-traffic") || !cfg.injections.empty()))
        throw std::invalid_argument("--recorded-traffic needs --no-traffic and no --inject");
    cfg.traffic=!opt.count("--no-traffic");cfg.samples=!opt.count("--no-samples");cfg.route_goal=!opt.count("--no-goal");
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
        // A trajectory policy drives with the planner's neural policy child's reach, the samples with theirs.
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
    cfg.traj_policy=get("--traj-policy");cfg.direct_control=opt.count("--direct-control")>0;
    if(opt.count("--policy-service-us")) {
        const auto values=nlohmann::json::parse(opt.at("--policy-service-us"));
        if(cfg.traj_policy.empty() || !values.is_array() || values.empty())
            throw std::invalid_argument("--policy-service-us needs a trajectory policy and a nonempty JSON array");
        std::vector<int64_t> ns;
        ns.reserve(values.size());
        for(const auto& v:values) {
            if(!v.is_number_unsigned() || v.get<uint64_t>()>uint64_t(INT64_MAX/1000))
                throw std::invalid_argument("Policy service times must be nonnegative whole microseconds");
            ns.push_back(v.get<int64_t>()*1000);
        }
        cfg.policy_service_ns=std::make_shared<const std::vector<int64_t>>(std::move(ns));
        cfg.ets2_parity=false; // Retain the 10 Hz cadence and 18 ms command delay, mark the different timing.
    }
    // The provider runs as a child process: absolute paths.
    for(auto* path:{&cfg.dotnet,&cfg.provider_dll,&cfg.route_file,&cfg.work_dir})
        if(!path->empty()) *path=std::filesystem::absolute(*path).string();
    if(!batch && cfg.static_lane_file.empty() && cfg.provider_pipe.empty() && (cfg.provider_dll.empty() || cfg.game_dir.empty()))
        throw std::runtime_error("--provider <map_lane_provider.dll> and --game <folder> are required (or --lane-file, --provider-pipe)");
    return cfg;
}
