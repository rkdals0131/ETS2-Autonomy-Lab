// sim_city: one closed loop episode of the city simulator (README section on the city simulator).
//   sim_city --graph <C1 lane graph> [--junctions <provider --dump-junction JSON>] [--signals <plans>]
//            --provider <map_lane_provider.dll> --game <game folder> [--dotnet <dotnet.exe>]
//            --out <folder> [--seconds 900] [--seed 1] [--start x,y,heading_deg] [--goal x,y]
//            [--start-base x,y,yaw_deg,steering_applied[,hitch_deg]] [--start-limit-kmh km/h] [--speed-offset-percent 10]
//            [--start-speed 30] [--start-offset-m 0] [--set-speed 60] [--density 10] [--spawn-route 420] [--spawn-branch 180] [--no-traffic]
//            [--closed-tolls [--manual-toll-delay-s 4]]
//            [--no-samples] [--no-goal] [--ai-speed 50|map] [--ai-style normal|yielding|assertive|mixed]
//            [--recorded-traffic <python/bag_replay.py's traffic.json> (with --no-traffic: the recorded vehicles and speed limits)]
//            [--traffic-window entry_m,exit_m] [--virtual-lead-range 0 (> 0: also drop the virtual leads beyond it)]
//            [--yield-intent off|shadow|on (the AI's exit intent in the junction yield)] [--intent-match auto|uid|position] [--intent-no-uid]
//            [--planner-debug] [--complete-prefabs (the dump's curves the strip left out, e.g. a roundabout's exits)]
//            [--rig solo|solo-lowered|single|single-lowered] [--mass-kg kg] [--start-gear SDK] [--actuation-delay-ms 0] [--policy-latency-ms 0]
//            [--policy-service-us <JSON array of measured worker times>]
//            [--lateral drive|snap (drive_speed's lateral chain on the measured plant, the default; snap: the drive
//             axle on the lane)] [--junction-paths (drive_speed's wide turns)] [--overtake confirm|auto]
//            [--lane-departure-s 1] [--max-standing-s 0 (> 0 ends the episode standing that long)] [--sample-every 0.5] [--future-step 0.1] [--future-s 8] [--past-step 0.5] [--past-s 1]
//            [--route-ahead 120] [--lane-radius 80] [--object-radius 80]
//             --traj-policy 사용 시 관측 범위의 기본값은 planning/neural_scene.hpp의 policy_settings를 따른다.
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
//            [--traj-policy "<command line>"] [--direct-control]
//            [--ets2-parity] [--no-driver-taps] (직접 제어의 명령 경로는 CityConfig::direct_control 참조)
// Writes <out>/metrics.json, episode.jsonl (for python/city_render.py), decisions.jsonl, samples.jsonl (contract
// C7 v2) with samples.meta.json and the provider's lane files under <out>/work.
#include "city/city_sim.hpp"
#include <iomanip>
#include <iostream>

int main(int argc,char** argv) {
    try {
        const auto cfg=city::parse_options(argc-1,argv+1);
        const auto rig=cfg.trailer?(cfg.tag_down?"single-lowered":"single"):(cfg.tag_down?"solo-lowered":"solo");
        city::CitySim sim(cfg);
        std::cout<<"제어 "<<cfg.control_mode()<<" / 주기 "<<cfg.sample_every_s<<" s / 정책 지연 ";
        if(cfg.policy_service_ns) std::cout<<"처리 시간 "<<cfg.policy_service_ns->size()<<"건";
        else std::cout<<cfg.policy_latency_ms<<" ms";
        std::cout<<" / 명령 지연 "<<cfg.actuation_delay_ms<<" ms / 차량 "<<rig<<" / 운전자 가속 입력 꺼짐"<<std::endl;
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
                 <<m.red_violations<<" red crossings, "<<m.stack_resumes<<" stack resumes, "<<m.launch_blocks<<" launch blocks, "<<m.acc_emergencies<<" ACC emergencies; "<<m.wall_s<<" s wall, "<<m.realtime_factor()<<"x real time"<<std::endl;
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
