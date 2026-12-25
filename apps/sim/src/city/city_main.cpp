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
