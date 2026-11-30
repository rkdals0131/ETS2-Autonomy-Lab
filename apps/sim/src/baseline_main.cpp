// The baseline the learned policy is compared with: the real behavior tree (config/behavior.xml
// through planning/behavior.hpp, overtake policy auto) driving the simulator, with its metrics,
// and the simulation speed. Options:
//   --seeds 1,2,3   --scenario 0   --minutes 10   --tree <behavior.xml>
//   --policy bt|idm_mobil|keep|random   (idm_mobil: IDM+MOBIL through the action interface, keeps
//   right; keep: always keep lane; random: uniform over masked actions)
#include "sim.hpp"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <sstream>
#include <string>
#include <vector>

int main(int argc,char** argv) {
    std::vector<uint64_t> seeds{1,2,3};
    int scenario=0;double minutes=10;std::string tree,policy="bt";
    for(int i=1;i+1<argc;i+=2) {
        const std::string key=argv[i],value=argv[i+1];
        if(key=="--seeds") {seeds.clear();std::stringstream list(value);std::string item;while(std::getline(list,item,',')) seeds.push_back(std::stoull(item));}
        else if(key=="--scenario") scenario=std::stoi(value);
        else if(key=="--minutes") minutes=std::stod(value);
        else if(key=="--tree") tree=value;
        else if(key=="--policy") policy=value;
        else {std::fprintf(stderr,"unknown option %s\n",key.c_str());return 2;}
    }
    sim::Sim::Config config;
    config.policy=policy=="bt"?sim::Sim::Policy::BehaviorTree:policy=="idm_mobil"?sim::Sim::Policy::IdmMobil:sim::Sim::Policy::External;
    config.behavior_tree=tree;
    sim::Sim env(config);
    for(const auto& n:env.stubbed_nodes()) std::printf("note: tree node %s unknown to this build: a failing condition\n",n.c_str());
    std::printf("| policy | scenario | seed | lanes | minutes | distance km | mean km/h | lane changes (done) | out of right lane s | min TTC s | collisions | off-road | reward | decisions/s | control steps/s |\n");
    std::printf("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n");
    int failures=0;
    for(const auto seed:seeds) {
        auto s=sim::preset(scenario,seed);s.episode_s=minutes*60;
        env.reset(seed,s);
        std::mt19937_64 rng(seed);
        const auto start=std::chrono::steady_clock::now();
        while(!env.done()) {
            int action=sim::Keep;
            if(policy=="random") {
                std::vector<int> allowed;
                for(int a=0;a<sim::ActionCount;++a) if(env.mask()[size_t(a)]) allowed.push_back(a);
                action=allowed[std::uniform_int_distribution<size_t>(0,allowed.size()-1)(rng)];
            }
            env.step(action);
        }
        const double wall=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
        const auto& m=env.metrics();
        failures+=m.collisions>0 || m.offroad>0;
        std::printf("| %s | %d | %llu | %d | %.1f | %.2f | %.1f | %d (%d) | %.0f | %.2f | %d | %d | %.1f | %.0f | %.0f |\n",policy.c_str(),scenario,
                    (unsigned long long)seed,s.lanes,m.time_s/60,m.distance_m/1000,m.mean_speed()*3.6,m.lane_changes_started,m.lane_changes_done,
                    m.out_of_right_s,m.min_ttc_s,m.collisions,m.offroad,m.reward,m.decisions/wall,m.control_steps/wall);
    }
    return failures?1:0;
}
