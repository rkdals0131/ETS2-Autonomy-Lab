#include "city/signals.hpp"
#include <nlohmann/json.hpp>
#include <cmath>
#include <fstream>
#include <map>
#include <random>
#include <stdexcept>

namespace city {

void Signals::reset(const Graph& graph,uint64_t seed,const std::string& plans_file) {
    graph_=&graph;
    plans_.assign(graph.signals.size(),{});
    origin_.assign(graph.signals.size(),0);
    forced_.assign(graph.signals.size(),-1);
    for(size_t i=0;i<graph.signals.size();++i) {
        auto& p=plans_[i];
        // Recorded plans (2026-12-01 first drive, 54 lights): Minor 16/3/32 s, Major 24/3/24 s, both with
        // 1 s red-amber, cycle 52 s, Major offset 30 s (the most common pair).
        p.green=16;p.amber=3;p.red=32;p.red_amber=1;p.cycle=52;p.offset=0;
        if(graph.signals[i].type=="TrafficLightMajor") {p.green=24;p.amber=3;p.red=24;p.red_amber=1;p.cycle=52;p.offset=30;}
    }
    std::vector<double> origins(graph.signals.size(),NAN);
    if(!plans_file.empty()) {
        std::ifstream in(plans_file);
        if(!in) throw std::runtime_error("Cannot open signal plans "+plans_file);
        const auto data=nlohmann::json::parse(in);
        for(const auto& e:data.value("plans",nlohmann::json::array())) {
            const int k=graph.signal_index(parse_uid(e.value("prefab","")),uint32_t(e.value("semaphore",0)));
            if(k<0) continue;
            auto& p=plans_[size_t(k)];
            const auto num=[&](const char* key,double fallback) {return e.contains(key) && e.at(key).is_number()?e.at(key).get<double>():fallback;};
            SignalPlan q;
            q.green=num("green_s",p.green);q.amber=num("amber_s",p.amber);q.red=num("red_s",p.red);q.red_amber=num("red_amber_s",0);
            q.cycle=num("cycle_s",q.green+q.amber+q.red+q.red_amber);q.offset=num("offset_s",0);q.recorded=true;
            if(q.cycle>1 && std::isfinite(q.green+q.amber+q.red+q.red_amber+q.offset)) p=q;
            origins[size_t(k)]=num("origin_s",NAN);
        }
    }
    // One common time origin per prefab.
    std::mt19937_64 rng(seed*0x9E3779B97F4A7C15ull+0x51D);
    std::map<uint64_t,double> by_prefab;
    for(size_t i=0;i<graph.signals.size();++i) {
        const auto it=by_prefab.find(graph.signals[i].prefab);
        if(it!=by_prefab.end()) {origin_[i]=it->second;continue;}
        const double o=std::uniform_real_distribution<double>(0,1000)(rng);
        by_prefab[graph.signals[i].prefab]=o;origin_[i]=o;
    }
    for(size_t i=0;i<origins.size();++i) if(std::isfinite(origins[i])) origin_[i]=origins[i];
}

Signals::Now Signals::at(int k,double t) const {
    Now out;
    if(k<0 || k>=int(plans_.size())) return out;
    if(forced_[size_t(k)]>=0) {out.state=uint32_t(forced_[size_t(k)]);out.remaining=INFINITY;return out;}
    if(graph_->signals[size_t(k)].barrier) {out.state=BarrierOpen;out.remaining=NAN;return out;}
    const auto& p=plans_[size_t(k)];
    double pos=std::fmod(t+origin_[size_t(k)]+p.offset,p.cycle);
    if(pos<0) pos+=p.cycle;
    if(pos<p.green) {out.state=Green;out.remaining=p.green-pos;}
    else if(pos<p.green+p.amber) {out.state=AmberToRed;out.remaining=p.green+p.amber-pos;}
    else if(pos<p.green+p.amber+p.red) {out.state=Red;out.remaining=p.green+p.amber+p.red-pos;}
    else {out.state=RedAmber;out.remaining=p.cycle-pos;}
    return out;
}

void Signals::force(int k,int state) {if(k>=0 && k<int(forced_.size())) forced_[size_t(k)]=state;}

std::vector<planning::SemaphoreEntry> Signals::entries(double t,double x,double y,double radius) const {
    std::vector<planning::SemaphoreEntry> out;
    for(size_t i=0;i<plans_.size();++i) {
        const auto& key=graph_->signals[i];
        if(std::hypot(key.x-x,key.y-y)>radius) continue;
        const auto now=at(int(i),t);
        planning::SemaphoreEntry e;
        e.prefab_uid=key.prefab;e.number=key.number;e.kind=key.barrier?2:1;e.state=now.state;e.time_remaining_s=now.remaining;
        if(!key.barrier) {
            const auto& p=plans_[i];
            e.green_s=p.green;e.amber_s=p.amber;e.red_s=p.red;e.red_amber_s=p.red_amber;e.cycle_s=p.cycle;e.offset_s=p.offset;
        }
        e.x=key.x;e.y=key.y;
        out.push_back(e);
    }
    return out;
}

} // namespace city
