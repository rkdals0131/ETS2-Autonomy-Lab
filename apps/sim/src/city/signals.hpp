#pragma once
// Traffic light plans of the city simulator (P3-3a). The game keeps each light's whole plan
// (docs/34, section on light plans): green, amber, red and red-amber lengths, the junction's cycle and the
// light's offset; the position in the cycle is (common time + offset) mod cycle, in the order green,
// amber, red, red-amber. Here:
//   - plans read from a recording (python/city_signal_plans.py: the semaphore topic's plan per key)
//     where the key was seen;
//   - otherwise by the semaphore type, the most common recorded pair (first drive, 2026-12-01, 54
//     lights; docs/34 measured the same at 04ba11321f870001 without the red-amber second): Minor green
//     16, amber 3, red 32, red-amber 1, offset 0; Major green 24, amber 3, red 24, red-amber 1, offset
//     30; cycle 52 s. The two never show green together and have 2-3 s of all red between them.
// Each prefab has its own common time origin, drawn from the seed (junctions are not coordinated).
// States are SemaphoreState's values (1 amber to red, 2 red, 4 amber to green, 8 green); barriers
// default to open (3). CitySim overrides the state of supported gates under --closed-tolls.
#include "city/graph.hpp"
#include "planning/world.hpp"
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace city {

struct SignalPlan {
    double green=16,amber=3,red=32,red_amber=0,cycle=51,offset=0;
    bool recorded=false;
};

class Signals {
public:
    enum State : uint32_t {AmberToRed=1,Red=2,RedAmber=4,Green=8,BarrierClosed=1,BarrierOpen=3};
    // plans_file: JSON {"plans": [{"prefab": hex, "semaphore": n, "green_s", "amber_s", "red_s",
    // "red_amber_s", "cycle_s", "offset_s"}]} or "" for the defaults. "origin_s" gives the common time at t=0.
    void reset(const Graph& graph,uint64_t seed,const std::string& plans_file="");
    struct Now {uint32_t state=Green;double remaining=0;};
    Now at(int signal,double t) const;
    // Force a state (tests): -1 back to the plan.
    void force(int signal,int state);
    // SemaphoreState entries (planning/world.hpp) of the signals within radius of (x, y) at t.
    std::vector<planning::SemaphoreEntry> entries(double t,double x,double y,double radius) const;
    const SignalPlan& plan(int signal) const {return plans_[size_t(signal)];}
    int recorded() const {int n=0;for(const auto& p:plans_) n+=p.recorded;return n;}
    // Red, red-amber (a stop) or amber that the given stop cannot make comfortably.
    static bool stop_state(uint32_t state) {return state==Red || state==RedAmber;}
private:
    const Graph* graph_=nullptr;
    std::vector<SignalPlan> plans_;
    std::vector<double> origin_;     // per signal: the common time origin of its prefab
    std::vector<int> forced_;
};

} // namespace city
