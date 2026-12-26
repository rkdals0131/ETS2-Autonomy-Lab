#pragma once
#include "city/city_sim.hpp"
#include "policy_observation.hpp"
#include <atomic>
#include <condition_variable>
#include <functional>
#include <thread>
#include <mutex>
#include <vector>

namespace city {

// 실행 중에는 호출 스레드가 요청·결과 버퍼를 소유하고 작업자는 각자 다른 슬롯만 쓴다.
// 같은 풀의 C API 호출은 한 스레드에서 순서대로 마친다.
class Workers {
    std::mutex mutex_;
    std::condition_variable ready_,done_;
    size_t generation_=0,complete_=0;
    std::atomic<size_t> next_{};
    size_t count_=0;
    bool stop_=false;
    std::exception_ptr failure_;
    std::function<void(size_t)> job_;
    std::vector<std::thread> threads_;
    void worker();
    void stop();
public:
    explicit Workers(int count);
    ~Workers();
    void run(size_t count,std::function<void(size_t)> job);
};

struct Action {
    const float* trajectory;
    const float* controls;
    int steps;
    int lever,intent;
    bool all_zero;
};

struct Slot {
    std::shared_ptr<const CityConfig> config;
    std::shared_ptr<const Graph> graph;
    std::shared_ptr<CitySim> sim;
    std::shared_ptr<policy_observation::History> observation;
    bool safety_limits=false,finished=false,branch=false,assertive=false;
    int lever=0,intent=0;
    std::string branch_out;
    double branch_duration=0;
    void start();
    void advance();
    void submit(const Action& action);
};

struct Pool {
    std::string error,diagnostic;
    std::vector<Slot> slots;
    std::vector<std::shared_ptr<CitySim>> previous;
    std::vector<int> waiting;
    Workers workers;
    explicit Pool(int n,int threads):slots(n),previous(n),workers(threads) {}
    void configure(int index,int argc,const char* const* argv,bool safety_limits);
    void snapshot_copy(int source,int target);
    void detach();
    void step(const uint8_t* active);
    void submit(int steps,const float* traj,const float* controls,const int32_t* levers,const uint8_t* all_zero,const int32_t* intent);
};

template<class F> int call(Pool* pool,F fn) {
    if(!pool) return -1;
    try {fn();return 0;}
    catch(const std::exception& e) {pool->error=e.what();return -1;}
}

} // namespace city
