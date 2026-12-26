#include "city/vector_pool.hpp"
#include "city/live_map.hpp"
#include <algorithm>
#include <stdexcept>
#include <filesystem>
#include <map>

namespace city {
Workers::Workers(int count) {
    try {
        for(int i=0;i<count;++i) threads_.emplace_back([this]{worker();});
    } catch(...) {stop();throw;}
}
Workers::~Workers() {stop();}
void Workers::stop() {
    {std::lock_guard lock(mutex_);stop_=true;}
    ready_.notify_all();
    for(auto& t:threads_) t.join();
}
void Workers::worker() {
    std::unique_lock lock(mutex_);
    for(size_t prev=0;;) {
        ready_.wait(lock,[&]{return stop_ || generation_!=prev;});
        if(stop_) return;
        prev=generation_;
        lock.unlock();
        try {
            for(;;) {
                const auto i=next_.fetch_add(1,std::memory_order_relaxed);
                if(i>=count_) break;
                job_(i);
            }
        } catch(...) {
            std::lock_guard guard(mutex_);
            if(!failure_) failure_=std::current_exception();
        }
        lock.lock();
        if(++complete_==threads_.size()) done_.notify_one();
    }
}
void Workers::run(size_t count,std::function<void(size_t)> job) {
    if(count<=1 || threads_.empty()) {
        for(size_t i=0;i<count;++i) job(i);
        return;
    }
    std::unique_lock lock(mutex_);
    failure_=nullptr;job_=std::move(job);next_=complete_=0;count_=count;++generation_;
    ready_.notify_all();
    done_.wait(lock,[&]{return complete_==threads_.size();});
    job_={};
    if(failure_) std::rethrow_exception(failure_);
}

void Slot::start() {
    auto map=config->static_lane_file.empty()?native_lanes(config->game_dir,config->route_file):nullptr;
    observation=std::make_shared<policy_observation::History>();
    sim=std::make_shared<CitySim>(*config,graph,std::move(map));
    sim->reset();
}

void Slot::advance() {
    if(!graph || finished) return;
    if(!sim) start();
    while(!sim->requested() && !sim->done()) sim->step();
    // 종료 프레임이 장면 시각과 겹치면 단건 실행기처럼 마지막 응답도 받는다.
    if(!sim->requested()) {sim->finish();finished=true;}
}

void Slot::submit(const Action& action) {
    // PolicyDriver의 tracking_answer와 같은 0.2초 격자와 마지막 조향점.
    // 문자열 직렬화 없이 기존 PolicyClock과 정책 수신기를 그대로 거친다.
    using Json=nlohmann::json;
    const double v=sim->requested()->data.at("ego").at("v");
    Json path={{-.2,-std::max(.5,.2*v),0.,0.,v},{0.,0.,0.,0.,v}};
    Json steer=Json::array(),accel=Json::array();
    for(int i=0;i<action.steps;++i) {
        const auto* p=&action.trajectory[4*i];
        if(i%2) path.push_back({(i+1)*.1,p[0],p[1],p[2],p[3]});
        steer.push_back(action.controls[2*i]);
        accel.push_back(action.controls[2*i+1]);
    }
    steer.push_back(action.controls[2*(action.steps-1)]);
    Json reply={{"branch",safety_limits?"neural-limited":"neural-only"},{"lever",action.lever},
        {"traj",std::move(path)},{"controls",{{"dt",.1},{"steer",std::move(steer)},{"accel",std::move(accel)}}}};
    if(action.all_zero) reply["all_zero"]=true;
    observation->remember(sim->requested()->data,reply.at("traj"),reply.at("controls").at("accel"));
    sim->submit(std::move(reply));
    lever=action.lever;intent=action.intent;
}

void Pool::snapshot_copy(int source,int target) {
    if(source==target) throw std::invalid_argument("분기에는 별도의 대상 슬롯이 필요합니다.");
    const auto& src=slots.at(source);
    if(!src.sim || src.finished) throw std::logic_error("실행 중인 슬롯이 필요합니다.");
    auto& dst=slots.at(target);
    // 다른 지도의 슬롯을 덮어써도 이전 차체·지도 해제는 첫 쓰기에서 한다.
    // 행동 트리 재사용 가능 여부는 CitySim::fork에서 판단한다.
    if(!dst.branch && dst.sim.use_count()==1)
        previous[target]=std::move(dst.sim);
    dst=src;
    dst.branch=true;
    dst.branch_out.clear();
    dst.branch_duration=0;
    waiting.clear();
}

// 공유 중인 상태를 쓰기 전에 분기 슬롯을 먼저 분리한다. 원본도 이 작업이
// 끝날 때까지 읽기 전용이다. 같은 상태를 여러 번 복제해도 행동 재생은 없다.
void Pool::detach() {
    std::vector<size_t> copies;
    for(size_t i=0;i<slots.size();++i) if(slots[i].branch) copies.push_back(i);
    workers.run(copies.size(),[&](size_t j) {
        auto& slot=slots[copies[j]];
        auto obs=std::make_shared<policy_observation::History>(*slot.observation);
        slot.sim=slot.sim->fork(std::move(previous[copies[j]]));
        if(slot.assertive) {
            slot.sim->traffic().make_assertive();
            slot.assertive=false;
        }
        slot.observation=std::move(obs);
        if(!slot.branch_out.empty()) slot.sim->record_branch(std::move(slot.branch_out),slot.branch_duration);
        slot.branch=false;
    });
}

// 여러 모델 풀이 같은 스트립을 쓰면 그래프의 수명만 공유한다.
// 마지막 슬롯이 사라지면 지도는 해제되고, 다음 요청에서는 파일을 새로 읽는다.
static std::shared_ptr<const Graph> shared_graph(const CityConfig& cfg) {
    namespace fs=std::filesystem;
    using Key=std::tuple<fs::path,fs::path,bool>;
    static std::mutex mutex;
    static std::map<Key,std::weak_ptr<const Graph>> graphs;
    const Key key{fs::absolute(cfg.graph_file).lexically_normal(),
                  cfg.junction_dump.empty()?fs::path{}:fs::absolute(cfg.junction_dump).lexically_normal(),cfg.complete_prefabs};
    std::lock_guard lock(mutex);
    std::erase_if(graphs,[](const auto& item){return item.second.expired();});
    auto& cached=graphs[key];
    if(auto graph=cached.lock()) return graph;
    auto graph=std::make_shared<const Graph>(Graph::load(cfg.graph_file,cfg.junction_dump,cfg.complete_prefabs));
    cached=graph;
    return graph;
}

void Pool::configure(int index,int argc,const char* const* argv,bool safety_limits) {
    auto& slot=slots.at(index);
    Slot next;
    next.config=std::make_shared<const CityConfig>(parse_options(argc,argv,true));
    const auto& cfg=*next.config;
    if(!cfg.direct_control || cfg.lateral!="drive") throw std::invalid_argument("배치 실행에는 직접 제어와 drive 모드가 필요합니다.");
    if(cfg.static_lane_file.empty() && cfg.game_dir.empty()) throw std::invalid_argument("지도 원본 폴더가 없습니다.");
    next.graph=shared_graph(cfg);
    next.safety_limits=safety_limits;
    previous[index].reset();
    slot=std::move(next);
    std::erase(waiting,index);
}

void Pool::step(const uint8_t* active) {
    // 응답을 기다리는 동안에는 읽기만 한다. 제출 직후의 분기는 전진 전에 분리한다.
    for(const auto& slot:slots) if(slot.branch && !slot.sim->requested()) {detach();break;}
    const auto enabled=[&](size_t i){return !active || active[i];};
    workers.run(slots.size(),[&](size_t i){if(enabled(i)) slots[i].advance();});
    waiting.clear();
    for(size_t i=0;i<slots.size();++i) if(enabled(i) && slots[i].sim && slots[i].sim->requested()) waiting.push_back(int(i));
}

void Pool::submit(int steps,const float* traj,const float* controls,const int32_t* levers,const uint8_t* all_zero,const int32_t* intent) {
    detach();
    workers.run(waiting.size(),[&](size_t i) {
        const bool zero=all_zero[i]!=0;
        Action a{traj+i*steps*4,controls+i*steps*2,steps,zero?0:levers[i],zero?0:intent[i],zero};
        slots[waiting[i]].submit(a);
    });
    waiting.clear();
}
} // namespace city
