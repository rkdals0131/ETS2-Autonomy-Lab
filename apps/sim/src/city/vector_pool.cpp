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
    auto map=config.static_lane_file.empty()?native_lanes(config.game_dir,config.route_file):nullptr;
    sim=std::make_unique<CitySim>(config,graph,std::move(map));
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
    // V3Driver의 tracking_answer와 같은 0.2초 격자와 마지막 조향점.
    // 문자열 직렬화 없이 기존 PolicyClock과 정책 수신기를 그대로 거친다.
    using Json=nlohmann::json;
    const double v=sim->requested()->data.at("ego").at("v");
    Json path={{-.2,-std::max(.5,.2*v),0.,0.,v},{0.,0.,0.,0.,v}};
    Json steer=Json::array(),accel=Json::array();
    for(size_t i=0;i<80;++i) {
        const auto* p=&action.trajectory[4*i];
        if(i%2) path.push_back({(i+1)*.1,p[0],p[1],p[2],p[3]});
        steer.push_back(action.controls[2*i]);
        accel.push_back(action.controls[2*i+1]);
    }
    steer.push_back(action.controls[158]);
    Json reply={{"branch",hybrid?"v3-hybrid":"v3-raw"},{"lever",action.lever},
        {"traj",std::move(path)},{"controls",{{"dt",.1},{"steer",std::move(steer)},{"accel",std::move(accel)}}}};
    if(action.all_zero) reply["all_zero"]=true;
    observation.remember(sim->requested()->data,reply.at("traj"));
    sim->submit(std::move(reply));
    history.push_back(action);
}

void Slot::branch_from(const Slot& other) {
    if(!other.sim || other.finished) throw std::logic_error("실행 중인 슬롯이 필요합니다.");
    // 생성된 ACC·LCC 인스턴스와 행동 트리는 복사할 수 없다. 같은 시드와 이미 제출한
    // 행동으로 같은 시점까지 복원한다. 추론을 다시 하지 않으며 원본 로그도 건드리지 않는다.
    config=other.config;config.out_dir.clear();config.work_dir.clear();
    graph=other.graph;hybrid=other.hybrid;
    history.reserve(other.history.size());
    start();
    for(const auto& action:other.history) {
        advance();
        if(!sim->requested()) throw std::runtime_error("분기 복원 중 원본보다 일찍 종료됐습니다.");
        submit(action);
    }
    if(other.sim->requested()) advance();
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

void Pool::configure(int index,int argc,const char* const* argv,bool hybrid) {
    auto& slot=slots.at(index);
    Slot next;
    auto& cfg=next.config;
    cfg=parse_options(argc,argv,true);
    if(!cfg.direct_control || cfg.lateral!="drive") throw std::invalid_argument("배치 실행에는 직접 제어와 drive 모드가 필요합니다.");
    if(cfg.static_lane_file.empty() && cfg.game_dir.empty()) throw std::invalid_argument("지도 원본 폴더가 없습니다.");
    next.graph=shared_graph(cfg);
    next.hybrid=hybrid;
    slot=std::move(next);
    std::erase(waiting,index);
}

void Pool::step() {
    workers.run(slots.size(),[&](size_t i){slots[i].advance();});
    waiting.clear();
    for(size_t i=0;i<slots.size();++i) if(slots[i].sim && slots[i].sim->requested()) waiting.push_back(int(i));
}

void Pool::submit(const float* traj,const float* controls,const int32_t* levers,const uint8_t* all_zero,const int32_t* intent) {
    workers.run(waiting.size(),[&](size_t i) {
        Action a;
        std::copy_n(traj+i*320,320,a.trajectory.begin());
        std::copy_n(controls+i*160,160,a.controls.begin());
        a.all_zero=all_zero[i]!=0;
        a.lever=a.all_zero?0:levers[i];a.intent=a.all_zero?0:intent[i];
        slots[waiting[i]].submit(a);
    });
    waiting.clear();
}
} // namespace city
