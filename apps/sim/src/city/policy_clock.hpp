#pragma once
#include <nlohmann/json.hpp>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace city {

// 실행 중인 추론과 다음 장면 한 개만 유지한다. 시각 단위는 가상 나노초다.
class PolicyClock {
public:
    struct Scene {int64_t stamp; nlohmann::json data;};
    struct Answer {int64_t stamp,ready; nlohmann::json pose,reply;double speed;};
    int64_t latency=0;
    // Branches share the recording but advance independently. A superseded
    // scene has not run on the worker and consumes no service time.
    std::shared_ptr<const std::vector<int64_t>> service_ns;
    size_t consumed=0;
    int dropped=0;

    void offer(Scene scene) {
        if(pending_) ++dropped;
        // 분기 시 제출 대기 중인 동일 장면은 공유하되 대기열의 진행은 독립적이다.
        pending_=std::make_shared<const Scene>(std::move(scene));
    }

    // 추론 시작과 응답 제출 사이에 다른 환경도 같은 시각까지 전진할 수 있다.
    const Scene* request() const {return started_.get();}

    void submit(nlohmann::json reply) {
        const auto& s=*request();
        const auto start=std::max(free_at_,s.stamp);
        if(service_ns && consumed>=service_ns->size())
            throw std::runtime_error("Policy service time recording ended before the episode");
        const int64_t duration=service_ns?(*service_ns)[consumed]:latency;
        if(start>INT64_MAX-duration) throw std::overflow_error("Policy response time overflow");
        running_=Answer{s.stamp,start+duration,s.data.at("pose"),std::move(reply),s.data.at("ego").at("v")};
        if(service_ns) ++consumed;
        started_.reset();
    }

    template<class Deliver>
    void deliver_ready(int64_t now,Deliver deliver) {
        if(running_) {
            if(running_->ready>now) return;
            free_at_=running_->ready;
            deliver(std::move(*running_));
            running_.reset();
        }
        // 이 시각에 추론을 시작할 장면은 이미 결정됐다. 배치 응답을 기다리는 동안
        // 같은 프레임에 발행되는 새 장면은 다음 대기 슬롯에만 넣는다.
        if(!started_) started_=std::move(pending_);
    }

    template<class Solve,class Deliver>
    void advance(int64_t now,Solve solve,Deliver deliver) {
        deliver_ready(now,deliver);
        if(const auto* s=request()) {
            submit(solve(s->data));
            deliver_ready(now,deliver);
        }
    }
private:
    int64_t free_at_=0;
    std::shared_ptr<const Scene> pending_,started_;
    std::optional<Answer> running_;
};
} // namespace city
