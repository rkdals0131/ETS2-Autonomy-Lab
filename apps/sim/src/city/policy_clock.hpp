#pragma once
#include <nlohmann/json.hpp>
#include <cstdint>
#include <optional>
#include <utility>

namespace city {

// 실행 중인 추론과 다음 장면 한 개만 유지한다. 시각 단위는 가상 나노초다.
class PolicyClock {
public:
    struct Scene {int64_t stamp; nlohmann::json data;};
    struct Answer {int64_t stamp,ready; nlohmann::json pose,reply;double speed;};
    int64_t latency=0;
    int dropped=0;

    void offer(Scene scene) {
        if(pending_) ++dropped;
        pending_=std::move(scene);
    }

    template<class Solve,class Deliver>
    void advance(int64_t now,Solve solve,Deliver deliver) {
        while(true) {
            if(running_) {
                if(running_->ready>now) return;
                free_at_=running_->ready;
                deliver(std::move(*running_));
                running_.reset();
            }
            if(!pending_) return;
            auto& s=*pending_;
            const auto start=std::max(free_at_,s.stamp);
            running_=Answer{s.stamp,start+latency,s.data.at("pose"),solve(s.data),s.data.at("ego").at("v")};
            pending_.reset();
        }
    }
private:
    int64_t free_at_=0;
    std::optional<Scene> pending_;
    std::optional<Answer> running_;
};
} // namespace city
