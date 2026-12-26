#pragma once
#include "control/drive_core.hpp"
#include "control/lane_source.hpp"
#include "record/map_files.hpp"
#include <atomic>
#include <thread>

namespace drive_speed {

// 지도 제공기는 파일을 통째로 교체한다. 디스크 접근과 파싱은 읽기 스레드에서
// 끝내고 제어 주기 동안에는 같은 차로, 제한속도, 교차로와 장면을 사용한다.
class RoadFiles final : public control::DriveMap {
    using Version=junction_turn::detail::FileVersion;
    struct Lane {
        nlohmann::json data;
        std::optional<LanePath> path;
        std::string error;
        std::vector<SpeedLimitEvent> limits;
        double start=NAN;
        std::vector<junction_turn::Span> spans;

        explicit Lane(nlohmann::json doc):data(std::move(doc)) {
            try {
                path=LanePath::of_data(data);
                if(auto it=data.find("events");it!=data.end()) {
                    limits=speed_limit_events(*it);
                    spans=junction_turn::span_events(*it);
                }
                if(auto it=data.find("speed_limit_mps");it!=data.end() && it->is_number() && it->get<double>()>=0)
                    start=it->get<double>();
            } catch(const std::exception& e) {path.reset();error=e.what();}
        }
    };
    struct Snapshot {
        std::array<std::shared_ptr<const Lane>,3> lanes;
        std::shared_ptr<const nlohmann::json> scene;
        long long scene_version=0;
    };
    const LaneSource files_;
    const std::string scene_file_;
    std::array<Version,4> versions_{};
    std::atomic<std::shared_ptr<const Snapshot>> latest_;
    std::shared_ptr<const Snapshot> frame_;
    std::shared_ptr<const Lane> kept_;
    std::jthread reader_;

    void refresh() {
        auto previous=latest_.load();
        auto next=previous?*previous:Snapshot{};
        bool changed=!previous;
        for(int i=0;i<4;++i) {
            const auto name=i==3?scene_file_:files_.file(i-1);
            const auto version=junction_turn::detail::file_version(name);
            if(version.same(versions_[i]) || (!version.known && !versions_[i].known)) continue;
            nlohmann::json data;
            if(version.known) {
                std::string text;
                if(!map_files::read_shared(name,text) || !version.same(junction_turn::detail::file_version(name))) continue;
                data=nlohmann::json::parse(text,nullptr,false);
                if(data.is_discarded() && i==3) continue; // SceneSource retains the last parse.
            }
            if(i==3) {
                next.scene=version.known?std::make_shared<const nlohmann::json>(std::move(data)):nullptr;
                ++next.scene_version;
            } else next.lanes[i]=version.known?std::make_shared<const Lane>(std::move(data)):nullptr;
            versions_[i]=version;changed=true;
        }
        if(changed) latest_.store(std::make_shared<const Snapshot>(std::move(next)));
    }
    const Lane& lane(int side) const {
        const auto& f=frame_->lanes.at(size_t(side+1));
        if(!f) throw std::runtime_error("Cannot open lane file "+files_.file(side));
        if(!f->path) throw std::runtime_error(f->error);
        return *f;
    }
    // 제공기가 다음 경로로 넘어가도 현재 타는 경로의 예고만 유지한다.
    const Lane* events(int side,long long id) {
        const auto& f=frame_->lanes.at(size_t(side+1));
        if(f && f->path && f->path->path_id==id) kept_=f;
        return kept_ && kept_->path->path_id==id?kept_.get():nullptr;
    }
public:
    explicit RoadFiles(const std::string& path):files_(path),scene_file_(junction_turn::scene_file(path)) {
        refresh();
        begin_frame();
        if(path.empty()) return;
        reader_=std::jthread([this](std::stop_token stop) {
            while(!stop.stop_requested()) {
                // map_files와 같은 10 Hz로 제공기의 변경을 확인한다.
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                if(!stop.stop_requested()) refresh();
            }
        });
    }
    void begin_frame() {frame_=latest_.load();}
    std::unique_ptr<LanePath> load(int side) override {return std::make_unique<LanePath>(*lane(side).path);}
    void extend(LanePath& path,int side) override {path.extend_data(lane(side).data);}
    void limits(int side,long long id,std::vector<SpeedLimitEvent>& out,double& start) override {
        if(const auto* f=events(side,id)) {out=f->limits;start=f->start;}
        else {out.clear();start=NAN;}
    }
    std::vector<junction_turn::Span> spans(int side,long long id) override {
        if(const auto* f=events(side,id)) return f->spans;
        return {};
    }
    junction_turn::Scene scene() override {
        return frame_->scene?junction_turn::Scene{frame_->scene.get(),frame_->scene_version}:junction_turn::Scene{};
    }
};

} // namespace drive_speed
