#pragma once
#include "control/drive_core.hpp"
#include "control/lane_source.hpp"

namespace control {

// 실제 지도 제공기와 오프라인 제공기의 동일한 파일 계약.
class DriveFiles final : public DriveMap {
public:
    explicit DriveFiles(const std::string& path):files_(path),scene_(junction_turn::scene_file(path)) {}
    std::unique_ptr<LanePath> load(int side) override {return files_.load(side);}
    void extend(junction_turn::Turns& turns,LanePath& lane,int side) override {turns.extend(lane,files_.file(side));}
    void limits(int side,long long id,std::vector<SpeedLimitEvent>& events,double& start) override {
        events=limits_.events(files_.file(side),id);
        start=limits_.start_limit(id);
    }
    std::vector<junction_turn::Span> spans(int side,long long id) override {return spans_.spans(files_.file(side),id);}
    junction_turn::Scene scene() override {return scene_.scene();}
private:
    ::LaneSource files_;
    SpeedLimitSource limits_;
    junction_turn::SpanSource spans_;
    junction_turn::SceneSource scene_;
};

} // namespace control
