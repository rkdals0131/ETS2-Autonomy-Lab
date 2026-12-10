#pragma once
// Where the ego's lane files come from (P3-3a). The game stack's lane files are written by the map
// provider in follow mode from the truck's placement; the city simulator runs the same provider
// offline (--follow --snapshot -: one placement per stdin line, one status line back, the files
// written before the answer), as apps/replay does with recorded poses, so drive_speed's lane, the
// planner's events (traffic lights, junctions, conflicts, speed limits, stop signs) and the lanes
// beside come from the game's own code. StaticLaneSource serves files written once (tests).
#include "planning/line_process.hpp"
#include <cmath>
#include <memory>
#include <string>

namespace city {

using ::LineProcess;

class LaneSource {
public:
    virtual ~LaneSource()=default;
    // The truck at (x, y, z) heading yaw (ROS world) at t_s (s, the simulator's clock): the files may be
    // rewritten. Returns the provider's status line ("" for a static source).
    virtual std::string update(double x,double y,double z,double yaw,double t_s)=0;
    // The followed lane file; .left/.right/.route next to it as the provider names them.
    virtual std::string path_file() const=0;
};

class StaticLaneSource : public LaneSource {
public:
    explicit StaticLaneSource(std::string file):file_(std::move(file)) {}
    std::string update(double,double,double,double,double) override {return "";}
    std::string path_file() const override {return file_;}
private:
    std::string file_;
};

// The provider as a child process. dotnet: the .NET host; dll: map_lane_provider.dll; game: the
// game folder (archives read only); out_file: the lane file it writes; route_file: --route (empty:
// none); log_file: its stderr. pipe: a resident provider's pipe name (map_lane_provider --follow
// --snapshot - --serve <name>) used in place of a child; dotnet, dll and game are then unused.
class ProviderLaneSource : public LaneSource {
public:
    struct Options {
        std::string dotnet,dll,game,out_file,route_file,log_file,pipe;
        double distance_m=1000;
        double scene_radius_m=0;   // the provider's scene file (<out>.scene.json) radius; 0 none
    };
    explicit ProviderLaneSource(const Options& options);
    ~ProviderLaneSource() override;
    std::string update(double x,double y,double z,double yaw,double t_s) override;
    std::string path_file() const override {return options_.out_file;}
    // The provider's snapshot line for a placement (its SDK placement: game position (x, height, -y),
    // heading in turns, 0 facing -z, counterclockwise), as apps/replay/replay_lib.py writes it, with the
    // pose's time t_s (the provider's side lane retry clock; left out when not finite).
    static std::string snapshot_line(double x,double y,double z,double yaw,double t_s=NAN);
private:
    Options options_;
    std::unique_ptr<LineProcess> process_;
};

} // namespace city
