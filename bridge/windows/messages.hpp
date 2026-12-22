#pragma once
#include "topics.hpp"
#include "lidar_range.hpp"
#include "motion_sensors.hpp"
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <future>
#include <map>
#include <numbers>
#include <optional>
#include <set>
#include <span>
#include <vector>
struct IWICImagingFactory;
namespace bridge {
using Bytes=std::vector<uint8_t>;
// XCDRv1 messages back to back in data; meta.messages lists topic/offset/length.
struct Packet {json meta;Bytes data;};
using Demand=std::set<std::string>;
// /ets2/overlay/path as received (docs/24 §4): base_link with the sensor stamp, or world.
// HUD decal input (docs/24): strokes in one frame (base_link or world) with one stamp. No
// strokes clears the decal. min_px: minimum on-screen half thickness at 1080 lines.
struct OverlayStrokeInput {std::vector<V> points;float width_m=3.5f,min_px=0;std::array<float,4> rgba{1,1,1,.22f};};
struct OverlayMarks {std::string frame;uint64_t stamp_us=0;uint64_t ttl_ms=1000;std::vector<OverlayStrokeInput> strokes;};
struct SensorBundle {json manifest;Bytes data;size_t blob_offset=0;};
SensorBundle decode_bundle(Bytes data);
Packet state_messages(const json& state,const std::string& session,const std::array<double,3>& base,bool gt_localization_tf);
Packet static_messages(const json& rig,const json& patterns,const std::string& session,const json& sensors);
void append_motion_messages(Packet& packet,const MotionSample& sample,const Demand& demand,uint64_t& last_gnss_us);
void add_sensor_configuration(Packet& packet,const json& configuration);
void add_diagnostics(Packet& packet,const json& values);
// /ets2/game/events: the SDK gameplay events in the states' game_events windows (core 0.67.0 with
// loader 0.49.0), each once and in seq order, as the core's JSON object on one line
// (std_msgs/String). Events received before start_steady_ns (the relay's start) are left out; a seq
// that no window carried counts as lost. One state worker calls append.
class GameEventPublisher {
public:
    explicit GameEventPublisher(uint64_t start_steady_ns):start_(start_steady_ns) {}
    void append(Packet& packet,const json& state);
    // available/reason as the core reports them, published, lost, before_start, invalid, and the
    // core's received and dropped counts.
    json status() const;
private:
    uint64_t start_;
    std::optional<uint64_t> last_;
    uint64_t published_=0,lost_=0,before_start_=0,invalid_=0;
    json core_={{"available",false},{"reason","no state yet"}};
};
// /ets2/game/job (JobInfo) and /ets2/vehicle/configuration (VehicleConfiguration): the SDK job,
// truck, trailer, controls and substances configurations, latched, each published when its content
// changes. fetch(cmd) runs a core pipe command ("configs", "truck_config"). With core 0.68.0 a state's
// configs_revision or truck_generation change triggers the fetch; with an older core (no
// configs_revision) it runs every kPollMs. A failed fetch is retried after kRetryMs and publishes
// nothing. base: the base_link origin in the truck's model frame (the rig's base_origin).
// asynchronous: the fetch runs on its own thread and a later append publishes its result (the
// relay); false fetches and publishes within append (tests). One state worker calls append.
class ConfigPublisher {
public:
    using Fetch=std::function<json(const char*)>;
    static constexpr uint64_t kPollMs=2000,kRetryMs=1000;
    ConfigPublisher(Fetch fetch,const std::array<double,3>& base,bool asynchronous=true):
        fetch_(std::move(fetch)),base_(base),asynchronous_(asynchronous) {}
    void append(Packet& packet,const json& state,uint64_t now_ms);
    // fetches, failures (and the last error), job and configuration publishes, the revision seen.
    json status() const;
private:
    struct Fetched {json configs,truck;bool ok=false;std::string error;};
    static Fetched run_fetch(const Fetch& fetch);
    void publish(Packet& packet,const json& state,uint64_t now_ms,Fetched fetched);
    Fetch fetch_;
    std::array<double,3> base_;
    bool asynchronous_;
    std::future<Fetched> pending_;
    std::pair<uint64_t,uint64_t> pending_key_{};bool pending_tracked_=false;
    std::optional<std::pair<uint64_t,uint64_t>> seen_; // truck_generation, configs_revision
    uint64_t next_ms_=0,fetches_=0,failures_=0,job_published_=0,configuration_published_=0;
    std::string error_;
    json job_=nullptr,configuration_=nullptr; // the content last published
};
// /ets2/game/job_target (JobTarget): the state's job_target (core 0.70.0 at Tier 1: the current job's
// parking spots and the job trailer read from the game's memory; core 0.71.0: also the HUD activation
// and state, the marker colour, the coupling state and the job's flags), latched, published when its content
// changes (the reading's frame, time and read count aside). A state without one (a core before 0.70.0,
// Tier 0) publishes one message with available false that says so. One state worker calls append.
// /ets2/vehicle/boxes (String, latched, on change): {"truck": box or null, "trailers": [box, ...]}, a
// box being [x0, y0, z0, x1, y1, z1] m about the model origin in SCS axes (x right, y up, z back).
class JobTargetPublisher {
public:
    void append(Packet& packet,const json& state);
    // published, and available, error, selected target, HUD activation, coupling state and marker
    // colour of the content last published.
    json status() const;
private:
    json content_=nullptr,boxes_=nullptr; // the content last published
    uint64_t published_=0;
};
// /ets2/vehicle/status (VehicleStatus): every kPeriodMs of wall time, and at once when a flag or a
// lamp changes. One state worker calls append.
class StatusPublisher {
public:
    static constexpr uint64_t kPeriodMs=100;
    void append(Packet& packet,const json& state,uint64_t now_ms);
    uint64_t published() const {return published_;}
private:
    std::optional<uint64_t> last_ms_;
    std::vector<uint8_t> flags_; // the discrete fields last published
    uint64_t published_=0;
};
// Paces a stream by motion: moving_hz while the pose moved at least move_m or turned at least
// turn_deg since the last accepted sample, still_hz otherwise (0: nothing while standing). A sample
// is accepted up to slack_us before its period ends; samples with the accepted sim_us all pass.
class MotionSchedule {
public:
    MotionSchedule(double moving_hz=2.0,double still_hz=0.5,double move_m=0.10,double turn_deg=1.0,uint64_t slack_us=5000)
        :moving_hz_(moving_hz),still_hz_(still_hz),move_m_(move_m),
         cos_turn_(std::cos(turn_deg*std::numbers::pi/180)),slack_us_(slack_us) {}
    bool due(uint64_t sim_us,const V& pos,const M& rot) {
        if(has_last_ && sim_us==accepted_us_) return true;
        const bool reset=!has_last_ || sim_us<last_us_;
        bool moved=true;
        if(!reset) {
            const double dist=std::hypot(pos[0]-last_pos_[0],pos[1]-last_pos_[1],pos[2]-last_pos_[2]);
            double tr=0;
            for(size_t i=0;i<9;++i) tr+=last_rot_[i]*rot[i];
            moved=dist>=move_m_ || tr<1+2*cos_turn_;
        }
        const double hz=moved?moving_hz_:still_hz_;
        if(!(hz>0)) return false;
        if(!reset) {
            const auto period_us=static_cast<uint64_t>(std::llround(1e6/hz));
            if(sim_us-last_us_+slack_us_<period_us) return false;
        }
        has_last_=true;last_us_=accepted_us_=sim_us;last_pos_=pos;last_rot_=rot;
        return true;
    }
private:
    double moving_hz_,still_hz_,move_m_,cos_turn_;
    uint64_t slack_us_;
    bool has_last_=false;uint64_t last_us_=0,accepted_us_=0;
    V last_pos_{};M last_rot_{};
};
// /ets2/camera/<id>/preview/image/compressed while the truck stands: the core renders previews at
// preview_hz (display_due), on the first frame after each period, so consecutive previews can be up
// to a game frame closer than the period. While moving every rendered preview passes; standing, one
// per camera at still_hz, accepted up to half a preview period early. One encode worker calls due.
class PreviewSchedule {
public:
    PreviewSchedule(double preview_hz,double still_hz):preview_hz_(preview_hz),still_hz_(still_hz) {}
    // Whether still_hz paces anything (below preview_hz); otherwise every preview passes.
    bool slows() const {return still_hz_<preview_hz_;}
    bool due(const std::string& camera,uint64_t sim_us,const V& pos,const M& rot) {
        if(!slows()) return true;
        auto found=cameras_.find(camera);
        if(found==cameras_.end()) found=cameras_.emplace(camera,MotionSchedule(std::numeric_limits<double>::infinity(),still_hz_,.10,1.0,
            static_cast<uint64_t>(std::llround(5e5/preview_hz_)))).first;
        return found->second.due(sim_us,pos,rot);
    }
private:
    double preview_hz_,still_hz_;
    std::map<std::string,MotionSchedule> cameras_;
};
// Baseline 8-bit JPEG of tightly packed RGBA pixels (alpha dropped), the format of
// preview/image/compressed.
Bytes encode_jpeg(IWICImagingFactory* factory,std::span<const uint8_t> rgba,uint32_t width,uint32_t height);
Packet sensor_messages(const SensorBundle& bundle,const std::string& session,const Demand& demand,uint64_t dropped,uint64_t stream_id,const json& rig,IWICImagingFactory* imaging,uint32_t lidar_preview_stride,MotionSchedule* range_schedule=nullptr,PreviewSchedule* preview_schedule=nullptr);
// Unit beam directions in the sensor frame, rows of elevations_deg by columns of azimuth_deg.
std::vector<V> lidar_beam_directions(const json& description);
// /ets2/lidar/<name>/beams (PointCloud2 x, y, z, latched): once while demanded, again on a change.
class LidarBeamPublisher {
public:
    void append(Packet& packet,const SensorBundle& bundle,const Demand& demand);
private:
    // The beam grid as described; the directions follow from it alone.
    struct Grid {
        uint32_t columns=0;std::vector<double> elevations;std::array<double,3> azimuth{};
        bool operator==(const Grid&) const=default;
    };
    std::map<std::string,Grid> published_;
};
}
