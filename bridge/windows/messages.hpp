#pragma once
#include "topics.hpp"
#include "motion_sensors.hpp"
#include <cmath>
#include <cstdint>
#include <functional>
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
class JobTargetPublisher {
public:
    void append(Packet& packet,const json& state);
    // published, and available, error, selected target, HUD activation, coupling state and marker
    // colour of the content last published.
    json status() const;
private:
    json content_=nullptr; // the content last published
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
class LidarRangeSchedule {
public:
    LidarRangeSchedule(double moving_hz=2.0,double still_hz=0.5,double move_m=0.10,double turn_deg=1.0)
        :moving_hz_(moving_hz),still_hz_(still_hz),move_m_(move_m),
         cos_turn_(std::cos(turn_deg*std::numbers::pi/180)) {}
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
            if(sim_us-last_us_+5000<period_us) return false;
        }
        has_last_=true;last_us_=accepted_us_=sim_us;last_pos_=pos;last_rot_=rot;
        return true;
    }
private:
    double moving_hz_,still_hz_,move_m_,cos_turn_;
    bool has_last_=false;uint64_t last_us_=0,accepted_us_=0;
    V last_pos_{};M last_rot_{};
};
Packet sensor_messages(const SensorBundle& bundle,const std::string& session,const Demand& demand,uint64_t dropped,uint64_t stream_id,const json& rig,IWICImagingFactory* imaging,uint32_t lidar_preview_stride,LidarRangeSchedule* range_schedule=nullptr);
// /ets2/lidar/<name>/range (16UC1): range in whole cm; no return (core status not 0) or too far: kLidarNoRange.
inline constexpr uint16_t kLidarNoRange=65535;
inline uint16_t lidar_range_cm(float range_m) {
    const double cm=std::round(double(range_m)*100);
    return std::isfinite(cm) && cm>=0 && cm<kLidarNoRange?static_cast<uint16_t>(cm):kLidarNoRange;
}
inline void encode_lidar_range_delta_shuffle(std::span<const uint16_t> cm,uint32_t rows,uint32_t columns,uint8_t* out) {
    const size_t count=size_t(rows)*columns;
    uint8_t* lo=out;uint8_t* hi=out+count;
    for(uint32_t r=0;r<rows;++r) {
        uint16_t prev=0;
        for(uint32_t c=0;c<columns;++c) {
            const size_t idx=size_t(r)*columns+c;
            const uint16_t cur=cm[idx];
            const int16_t d=static_cast<int16_t>(static_cast<uint16_t>(cur-prev));
            const uint16_t z=static_cast<uint16_t>((static_cast<uint16_t>(d)<<1)^static_cast<uint16_t>(d>>15));
            lo[idx]=static_cast<uint8_t>(z&0xFFu);
            hi[idx]=static_cast<uint8_t>(z>>8);
            prev=cur;
        }
    }
}
// Unit beam directions in the sensor frame, rows of elevations_deg by columns of azimuth_deg.
std::vector<V> lidar_beam_directions(const json& description);
// /ets2/lidar/<name>/beams (PointCloud2 x, y, z, latched): once while demanded, again on a change.
class LidarBeamPublisher {
public:
    void append(Packet& packet,const SensorBundle& bundle,const Demand& demand);
private:
    std::map<std::string,std::vector<V>> published_;
};
}
