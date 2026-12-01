#pragma once
// The speed limits ahead on the lane (map_lane_provider's speed_limit events, contract C4, docs/32)
// as a cap on drive_speed's speed target (P2-8). The game's limit (SDK, PowertrainState
// speed_limit_mps) changes only at the sign, so with it alone the truck slows for a lower limit
// (a ramp, a town) after the sign. drive_speed takes the lower of the two caps: this one only ever
// lowers the speed, so a higher limit ahead takes effect when the game's limit changes, never
// before. No ROS here.
//
// The rule, with front_s the front bumper's provider arc length on the lane in use and target(l) =
// l (1 + tolerance) - margin_mps (the speed drive_speed keeps under the game's limit l: its
// speed_limit_tolerance and speed_limit_margin_mps):
//   an event ahead (s - sdk_lead_m > front_s) with a limit l > 0:
//     cap sqrt(target(l)^2 + 2 deceleration_mps2 (s - sdk_lead_m - front_s)): the truck is at target(l)
//     when the front bumper is sdk_lead_m (2 m) before the event's s. The game changes its limit 0.8
//     to 1.8 m before the map position (two drives, five changes, docs/32), and the front bumper is
//     ahead of the pose the game uses: the truck is at the new limit before the game says so.
//   the last event passed (s - sdk_lead_m <= front_s): the map's limit at the front bumper. A limit
//     l > 0 caps at target(l) until the reference point (the rear point, at the pose) is hold_m (5 m)
//     past s, by when the game has changed (if the map is right); without it the target would go
//     back up for the few metres between the front bumper's arrival and the game's change. After
//     hold_m only the game's limit counts: a map that disagrees with the game slows the truck for
//     hold_m at most.
//   limit 0 (no limit) lowers nothing; an event without a limit (null: the provider could not tell)
//     is left out.
// deceleration_mps2: 0.45 like the curve speed rule (curve_speed.hpp, parameters.hpp): under the
// ACC's set-speed ramp of at most 0.5 m/s^2 (acc README), so the ramp arrives on time.
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>
#include <system_error>
#include <vector>

// A speed_limit event: the provider arc length where the new limit starts and the truck's limit
// there (m/s; 0: no limit).
struct SpeedLimitEvent {double s=0,limit_mps=0;};

// A lane file event as a speed limit (type speed_limit with a finite s and a finite, nonnegative
// limit_mps), else none: limit_mps null (the provider could not tell) is none too.
inline std::optional<SpeedLimitEvent> speed_limit_event(const nlohmann::json& e) {
    if(!e.is_object() || !e.contains("type") || !e.at("type").is_string() || e.at("type").get<std::string>()!="speed_limit") return std::nullopt;
    if(!e.contains("s") || !e.at("s").is_number() || !e.contains("limit_mps") || !e.at("limit_mps").is_number()) return std::nullopt;
    const double s=e.at("s").get<double>(),limit=e.at("limit_mps").get<double>();
    if(!std::isfinite(s) || !std::isfinite(limit) || limit<0) return std::nullopt;
    return SpeedLimitEvent{s,limit};
}
// The speed_limit events of a lane file's events array, in s order.
inline std::vector<SpeedLimitEvent> speed_limit_events(const nlohmann::json& events) {
    std::vector<SpeedLimitEvent> out;
    if(events.is_array()) for(const auto& e:events) if(auto limit=speed_limit_event(e)) out.push_back(*limit);
    std::stable_sort(out.begin(),out.end(),[](const SpeedLimitEvent& a,const SpeedLimitEvent& b) {return a.s<b.s;});
    return out;
}

// The map's limit at provider arc length s on the lane the events are of: the last event at or before s,
// else start_limit (the lane file's top-level speed_limit_mps, the limit at its first point; NaN unknown).
// 0: no limit. The autopilot's limit where the game gives none (autopilot.hpp).
inline double map_limit_at(const std::vector<SpeedLimitEvent>& events,double start_limit,double s) {
    double limit=start_limit;
    if(!std::isfinite(s)) return limit;
    for(const auto& e:events) {if(e.s>s) break;limit=e.limit_mps;}
    return limit;
}

struct LimitPreviewSettings {
    double deceleration_mps2=.45;
    double sdk_lead_m=2,hold_m=5;
    // drive_speed's speed_limit_tolerance, speed_limit_margin_mps. The autopilot's rule l (1 + p / 100) +
    // k / 3.6 (autopilot.hpp) is the same form: tolerance p / 100 and margin -k / 3.6.
    double tolerance=.09,margin_mps=.3;
};
// The speed drive_speed keeps under the limit limit_mps (its tolerance and margin), at least 0.
inline double limit_target(double limit_mps,const LimitPreviewSettings& s) {return std::max(0.0,limit_mps*(1+s.tolerance)-s.margin_mps);}

struct LimitPreview {
    double cap=INFINITY;                      // m/s; infinite: nothing on the lane lowers the speed
    // The event that gives the cap: its limit, s and the distance from the front bumper to s (negative
    // once passed); NaN without one.
    double limit_mps=NAN,s=NAN,distance_m=NAN;
    bool passed=false;                        // the cap is the last event passed, held until the game changes
};
// The cap for the front bumper at front_s and the reference point at reference_s (provider arc
// length on the lane the events are of), the header's rule.
inline LimitPreview limit_preview(const std::vector<SpeedLimitEvent>& events,double front_s,double reference_s,const LimitPreviewSettings& s) {
    LimitPreview out;
    if(!std::isfinite(front_s)) return out;
    const SpeedLimitEvent* passed=nullptr;
    for(const auto& e:events) {
        if(e.s-s.sdk_lead_m<=front_s) {passed=&e;continue;}
        if(!(e.limit_mps>0)) continue;
        const double target=limit_target(e.limit_mps,s);
        const double cap=std::sqrt(target*target+2*s.deceleration_mps2*(e.s-s.sdk_lead_m-front_s));
        if(cap<out.cap) out={cap,e.limit_mps,e.s,e.s-front_s,false};
    }
    if(passed && passed->limit_mps>0 && !(reference_s>=passed->s+s.hold_m)) {
        const double cap=limit_target(passed->limit_mps,s);
        if(cap<=out.cap) out={cap,passed->limit_mps,passed->s,passed->s-front_s,true};
    }
    return out;
}

// The speed limit events of the lane file drive_speed follows (the followed lane's file, or a lane
// file beside it after a lane change), parsed once per version of the file (modification time and
// size, as LaneSource). Only a file of the lane's path counts (its path_id: the events' s are that
// path's arc length): while the file already belongs to another path (the provider moved on before
// drive_speed took the new lane) the last events read for the lane's path stay in use.
class SpeedLimitSource {
public:
    // The events for path path_id from file (re-read when it changed); empty when none were read for it.
    const std::vector<SpeedLimitEvent>& events(const std::string& file,long long path_id) {
        std::error_code error;std::filesystem::file_time_type time{};std::uintmax_t size=0;
        try {
            time=std::filesystem::last_write_time(file,error);
            if(!error) size=std::filesystem::file_size(file,error);
        } catch(const std::exception&) {error=std::make_error_code(std::errc::invalid_argument);}
        const bool same=!error && version_ && version_->file==file && version_->time==time && version_->size==size;
        if(!same) {
            version_.reset();
            try {
                std::ifstream input(file);
                if(input) {
                    const auto data=nlohmann::json::parse(input);
                    const auto start=data.find("speed_limit_mps");
                    const double start_limit=start!=data.end() && start->is_number() && std::isfinite(start->get<double>()) && start->get<double>()>=0?start->get<double>():NAN;
                    Version v{file,time,size,data.value("path_id",0LL),speed_limit_events(data.value("events",nlohmann::json::array())),start_limit};
                    ++parses_;
                    if(!error) version_=v;          // a file whose time or size is unknown is parsed again next time
                    if(v.path_id==path_id) {kept_path_=path_id;kept_=std::move(v.events);kept_start_=v.start_limit;kept_valid_=true;}
                }
            } catch(const std::exception&) {}      // a file being replaced: the last events stay
        } else if(version_->path_id==path_id) {kept_path_=path_id;kept_=version_->events;kept_start_=version_->start_limit;kept_valid_=true;}
        return kept_valid_ && kept_path_==path_id?kept_:none_;
    }
    // The lane file's top-level speed_limit_mps (the limit at its first point) of the last events() for
    // path_id; NaN unknown (none read for that path, or null in the file).
    double start_limit(long long path_id) const {return kept_valid_ && kept_path_==path_id?kept_start_:NAN;}
    size_t parses() const {return parses_;}
private:
    struct Version {std::string file;std::filesystem::file_time_type time;std::uintmax_t size;long long path_id;std::vector<SpeedLimitEvent> events;double start_limit;};
    std::optional<Version> version_;
    long long kept_path_=0;std::vector<SpeedLimitEvent> kept_;double kept_start_=NAN;bool kept_valid_=false;
    const std::vector<SpeedLimitEvent> none_;
    size_t parses_=0;
};
