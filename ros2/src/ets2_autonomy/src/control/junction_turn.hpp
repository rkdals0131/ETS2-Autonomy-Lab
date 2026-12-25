#pragma once
#include "control/standstill.hpp"
// Junction turns of the followed lane: the space a turn may use beside the lane, the speed through it, and when
// to go into other vehicles' space.
//
//  - The path itself is control/rig_path.hpp's, within edges() here. Ahead of the truck each turn has its own
//    path from the approach on; it stays in the lane's outer edge if the bodies fit the junction's lanes that
//    way, else it may use beside_m of the next one.
//  - Speed: control/junction_speed.hpp's rule on the path's radius, every span up to cap_horizon_m ahead, each
//    sqrt(v^2 + 2 decel d) at d metres before it.
//  - Going (turn_conflicts): the bodies' sweep of the path, the traffic's predictions and the s-t decision
//    (prediction/*.hpp), in the map's conflict zones on the lane and wherever a body leaves the lane. A vehicle on
//    a flow the map puts below the path at the conflict point, or whose light is red, gives way to the truck; one
//    of the same priority goes in the order of arrival (at a give way sign first); any other has priority. The wait
//    is at the junction's stop position, or nearer when the body needs the space before. The nearest wait line, the lowest cap.
#include "defaults.hpp"
#include "junction_speed.hpp"
#include "lane_gap.hpp"
#include "path_following.hpp"
#include "rig_path.hpp"
#include "turn_space.hpp"
#include "planning/world.hpp"
#include "prediction/st_plan.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

namespace junction_turn {

using junction_geometry::Xy;

// ---------------------------------------------------------------- the lane file's junction events

// A junction event (contract C3): the followed path's span through a prefab, provider arc length,
// the prefab's uid (hex, for the log) and the points where other flows meet the path there.
struct Span {double s=0,s_end=0;std::string prefab;bool toll=false;std::shared_ptr<const std::vector<planning::Conflict>> conflicts;std::shared_ptr<const planning::Junction> junction;};

inline bool in_toll_plaza(const std::vector<Span>& spans,double front,double rear) {
    return std::any_of(spans.begin(),spans.end(),[&](const Span& span) {
        return span.toll && front>=span.s && rear<=span.s_end;
    });
}

// A lane file event as a span (type junction with finite s <= s_end), else none.
inline std::optional<Span> span_event(const nlohmann::json& e) {
    if(!e.is_object() || !e.contains("type") || !e.at("type").is_string() || e.at("type").get<std::string>()!="junction") return std::nullopt;
    if(!e.contains("s") || !e.at("s").is_number() || !e.contains("s_end") || !e.at("s_end").is_number()) return std::nullopt;
    const double s=e.at("s").get<double>(),s_end=e.at("s_end").get<double>();
    if(!std::isfinite(s) || !std::isfinite(s_end) || s_end<s) return std::nullopt;
    Span out{s,s_end,e.contains("prefab") && e.at("prefab").is_string()?e.at("prefab").get<std::string>():std::string()};
    if(auto junction=planning::junction_event(e)) out.junction=std::make_shared<const planning::Junction>(std::move(*junction));
    return out;
}
// The junction events of a lane file's events array, in s order.
std::vector<Span> span_events(const nlohmann::json& events);

namespace detail {
struct FileVersion {
    std::filesystem::file_time_type time{};std::uintmax_t size=0;bool known=false;
    bool same(const FileVersion& o) const {return known && o.known && time==o.time && size==o.size;}
};
FileVersion file_version(const std::string& file);
} // namespace detail

// The junction events of the lane file drive_speed follows, parsed once per version of the file
// (modification time and size, as LaneSource and SpeedLimitSource). Only a file of the lane's path
// counts (the events' s are that path's): while the file already belongs to another path the last
// spans read for the lane's path stay in use.
class SpanSource {
public:
    const std::vector<Span>& spans(const std::string& file,long long path_id);
    size_t parses() const {return parses_;}
private:
    std::string file_;detail::FileVersion version_;
    long long read_path_=0;std::vector<Span> read_;
    long long kept_path_=0;std::vector<Span> kept_;bool kept_valid_=false;
    const std::vector<Span> none_;
    size_t parses_=0;
};

// The provider's scene file for a lane file: follow-lane.json -> follow-lane.scene.json.
inline std::string scene_file(const std::string& path_file) {
    const auto dot=path_file.rfind('.'),slash=path_file.find_last_of("/\\");
    if(dot==std::string::npos || (slash!=std::string::npos && dot<slash)) return path_file+".scene.json";
    return path_file.substr(0,dot)+".scene"+path_file.substr(dot);
}
// The scene as read: its JSON (nullptr without a readable file) and a version that changes with every
// new parse (the plan's key; -1 without a scene).
struct Scene {const nlohmann::json* json=nullptr;long long version=-1;};
class SceneSource {
public:
    explicit SceneSource(std::string file):file_(std::move(file)) {}
    const std::string& file() const {return file_;}
    // The scene file now (parsed again when its time or size changed; a file that does not parse keeps
    // the last one, a missing file gives none).
    Scene scene();
    size_t parses() const {return parses_;}
private:
    std::string file_;detail::FileVersion version_;
    std::optional<nlohmann::json> data_;
    size_t parses_=0;
};

// ---------------------------------------------------------------- the manager drive_speed holds

struct Settings {
    JunctionCapSettings cap;
    double cap_horizon_m=700;          // spans capped this far ahead of the reference point
    double plan_ahead_m=150;           // a span is planned once its start is this close to the front bumper
    double near_m=60;                  // scene lines this close to the lane over the span are its space
    double fixed_m=3;                  // this close to the turn's stretch the choice of its outer side stays
    double outside_gain_m=.3;          // the outer side is used when it brings the bodies this much less over the edges
    double rear_m=control::RigModel{}.trailer_rear_behind_base_m();   // reference point to the trailer's rear end
    double stop_margin_m=2;            // the front bumper stops this far before a stop line (drive_speed's stop_margin_m)
    double check_every_s=.1;           // turns and decisions looked at this often
    control::TurnSpaceSettings space;
    junction_geometry::Vehicle vehicle;
    double lead_heading_deg=45;        // a vehicle in the own band heading within this of the lane: a lead, not an obstacle
    double approach_m=30,sweep_after_m=5,sweep_every_m=2,path_join_m=20;   // each turn's own path starts this far before its span
    // CrawlSpeed brakes hard only at the line: the last crawl_m to a Wait's or a Blocked's line, reached at crawl_mps
    // or slower, go with its pedals. A truck faster than the creep's speed and than sqrt(2 crawl_profile_mps2 d) to
    // the line is given the wait less its stop from the present speed at crawl_hold_mps2 after crawl_lag_s (not
    // behind the truck; until it nearly stands, crawl_still_mps, never forward again).
    double crawl_m=6,crawl_mps=3,crawl_profile_mps2=.5,crawl_hold_mps2=1.5,crawl_lag_s=.4,crawl_still_mps=standstill::crawl_hold;
    prediction::SweepOptions sweep;    // tolerance, wait_back_m (provider_s, offset, front_m, trailer are set per call)
    prediction::PredictSettings predict{.predictor="intent"};
    prediction::SpeedSettings speed;
};

struct Inputs {
    double t=0;                        // s, monotonic
    double front_m=control::RigModel{}.front_m;   // reference point to the front bumper, m
    double speed=0;                    // m/s
    double deceleration=driving_style::relaxed.curve_deceleration_mps2;   // the curve speed rule's (drive_speed: its driving style's)
    bool cap=false,paths=false;        // junction_speed_cap, junction_paths
    const std::vector<TrafficObject>* actors=nullptr;
    double ego_z=NAN,grade=NAN;
    double stop_s=NAN;                 // the planner's stop line in force on this path (provider s), NaN none
    std::function<Scene()> scene;      // the scene file, called only while a junction is being planned (and by turn conflicts)
    std::function<std::optional<double>(double)> path;   // the driven path's offset at a lane distance, less a lane change's
    double path_end_s=NAN;                               // the lane distance where it ends
    // Turn conflicts, all optional:
    bool conflicts=false;              // turn_conflicts: without it nothing watches the space outside the lane, and the outer side stays closed
    double set_speed=NAN;              // m/s: drive_speed's cap without the junction and conflict caps (Go's profile); NaN: max(speed, 30 km/h)
    double accel=NAN;                  // m/s^2 along the heading
    double hitch=NAN;                  // tractor yaw - trailer yaw, rad (NaN: straight)
    bool trailer=true;                 // a trailer is coupled
    bool must_stop=false;              // the stop line in force is one the truck keeps (red, stop sign, barrier): no creep
    std::string predictor;             // "velocity" | "line" | "intent" (drive_speed's turn_predictor); empty: Settings::predict's
    const std::vector<planning::SemaphoreEntry>* signals=nullptr;   // the game's traffic lights now; nullptr: unknown
    const prediction::PlannedPaths* planned=nullptr;    // intent: the AI's plans (TrafficState's E4)
};

struct Frame {
    double cap=INFINITY;               // m/s (cap on); infinite: no junction caps the speed
    std::string cap_prefab;            // the span that gives it, its radius and the distance from the
    double cap_radius_m=INFINITY,cap_distance_m=NAN; // reference point to its start (<= 0: inside)
    double cap_span_mps=INFINITY;      // that span's own cap (cap is its profile before the span)
    std::string wide;                  // the turns ahead that use their outer side: "<uid> +0.85 m right", "" none
    std::vector<std::string> log;      // lines for drive.log
    // Turn conflicts (empty with conflicts off):
    std::string plan;                  // "go", "slow", "wait", "creep", "blocked" of the span that decides; "" none
    double conflict_cap=INFINITY;      // m/s: Slow's and Creep's cap, Go's approach cap (drive_speed's cap `conflict`)
    double wait_line_s=NAN;            // provider s, StopPoint meaning: Wait's line, Creep's end, Blocked's
    bool creep=false;                  // drive_speed crawls to the wait line (CrawlSpeed) and holds there: a creep's end, or the
                                       // last crawl_m of a Wait or a Blocked (the plan says which)
    bool inside=false;                 // the deciding span's body is in someone else's space (SpeedDecision::inside)
    double cost_ms=0;                  // the time of every span decided in this update (0: none this frame)
    uint64_t prefab_uid=0;
    std::string turn;                  // the span that decides (its prefab uid)
    uint64_t deciding=0;               // the vehicle it decides on (front of its combination)
    double waited_s=0;                 // the truck stood at the wait this long
    std::string phase;                 // the interaction's phase ("none", "waiting", ...)
    nlohmann::json prediction;         // the decision's record (null: none)
};

class Turns {
public:
    explicit Turns(Settings settings={}):s_(std::move(settings)) {}
    const Settings& settings() const {return s_;}
    void cap_settings(const JunctionCapSettings& cap) {s_.cap=cap;}
    void set_rig(const control::RigModel& rig) {
        if(rig==rig_) return;
        rig_=rig;s_.vehicle=junction_geometry::Vehicle(rig);s_.rear_m=rig.trailer_rear_behind_base_m();
        turns_.clear();
    }

    // Once per control frame with the lane in use and its path's junction spans.
    Frame update(const LanePath& lane,const std::vector<Span>& spans,const Inputs& in);
    // The edges the bodies keep at a lane distance; none away from the turns: the lane's own.
    std::optional<control::TurnSpace::Edges> edges(const LanePath& lane,double s) const;

    // The turn at the junction with this prefab uid, for tests and the log.
    struct State {
        bool known=false,turn=false,wide=false,fixed=false;
        double from=NAN,to=NAN;        // its stretch, provider s
        double offset_m=0;             // its path's largest offset toward the outer side
        double over_m=NAN;             // its bodies' largest distance over the edges (negative: inside)
        size_t plans=0;
    };
    State state(const std::string& prefab) const;
    // Turn conflicts' state of the junction with this prefab uid (nullptr: none), for tests and records.
    const prediction::SpeedDecision* decision(const std::string& prefab) const {const auto* c=conflict(prefab);return c && c->decided?&c->d:nullptr;}
    const prediction::Interaction* interaction(const std::string& prefab) const {const auto* c=conflict(prefab);return c?&c->ia:nullptr;}
    const prediction::EgoSweep* sweep(const std::string& prefab) const {const auto* c=conflict(prefab);return c && c->swept?&c->sweep:nullptr;}

private:
    struct Mark {
        long long path_id=0;double start_s=0;size_t points=0;
        bool operator==(const Mark&) const=default;
        static Mark of(const LanePath& lane) {return {lane.path_id,lane.start_s,lane.points.size()};}
    };
    struct Turn {
        Span span;
        bool looked=false;Mark lane;long long scene=-1;
        std::vector<control::StandingVehicle> standing;double stop_s=NAN;bool conflicts=false;
        std::optional<control::TurnSpace> space;   // none: no turn here
        bool wide=false,fixed=false;
        control::RigPath path;                     // from the approach in the lane's middle to behind the turn
        double outer_m=0,over_m=NAN;               // its largest offset toward the outer side; State::over_m
        size_t plans=0;
        std::string said;
    };
    struct Conflict {
        Span span;
        prediction::EgoSweep sweep;bool swept=false;double sweep_from=NAN,sweep_roll=NAN,sweep_own_from=INFINITY;Mark sweep_lane;size_t sweep_plans=0;
        uint64_t touched=0;double touched_s=NAN;   // the first standing vehicle its bodies meet
        std::vector<prediction::SweepOptions::Zone> zones;Mark zone_lane;double stop_s=NAN;   // the map's zones and stop position, provider s
        std::map<uint64_t,prediction::Right> rights;   // by the flows a vehicle was last matched to
        prediction::Interaction ia;
        prediction::SpeedDecision d;bool decided=false;
        bool crawl=false;              // the last metres to its Wait's or Blocked's line go with CrawlSpeed
        double crawl_s=INFINITY;       // the crawl's line (sweep s) while the truck moves
        std::string said,need_said;
        nlohmann::json record;
    };
    const Conflict* conflict(const std::string& prefab) const {
        for(const auto& [key,c]:conflicts_) if(c.span.prefab==prefab) return &c;
        return nullptr;
    }
    struct Radius {Mark lane;size_t plans=0;double m=INFINITY;};

    Settings s_;
    control::RigModel rig_;
    std::map<std::string,Turn> turns_;
    std::map<std::string,Conflict> conflicts_;
    std::map<std::string,Radius> radius_;
    long long path_id_=0;
    prediction::StandingTracker standing_;
    prediction::SceneSpace scene_space_;long long scene_space_version_=-3;
    double last_check_=-INFINITY;
    double follower_s_=INFINITY;       // the farthest vehicle behind in the own lane that reaches the truck within the prediction

    static std::string key(const Span& span) {return span.prefab+"@"+std::to_string(std::llround(span.s*10));}
    static std::string number(double v) {char b[32];std::snprintf(b,sizeof b,"%.2f",v);return b;}
    const Turn* turn_of(const Span& span) const {
        const auto it=turns_.find(key(span));
        return it!=turns_.end() && it->second.space?&it->second:nullptr;
    }
    double end_of(const LanePath& lane,const Span& span) const {
        const auto* t=turn_of(span);
        return (t?std::max(span.s_end,t->space->to()):span.s_end)-lane.start_s;
    }
    double radius(const LanePath& lane,const Span& span);
    std::vector<control::StandingVehicle> standing_beside(const LanePath& lane,const Span& span,const Inputs& in) const;
    void plan(const LanePath& lane,Turn& t,const Inputs& in,Frame& out);
    void plan_turns(const LanePath& lane,const std::vector<Span>& spans,const Inputs& in,Frame& out);
    void map_zones(const LanePath& lane,Conflict& c) const;
    void update_rights(const LanePath& lane,Conflict& c,const Inputs& in) const;
    double last_follower_s(const LanePath& lane,const Inputs& in) const;
    void turn_conflicts(const LanePath& lane,const std::vector<Span>& spans,const Inputs& in,bool look,Frame& out);
    void sweep_turn(const LanePath& lane,Conflict& c,double la,double end,const Inputs& in,Frame& out);
    void decide_conflict(const LanePath& lane,Conflict& c,double la,double end,const Inputs& in,Frame& out);
    nlohmann::json record(const Conflict& c,const prediction::Prediction& p,const std::string& what,double cost_ms) const;
    void speed_cap(const LanePath& lane,const std::vector<Span>& spans,const Inputs& in,Frame& out);
};

} // namespace junction_turn
