#pragma once
// Junction turns in drive_speed (P2-4c, docs/36 method steps 4-6): the junction speed cap and the wide turn
// path spliced into the followed lane. No ROS here.
//
// Inputs: the lane file's junction events (contract C3: the path's span through each prefab in the
// provider's arc length; SpanSource reads them once per file version, for the lane's path only), the
// provider's scene file next to the lane file (<path_file stem>.scene.json, map_lane_provider README
// scene section; SceneSource) and the traffic ground truth.
//
// Speed cap (drive_speed's junction_speed_cap): control/junction_speed.hpp's rule on the lane being
// followed (spliced or not), every span from the reference point to cap_horizon_m (700 m, the curve
// speed rule's horizon) ahead; the lowest of the spans' caps, each sqrt(v^2 + 2 decel d) at d metres
// before its span. Each span's radius is kept until the lane's geometry changes.
//
// Wide turn (drive_speed's junction_paths):
//  - Which junctions: every span not yet passed whose start is within plan_ahead_m (100 m) of the
//    front bumper.
//  - Plan: junction_path::plan() on the lane as the provider wrote it (the unspliced copy kept here,
//    plan_before_m 90 m before the span to plan_after_m 110 m after it) with the bands of the scene's
//    lines within near_m (60 m) of the lane over the span (bands_from_scene), again only when the
//    lane file's or the scene file's version changed since the last plan of that junction (4-7 ms;
//    the scene changes every 18 m driven). Two changes from P2-4b's grid: no delayed turn-in (it
//    leaves the exit D sin(turn) wide, 3 m at 90 deg, past the provider's restart distance below,
//    and P2-4b found it mostly rejected), and shifts only up to reset_fraction (0.75) of the lane
//    width less reset_allowance_m (1 m): the provider's follow starts a new path when the truck is
//    0.75 lane widths off the lane (README "follow"), and the truck's placement is ahead of the drive
//    axle (0.6 m further out at R 8) with up to 0.4 m of tracking error. 4.5 m lanes: every shift
//    (2.4 m); 3 m lanes: up to 1.25 m.
//  - Choice, made again every check until the commit (widths()): the outer side is the one opposite
//    plan.side, a candidate's outer excess its bodies' largest distance over the lane's band edge
//    there (Candidate::excess).
//      wide: among the stage 1 eligible candidates whose outer excess is at most max_outer_m (1 m;
//        the lane as is always counts), the tractor inside the region if any can be (else the least
//        tractor excursion), then the least trailer excursion outside the region (the kerb) within
//        tie_m, then the smallest shift: the least widening that keeps the trailer off the kerb.
//      own lane: the same order among those whose outer excess is at most own_lane_tolerance_m
//        (0.1 m) or no more than the lane as is's.
//    The wide one is taken while its space is free; while it is occupied (or for free_hold_s after),
//    the own-lane one. With turn conflicts an own-lane path whose trailer leaves the region
//    kerb_wait_m (0.3 m) farther than the wide one's is not taken: the wide one stays and the C9
//    decision below waits or slows for the vehicle in its space. A chosen candidate with Plan::clear
//    false among the allowed (the tractor not in the region with its 0.35 m margin) is taken only
//    when its body without the margin stays inside (tractor_body_out_m <= 0), else the lane as is.
//  - Free space: the wide candidate's outside_own_lane spans: those on the outer side and any with
//    the tractor; a trailer-only span on the inner side is the corner cut, which the lane as is cuts
//    deeper, and is not checked. Each is an area from
//    the lane's band edge out to the excess plus lateral_m (0.5 m), along_m (2 m) longer at both
//    ends. Its space is free when no traffic GT box (parked ones too; an AI trailer moves at its
//    tractor's speed; another level is left out, lane_gap.hpp's other_level), moved on at constant
//    velocity along its heading every step_s (0.25 s) from now until the truck's rear end (rear_m
//    behind the reference point) leaves the last area (passing_time: the truck's speed, slowing to the
//    plan's cap at the curve rule's deceleration, never slower; at most 30 s), enters them. Plans and the free space
//    are looked at every check_every_s (0.1 s); the commit below every frame.
//  - A stop line in force (the planner's stop point on this path) where the front bumper would wait
//    with the wide path more than stop_offset_m (0.5 m) off the lane: the lane as is while it holds
//    (the truck would stand across the lane line waiting).
//  - Splice: the chosen path replaces the lane between its shift's start and end (junction_path::
//    splice); the lane object drive_speed follows is rebuilt (its progress kept) and every lane
//    distance after the splice is length_delta_m further than the provider's: provider_s() and
//    lane_s() map between the two (piecewise linear over the splice from each path point's projection
//    on the lane), and the speed cap and the stop line use them. Newer revisions of the lane file are
//    spliced into the unspliced copy and the new points appended to the followed lane (extend()).
//  - Switching: from the path in use to another candidate only while the reference point is more than
//    commit_m (3 m) before the new path's shift start (the lane as is has none): every candidate is the
//    lane itself up to its own start, so the switch moves only path ahead of the truck that it has not
//    begun to steer for. A wide path whose start is that close is not taken ("too late").
//  - Commit: once the reference point is within commit_m of the shift start of the path in use (the
//    lane as is: of the wide candidate's), its choice is final, even if the area fills later (the ACC
//    and the emergency logic then act) or a newer lane or scene arrives.
//  - A lane of another path (a lane change, a provider restart) drops the splices and the choices;
//    the same path read again from its file (find_lane) keeps them.
// Log lines (Frame::log) when a junction's choice changes, at commit, and when a lane is replaced
// during a wide turn.
//
// Turn conflicts (drive_speed's turn_conflicts, docs/43 bundle 43-1, contract C9; off: everything above
// as it was):
//  - The plan (stage 1): candidates under min_radius_m (5.3 m) are not eligible (none left: the largest
//    radius, logged "the truck cannot follow this path"); standing vehicles (parked, or below 0.5 m/s
//    for 2 s; not a vehicle in the own lane's band heading within lead_heading_deg of it, the ACC's
//    lead) grown by standing_margin_m (0.3 m) rule out the candidates touching them (all touching:
//    Blocked); a stop line inside the shift keeps the candidates whose body waits there in the own
//    band. A change of those (ids, a position by 0.5 m, the stop line by 1 m) plans the junction again.
//    The choice no longer looks at the stop line or the free space: the plan's best is taken.
//  - The decision (stages 2-4 and the interaction, prediction/*.hpp) for every span not yet left within
//    plan_ahead_m, on the path followed (wide or the lane as is, so junction_paths off too): the
//    truck's occupancy (EgoSweep from the truck, or from sweep_before_m 30 m before the span when the
//    truck is farther; the trailer rolled from the truck with its hitch angle, or, its angle unknown,
//    aligned at the sweep's start; to the rear end sweep_after_m 5 m past the span or the wide path's
//    end), the traffic's predictions (velocity, line or intent), the s-t decision (turns: the other
//    vehicle always has priority) and the creep. Every check_every_s (0.1 s); the sweep again after the truck moved sweep_every_m (2 m)
//    or the lane changed.
//  - Frame: the nearest wait line (Wait, Creep's end, Blocked; provider s, StopPoint meaning) and its
//    plan, the lowest cap of Slow and Creep (cap `conflict`), creep, the C9-5 record of the span that
//    decides. A log line when a span's decision key changes ("turn <uid>: ...") and when the space its
//    path needs changes ("turn <uid>: path ... needs the oncoming lane from s ... to ...").
#include "defaults.hpp"
#include "junction_speed.hpp"
#include "lane_gap.hpp"
#include "path_following.hpp"
#include "prediction/st_plan.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

namespace junction_turn {

using junction_path::Xy;

// ---------------------------------------------------------------- the lane file's junction events

// A junction event (contract C3): the followed path's span through a prefab, provider arc length,
// and the prefab's uid (hex, for the log).
struct Span {double s=0,s_end=0;std::string prefab;bool toll=false;};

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
    return Span{s,s_end,e.contains("prefab") && e.at("prefab").is_string()?e.at("prefab").get<std::string>():std::string()};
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

// ---------------------------------------------------------------- free space for a wide turn

// Space outside the followed lane's band that a wide turn uses: lane distance s to s_end on the
// unspliced lane, side (+1 left of the lane's direction, -1 right), from the band's edge (half the
// lane width from the centre line) out to reach_m from it.
struct Area {double s=0,s_end=0;int side=0;double reach_m=0;};
// The first traffic box found in an area: its id and when (s from now).
struct Occupant {uint64_t id=0;double t=0;};

struct FreeSpaceSettings {
    double along_m=2,lateral_m=.5;   // the areas grown along the lane and outward
    double step_s=.25;               // prediction step
    double search_m=20;              // lane searched this far around an area for a box's projection
};

// The first box of actors in one of the areas at any step from now to window_s (constant velocity
// along its heading; an AI trailer at its combination's front vehicle's speed); none when free.
// reference_s: the truck's distance on lane (other_level's distance); ego_z, grade: the truck's height
// and grade (NaN unknown).
std::optional<Occupant> occupant(const LanePath& lane,const std::vector<Area>& areas,const std::vector<TrafficObject>& actors,double window_s,
                                        double reference_s,double ego_z,double grade,const FreeSpaceSettings& s={});

// Seconds for the reference point to cover d metres from speed v0: it keeps its speed (at least
// v_turn), slows on the deceleration profile to v_turn at to_turn metres ahead and goes on at v_turn
// (a stop on the way is not predicted). 0.5 m steps.
inline double passing_time(double d,double v0,double v_turn,double to_turn,double deceleration) {
    if(!(d>0)) return 0;
    const double floor=std::max(.5,v_turn),start=std::max(std::isfinite(v0)?v0:0.0,floor);
    double t=0;
    for(double x=0;x<d;x+=.5) {
        const double profile=std::sqrt(v_turn*v_turn+2*deceleration*std::max(0.0,to_turn-x));
        t+=std::min(.5,d-x)/std::max(floor,std::min(start,profile));
    }
    return t;
}

// ---------------------------------------------------------------- the width of a junction's path

// A junction's two candidates (indices into plan.candidates; the header's "Choice"): the wide one for
// a free outer space and the one that stays in the own lane.
struct Widths {size_t wide=0,own=0;};
Widths widths(const junction_path::Plan& plan,double max_outer_m,double own_lane_tolerance_m,double tie_m);

// ---------------------------------------------------------------- the manager drive_speed holds

// The lane MPC's wheel limit and the radius kept over its tightest circle.
inline constexpr double kMpcWheelLimitRad=.63,kRadiusReserveM=.9;

struct Settings {
    JunctionCapSettings cap;
    double cap_horizon_m=700;          // spans capped this far ahead of the reference point
    double plan_ahead_m=100;           // a span is planned once its start is this close to the front bumper
    double plan_before_m=90,plan_after_m=110; // the unspliced lane given to plan() around the span
    double near_m=60;                  // scene lines this close to the lane over the span are bands
    double commit_m=3;                 // the reference point this close to the shift start: the choice is final
    double rear_m=control::RigModel{}.trailer_rear_behind_base_m();   // reference point to the trailer's rear end
    double free_hold_s=1;              // an occupied area is taken again after this long free
    double stop_offset_m=.5;           // a stop line where the wide path is this far off the lane: lane as is while it holds
    double stop_margin_m=2;            // the front bumper stops this far before a stop line (drive_speed's stop_margin_m)
    double max_window_s=30;            // the free space is checked at most this far ahead in time
    double check_every_s=.1;           // plans and free space looked at this often (the commit: every frame)
    double reset_fraction=.75,reset_allowance_m=1; // shifts up to reset_fraction * lane width - allowance
    double max_outer_m=1;              // wide: bodies at most this far over the lane's outer edge
    double own_lane_tolerance_m=.1;    // own lane: bodies at most this far over the outer edge (or no farther than the lane as is)
    double kerb_wait_m=.3;             // turn conflicts: an own-lane trailer this much farther out of the region keeps the wide path
    FreeSpaceSettings free;
    junction_path::Vehicle vehicle;
    junction_path::Settings path;
    // Turn conflicts (docs/43; the header's last section):
    double min_radius_m=5.3;           // stage 1: the drive axle's path radius at least this (S50's evidence: MPC limit 0.63 rad gives 4.4 m, + 0.9 m)
    double standing_margin_m=.3;       // a standing vehicle's box grown by this (yard_session.hpp)
    double lead_heading_deg=45;        // a vehicle in the own band heading within this of the lane: a lead, not an obstacle
    double sweep_before_m=30,sweep_after_m=5,sweep_every_m=2;
    // 43-1b: the last crawl_m to a Wait's or a Blocked's line, reached at crawl_mps or slower, go with CrawlSpeed's
    // pedals (Frame::creep): the ACC's stop below 2 m/s comes late against the gearbox's idle creep (S50, S51).
    // CrawlSpeed brakes hard (its hold brake) only at the line: a truck faster than the creep's speed and than
    // drive_speed's creep profile (sqrt(2 crawl_profile_mps2 d) to the line) is given the wait less its stop from
    // the present speed at crawl_hold_mps2 after crawl_lag_s (not behind the truck; until it nearly stands,
    // crawl_still_mps, never forward again): it stops at the wait, then crawls on to it if short.
    double crawl_m=6,crawl_mps=3,crawl_profile_mps2=.5,crawl_hold_mps2=1.5,crawl_lag_s=.4,crawl_still_mps=.3;
    prediction::SweepOptions sweep;    // tolerance, wait_back_m (own, provider_s, front_m, trailer, path are set per call)
    prediction::PredictSettings predict;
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
    // Turn conflicts (docs/43), all optional:
    bool conflicts=false;              // turn_conflicts: the C9 decision instead of the stop line and free space rules
    double set_speed=NAN;              // m/s: drive_speed's cap without the junction and conflict caps (Go's profile); NaN: max(speed, 30 km/h)
    double accel=NAN;                  // m/s^2 along the heading
    double hitch=NAN;                  // tractor yaw - trailer yaw, rad (NaN: straight)
    bool trailer=true;                 // a trailer is coupled
    bool must_stop=false;              // the stop line in force is one the truck keeps (red, stop sign, barrier): no creep
    std::string predictor;             // "velocity" | "line" | "intent" (drive_speed's turn_predictor); empty: Settings::predict's
    const prediction::PlannedPaths* planned=nullptr;    // intent: the AI's plans (TrafficState's E4)
};

struct Frame {
    double cap=INFINITY;               // m/s (cap on); infinite: no junction caps the speed
    std::string cap_prefab;            // the span that gives it, its radius and the distance from the
    double cap_radius_m=INFINITY,cap_distance_m=NAN; // reference point to its start (<= 0: inside)
    double cap_span_mps=INFINITY;      // that span's own cap (cap is its profile before the span)
    std::string wide;                  // the wide turns in use ahead: "<uid> +1.25 m right", "" none
    std::vector<std::string> log;      // lines for drive.log
    // Turn conflicts (docs/43; empty with conflicts off):
    std::string plan;                  // "go", "slow", "wait", "creep", "blocked" of the span that decides; "" none
    double conflict_cap=INFINITY;      // m/s: Slow's and Creep's cap, Go's approach cap (drive_speed's cap `conflict`)
    double wait_line_s=NAN;            // provider s, StopPoint meaning: Wait's line, Creep's end, Blocked's
    bool creep=false;                  // drive_speed crawls to the wait line (CrawlSpeed) and holds there: a creep's end, or the
                                       // last crawl_m of a Wait or a Blocked (43-1b; the plan says which)
    bool inside=false;                 // 43-1b: the deciding span's body is in someone else's space (SpeedDecision::inside)
    double cost_ms=0;                  // 43-1b: the C9 time of every span decided in this update (0: none this frame)
    std::string turn;                  // the span that decides (its prefab uid)
    uint64_t deciding=0;               // the vehicle it decides on (front of its combination)
    double waited_s=0;                 // the truck stood at the wait this long
    std::string phase;                 // the interaction's phase ("none", "waiting", ...)
    nlohmann::json prediction;         // C9-5 record (null: none)
};

class Turns {
public:
    explicit Turns(Settings settings={}):s_(std::move(settings)) {}
    const Settings& settings() const {return s_;}
    void cap_settings(const JunctionCapSettings& cap) {s_.cap=cap;}
    // The rig's bodies and wheelbases for the plans made from now on.
    void set_rig(const control::RigModel& rig) {
        if(rig==rig_) return;
        rig_=rig;s_.vehicle=junction_path::Vehicle(rig);s_.rear_m=rig.trailer_rear_behind_base_m();
        s_.min_radius_m=std::max(Settings{}.min_radius_m,rig.wheelbase_m/std::tan(kMpcWheelLimitRad)+kRadiusReserveM);
    }

    // A newer revision of the lane file (LanePath::extend): spliced into the unspliced copy, and its
    // new points appended to the followed lane. Throws as LanePath::extend does (the caller then reads
    // the lane anew).
    size_t extend(LanePath& lane,const std::string& file);
    size_t extend_data(LanePath& lane,const nlohmann::json& data);
private:
    template<class Append> size_t extend_with(LanePath& lane,Append append);
public:
    // The provider's arc length of a lane distance on lane, and back (identity with start_s unless
    // lane is the one this object spliced).
    double provider_s(const LanePath& lane,double s) const {return holds(lane)?to_base(s)+base_->start_s:lane.start_s+s;}
    double lane_s(const LanePath& lane,double provider) const {return holds(lane)?to_lane(provider-base_->start_s):provider-lane.start_s;}

    // Once per control frame with the lane in use (it may be rebuilt here) and its path's junction spans.
    Frame update(LanePath& lane,const std::vector<Span>& spans,const Inputs& in);

    size_t plans() const {return plans_;}                 // plan() calls so far
    size_t splices() const {return splices_.size();}
    // The wide turns in the followed lane: lane distance from, to.
    std::vector<std::pair<double,double>> wide_spans(const LanePath& lane) const {
        std::vector<std::pair<double,double>> out;
        if(holds(lane)) for(const auto& sp:splices_) if(!sp.knots.empty()) out.emplace_back(sp.knots.front().first,sp.knots.back().first);
        return out;
    }
    // The state of the junction with this prefab uid, for tests and the log: planned, wide, committed, the
    // chosen candidate (shift; where its path leaves and rejoins the lane, provider s; its length less
    // the lane's), the candidates tried and the plan's clear.
    struct State {
        bool known=false,planned=false,wide=false,committed=false,turn=false,clear=false;
        double shift_m=0,s_from=NAN,s_to=NAN,length_delta_m=0;size_t candidates=0;
        double trailer_out_m=NAN,lane_trailer_out_m=NAN;   // the chosen's and the lane as is's trailer outside the region (plan)
    };
    State state(const std::string& prefab) const;
    // Turn conflicts' state of the junction with this prefab uid (nullptr: none), for tests and records.
    const prediction::SpeedDecision* decision(const std::string& prefab) const {const auto* c=conflict(prefab);return c && c->decided?&c->d:nullptr;}
    const prediction::Interaction* interaction(const std::string& prefab) const {const auto* c=conflict(prefab);return c?&c->ia:nullptr;}
    const prediction::EgoSweep* sweep(const std::string& prefab) const {const auto* c=conflict(prefab);return c && c->swept?&c->sweep:nullptr;}
    const junction_path::Plan* plan_of(const std::string& prefab) const {
        for(const auto& [key,t]:turns_) if(t.span.prefab==prefab && t.planned) return &t.plan;
        return nullptr;
    }

private:
    struct Turn {
        Span span;
        bool planned=false,committed=false,wide=false,scene=false;
        long long lane_revision=0,scene_version=-2;
        junction_path::Plan plan;double offset=0;    // provider s of the plan's arc length 0
        std::string error;
        double occupied_t=-INFINITY;
        std::string said;
        std::optional<junction_path::Constraints> constraints;   // turn conflicts: the plan's constraints
    };
    // Turn conflicts per span (docs/43).
    struct Conflict {
        Span span;
        prediction::EgoSweep sweep;bool swept=false;double sweep_from=NAN,sweep_roll=NAN;uint64_t sweep_geometry=0;bool sweep_shifted=false;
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
    struct Splice {std::string key;double from=0,to=0;std::vector<Xy> path;std::vector<std::pair<double,double>> knots;}; // provider s; knots (lane s, base s)
    struct Held {bool valid=false;long long path_id=0;double start_s=0;size_t n=0;std::array<double,6> xy{};};

    Settings s_;
    std::optional<LanePath> base_;    // the lane as the provider wrote it
    std::vector<Splice> splices_;     // in s order
    control::RigModel rig_;
    std::map<std::string,Turn> turns_;
    Held held_;
    size_t plans_=0;uint64_t geometry_=0;
    std::map<std::string,std::pair<uint64_t,double>> radius_;   // span key -> (geometry, radius)
    std::map<std::string,Conflict> conflicts_;
    prediction::StandingTracker standing_;
    prediction::SceneSpace scene_space_;long long scene_space_version_=-3;
    double last_conflict_check_=-INFINITY;

    static std::string key(const Span& span) {return span.prefab+"@"+std::to_string(std::llround(span.s*10));}
    static std::string side_word(int side) {return side>0?"left":"right";}
    static std::string number(double v) {char b[32];std::snprintf(b,sizeof b,"%.2f",v);return b;}
    static std::string shift_text(const Turn& t,size_t i) {return "+"+number(t.plan.candidates.at(i).shift_m)+" m "+side_word(-t.plan.side);}
    static std::string shift_text(const Turn& t) {return shift_text(t,t.plan.chosen);}
    static std::string outer_text(const Turn& t,size_t i) {return "body "+number(std::max(0.0,t.plan.candidates.at(i).excess(-t.plan.side)))+" m over the outer lane edge";}

    // ---- the lane object drive_speed holds
    void remember(const LanePath& lane);
    bool holds(const LanePath& lane) const;
    // A lane that is not the one held: the same path read again (its first point on the copy: keep the
    // splices that are still on it) or another path (start over).
    void sync(LanePath& lane,Frame& out);
    double held_progress_=0;   // the followed lane's last progress (the log of a replaced lane)
    double last_check_=-INFINITY;   // when the plans and the free space were last looked at

    // The followed lane: the unspliced copy with each splice's path in place; progress_base: the
    // reference point's distance on the copy.
    void rebuild(LanePath& lane,double progress_base,bool tracked);
    double to_base(double l) const;
    double to_lane(double b) const;
    void set_splice(const Turn& t,bool on);
    void drop_uncommitted(LanePath& lane);

    // ---- the wide turns
    // Turn conflicts' stage 1 constraints for a junction (base lane arc length for wait_s) and their key.
    junction_path::Constraints constraints(const Span& span,const Inputs& in) const;
    // The same constraints for the plan: the same vehicles within 0.5 m, the wait within 1 m.
    static bool same(const std::optional<junction_path::Constraints>& a,const std::optional<junction_path::Constraints>& b);
    static std::string radius_note(const junction_path::Plan& p,double min_radius_m) {
        if(p.radius_ok || !p.turn) return "";
        return "; the truck cannot follow this path (radius "+number(p.best().min_radius_m)+" m, under "+number(min_radius_m)+" m)";
    }
    void plan_turn(Turn& t,const Scene& scene,const junction_path::Constraints* constraints=nullptr);
    double inner_trailer(const Turn& t) const {
        const auto& b=t.plan.baseline_own_lane;
        return t.plan.side>0?b.trailer_left:b.trailer_right;
    }
    std::string lane_text(const Turn& t) const {
        const double inner=inner_trailer(t);
        return std::isfinite(inner)?"trailer "+number(std::max(0.0,inner))+" m over the inner lane edge":"trailer inside the lane";
    }
    // The candidate wanted now (wide: index, else the lane as is) and the wide one (the plan's chosen
    // while the lane as is is followed); key: what was decided, without the numbers that move every
    // frame (a new key is a new log line); text: the log line ("" for no turn).
    struct Choice {bool wide=false;size_t index=0,nominal=0;std::string key,text;};
    Choice decide(Turn& t,const Inputs& in,double progress_base);
    void wide_turns(LanePath& lane,const std::vector<Span>& spans,const Inputs& in,double progress_base,Frame& out);

    // ---- turn conflicts (docs/43)
    void turn_conflicts(const LanePath& lane,const std::vector<Span>& spans,const Inputs& in,bool look,Frame& out);
    void decide_conflict(const LanePath& lane,Conflict& c,double la,double end,const Inputs& in,Frame& out);
    nlohmann::json record(const Conflict& c,const prediction::Prediction& p,const std::string& what,double cost_ms) const;

    // ---- the speed cap
    void speed_cap(const LanePath& lane,const std::vector<Span>& spans,const Inputs& in,Frame& out);
};

} // namespace junction_turn
