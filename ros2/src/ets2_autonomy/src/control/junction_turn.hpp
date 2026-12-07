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
//  - Choice: the plan's candidate when it beats the lane as is (a shift > 0). Plan::clear false (no
//    candidate keeps the tractor in the region with its 0.35 m margin): the least-bad one only when
//    its body without the margin stays inside (tractor_body_out_m <= 0), else the lane as is.
//  - Free space: the plan's outside_own_lane spans that the wide turn adds: those on the outer side
//    (opposite plan.side) and any with the tractor; a trailer-only span on the inner side is the
//    corner cut, which the lane as is cuts deeper (P2-4a), and is not checked. Each is an area from
//    the lane's band edge out to the excess plus lateral_m (0.5 m), along_m (2 m) longer at both
//    ends. Every traffic GT box (parked ones too; an AI trailer moves at its tractor's speed; another
//    level is left out, lane_gap.hpp's other_level), moved on at constant velocity along its heading
//    every step_s (0.25 s) from now until the truck's rear end (rear_m behind the reference point)
//    leaves the last area (passing_time: the truck's speed, slowing to the plan's cap at the curve
//    rule's deceleration, never slower; at most 30 s), must stay out of them. An occupied area
//    gives the lane as is; it is taken again after free_hold_s (1 s) free. Plans and the free space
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
//  - Commit: once the reference point is within commit_m (3 m) of a junction's shift start, its
//    choice is final (the wide path or the lane as is), even if the area fills later (the ACC and the
//    emergency logic then act) or a newer lane or scene arrives. A choice not yet made by then is the
//    lane as is ("too late").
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
//    truck's occupancy (EgoSweep from the truck with its hitch angle, or from sweep_before_m 30 m before
//    the span: before that point, or a trailer whose angle is unknown, aligned there; to the rear end
//    sweep_after_m 5 m past the span or the wide path's end), the traffic's
//    predictions (velocity or line), the s-t decision (turns: the other vehicle always has priority)
//    and the creep. Every check_every_s (0.1 s); the sweep again after the truck moved sweep_every_m (2 m)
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
struct Span {double s=0,s_end=0;std::string prefab;};

// A lane file event as a span (type junction with finite s <= s_end), else none.
inline std::optional<Span> span_event(const nlohmann::json& e) {
    if(!e.is_object() || !e.contains("type") || !e.at("type").is_string() || e.at("type").get<std::string>()!="junction") return std::nullopt;
    if(!e.contains("s") || !e.at("s").is_number() || !e.contains("s_end") || !e.at("s_end").is_number()) return std::nullopt;
    const double s=e.at("s").get<double>(),s_end=e.at("s_end").get<double>();
    if(!std::isfinite(s) || !std::isfinite(s_end) || s_end<s) return std::nullopt;
    return Span{s,s_end,e.contains("prefab") && e.at("prefab").is_string()?e.at("prefab").get<std::string>():std::string()};
}
// The junction events of a lane file's events array, in s order.
inline std::vector<Span> span_events(const nlohmann::json& events) {
    std::vector<Span> out;
    if(events.is_array()) for(const auto& e:events) if(auto span=span_event(e)) out.push_back(*span);
    std::stable_sort(out.begin(),out.end(),[](const Span& a,const Span& b) {return a.s<b.s;});
    return out;
}

namespace detail {
struct FileVersion {
    std::filesystem::file_time_type time{};std::uintmax_t size=0;bool known=false;
    bool same(const FileVersion& o) const {return known && o.known && time==o.time && size==o.size;}
};
inline FileVersion file_version(const std::string& file) {
    FileVersion v;std::error_code error;
    try {
        v.time=std::filesystem::last_write_time(file,error);
        if(!error) v.size=std::filesystem::file_size(file,error);
        v.known=!error;
    } catch(const std::exception&) {v.known=false;}
    return v;
}
} // namespace detail

// The junction events of the lane file drive_speed follows, parsed once per version of the file
// (modification time and size, as LaneSource and SpeedLimitSource). Only a file of the lane's path
// counts (the events' s are that path's): while the file already belongs to another path the last
// spans read for the lane's path stay in use.
class SpanSource {
public:
    const std::vector<Span>& spans(const std::string& file,long long path_id) {
        const auto version=detail::file_version(file);
        if(!(file==file_ && version.same(version_))) {
            file_.clear();version_={};
            try {
                std::ifstream input(file);
                if(input) {
                    const auto data=nlohmann::json::parse(input);
                    ++parses_;
                    read_path_=data.value("path_id",0LL);read_=span_events(data.value("events",nlohmann::json::array()));
                    if(version.known) {file_=file;version_=version;}
                }
            } catch(const std::exception&) {}   // a file being replaced: the last spans stay
        }
        if(read_path_==path_id && !file_.empty()) {kept_path_=path_id;kept_=read_;kept_valid_=true;}
        return kept_valid_ && kept_path_==path_id?kept_:none_;
    }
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
    Scene scene() {
        const auto version=detail::file_version(file_);
        if(!version.known) {data_.reset();version_={};return {};}
        if(!version.same(version_)) {
            try {
                std::ifstream input(file_);
                if(input) {data_=nlohmann::json::parse(input);version_=version;++parses_;}
            } catch(const std::exception&) {}
        }
        return data_?Scene{&*data_,(long long)parses_}:Scene{};
    }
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
inline std::optional<Occupant> occupant(const LanePath& lane,const std::vector<Area>& areas,const std::vector<TrafficObject>& actors,double window_s,
                                        double reference_s,double ego_z,double grade,const FreeSpaceSettings& s={}) {
    if(lane.points.size()<2 || areas.empty()) return std::nullopt;
    const double half=lane.width/2;
    std::optional<Occupant> best;
    for(const auto& area:areas) {
        const double from=area.s-s.along_m,to=area.s_end+s.along_m;
        const auto mid=lane.at((from+to)/2);
        const double area_radius=(to-from)/2+area.reach_m+2;
        for(const auto& a:actors) {
            uint64_t front=combination_of(actors,a.id);double speed=a.speed;
            if(front!=a.id) for(const auto& f:actors) if(f.id==front) {speed=f.speed;break;}
            speed=std::isfinite(speed)?std::max(0.0,speed):0.0;
            const double box=std::hypot(a.length,a.width)/2;
            if(std::hypot(a.x-mid.x,a.y-mid.y)>area_radius+box+speed*window_s) continue;
            if(other_level(a,ego_z,grade,(from+to)/2-reference_s)) continue;
            const double c=std::cos(a.yaw),sn=std::sin(a.yaw);
            for(double t=0;t<=window_s+1e-9;t+=s.step_s) {
                if(best && t>=best->t) break;
                const double x=a.x+c*speed*t,y=a.y+sn*speed*t;
                const auto p=lane.project(x,y,from-s.search_m,to+s.search_m);
                if(!std::isfinite(p.d) || p.segment+1>=lane.points.size()) continue;
                const auto& A=lane.points[p.segment];const auto& B=lane.points[p.segment+1];
                const double phi=a.yaw-std::atan2(B.y-A.y,B.x-A.x);
                const double ext_s=std::abs(std::cos(phi))*a.length/2+std::abs(std::sin(phi))*a.width/2;
                const double ext_d=std::abs(std::sin(phi))*a.length/2+std::abs(std::cos(phi))*a.width/2;
                // A projection at the searched stretch's ends is a box beyond it.
                if(p.s<=from-s.search_m+1e-6 || p.s>=to+s.search_m-1e-6) continue;
                if(p.s+ext_s<from || p.s-ext_s>to) continue;
                const double out=p.offset*area.side;   // toward the area's side
                if(out+ext_d<half || out-ext_d>area.reach_m) continue;
                best=Occupant{a.id,t};
                break;
            }
        }
    }
    return best;
}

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

// ---------------------------------------------------------------- the manager drive_speed holds

struct Settings {
    JunctionCapSettings cap;
    double cap_horizon_m=700;          // spans capped this far ahead of the reference point
    double plan_ahead_m=100;           // a span is planned once its start is this close to the front bumper
    double plan_before_m=90,plan_after_m=110; // the unspliced lane given to plan() around the span
    double near_m=60;                  // scene lines this close to the lane over the span are bands
    double commit_m=3;                 // the reference point this close to the shift start: the choice is final
    double rear_m=.478+5.066+7.045;    // reference point to the trailer's rear end (junction_path::Vehicle hitch + trailer_rear, S48)
    double free_hold_s=1;              // an occupied area is taken again after this long free
    double stop_offset_m=.5;           // a stop line where the wide path is this far off the lane: lane as is while it holds
    double stop_margin_m=2;            // the front bumper stops this far before a stop line (drive_speed's stop_margin_m)
    double max_window_s=30;            // the free space is checked at most this far ahead in time
    double check_every_s=.1;           // plans and free space looked at this often (the commit: every frame)
    double reset_fraction=.75,reset_allowance_m=1; // shifts up to reset_fraction * lane width - allowance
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
    double front_m=4.66;               // reference point to the front bumper, m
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
    const prediction::PlannedCurves* planned=nullptr;   // intent: the AI's planned junction curves (TrafficState's E4)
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

    // A newer revision of the lane file (LanePath::extend): spliced into the unspliced copy, and its
    // new points appended to the followed lane. Throws as LanePath::extend does (the caller then reads
    // the lane anew).
    size_t extend(LanePath& lane,const std::string& file) {
        if(!holds(lane) || splices_.empty()) return lane.extend(file);
        const auto before=base_->points.size();
        const auto added=base_->extend(file);
        lane.revision=base_->revision;lane.end_reason=base_->end_reason;
        if(added) {
            std::vector<std::array<double,2>> tail;
            for(auto i=before;i<base_->points.size();++i) tail.push_back({base_->points[i].x,base_->points[i].y});
            lane.extend(tail);
            remember(lane);++geometry_;
        }
        return added;
    }
    // The provider's arc length of a lane distance on lane, and back (identity with start_s unless
    // lane is the one this object spliced).
    double provider_s(const LanePath& lane,double s) const {return holds(lane)?to_base(s)+base_->start_s:lane.start_s+s;}
    double lane_s(const LanePath& lane,double provider) const {return holds(lane)?to_lane(provider-base_->start_s):provider-lane.start_s;}

    // Once per control frame with the lane in use (it may be rebuilt here) and its path's junction spans.
    Frame update(LanePath& lane,const std::vector<Span>& spans,const Inputs& in) {
        Frame out;
        sync(lane,out);
        const double progress_base=to_base(lane.progress);
        const bool look_c9=in.conflicts && !(in.t-last_conflict_check_<s_.check_every_s && in.t>=last_conflict_check_);
        if(look_c9) {last_conflict_check_=in.t;if(in.actors) standing_.update(in.t,*in.actors,s_.predict.stopped_mps);}
        if(in.paths) wide_turns(lane,spans,in,progress_base,out);
        else drop_uncommitted(lane);
        if(in.cap) speed_cap(lane,spans,in,out);
        if(in.conflicts) turn_conflicts(lane,spans,in,look_c9,out);
        else if(!conflicts_.empty()) {conflicts_.clear();standing_.clear();}
        for(const auto& [key,turn]:turns_) if(turn.wide) out.wide+=(out.wide.empty()?"":", ")+turn.span.prefab+" "+shift_text(turn);
        held_progress_=lane.progress;
        return out;
    }

    size_t plans() const {return plans_;}                 // plan() calls so far
    size_t splices() const {return splices_.size();}
    // The state of the junction with this prefab uid, for tests and the log: planned, wide, committed, the
    // chosen candidate (shift; where its path leaves and rejoins the lane, provider s; its length less
    // the lane's), the candidates tried and the plan's clear.
    struct State {
        bool known=false,planned=false,wide=false,committed=false,turn=false,clear=false;
        double shift_m=0,s_from=NAN,s_to=NAN,length_delta_m=0;size_t candidates=0;
        double trailer_out_m=NAN,lane_trailer_out_m=NAN;   // the chosen's and the lane as is's trailer outside the region (plan)
    };
    State state(const std::string& prefab) const {
        for(const auto& [key,t]:turns_) {
            if(t.span.prefab!=prefab) continue;
            State out{true,t.planned,t.wide,t.committed,t.plan.turn,t.plan.clear};
            out.candidates=t.plan.candidates.size();
            if(t.plan.turn) {
                const auto& b=t.plan.best();
                out.shift_m=b.shift_m;out.s_from=b.s_from+t.offset;out.s_to=b.s_to+t.offset;out.length_delta_m=t.plan.length_delta_m;
                out.trailer_out_m=b.trailer_out_m;out.lane_trailer_out_m=t.plan.candidates.front().trailer_out_m;
            }
            return out;
        }
        return {};
    }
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
        prediction::EgoSweep sweep;bool swept=false;double sweep_from=NAN;uint64_t sweep_geometry=0;bool sweep_shifted=false;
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
    static std::string shift_text(const Turn& t) {return "+"+number(t.plan.best().shift_m)+" m "+side_word(-t.plan.side);}

    // ---- the lane object drive_speed holds
    void remember(const LanePath& lane) {
        held_.valid=lane.points.size()>=2;
        if(!held_.valid) return;
        held_.path_id=lane.path_id;held_.start_s=lane.start_s;held_.n=lane.points.size();
        const auto& a=lane.points.front();const auto& m=lane.points[held_.n/2];const auto& b=lane.points.back();
        held_.xy={a.x,a.y,m.x,m.y,b.x,b.y};
    }
    bool holds(const LanePath& lane) const {
        if(!held_.valid || !base_ || lane.path_id!=held_.path_id || lane.start_s!=held_.start_s || lane.points.size()!=held_.n) return false;
        const auto& a=lane.points.front();const auto& m=lane.points[held_.n/2];const auto& b=lane.points.back();
        return std::array<double,6>{a.x,a.y,m.x,m.y,b.x,b.y}==held_.xy;
    }
    // A lane that is not the one held: the same path read again (its first point on the copy: keep the
    // splices that are still on it) or another path (start over).
    void sync(LanePath& lane,Frame& out) {
        if(holds(lane)) return;
        ++geometry_;
        bool same=false;
        if(base_ && lane.points.size()>=2 && lane.path_id==base_->path_id && lane.start_s>=base_->start_s-1e-9) {
            const auto q=base_->at(lane.start_s-base_->start_s);
            same=std::hypot(q.x-lane.points.front().x,q.y-lane.points.front().y)<.01;
        }
        const double progress=lane.progress;const bool tracked=lane.tracked;
        if(!same) {
            for(const auto& [k,t]:turns_)
                if(t.wide && t.committed && base_ && to_base(held_progress_)<t.plan.best().s_to+t.offset-base_->start_s)
                    out.log.push_back("junction "+t.span.prefab+": the lane was replaced during the wide turn; following the new lane as is");
            splices_.clear();turns_.clear();radius_.clear();
            base_=lane;remember(lane);
            return;
        }
        base_=lane;
        const double end=base_->start_s+base_->points.back().s;
        std::erase_if(splices_,[&](const Splice& sp){return sp.from<base_->start_s || sp.to>end;});
        rebuild(lane,progress,tracked);
    }
    double held_progress_=0;   // the followed lane's last progress (the log of a replaced lane)
    double last_check_=-INFINITY;   // when the plans and the free space were last looked at

    // The followed lane: the unspliced copy with each splice's path in place; progress_base: the
    // reference point's distance on the copy.
    void rebuild(LanePath& lane,double progress_base,bool tracked) {
        const auto& base=*base_;
        std::vector<std::array<double,2>> xy;std::vector<double> arc;
        const auto push=[&](double x,double y) {
            if(!xy.empty() && xy.back()[0]==x && xy.back()[1]==y) return;
            arc.push_back(xy.empty()?0:arc.back()+std::hypot(x-xy.back()[0],y-xy.back()[1]));
            xy.push_back({x,y});
        };
        size_t i=0;
        for(auto& sp:splices_) {
            const double from=sp.from-base.start_s,to=sp.to-base.start_s;
            for(;i<base.points.size() && base.points[i].s<from;++i) push(base.points[i].x,base.points[i].y);
            sp.knots.clear();
            double last_base=from;
            for(const auto& q:sp.path) {
                push(q[0],q[1]);
                const auto p=base.project(q[0],q[1],std::max(0.0,from-1),to+1);
                last_base=std::clamp(std::max(last_base,p.s),from,to);
                if(sp.knots.empty() || arc.back()>sp.knots.back().first) sp.knots.emplace_back(arc.back(),last_base);
            }
            for(;i<base.points.size() && base.points[i].s<=to;++i) {}
        }
        for(;i<base.points.size();++i) push(base.points[i].x,base.points[i].y);
        LanePath out(xy,base.width);
        // The file's fields with the points (end_reason: the fifth drive's route end arrival never matched
        // after the lane's first revision, 2026-12-01 23:47:11, P1-16).
        out.start_s=base.start_s;out.path_id=base.path_id;out.revision=base.revision;out.end_reason=base.end_reason;out.fit_half_m=lane.fit_half_m;
        out.progress=std::max(0.0,to_lane(progress_base));out.tracked=tracked;
        lane=std::move(out);
        remember(lane);++geometry_;
    }
    double to_base(double l) const {
        double shift=0;
        for(const auto& sp:splices_) {
            if(sp.knots.empty()) continue;
            if(l<sp.knots.front().first) return l-shift;
            if(l<=sp.knots.back().first) {
                const auto it=std::lower_bound(sp.knots.begin(),sp.knots.end(),l,[](const auto& k,double v){return k.first<v;});
                if(it==sp.knots.begin()) return it->second;
                const auto& a=*(it-1);const auto& b=*it;
                return a.second+(b.second-a.second)*(l-a.first)/(b.first-a.first);
            }
            shift=sp.knots.back().first-sp.knots.back().second;
        }
        return l-shift;
    }
    double to_lane(double b) const {
        double shift=0;
        for(const auto& sp:splices_) {
            if(sp.knots.empty()) continue;
            if(b<sp.knots.front().second) return b+shift;
            if(b<=sp.knots.back().second) {
                const auto it=std::lower_bound(sp.knots.begin(),sp.knots.end(),b,[](const auto& k,double v){return k.second<v;});
                if(it==sp.knots.begin()) return it->first;
                const auto& p=*(it-1);const auto& q=*it;
                return q.second>p.second?p.first+(q.first-p.first)*(b-p.second)/(q.second-p.second):q.first;
            }
            shift=sp.knots.back().first-sp.knots.back().second;
        }
        return b+shift;
    }
    void set_splice(const Turn& t,bool on) {
        std::erase_if(splices_,[&](const Splice& sp){return sp.key==key(t.span);});
        if(!on) return;
        const auto& best=t.plan.best();
        splices_.push_back({key(t.span),best.s_from+t.offset,best.s_to+t.offset,t.plan.path,{}});
        std::sort(splices_.begin(),splices_.end(),[](const Splice& a,const Splice& b){return a.from<b.from;});
    }
    void drop_uncommitted(LanePath& lane) {
        bool changed=false;
        for(auto& [k,t]:turns_) if(t.wide && !t.committed) {t.wide=false;set_splice(t,false);changed=true;}
        if(changed) rebuild(lane,to_base(lane.progress),lane.tracked);
    }

    // ---- the wide turns
    // Turn conflicts' stage 1 constraints for a junction (base lane arc length for wait_s) and their key.
    junction_path::Constraints constraints(const Span& span,const Inputs& in) const {
        junction_path::Constraints c;
        const auto& base=*base_;
        const double a=span.s-base.start_s,b=span.s_end-base.start_s;
        if(std::isfinite(in.stop_s)) c.wait_s=in.stop_s-base.start_s-s_.stop_margin_m-in.front_m;
        if(!in.actors) return c;
        const double progress=to_base(held_progress_);
        for(const auto& o:*in.actors) {
            if(!o.parked && standing_.stopped_s(o.id,in.t)<s_.predict.standing_s) continue;
            const auto p=base.project(o.x,o.y,std::max(0.0,a-s_.plan_before_m),b+s_.plan_after_m);
            if(!std::isfinite(p.d) || p.d>s_.near_m/2) continue;
            if(other_level(o,in.ego_z,in.grade,p.s-progress)) continue;
            const double lane_heading=base.segment_heading(p.s);
            if(std::abs(p.offset)<=base.width/2 && std::cos(o.yaw-lane_heading)>std::cos(s_.lead_heading_deg*junction_path::detail::pi/180)) continue;
            c.obstacles.push_back({o.id,o.x,o.y,o.yaw,o.length+2*s_.standing_margin_m,o.width+2*s_.standing_margin_m});
        }
        std::sort(c.obstacles.begin(),c.obstacles.end(),[](const auto& x,const auto& y){return x.id<y.id;});
        return c;
    }
    // The same constraints for the plan: the same vehicles within 0.5 m, the wait within 1 m.
    static bool same(const std::optional<junction_path::Constraints>& a,const std::optional<junction_path::Constraints>& b) {
        if(!a || !b) return !a && !b;
        if(std::isfinite(a->wait_s)!=std::isfinite(b->wait_s) || (std::isfinite(a->wait_s) && std::abs(a->wait_s-b->wait_s)>=1)) return false;
        if(a->obstacles.size()!=b->obstacles.size()) return false;
        for(size_t i=0;i<a->obstacles.size();++i) {
            const auto& p=a->obstacles[i];const auto& q=b->obstacles[i];
            if(p.id!=q.id || std::hypot(p.x-q.x,p.y-q.y)>.5) return false;
        }
        return true;
    }
    static std::string radius_note(const junction_path::Plan& p,double min_radius_m) {
        if(p.radius_ok || !p.turn) return "";
        return "; the truck cannot follow this path (radius "+number(p.best().min_radius_m)+" m, under "+number(min_radius_m)+" m)";
    }
    void plan_turn(Turn& t,const Scene& scene,const junction_path::Constraints* constraints=nullptr) {
        const auto& base=*base_;
        const double a=t.span.s-base.start_s,b=t.span.s_end-base.start_s;
        std::vector<Xy> xy,around;double first=NAN;
        for(const auto& p:base.points) {
            if(p.s<a-s_.plan_before_m) continue;
            if(p.s>b+s_.plan_after_m) break;
            if(xy.empty()) first=p.s;
            xy.push_back({p.x,p.y});
            if(p.s>=a && p.s<=b) around.push_back({p.x,p.y});
        }
        for(const double s:{a,(a+b)/2,b}) {const auto q=base.at(s);around.push_back({q.x,q.y});}
        ++plans_;t.planned=true;t.error.clear();t.plan={};
        t.lane_revision=base.revision;t.scene_version=scene.version;t.scene=scene.json!=nullptr;
        if(xy.size()<2) {t.error="no lane around it";return;}
        std::vector<junction_path::Band> bands;
        if(scene.json) try {bands=junction_path::bands_from_scene(*scene.json,base.width,around,s_.near_m);} catch(const std::exception&) {t.scene=false;}
        auto set=s_.path;
        set.delays.clear();
        const double limit=s_.reset_fraction*base.width-s_.reset_allowance_m;
        std::vector<double> shifts{0};
        for(const double h:s_.path.shifts) if(h>0 && h<=limit+1e-9) shifts.push_back(h);
        set.shifts=shifts;
        junction_path::Constraints c;
        if(constraints) {
            set.min_radius_m=s_.min_radius_m;
            c=*constraints;
            if(std::isfinite(c.wait_s)) c.wait_s-=first;
        }
        try {t.plan=junction_path::plan(xy,base.width,a-first,b-first,bands,s_.vehicle,set,c);}
        catch(const std::exception& e) {t.plan={};t.error=e.what();}
        t.offset=first+base.start_s;
    }
    double inner_trailer(const Turn& t) const {
        const auto& b=t.plan.baseline_own_lane;
        return t.plan.side>0?b.trailer_left:b.trailer_right;
    }
    std::string lane_text(const Turn& t) const {
        const double inner=inner_trailer(t);
        return std::isfinite(inner)?"trailer "+number(std::max(0.0,inner))+" m over the inner lane edge":"trailer inside the lane";
    }
    // The wide turn wanted now or the lane as is; key: what was decided, without the numbers that move
    // every frame (a new key is a new log line); text: the log line ("" for no turn).
    struct Choice {bool wide=false;std::string key,text;};
    Choice decide(Turn& t,const Inputs& in,double progress_base) {
        const std::string head="junction "+t.span.prefab+": ";
        if(!t.error.empty()) return {false,"error",head+"no plan ("+t.error+"); lane as is"};
        const auto& p=t.plan;
        if(!p.turn) return {false,"",""};
        const auto& best=p.best();
        const std::string scene=t.scene?"":" (no scene file: the lane's own band only)";
        const std::string radius=in.conflicts?radius_note(p,s_.min_radius_m):std::string();
        const std::string radius_key=radius.empty()?"":" radius";
        if(best.shift_m<=0 && best.delay_m<=0) {
            if(!p.clear) return {false,"blocked0"+radius_key,head+"no path keeps the tractor inside the junction's lanes ("+number(best.tractor_out_m)+" m out with its margin); lane as is, "+lane_text(t)+radius+scene};
            return {false,"zero"+radius_key,head+"lane as is (the plan's best: no wider path keeps the tractor in and the trailer further in), "+lane_text(t)+radius+scene};
        }
        const std::string wide_key="wide "+number(best.shift_m);
        std::string what=head+"wide turn "+shift_text(t)+", trailer "+number(best.trailer_out_m)+" m outside the junction's lanes (lane as is: "+lane_text(t)+")";
        if(!p.clear) {
            if(!(best.tractor_body_out_m<=0))
                return {false,"blocked",head+"no path keeps the tractor inside the junction's lanes (least-bad "+shift_text(t)+": body "+number(best.tractor_body_out_m)+" m out); lane as is, "+lane_text(t)+scene};
            what=head+"no path keeps the tractor "+number(s_.path.tractor_margin_m)+" m inside the junction's lanes; least-bad wide turn "+shift_text(t)+
                 " (its body inside), trailer "+number(best.trailer_out_m)+" m outside the junction's lanes";
        }
        const auto& base=*base_;
        const double from=best.s_from+t.offset-base.start_s,to=best.s_to+t.offset-base.start_s;
        if(!t.wide && progress_base>=from-s_.commit_m) return {false,"late",head+"planned too late (the truck is at the wide turn's start); lane as is"};
        for(const auto& sp:splices_) {
            if(sp.key==key(t.span) || sp.to<=best.s_from+t.offset || sp.from>=best.s_to+t.offset) continue;
            return {false,"overlap",head+"the wide turn overlaps the one before; lane as is"};
        }
        // Turn conflicts: the plan kept the stop line's condition; the timing is the C9 decision's.
        if(in.conflicts) return {true,wide_key+radius_key,what+radius+scene};
        if(std::isfinite(in.stop_s)) {
            const double wait=in.stop_s-base.start_s-s_.stop_margin_m;   // the front bumper waits there
            if(wait>from && wait<to) {
                const auto q=base.at(wait);double off=INFINITY;
                for(const auto& r:p.path) off=std::min(off,std::hypot(r[0]-q.x,r[1]-q.y));
                if(off>s_.stop_offset_m) return {false,"stop",head+"a stop line holds the truck where the wide turn is "+number(off)+" m off the lane; lane as is while it holds"};
            }
        }
        // The space the wide turn adds outside the lane's band.
        std::vector<Area> areas;
        double last=from;
        for(const auto& o:p.outside_own_lane) {
            if(o.side!=-p.side && !o.tractor) continue;
            areas.push_back({o.s+t.offset-base.start_s,o.s_end+t.offset-base.start_s,o.side,base.width/2+o.excess_m+s_.free.lateral_m});
            last=std::max(last,areas.back().s_end);
        }
        if(!areas.empty() && in.actors) {
            const double v_turn=junction_path::junction_speed_cap(best.min_radius_m);
            const double window=std::min(s_.max_window_s,passing_time(last+s_.rear_m-progress_base,in.speed,std::isfinite(v_turn)?v_turn:in.speed,
                                                                      t.span.s-base.start_s-progress_base,in.deceleration));
            if(const auto o=occupant(base,areas,*in.actors,window,progress_base,in.ego_z,in.grade,s_.free)) {
                t.occupied_t=in.t;
                char b[96];std::snprintf(b,sizeof b,"vehicle %llu in %.1f s",(unsigned long long)o->id,o->t);
                return {false,"occupied "+std::to_string(o->id),head+"lane as is, "+lane_text(t)+" (the wide turn's space "+side_word(-p.side)+" of the lane is occupied: "+b+")"};
            }
        }
        if(in.t-t.occupied_t<s_.free_hold_s) return {false,"hold",head+"lane as is, "+lane_text(t)+" (the wide turn's space was occupied; waiting for it to stay free)"};
        return {true,wide_key,what+scene};
    }
    void wide_turns(LanePath& lane,const std::vector<Span>& spans,const Inputs& in,double progress_base,Frame& out) {
        const auto& base=*base_;
        const double front=progress_base+in.front_m;
        // Passed junctions go (their splices stay behind the truck).
        std::erase_if(turns_,[&](const auto& item) {
            const auto& t=item.second;
            double end=t.span.s_end;
            if(t.plan.turn) end=std::max(end,t.plan.best().s_to+t.offset);
            return progress_base>end-base.start_s+s_.rear_m;
        });
        std::optional<Scene> scene;
        bool changed=false;
        const bool look=!(in.t-last_check_<s_.check_every_s && in.t>=last_check_);
        if(look) last_check_=in.t;
        for(const auto& span:spans) {
            if(!look) break;
            const double a=span.s-base.start_s,b=span.s_end-base.start_s;
            if(progress_base>b+s_.rear_m || a-front>s_.plan_ahead_m) continue;
            auto& t=turns_[key(span)];
            if(!t.planned) t.span=span;
            if(t.committed) continue;
            if(!scene) scene=in.scene?in.scene():Scene{};
            std::optional<junction_path::Constraints> cons;
            if(in.conflicts) cons=constraints(span,in);
            if(!t.planned || t.lane_revision!=base.revision || t.scene_version!=scene->version || !same(t.constraints,cons)) {
                const auto before=t.plan.turn?t.plan.path:std::vector<Xy>{};
                plan_turn(t,*scene,cons?&*cons:nullptr);t.constraints=cons;
                // A new path for a turn already spliced: put the new one in.
                if(t.wide && (!t.plan.turn || t.plan.path!=before)) {t.wide=false;set_splice(t,false);changed=true;}
            }
            const auto choice=decide(t,in,progress_base);
            if(choice.wide!=t.wide) {t.wide=choice.wide;set_splice(t,choice.wide);changed=true;}
            if(choice.key!=t.said) {if(!choice.text.empty()) out.log.push_back(choice.text);t.said=choice.key;}
        }
        if(changed) rebuild(lane,progress_base,lane.tracked);
        // Commit: the reference point within commit_m of the shift start.
        for(auto& [k,t]:turns_) {
            if(t.committed || !t.plan.turn) continue;
            const double from=t.plan.best().s_from+t.offset-base_->start_s;
            if(progress_base<from-s_.commit_m) continue;
            t.committed=true;
            if(t.plan.best().shift_m>0) out.log.push_back("junction "+t.span.prefab+": committed to "+(t.wide?"the wide turn "+shift_text(t):std::string("the lane as is")));
        }
    }

    // ---- turn conflicts (docs/43)
    void turn_conflicts(const LanePath& lane,const std::vector<Span>& spans,const Inputs& in,bool look,Frame& out) {
        if(!base_) return;
        const auto& base=*base_;
        const double x=lane.progress;
        // The end of each span's path on the followed lane: the span, or the wide path's rejoin.
        const auto end_of=[&](const Span& span) {
            double end=to_lane(span.s_end-base.start_s);
            if(const auto it=turns_.find(key(span));it!=turns_.end() && it->second.wide && it->second.plan.turn)
                end=std::max(end,to_lane(it->second.plan.best().s_to+it->second.offset-base.start_s));
            return end;
        };
        std::erase_if(conflicts_,[&](const auto& item){return x>end_of(item.second.span)+s_.rear_m+s_.sweep_after_m;});
        if(look && (in.scene || scene_space_version_!=-1)) {
            const Scene scene=in.scene?in.scene():Scene{};
            if(scene.version!=scene_space_version_) {
                scene_space_={};
                if(scene.json) try {scene_space_=prediction::scene_space(*scene.json);} catch(const std::exception&) {scene_space_={};}
                scene_space_version_=scene.version;
            }
        }
        Conflict* deciding=nullptr;Conflict* nearest=nullptr;
        for(const auto& span:spans) {
            const double la=to_lane(span.s-base.start_s),end=end_of(span);
            if(x>end+s_.rear_m || la-(x+in.front_m)>s_.plan_ahead_m) continue;
            auto& c=conflicts_[key(span)];
            c.span=span;
            if(look) decide_conflict(lane,c,la,end,in,out);
            if(!c.decided) continue;
            if(!nearest) nearest=&c;
            const auto plan=c.d.plan;
            // Slow's and Creep's cap, and Go's approach cap (43-1b).
            if(plan==prediction::Plan::Slow || plan==prediction::Plan::Creep || plan==prediction::Plan::Go) out.conflict_cap=std::min(out.conflict_cap,c.d.cap_mps);
            if((plan==prediction::Plan::Wait || plan==prediction::Plan::Creep || plan==prediction::Plan::Blocked) && std::isfinite(c.d.wait_line_s)
               && (!deciding || !std::isfinite(deciding->d.wait_line_s) || c.d.wait_line_s<deciding->d.wait_line_s)) deciding=&c;
            else if(plan==prediction::Plan::Slow && !deciding) deciding=&c;
        }
        Conflict* c=deciding?deciding:nearest;
        if(!c) return;
        const auto& d=c->d;
        out.plan=prediction::plan_name(d.plan);out.turn=c->span.prefab;out.inside=d.inside;
        if(d.plan==prediction::Plan::Wait || d.plan==prediction::Plan::Creep || d.plan==prediction::Plan::Blocked) {
            out.wait_line_s=d.wait_line_s;out.creep=d.plan==prediction::Plan::Creep;
        }
        // The last crawl_m to a Wait's or a Blocked's line, reached at crawl_mps or slower: CrawlSpeed's pedals to it
        // and its brake there (43-1b), until the plan changes.
        const bool stop=(d.plan==prediction::Plan::Wait || d.plan==prediction::Plan::Blocked) && std::isfinite(d.wait_line_s) && std::isfinite(d.wait_s);
        const double to=stop?d.wait_s-x:NAN;
        for(auto& [k,other]:conflicts_) if(&other!=c) {other.crawl=false;other.crawl_s=INFINITY;}
        if(!(to<=s_.crawl_m)) c->crawl=false;
        else if(!c->crawl && std::isfinite(in.speed) && in.speed<=s_.crawl_mps) c->crawl=true;
        if(!c->crawl) c->crawl_s=INFINITY;
        else {
            const double v=std::isfinite(in.speed)?std::max(0.0,in.speed):0.0;
            out.creep=true;
            out.conflict_cap=std::min(out.conflict_cap,std::max(s_.speed.interaction.creep_mps,std::min(v,s_.crawl_mps)));
            const bool fast=v>std::max(s_.speed.interaction.creep_mps,std::sqrt(2*s_.crawl_profile_mps2*std::max(0.0,to)));
            if(v<s_.crawl_still_mps) c->crawl_s=INFINITY;
            else if(fast) c->crawl_s=std::min(c->crawl_s,std::max(x,d.wait_s-(v*v/(2*s_.crawl_hold_mps2)+v*s_.crawl_lag_s)));
            if(std::isfinite(c->crawl_s)) out.wait_line_s=c->sweep.path_s_at(std::min(d.wait_s,c->crawl_s)+c->sweep.front_m+s_.stop_margin_m);
        }
        if(d.deciding>=0 && size_t(d.deciding)<d.conflicts.size()) out.deciding=d.conflicts[size_t(d.deciding)].front;
        out.waited_s=c->ia.waited(in.t);out.phase=prediction::Interaction::phase_name(c->ia.phase);
        out.prediction=c->record;
    }
    void decide_conflict(const LanePath& lane,Conflict& c,double la,double end,const Inputs& in,Frame& out) {
        const auto started=std::chrono::steady_clock::now();
        const auto& base=*base_;
        const double x=lane.progress;
        const std::string what="turn "+c.span.prefab;
        // Stage 2: the sweep of the path followed: from the truck with its hitch angle, or (a trailer whose angle
        // is unknown) from sweep_before_m before the span, the trailer aligned there.
        const bool from_truck=x>la-s_.sweep_before_m && (std::isfinite(in.hitch) || !in.trailer);
        const double from=from_truck?x:la-s_.sweep_before_m,to=end+s_.rear_m+s_.sweep_after_m;
        if(!c.swept || c.sweep_geometry!=geometry_ || (from_truck && !(std::abs(c.sweep_from-from)<s_.sweep_every_m)) || (!from_truck && c.sweep_from!=from)) {
            auto o=s_.sweep;
            const bool spliced=!splices_.empty() && holds(lane);
            o.own=spliced?&base:nullptr;
            o.provider_s=[&](double s){return provider_s(lane,s);};
            if(spliced) o.own_s=[&](double s){return to_base(s);};
            o.front_m=in.front_m;o.stop_margin_m=s_.stop_margin_m;o.trailer=in.trailer;o.path=s_.path;o.tractor_margin_m=s_.path.tractor_margin_m;
            c.sweep=prediction::ego_sweep(lane,s_.vehicle,from_truck && std::isfinite(in.hitch)?in.hitch:0.0,base.width,&scene_space_,std::max(0.0,from),to,.5,o);
            c.swept=true;c.sweep_from=from;c.sweep_geometry=geometry_;
            // The space the path needs (a line when it changes).
            const auto it=turns_.find(key(c.span));
            const bool wide=it!=turns_.end() && it->second.wide;
            const std::string path=wide?"path "+shift_text(it->second):std::string("lane as is");
            std::string need_key=path+" "+(std::isfinite(c.sweep.leave_s)?prediction::space_name(c.sweep.leave_space):"none");
            if(need_key!=c.need_said) {
                char b[200];
                if(std::isfinite(c.sweep.leave_s)) {
                    std::snprintf(b,sizeof b,"%s: %s needs %s from s %.0f to %s (body %.1f m out of its lane)",what.c_str(),path.c_str(),prediction::space_words(c.sweep.leave_space),
                                  c.sweep.path_s_at(c.sweep.leave_s),std::isfinite(c.sweep.back_s)?std::to_string(std::llround(c.sweep.path_s_at(c.sweep.back_s))).c_str():"its end",
                                  double(c.sweep.max_out_m));
                } else std::snprintf(b,sizeof b,"%s: %s stays in its lane",what.c_str(),path.c_str());
                out.log.push_back(b);c.need_said=need_key;
            }
        }
        // Stage 3: predictions.
        std::vector<prediction::Actor> actors;
        if(in.actors) actors=prediction::actors_from(*in.actors,&standing_,in.t);
        const prediction::PredictSettings* ps=&s_.predict;
        prediction::PredictSettings chosen;
        if(!in.predictor.empty() && in.predictor!=s_.predict.predictor) {chosen=s_.predict;chosen.predictor=in.predictor;ps=&chosen;}
        prediction::PredictContext ctx;
        ctx.lines=ps->predictor=="line" || ps->predictor=="intent"?&scene_space_.junction:nullptr;
        if(ps->predictor=="intent") {ctx.line_tags=&scene_space_.junction_tags;ctx.planned=in.planned;}
        ctx.ego_z=in.ego_z;ctx.grade=in.grade;ctx.stamp_s=in.t;
        {const auto here=lane.at(x);ctx.ego_x=here.x;ctx.ego_y=here.y;ctx.ego_yaw=lane.heading(x);}
        std::vector<Xy> zone;
        for(size_t i=0;i<c.sweep.stations.size();i+=4) {
            const auto& st=c.sweep.stations[i];
            if(!prediction::others(st.space)) continue;
            for(const auto& q:st.tractor) zone.push_back(q);
            if(std::isfinite(st.trailer[0][0])) for(const auto& q:st.trailer) zone.push_back(q);
        }
        ctx.zone=&zone;ctx.yielding=c.ia.yielding();
        const auto pred=prediction::predict(actors,ctx,*ps);
        // Stage 4 with the interaction.
        prediction::SpeedInputs si;
        si.t=in.t;si.speed=in.speed;si.accel=std::isfinite(in.accel)?in.accel:0.0;si.s_now=x;si.stop_line_s=in.stop_s;
        si.what=what;si.right=prediction::Right::Theirs;si.stop_margin_m=s_.stop_margin_m;si.must_stop=in.must_stop;
        si.last=c.decided?c.d.plan:prediction::Plan::Go;
        const double vset=std::isfinite(in.set_speed)?in.set_speed:std::max(std::isfinite(in.speed)?in.speed:0.0,30/3.6);
        double vj=INFINITY;
        {
            auto& cached=radius_[key(c.span)];
            const double lb=to_lane(c.span.s_end-base.start_s);
            if(cached.first!=geometry_) cached={geometry_,junction_radius(lane,la,lb)};
            vj=junction_cap(cached.second,s_.cap);
            if(x<la) si.caps={{float(x),float(vset)},{float(la),float(std::min(vset,vj))},{float(lb),float(vset)}};
            else si.caps={{float(x),float(std::min(vset,vj))},{float(lb),float(vset)}};
        }
        // Stage 1's Blocked while that vehicle still stands there (a committed plan is not made again) and the
        // truck has not passed the place.
        if(const auto it=turns_.find(key(c.span));it!=turns_.end() && it->second.planned && it->second.plan.blocked && in.actors) {
            const auto& t=it->second;
            const double at=std::isfinite(t.plan.blocked_s)?to_lane(t.plan.blocked_s+t.offset-base.start_s):NAN;
            bool standing=false;
            for(const auto& o:*in.actors) if(o.id==t.plan.blocked_by) standing=o.parked || standing_.stopped_s(o.id,in.t)>=s_.predict.standing_s;
            if(standing && !(at<x)) {si.blocked_by=t.plan.blocked_by;si.blocked_s=at;}
        }
        c.d=prediction::plan_speed(c.sweep,pred,si,c.ia,s_.speed);c.decided=true;
        if(c.d.key!=c.said) {if(!c.d.text.empty()) out.log.push_back(c.d.text);c.said=c.d.key;}
        const double cost=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
        out.cost_ms+=cost;
        c.record=record(c,pred,what,cost);
    }
    nlohmann::json record(const Conflict& c,const prediction::Prediction& p,const std::string& what,double cost_ms) const {
        const auto& d=c.d;const auto& w=c.sweep;
        const auto r1=[](double v){return std::isfinite(v)?nlohmann::json(std::round(v*10)/10):nlohmann::json();};
        nlohmann::json j={{"c9",prediction::c9_version},{"predictor",p.predictor},{"plan",prediction::plan_name(d.plan)},{"what",what},
            {"leave_s",r1(std::isfinite(w.leave_s)?w.path_s_at(w.leave_s):NAN)},{"back_s",r1(std::isfinite(w.back_s)?w.path_s_at(w.back_s):NAN)},
            {"wait_line_s",r1(d.wait_line_s)},{"cap_mps",r1(d.cap_mps)},{"go_in_s",r1(d.go_in_s)},
            {"conflicts",d.conflicts.size()},{"hypotheses",p.hypotheses.size()},{"cost_ms",std::round(cost_ms*100)/100},
            {"inside",d.inside},{"approach",d.approach},{"crawl",c.crawl}};
        if(d.deciding>=0 && size_t(d.deciding)<d.conflicts.size()) {
            const auto& k=d.conflicts[size_t(d.deciding)];
            const std::string why=k.hypothesis>=0 && size_t(k.hypothesis)<p.hypotheses.size()?p.hypotheses[size_t(k.hypothesis)].why:std::string();
            j["deciding"]={{"actor",k.front},{"source",prediction::source_name(k.source)},{"right",prediction::right_name(k.right)},
                           {"space",prediction::space_name(k.space)},{"s",{r1(w.path_s_at(k.s_lo)),r1(w.path_s_at(k.s_hi))}},
                           {"t",{r1(k.t_in),r1(k.t_out)}},{"margin_s",r1(k.margin_s)},{"ego",{r1(d.ego_in),r1(d.ego_out)}},{"why",why}};
        } else j["deciding"]=nullptr;
        const auto& ia=c.ia;
        j["interaction"]={{"phase",prediction::Interaction::phase_name(ia.phase)},{"other",ia.other},{"waited_s",r1(ia.waited(p.stamp_s))},
                          {"other_standing_s",r1(ia.other_standing(p.stamp_s))},{"creeps",ia.creeps}};
        return j;
    }

    // ---- the speed cap
    void speed_cap(const LanePath& lane,const std::vector<Span>& spans,const Inputs& in,Frame& out) {
        const auto& base=*base_;
        const double x=lane.progress;
        for(const auto& span:spans) {
            const double la=to_lane(span.s-base.start_s),lb=to_lane(span.s_end-base.start_s);
            if(lb<x || la-x>s_.cap_horizon_m) continue;
            auto& cached=radius_[key(span)];
            if(cached.first!=geometry_) cached={geometry_,junction_radius(lane,la,lb)};
            const double v=junction_cap(cached.second,s_.cap);
            if(!std::isfinite(v)) continue;
            const double cap=x>=la?v:std::sqrt(v*v+2*in.deceleration*(la-x));
            if(cap<out.cap) {out.cap=cap;out.cap_prefab=span.prefab;out.cap_radius_m=cached.second;out.cap_distance_m=la-x;out.cap_span_mps=v;}
        }
    }
};

} // namespace junction_turn
