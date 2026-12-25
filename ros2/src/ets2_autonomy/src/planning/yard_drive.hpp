#pragma once
#include "control/standstill.hpp"
// drive_speed's yard mode (S43, P2-11f) without ROS: the yard library folder it reads, what the start
// button does, and the threads that plan. gt_drive_node.cpp wires them to the topics, the yard session
// (planning/yard_session.hpp) and the maneuver (control/maneuver.hpp).
//
// choose_yard_library(root, game): the folder <root>/<game>/ (C8: map_lane_provider
// --export-yard-library writes <root>/<game version>/ with index.json last). Without it (or without a
// game version) the newest version folder that has an index.json, with a warning; never a refusal
// (docs/01: no version gates in reading tools). The provider's own work folders (<v>.tmp-<pid>,
// <v>.old-<time>) are left out. Newest: dotted versions compared part by part as numbers
// (1.62.3.3 < 1.62.3.10 < 1.63.0.1); a part that is not a number sorts below any number ("unknown").
//
// yard_button(): the autopilot's start button (the pad's engage_buttons, LB+RT) in the standby, or while
// the yard mode drives:
//   - the yard mode drives: cancel (stop, parking brake: the session's cancel, the maneuver's ending);
//   - yard mode off, no library, the truck on a lane (LCC can take it: lane_fit settled; except a park
//     whose spot the player chose: the company's marker may be beside the road), or not in a known yard
//     (C8 rule 2: bbox + 20 m): the autopilot as before (it says "not on a lane" itself);
//   - the session ready for a task (couple, exit, park after the choice), or ended (failed, aborted,
//     cancelled) with its task's conditions still there: start it (the session plans);
//   - waiting for the player's choice with the drive over the company's marker possible (S48: the yard
//     file's marker not under the tractor; also on a lane): start it (the session plans that drive);
//   - otherwise waiting for the player's choice, at the marker, checking the choice for a skip, dropping
//     or waiting for the delivery: refused with what to do;
//   - otherwise (nothing to do in the yard: no job, the truck not in the trailer's yard, ...): the
//     autopilot, the session's reason said.
//
// yard_handover(): after the autopilot stopped destination_arrived (pending) in or at a known yard, the yard
// mode starts the session's task without the start button: the yard mode and its hand-over on, the truck
// standing (below standing_mps, 1 km/h), in a known yard (on a lane too: a route often ends on the road at the
// entrance), the session ready for a task (couple, park after the choice, free park). Idle or checking the
// choice for a skip, or still rolling: wait (the caller gives up after a few seconds); anything else: no hand-over, why said.
//
// YardPlanWorker: run_yard_plan() (up to time_limit_s per candidate) on a thread of its own per request,
// so the 50 Hz control loop never waits; finished results are taken one at a time (YardSession::on_plan
// keeps one). A result of an older request still arrives; the session ignores a plan id it does not wait
// for. The destructor waits for running plans (at most one plan's time).
//
// read_yard_route(file): the provider's route file (follow-lane.route.json next to the follow file: frame_id
// world, polyline [[x, y, z], ...]; "unavailable" without a GPS destination) as the session's route. The
// file has no C1 lane ids, so lane_ids stays empty and the exit's branches on the route are the ones within
// route_near_m of the polyline. No file, unreadable, another frame or unavailable: an empty route.
#include "planning/yard_session.hpp"
#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstddef>
#include <deque>
#include <exception>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

namespace planning {

// -1, 0, 1 as a < b, a == b, a > b (the header's rule).
inline int compare_versions(const std::string& a,const std::string& b) {
    const auto parts=[](const std::string& v) {
        std::vector<std::string> out;std::string part;
        for(const char c:v) {if(c=='.') {out.push_back(part);part.clear();} else part+=c;}
        out.push_back(part);
        return out;
    };
    const auto number=[](const std::string& p)->std::optional<unsigned long long> {
        if(p.empty() || p.size()>18 || !std::all_of(p.begin(),p.end(),[](unsigned char c) {return std::isdigit(c)!=0;})) return std::nullopt;
        return std::stoull(p);
    };
    const auto pa=parts(a),pb=parts(b);
    for(std::size_t i=0;i<std::max(pa.size(),pb.size());++i) {
        if(i>=pa.size()) return -1;
        if(i>=pb.size()) return 1;
        const auto na=number(pa[i]),nb=number(pb[i]);
        if(na && nb) {if(*na!=*nb) return *na<*nb?-1:1;continue;}
        if(na!=nb) return na?1:-1;   // a number above a word
        if(pa[i]!=pb[i]) return pa[i]<pb[i]?-1:1;
    }
    return 0;
}

struct YardLibraryChoice {
    std::filesystem::path dir;        // empty: no folder to read
    std::string version;              // the folder's name
    std::string warning;              // "" when the game's own folder was found
    std::vector<std::string> folders; // the version folders seen (with index.json)
};

inline YardLibraryChoice choose_yard_library(const std::filesystem::path& root,const std::string& game_version) {
    namespace fs=std::filesystem;
    YardLibraryChoice out;
    std::error_code error;
    if(root.empty()) {out.warning="no yard library folder given";return out;}
    if(!fs::is_directory(root,error)) {out.warning="no yard library folder "+root.string();return out;}
    for(fs::directory_iterator it(root,error),end;!error && it!=end;it.increment(error)) {
        if(!it->is_directory(error)) continue;
        const auto name=it->path().filename().string();
        if(name.find(".tmp-")!=std::string::npos || name.find(".old-")!=std::string::npos) continue;
        if(fs::is_regular_file(it->path()/"index.json",error)) out.folders.push_back(name);
    }
    std::sort(out.folders.begin(),out.folders.end(),[](const std::string& a,const std::string& b) {return compare_versions(a,b)<0;});
    if(out.folders.empty()) {out.warning="no yard library (a folder with index.json) under "+root.string();return out;}
    if(!game_version.empty() && std::find(out.folders.begin(),out.folders.end(),game_version)!=out.folders.end()) {
        out.version=game_version;out.dir=root/game_version;return out;
    }
    out.version=out.folders.back();out.dir=root/out.version;
    out.warning=(game_version.empty()?std::string("the game version is unknown"):"no yard library for game "+game_version)+
                ": using the newest, "+out.version;
    return out;
}

// ---- The start button.
enum class YardButton {Autopilot,Start,Cancel,Refuse};
inline const char* to_string(YardButton b) {
    switch(b) {
    case YardButton::Autopilot: return "autopilot";case YardButton::Start: return "start";
    case YardButton::Cancel: return "cancel";case YardButton::Refuse: return "refuse";
    }
    return "?";
}
struct YardButtonInputs {
    bool enabled=false;               // drive_speed's yard parameter
    bool library=false;               // a library was read
    bool running=false;               // the yard mode drives (armed)
    bool on_lane=false;               // LCC could take the lane (lane_fit settled)
    bool in_yard=false;               // find_by_position found a yard
    YardTask task=YardTask::None;
    YardSessionState state=YardSessionState::Idle;
    std::string reason;               // the session's
    bool marker_drive=false;          // the session's: the start request would drive over the company's marker (S48)
};
struct YardButtonDecision {YardButton action=YardButton::Autopilot;std::string why;};

inline YardButtonDecision yard_button(const YardButtonInputs& in) {
    using S=YardSessionState;
    if(in.running) return {YardButton::Cancel,"the start button while the yard mode drives"};
    if(!in.enabled) return {YardButton::Autopilot,"the yard mode is off"};
    if(!in.library) return {YardButton::Autopilot,"no yard library"};
    const bool park_chosen=in.task==YardTask::Park && in.state!=S::Idle && (in.state!=S::WaitChoice || in.marker_drive);
    if(in.on_lane && !park_chosen) return {YardButton::Autopilot,"on a lane"};
    if(!in.in_yard) return {YardButton::Autopilot,"not in a known yard"};
    const std::string what=std::string(to_string(in.task));
    switch(in.state) {
    case S::Ready:
        if(in.task!=YardTask::None) return {YardButton::Start,what+" ready"};
        break;
    case S::Failed:case S::Aborted:case S::Cancelled:
        if(in.task!=YardTask::None) return {YardButton::Start,what+" again (it ended "+to_string(in.state)+(in.reason.empty()?"":": "+in.reason)+")"};
        break;
    case S::WaitChoice:
        if(in.marker_drive) return {YardButton::Start,"the drive over the company's marker"};
        return {YardButton::Refuse,in.reason.empty()?"choose the parking spot first: Enter on the company's marker under the tractor, then a difficulty":in.reason};
    case S::AtMarker: return {YardButton::Refuse,"at the company's marker: the HUD activation is being checked"};
    case S::SkipCheck: return {YardButton::Refuse,"the choice is being checked for a skip; press again in a few seconds"};
    case S::Uncoupling:case S::WaitDelivery: return {YardButton::Refuse,"the trailer is being dropped; waiting for the delivery"};
    case S::Planning:case S::Replanning:case S::Executing:case S::WaitLane:
        return {YardButton::Refuse,"the "+what+" is in progress ("+to_string(in.state)+")"};
    case S::Idle:case S::Done:
        break;
    }
    return {YardButton::Autopilot,"nothing to do in the yard"+(in.reason.empty()?std::string():" ("+in.reason+")")};
}

// ---- The hand-over at the route's end.
enum class YardHandover {None,Wait,Start};
struct YardHandoverInputs {
    bool pending=false;               // the autopilot ended destination_arrived and nothing started since
    bool enabled=false,handover=false,library=false;   // the yard mode, its hand-over, a library read
    bool in_yard=false;
    double speed_mps=0;
    double standing_mps=standstill::yard_handover;
    YardTask task=YardTask::None;
    YardSessionState state=YardSessionState::Idle;
    std::string reason;
};
struct YardHandoverDecision {YardHandover action=YardHandover::None;std::string why;};

inline YardHandoverDecision yard_handover(const YardHandoverInputs& in) {
    using S=YardSessionState;
    if(!in.pending) return {YardHandover::None,"no arrival"};
    if(!in.enabled) return {YardHandover::None,"the yard mode is off"};
    if(!in.handover) return {YardHandover::None,"the hand-over is off: the start button starts the yard mode"};
    if(!in.library) return {YardHandover::None,"no yard library"};
    if(!(std::abs(in.speed_mps)<in.standing_mps)) {
        char text[96];std::snprintf(text,sizeof text,"the truck moves (%.1f km/h)",std::abs(in.speed_mps)*3.6);
        return {YardHandover::Wait,text};
    }
    if(!in.in_yard) return {YardHandover::None,"the route's end is not in a known yard"};
    const std::string what=to_string(in.task);
    switch(in.state) {
    case S::Ready:
        if(in.task!=YardTask::None) return {YardHandover::Start,what+" ready"};
        break;
    case S::Idle:case S::SkipCheck: return {YardHandover::Wait,in.reason.empty()?std::string(to_string(in.state)):in.reason};
    case S::WaitChoice: return {YardHandover::None,"the park waits for the player's choice"};
    default: break;
    }
    return {YardHandover::None,what+" "+to_string(in.state)+(in.reason.empty()?"":": "+in.reason)};
}

// ---- The route.
inline YardRoute yard_route_from_json(const nlohmann::json& j) {
    YardRoute r;
    if(!j.is_object() || j.contains("unavailable")) return r;
    if(const auto f=j.find("frame_id");f!=j.end() && f->is_string() && f->get<std::string>()!="world") return r;
    const auto p=j.find("polyline");
    if(p==j.end() || !p->is_array()) return r;
    for(const auto& q:*p) {
        if(!q.is_array() || q.size()<2 || !q[0].is_number() || !q[1].is_number()) continue;
        const double x=q[0].get<double>(),y=q[1].get<double>();
        if(std::isfinite(x) && std::isfinite(y)) r.polyline.push_back({x,y});
    }
    return r;
}
inline YardRoute read_yard_route(const std::string& file) {
    if(file.empty()) return {};
    try {
        std::ifstream in(file,std::ios::binary);
        if(!in) return {};
        return yard_route_from_json(nlohmann::json::parse(in));
    } catch(const std::exception&) {return {};}
}

// ---- Planning threads.
class YardPlanWorker {
public:
    YardPlanWorker()=default;
    YardPlanWorker(const YardPlanWorker&)=delete;
    YardPlanWorker& operator=(const YardPlanWorker&)=delete;
    ~YardPlanWorker() {for(auto& j:jobs_) if(j.thread.joinable()) j.thread.join();}

    void start(YardPlanRequest request) {
        reap();
        auto done=std::make_shared<std::atomic<bool>>(false);
        Job job;job.done=done;
        job.thread=std::thread([this,r=std::move(request),done]() {
            YardPlanResult res;
            try {res=run_yard_plan(r);}
            catch(const std::exception& e) {res=YardPlanResult{};res.plan_id=r.plan_id;res.ok=false;res.why=std::string("the planner threw: ")+e.what();}
            {std::scoped_lock lock(mutex_);results_.push_back(std::move(res));}
            done->store(true);
        });
        jobs_.push_back(std::move(job));
    }
    // The oldest finished result, if any.
    std::optional<YardPlanResult> take() {
        std::scoped_lock lock(mutex_);
        if(results_.empty()) return std::nullopt;
        auto r=std::move(results_.front());results_.pop_front();
        return r;
    }
    // Plans still running (finished threads are joined here).
    std::size_t running() {
        reap();
        return jobs_.size();
    }
private:
    struct Job {std::thread thread;std::shared_ptr<std::atomic<bool>> done;};
    void reap() {
        for(auto it=jobs_.begin();it!=jobs_.end();) {
            if(it->done->load()) {if(it->thread.joinable()) it->thread.join();it=jobs_.erase(it);}
            else ++it;
        }
    }
    std::vector<Job> jobs_;
    std::mutex mutex_;
    std::deque<YardPlanResult> results_;
};

// One line for drive.log: a plan's outcome (time, the candidate taken, length, changes of direction).
inline std::string yard_plan_line(const YardPlanResult& r,YardPlanKind kind) {
    char text[320];
    if(r.ok) std::snprintf(text,sizeof text,"Yard: plan %llu (%s) ready in %.0f ms: %s, %.1f m, %d change(s) of direction",
                           static_cast<unsigned long long>(r.plan_id),to_string(kind),r.ms,r.label.c_str(),r.plan.length_m,r.plan.cusps);
    else std::snprintf(text,sizeof text,"Yard: plan %llu (%s) failed after %.0f ms: %s",static_cast<unsigned long long>(r.plan_id),to_string(kind),r.ms,r.why.c_str());
    return text;
}

} // namespace planning
