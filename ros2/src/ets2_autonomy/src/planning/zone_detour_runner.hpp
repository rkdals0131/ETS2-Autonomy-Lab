#pragma once
// drive_speed's side of the zone detour (planning/zone_detour.hpp): the local map fed from the occupancy
// grids, the sweeps and plans on a worker thread (never in the control loop), and per frame the decision as
// a stop line (lane s), a trajectory to drive, or a hand-over text. No ROS.
#include "control/lane_gap.hpp"
#include "control/rig_model.hpp"
#include "control/trajectory.hpp"
#include "perception/local_map.hpp"
#include "planning/zone_detour.hpp"
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <future>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace planning {

struct ZoneRunnerInput {
    double t_s=0;
    bool enabled=false;
    LowSpeedZone zone;
    double x=0,y=0,yaw=0;                 // base_link
    double hitch=NAN;                     // NaN without a trailer
    double front_rad=0,speed_mps=0;
    double decel_mps2=1.5,margin_m=2,planner_hold_m=NAN;
    std::vector<std::array<double,2>> lane;double lane_s0=0;   // the followed lane around the truck, s of its first point
    std::vector<TrafficObject> actors;
    bool driving=false;                   // the detour's maneuver (or another) controls the truck
    bool barrier_stop=false;              // ZoneDetourInput::barrier_stop
};

struct ZoneRunnerOutput {
    ZoneCall call=ZoneCall::None;
    double hold_s=NAN;                    // P stops at this lane s (Hold, Plan)
    std::optional<control::Trajectory> drive;
    std::string handover;
    std::vector<std::string> log;
};

class ZoneDetourRunner {
public:
    explicit ZoneDetourRunner(const control::RigModel& model,const ZoneDetourSettings& settings={},const perception::LocalMapSettings& map={})
        :model_(model),settings_(settings),detour_(settings),map_(map) {}
    // The rig model of the next plans (the tractor's tag axle).
    void set_model(const control::RigModel& model) {model_=model;}

    // 오프라인 재생에서만 다음 제어 주기 전에 현재 작업을 마친다. 결과는 원래 step 경로에서 받는다.
    void wait_for_pending() const {if(job_.valid()) job_.wait();}
    void on_grid(const perception::GridFrame& f,double t_s) {map_.integrate(f,t_s);}
    const perception::LocalObstacleMap& map() const {return map_;}
    void detour_ended(bool done) {if(done) detour_.detour_done();}

    ZoneRunnerOutput step(const ZoneRunnerInput& in) {
        ZoneRunnerOutput out;
        if(job_.valid() && job_.wait_for(std::chrono::seconds(0))==std::future_status::ready) take(in.t_s,out);
        const ZoneLane lane(in.lane,in.lane_s0);
        if(!lane.valid()) return out;
        const bool trailer=std::isfinite(in.hitch);
        const auto p=control::state_from_base(in.x,in.y,in.yaw,trailer?in.hitch:0.0,model_);
        const double s_now=lane.project(p.x,p.y).s;
        const bool on=in.enabled && in.zone.inside;
        if(on && !in.driving && !job_.valid() && !(in.t_s<next_sweep_t_)) {
            launch(in,false);
            next_sweep_t_=in.t_s+sweep_every_s;
        }
        ZoneDetourInput d;
        d.t_s=in.t_s;d.enabled=in.enabled;d.zone=in.zone;d.speed_mps=in.speed_mps;d.s_now=s_now;d.driving=in.driving;
        d.decel_mps2=in.decel_mps2;d.margin_m=in.margin_m;d.planner_hold_m=in.planner_hold_m;
        d.plan_running=job_.valid() && job_plan_;d.barrier_stop=in.barrier_stop;
        d.sweep=has_sweep_?&sweep_:nullptr;d.sweep_t_s=sweep_t_;
        const auto decision=detour_.decide(d);
        out.call=decision.call;
        if(decision.call==ZoneCall::Hold || decision.call==ZoneCall::Plan) out.hold_s=s_now+decision.hold_m;
        if(decision.call!=last_call_ && !decision.text.empty()) out.log.push_back("Zone detour: "+std::string(to_string(decision.call))+": "+decision.text);
        last_call_=decision.call;
        if(decision.call==ZoneCall::Plan && !job_.valid()) {
            detour_.plan_started();
            launch(in,true);
            out.log.push_back("Zone detour: planning (try "+std::to_string(detour_.tries())+")");
        }
        if(decision.call==ZoneCall::Handover) out.handover=decision.text;
        return out;
    }

    static constexpr double sweep_every_s=1;

private:
    void launch(const ZoneRunnerInput& in,bool plan) {
        ZoneRequest r;
        r.id=++id_;r.plan=plan;r.t_s=in.t_s;r.lane=in.lane;r.lane_s0=in.lane_s0;r.zone=in.zone;r.map=map_;
        // The ACC follows the moving vehicles; only a standing one holds the truck here.
        auto actors=in.actors;
        if(!plan) std::erase_if(actors,[this](const auto& o) {return std::abs(o.speed)>=settings_.standing_mps;});
        r.vehicles=vehicle_polygons(actors,in.x,in.y,settings_.vehicle_radius_m,settings_.vehicle_margin_m);
        r.trailer=std::isfinite(in.hitch);
        r.start={in.x,in.y,in.yaw,r.trailer?in.hitch:0.0,in.front_rad};
        r.model=model_;r.settings=settings_;
        job_plan_=plan;job_t_=in.t_s;
        job_=std::async(std::launch::async,[r=std::move(r)] {return run_zone_request(r);});
    }
    void take(double t_s,ZoneRunnerOutput& out) {
        auto r=job_.get();
        if(!job_plan_) {sweep_=std::move(r);sweep_t_=job_t_;has_sweep_=true;return;}
        detour_.plan_finished(t_s,r.plan.ok,r.why);
        char text[240];
        if(r.plan.ok) {
            std::snprintf(text,sizeof text,"Zone detour: plan %llu ready in %.0f ms (world %.0f ms): %.1f m, %s, largest offset %.1f m",
                          static_cast<unsigned long long>(r.id),r.plan.ms,r.world_ms,r.plan.length_m,
                          r.plan.offset_m!=0?"shifted lane":"search",r.plan.max_lateral_m);
            out.drive=std::move(r.plan.trajectory);
        } else std::snprintf(text,sizeof text,"Zone detour: plan %llu failed after %.0f ms: %s",static_cast<unsigned long long>(r.id),r.plan.ms,r.why.c_str());
        out.log.push_back(text);
    }

    control::RigModel model_;
    ZoneDetourSettings settings_;
    ZoneDetour detour_;
    perception::LocalObstacleMap map_;
    std::future<ZoneResult> job_;bool job_plan_=false;double job_t_=0;
    ZoneResult sweep_;double sweep_t_=NAN;bool has_sweep_=false;
    double next_sweep_t_=-1e300;
    std::uint64_t id_=0;
    ZoneCall last_call_=ZoneCall::None;
};

} // namespace planning
