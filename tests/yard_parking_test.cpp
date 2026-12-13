// S34: the yard planner and follower headers (planning/yard_map.hpp, planning/yard_planner.hpp,
// control/yard_follow.hpp) in closed loop on a kinematic plant.
//
//   yard_parking_test --fixture tests/fixtures/yard_synthetic.json
//       A synthetic C6 yard (docs/42): reverse parking at a dock and coupling to a parked trailer with the
//       measured model (docs/29, 2026-12-01) and a pedal plant without creep, one run with a 1 m knock to
//       exercise the replan signal. Checks success, the trajectories' validate() and the boundary.
//   yard_parking_test --study research/yard_parking [--out <csv>] [--models s24,measured] [--modes park,couple]
//                     [--yards <substring>] [--spots 1,2] [--trace-dir <dir>] [--time-scale 1] [--first-goal] [--debug]
//       The study's seven yards (out/scen/*.json + .grid, git-ignored; skipped with a message when absent):
//       every Unload spot parked and every Load spot coupled, once with the S24 model and plant
//       (research/yard_parking README: L1 3.158, c 0.478, L2 7.851, lock 0.94 x 0.70, 3 frame delay,
//       VirtualEps plant, speed as a 0.3 s lag) and once with the measured ones (control/rig_model.hpp,
//       steering plant of turn-20261201-182135, pedals and brake of turn-20261201-194657). Rows in the
//       study's results.csv columns (variant header_s24 / header_measured) for its summary script.
//       --first-goal: couple with the first closed-loop goal found and no reverse turn limit.
#include "control/rig_model.hpp"
#include "control/trajectory.hpp"
#include "control/virtual_eps.hpp"
#include "control/yard_follow.hpp"
#include "planning/yard_map.hpp"
#include "planning/yard_planner.hpp"
#include "rig_plant.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

namespace {

namespace fs=std::filesystem;
using json=nlohmann::json;
constexpr double pi=std::numbers::pi;
constexpr double deg=pi/180;

int failures=0;
bool g_debug=false;   // --debug: phase changes and plans of the closed loop
bool g_first_goal=false;
void check(bool ok,const std::string& what) {
    if(!ok) {std::cerr<<"FAIL "<<what<<"\n";++failures;}
}

json read_json(const fs::path& f) {
    std::ifstream in(f);
    if(!in) throw std::runtime_error("Cannot open "+f.string());
    json j;in>>j;return j;
}

planning::YardPolygon poly_of(const json& a) {
    planning::YardPolygon p;
    for(const auto& q:a) p.push_back({q[0].get<double>(),q[1].get<double>()});
    return p;
}

// C6 yard file -> YardMap (what yard_planner_node will do).
planning::YardMap read_c6(const json& j) {
    if(j.value("format","")!="ets2-yard") throw std::runtime_error("not an ets2-yard file");
    planning::YardMap m;
    m.company=j.value("company","");m.city=j.value("city","");m.company_item_uid=j.value("company_item_uid","");
    m.prefab_uid=j.value("prefab_uid","");m.descriptor=j.value("descriptor","");
    if(j.contains("company_point")) m.company_point={j["company_point"][0].get<double>(),j["company_point"][1].get<double>()};
    for(const auto& s:j["spots"]) {
        planning::YardSpot p;
        p.index=s["index"];p.uid=s.value("uid","");
        p.depot=s["depot"]=="load"?planning::YardDepot::Load:planning::YardDepot::Unload;
        p.difficulty=s["difficulty"].is_string()?s["difficulty"].get<std::string>():"";
        p.trailer_length_m=s["trailer_length_m"].is_number()?s["trailer_length_m"].get<double>():std::nan("");
        p.trailer_type=s.value("trailer_type","");
        p.x=s["x"];p.y=s["y"];p.z=s.value("z",0.0);p.yaw=s["yaw"];
        m.spots.push_back(p);
    }
    for(const auto& p:j["outlines"]) m.outlines.push_back(poly_of(p));
    for(const auto& p:j["obstacles"]) m.obstacles.push_back(poly_of(p));
    for(const auto& p:j["yard_roads"]) m.yard_roads.push_back(poly_of(p));
    for(const auto& e:j["entrances"]) m.entrances.push_back({e["x"].get<double>(),e["y"].get<double>(),e["yaw_in"].get<double>(),e.value("how","")});
    return m;
}

// Study scenario (make_scenarios.py output, local coordinates) -> YardMap with its one gate.
planning::YardMap read_scenario(const json& j) {
    planning::YardMap m;
    m.company=j["company"];m.city=j["city"];m.descriptor=j["descriptor"];
    for(const auto& s:j["spots"]) {
        planning::YardSpot p;
        p.index=s["index"];p.depot=s["depot"]=="Load"?planning::YardDepot::Load:planning::YardDepot::Unload;
        p.difficulty=s["difficulty"].get<std::string>();
        p.x=s["x"];p.y=s["y"];p.yaw=s["yaw"];
        m.spots.push_back(p);
    }
    for(const auto& p:j["outlines"]) m.outlines.push_back(poly_of(p));
    for(const auto& p:j["blocks"]) m.obstacles.push_back(poly_of(p));
    for(const auto& r:j["roads"]) m.yard_roads.push_back({{r[0][0].get<double>(),r[0][1].get<double>()},{r[1][0].get<double>(),r[1][1].get<double>()}});
    m.entrances.push_back({j["gate"]["x"].get<double>(),j["gate"]["y"].get<double>(),j["gate"]["yaw_in"].get<double>(),j["gate"]["why"].get<std::string>()});
    return m;
}

// ---------------------------------------------------------------- plant (tests/rig_plant.hpp)
struct PlantConfig {
    control::RigModel rig;            // the true vehicle
    rig_plant::SteerPlant steer;
    int delay_frames=0;
    bool pedals=true;                 // pedal plant (measured) or a first-order speed lag (S24)
    double speed_tau=.3,accel_max=1.0;
    rig_plant::PedalSettings pedal;
    double shift_s=.6;                // the maneuver mode's gear change at a standstill (assumed)

    static PlantConfig measured() {
        PlantConfig p;p.steer=rig_plant::SteerPlant::measured();
        return p;
    }
    static PlantConfig s24() {
        PlantConfig p;p.rig=control::RigModel::research_s24();p.steer.virtual_eps=true;p.delay_frames=3;p.pedals=false;
        return p;
    }
};

struct Truth {
    bool trailer=true;
    double spot_x=0,spot_y=0,spot_yaw=0;  // park: the spot; couple: the target trailer's rear end (the Load spot)
    double tol_radius=1.2,tol_yaw=10*deg;                       // park (S23 candidate)
    double ctol_lat=.25,ctol_lon=.5,ctol_yaw=5*deg;             // couple (assumed)
};

struct Result {
    bool success=false,planned=false;std::string why;
    double first_plan_ms=0,plan_ms=0;int first_stage=0,expansions=0,cl_tries=0,replans=0,plans=0;
    int plan_cusps=0;double plan_length=0;
    int cusps=0;double distance=0,time=0,max_beta=0,max_pen=0,max_lat=0;
    double err_lon=0,err_lat=0,err_th=0,err_beta=0;
    int invalid_trajectories=0;std::string invalid_text;
    double max_point_gap=0;
};

struct RunSetup {
    const planning::YardPlanner* planner=nullptr;
    control::YardFollowSettings follow;
    PlantConfig plant;
    Truth truth;
    double time_limit_s=900;int max_replans=4;
    double knock_at_s=-1,knock_lateral_m=0;   // move the truck sideways once (tests the replan signal)
};

Result run_case(const RunSetup& R,const planning::YardStart& start,std::ostream* trace,std::ostream* plans) {
    Result r;
    const auto& model=R.planner->model();
    const auto& P=R.plant;
    const bool trailer=R.truth.trailer;
    control::YardFollower follower(model,R.follow);
    control::RigState s=control::state_from_base(start.x_m,start.y_m,start.yaw_rad,trailer?start.hitch_rad:0.0,P.rig,start.following_hitches);
    double applied=0,v=0,t=0,next_control=.003,command=0;
    int gear=1;double shift_timer=0;
    std::deque<double> pipe(std::size_t(P.delay_frames),0.0);
    VirtualEps eps;
    bool need_plan=true;int plan_id=0;bool knocked=false;
    control::YardPhase last_phase=control::YardPhase::Idle;std::size_t last_segment=99;
    double v_target=0;control::Pedals pedals{0,.3};
    rig_plant::PedalPlant pedal_plant(P.pedal);
    constexpr double game_dt=1.0/60,control_dt=.02;
    const auto final_errors=[&] {
        const double ux=std::cos(R.truth.spot_yaw),uy=std::sin(R.truth.spot_yaw);
        if(trailer) {
            const auto re=control::park_point_pose(s,P.rig);
            r.err_lon=(re.x-R.truth.spot_x)*ux+(re.y-R.truth.spot_y)*uy;r.err_lat=-(re.x-R.truth.spot_x)*uy+(re.y-R.truth.spot_y)*ux;
            r.err_th=control::trailer_yaw_error(s,P.rig,R.truth.spot_yaw);r.err_beta=s.hitch;
            return std::hypot(r.err_lat,r.err_lon)<=R.truth.tol_radius && std::abs(r.err_th)<=R.truth.tol_yaw;
        }
        const double kx=R.truth.spot_x+P.rig.trailer_rear_m*ux,ky=R.truth.spot_y+P.rig.trailer_rear_m*uy;   // the trailer stands still
        const auto f=control::kingpin_pose(s,P.rig);
        r.err_lon=(f.x-kx)*ux+(f.y-ky)*uy;r.err_lat=-(f.x-kx)*uy+(f.y-ky)*ux;r.err_th=control::wrap_angle(s.yaw-R.truth.spot_yaw);r.err_beta=0;
        return std::abs(r.err_lat)<=R.truth.ctol_lat && std::abs(r.err_lon)<=R.truth.ctol_lon && std::abs(r.err_th)<=R.truth.ctol_yaw;
    };
    for(long n=0;t<R.time_limit_s;++n) {
        t=double(n)*game_dt;
        if(R.knock_at_s>=0 && !knocked && t>=R.knock_at_s) {
            knocked=true;s.x+=-R.knock_lateral_m*std::sin(s.yaw);s.y+=R.knock_lateral_m*std::cos(s.yaw);
        }
        for(;next_control<=t;next_control+=control_dt) {
            const auto base=control::base_pose(s,P.rig);
            if(need_plan) {
                if(std::abs(v)>.01) {v_target=0;pedals={0,.3};command=eps.command(applied,0,applied,v,control_dt,{});continue;}
                need_plan=false;
                if(r.plans>0) ++r.replans;
                if(r.replans>R.max_replans) {r.why="too many replans";goto done;}
                const planning::YardStart st{base.x,base.y,base.yaw,trailer?s.hitch:0.0,applied*model.front_per_unit,s.following_hitches};
                const auto p=R.planner->plan(st,r.plans>0,std::uint64_t(++plan_id));
                ++r.plans;r.plan_ms+=p.ms;r.expansions+=p.expansions;r.cl_tries+=p.cl_tries;
                if(r.plans==1) {r.first_plan_ms=p.ms;r.planned=p.ok;r.first_stage=p.stage;}
                if(!p.ok) {r.why="plan: "+p.why;goto done;}
                const auto problem=control::validate(p.trajectory);
                if(!problem.empty()) {++r.invalid_trajectories;if(r.invalid_text.empty()) r.invalid_text=problem;}
                for(std::size_t k=1;k<p.trajectory.points.size();++k) {
                    const auto& a=p.trajectory.points[k-1];const auto& b=p.trajectory.points[k];
                    r.max_point_gap=std::max(r.max_point_gap,std::hypot(b.x_m-a.x_m,b.y_m-a.y_m));
                }
                if(r.plans==1) {r.plan_cusps=p.cusps;r.plan_length=p.length_m;}
                if(g_debug) std::printf("    t %.2f plan %d: %s, %.0f ms stage %d, %d change(s) of direction, %.1f m\n",t,r.plans,p.ok?"ok":p.why.c_str(),p.ms,p.stage,p.cusps,p.length_m);
                if(plans) {
                    int seg=0;
                    for(std::size_t k=0;k<p.trajectory.points.size();++k) {
                        const auto& q=p.trajectory.points[k];
                        if(k && q.direction!=p.trajectory.points[k-1].direction) ++seg;
                        const auto st2=control::state_from_base(q.x_m,q.y_m,q.yaw_rad,trailer?q.hitch_rad:0.0,model,q.following_hitches);
                        const auto ax=control::trailer_axle_pose(st2,model);
                        *plans<<plan_id-1<<','<<seg<<','<<q.direction<<','<<st2.x<<','<<st2.y<<','<<st2.yaw<<','<<(trailer?q.hitch_rad:0.0)<<','<<q.steer_wheel_rad<<','<<ax.x<<','<<ax.y<<'\n';
                    }
                }
                const auto text=follower.set(p.trajectory);
                if(!text.empty()) {r.why="follower refused: "+text;goto done;}
            }
            control::YardFollowInput in;
            in.t_s=next_control;in.x_m=base.x;in.y_m=base.y;in.yaw_rad=base.yaw;
            in.hitch_rad=trailer?s.hitch:std::nan("");in.speed_mps=v;in.steer_applied=applied;in.gear=gear;
            in.following_hitches=s.following_hitches;
            const auto o=follower.update(in);
            if(g_debug && (o.phase!=last_phase || o.segment!=last_segment)) {
                std::printf("    t %.2f %s seg %zu dir %+d gear %+d v %+.2f cusps %d remaining %.2f %s\n",next_control,control::to_string(o.phase),o.segment,o.direction,gear,v,o.cusps,
                            o.remaining_m,control::to_string(o.reason));
                last_phase=o.phase;last_segment=o.segment;
            }
            if(o.phase==control::YardPhase::Drive) r.max_lat=std::max(r.max_lat,std::abs(o.lateral_m));
            r.cusps=o.cusps;
            if(o.phase==control::YardPhase::Done) {
                if(final_errors()) {r.success=true;goto done;}
                r.why="final error (truth)";goto done;
            }
            if(o.phase==control::YardPhase::Replan && o.standing) {need_plan=true;r.why=control::to_string(o.reason);}
            command=eps.command(o.steer_unit,0,applied,v,control_dt,{});
            v_target=o.speed_mps;pedals={o.throttle,o.brake};
            if(o.phase==control::YardPhase::ChangeGear && o.standing && gear!=o.direction) {
                shift_timer+=control_dt;
                if(shift_timer>=P.shift_s) {gear=o.direction;shift_timer=0;}
            } else shift_timer=0;
            if(!P.pedals) gear=o.direction!=0?o.direction:gear;   // the lag plant takes the signed speed
        }
        // Steering plant.
        const double active=pipe.empty()?command:pipe.front();
        if(!pipe.empty()) {pipe.pop_front();pipe.push_back(command);}
        applied=P.steer.step(applied,active,v,game_dt,P.rig.applied_max);
        // Speed plant.
        double v_mid;
        if(!P.pedals) {
            const double dv=std::clamp((v_target-v)/P.speed_tau*game_dt,-P.accel_max*game_dt,P.accel_max*game_dt);
            v_mid=v+dv/2;v+=dv;
        } else v_mid=pedal_plant.step(v,game_dt,pedals.throttle,pedals.brake,gear);
        if(std::abs(v_mid)>1e-9) control::rig_step(s,v_mid>0?1:-1,P.rig.front_per_unit*applied,std::abs(v_mid)*game_dt,P.rig,trailer);
        r.distance+=std::abs(v_mid)*game_dt;
        r.max_beta=std::max(r.max_beta,s.max_articulation(P.rig));
        if(n%6==0) {
            r.max_pen=std::max(r.max_pen,planning::YardPlanner::penetration(s,P.rig,trailer,*R.planner->world()));
            if(trace) {
                const auto ax=control::trailer_axle_pose(s,P.rig);
                *trace<<t<<','<<s.x<<','<<s.y<<','<<s.yaw<<','<<s.hitch<<','<<v<<','<<applied<<','<<0<<','<<0<<','<<plan_id-1<<','<<ax.x<<','<<ax.y<<'\n';
            }
        }
    }
    r.why="time limit";
done:
    r.time=t;
    if(!r.success) final_errors();
    if(r.success) r.why="";
    return r;
}

// ---------------------------------------------------------------- (b) the synthetic C6 yard
void fixture(const fs::path& file) {
    const auto map=read_c6(read_json(file));
    check(map.spots.size()>=3 && map.entrances.size()==1 && !map.outlines.empty(),"fixture read");
    const auto t0=std::chrono::steady_clock::now();
    const auto grid=planning::build_yard_grid(map);
    std::cout<<"fixture "<<map.company<<" "<<map.city<<": grid "<<grid.nx<<"x"<<grid.ny<<" at ("<<grid.x0<<", "<<grid.y0<<"), "
             <<std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count()<<" ms\n";
    // Cells: outline free, a building blocked, the corridor free, outside blocked.
    const auto& e=map.entrances[0];
    check(!grid.is_blocked(e.x-10*std::cos(e.yaw_in),e.y-10*std::sin(e.yaw_in)),"entry corridor free");
    check(grid.is_blocked(e.x-10*std::cos(e.yaw_in)+20*std::sin(e.yaw_in),e.y-10*std::sin(e.yaw_in)-20*std::cos(e.yaw_in)),"outside the corridor blocked");
    {
        const auto& b=map.obstacles[0];double cx=0,cy=0;for(const auto& p:b) {cx+=p[0];cy+=p[1];}
        check(grid.is_blocked(cx/double(b.size()),cy/double(b.size())),"building blocked");
    }
    const control::RigModel model;
    const auto plant=PlantConfig::measured();
    const auto start=planning::yard_start_at_entrance(e,model);
    struct Case {const char* name;planning::YardDepot depot;double knock_at;};
    for(const auto& cs:{Case{"park",planning::YardDepot::Unload,-1},Case{"park, knocked 1 m at 12 s",planning::YardDepot::Unload,12},Case{"couple",planning::YardDepot::Load,-1}}) {
        const bool couple=cs.depot==planning::YardDepot::Load;
        const auto it=std::find_if(map.spots.begin(),map.spots.end(),[&](const planning::YardSpot& sp) {return sp.depot==cs.depot;});
        if(it==map.spots.end()) {check(false,std::string("fixture has a spot for ")+cs.name);continue;}
        const auto& spot=*it;
        auto world=std::make_shared<planning::YardWorld>(planning::build_yard_world(grid,map,spot,couple,model.trailer_rear_m));
        planning::YardPlanner planner(model);
        planning::YardGoal goal;
        if(couple) {goal.mode=planning::YardMode::Couple;goal.x_m=spot.x+model.trailer_rear_m*std::cos(spot.yaw);goal.y_m=spot.y+model.trailer_rear_m*std::sin(spot.yaw);}
        else {goal.mode=planning::YardMode::Park;goal.x_m=spot.x;goal.y_m=spot.y;}
        goal.yaw_rad=spot.yaw;
        planner.prepare(world,goal);
        // The first plan on its own: C5 rules.
        const auto p=planner.plan(start,false,7);
        check(p.ok,std::string(cs.name)+": planned ("+p.why+")");
        if(p.ok) {
            const auto& tr=p.trajectory;
            check(control::validate(tr).empty(),std::string(cs.name)+": trajectory valid: "+control::validate(tr));
            check(tr.plan_id==7 && tr.source==(couple?control::TrajectorySource::YardCouple:control::TrajectorySource::YardPark),std::string(cs.name)+": source and plan id");
            check(tr.goal_kind==(couple?control::TrajectoryGoal::Kingpin:control::TrajectoryGoal::TrailerSpot) && std::isfinite(tr.tol_long_m),std::string(cs.name)+": goal");
            check(couple?std::isnan(tr.trailer_wheelbase_m) && std::isnan(tr.points.front().hitch_rad):std::abs(tr.trailer_wheelbase_m-model.trailer_wheelbase_m)<1e-12 && std::isfinite(tr.points.front().hitch_rad),
                  std::string(cs.name)+": trailer fields");
            const auto segs=control::segments(tr);
            check(int(segs.size())==p.cusps+1,std::string(cs.name)+": segments = cusps + 1");
            for(std::size_t k=0;k<segs.size();++k) {
                check(segs[k].back().v_mps==0,std::string(cs.name)+": segment end stops");
                if(k) check(std::hypot(segs[k].front().x_m-segs[k-1].back().x_m,segs[k].front().y_m-segs[k-1].back().y_m)<.01,std::string(cs.name)+": segments join");
            }
            std::cout<<"  "<<cs.name<<": first plan "<<p.ms<<" ms (guides "<<planner.prepare_ms()<<" ms), stage "<<p.stage<<", "<<tr.points.size()<<" points, "
                     <<p.length_m<<" m, "<<p.cusps<<" change(s) of direction\n";
        }
        RunSetup R;R.planner=&planner;R.plant=plant;
        R.truth.trailer=!couple;R.truth.spot_x=spot.x;R.truth.spot_y=spot.y;R.truth.spot_yaw=spot.yaw;
        R.knock_at_s=cs.knock_at;R.knock_lateral_m=1.0;
        const auto r=run_case(R,start,nullptr,nullptr);
        std::printf("  %s: %s%s, plans %d (replans %d), cusps %d, %.0f m in %.0f s, error lon %+.3f lat %+.3f m yaw %+.2f deg, max hitch %.0f deg, max lateral %.2f m, penetration %.3f m\n",
                    cs.name,r.success?"ok":"FAIL ",r.why.c_str(),r.plans,r.replans,r.cusps,r.distance,r.time,r.err_lon,r.err_lat,r.err_th/deg,r.max_beta/deg,r.max_lat,r.max_pen);
        check(r.success,std::string(cs.name)+": closed loop success ("+r.why+")");
        check(r.invalid_trajectories==0,std::string(cs.name)+": every plan valid: "+r.invalid_text);
        check(r.max_point_gap<=1.0,std::string(cs.name)+": points at most 1 m apart");
        check(r.max_pen<.05,std::string(cs.name)+": stays out of blocked cells");
        if(couple) check(std::abs(r.err_lat)<=.25 && std::abs(r.err_lon)<=.5 && std::abs(r.err_th)<=5*deg,std::string(cs.name)+": fifth wheel on the kingpin");
        else check(std::abs(r.err_lat)<=.3 && std::abs(r.err_lon)<=.5 && std::abs(r.err_th)<=3*deg,std::string(cs.name)+": strict parking criterion");
        if(cs.knock_at>0) check(r.replans>=1,std::string(cs.name)+": the knock made the follower ask for a new plan");
    }
    // A start at a hitch angle beyond the maneuver's reverse limit (the 2026-12-08 13:28 park stood at 60.9 deg
    // after a failed reverse and was planned a reverse from there four times): the plan moves forward first,
    // or fails saying why; no reversing state beyond the limit. The start: the first free one, ahead of the
    // spot on its axis (nose away) or in the entry corridor, where a planner without the limit reverses first.
    {
        const auto spot=*std::find_if(map.spots.begin(),map.spots.end(),[](const planning::YardSpot& sp) {return sp.depot==planning::YardDepot::Unload;});
        auto world=std::make_shared<planning::YardWorld>(planning::build_yard_world(grid,map,spot,false,model.trailer_rear_m));
        const planning::YardGoal goal{planning::YardMode::Park,spot.x,spot.y,spot.yaw};
        planning::YardPlanner planner(model);planner.prepare(world,goal);
        planning::YardPlannerSettings unlimited;unlimited.reverse_hitch_limit_rad=pi;
        planning::YardPlanner before(model,unlimited);before.prepare(world,goal);
        std::vector<planning::YardStart> starts;
        const double back=model.fifth_wheel_behind_base_m()+model.park_ref_behind_kingpin_m;
        for(const double ahead:{4.0,8.0,12.0,16.0,20.0}) for(const double sign:{1.0,-1.0})
            starts.push_back({spot.x+(back+ahead)*std::cos(spot.yaw),spot.y+(back+ahead)*std::sin(spot.yaw),spot.yaw,sign*61*deg,0});
        for(double inside=12;inside<=40;inside+=4) for(const double sign:{1.0,-1.0})
            starts.push_back({e.x+inside*std::cos(e.yaw_in),e.y+inside*std::sin(e.yaw_in),e.yaw_in,sign*61*deg,0});
        bool tried=false;
        for(const auto& st:starts) {
            if(planning::YardPlanner::penetration(control::state_from_base(st.x_m,st.y_m,st.yaw_rad,st.hitch_rad,model),model,true,*world)>0) continue;
            const auto q=before.plan(st,true,10);
            if(!q.ok || q.trajectory.points.front().direction>0) continue;
            tried=true;
            const auto p=planner.plan(st,true,9);
            std::cout<<"  start at "<<st.hitch_rad/deg<<" deg hitch ("<<st.x_m-spot.x<<", "<<st.y_m-spot.y<<") from the spot: without the limit reverses first; with it "
                     <<(p.ok?"planned, "+std::to_string(p.cusps)+" change(s) of direction":p.why)<<"\n";
            if(!p.ok) {check(p.why.find("reverse limit")!=std::string::npos,"61 deg start: the failure names the reverse limit ("+p.why+")");break;}
            check(p.trajectory.points.front().direction>0,"61 deg start: the plan moves forward first");
            double worst=0;
            for(const auto& x:p.trajectory.points) if(x.direction<0) worst=std::max(worst,std::abs(x.hitch_rad));
            check(worst<=control::kReverseHitchLimitRad,"61 deg start: reversing within the maneuver's limit (worst "+std::to_string(worst/deg)+" deg)");
            break;
        }
        check(tried,"a free start at 61 deg hitch from which a planner without the limit reverses first");
    }
    // S43 (S40's mass test): a start or a goal inside a building fails at once, with the depth.
    {
        const auto& b=map.obstacles[0];double cx=0,cy=0;for(const auto& p:b) {cx+=p[0];cy+=p[1];}
        cx/=double(b.size());cy/=double(b.size());
        const auto spot=*std::find_if(map.spots.begin(),map.spots.end(),[](const planning::YardSpot& sp) {return sp.depot==planning::YardDepot::Unload;});
        auto world=std::make_shared<planning::YardWorld>(planning::build_yard_world(grid,map,spot,false,model.trailer_rear_m));
        planning::YardPlanner planner(model);
        planner.prepare(world,{planning::YardMode::Park,spot.x,spot.y,spot.yaw});
        check(planner.goal_depth()==0,"the spot can be stood on (goal check 0)");
        const auto ts=std::chrono::steady_clock::now();
        const auto p=planner.plan({cx,cy,0,0,0});
        const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-ts).count();
        check(!p.ok && p.why.rfind("start in collision (",0)==0,"a start in the building: start in collision ("+p.why+")");
        check(ms<200,"start in collision at once ("+std::to_string(ms)+" ms)");
        planning::YardPlanner blocked(model);
        const auto t1=std::chrono::steady_clock::now();
        blocked.prepare(world,{planning::YardMode::Park,cx,cy,0});
        const auto q=blocked.plan(start);
        const double ms2=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t1).count();
        check(blocked.goal_depth()>0 && !q.ok && q.why.rfind("goal in collision (",0)==0,"a goal in the building: goal in collision ("+q.why+")");
        check(ms2<500,"goal in collision at once, no guides ("+std::to_string(ms2)+" ms)");
        std::cout<<"  blocked start: "<<p.why<<" ("<<ms<<" ms); blocked goal: "<<q.why<<" ("<<ms2<<" ms)\n";
        // rect_clear sees a blocked patch inside the body that its outline does not reach.
        planning::YardGrid g;g.nx=200;g.ny=100;g.res=.1;g.x0=-10;g.y0=-5;g.blocked.assign(std::size_t(g.nx*g.ny),0);
        g.fill({{-.3,-.3},{.3,-.3},{.3,.3},{-.3,.3}},1);g.compute_fields();
        check(!planning::yard_detail::rect_clear(g,0,0,0,6,6,1.3,.15,.25),"rect_clear: a patch inside the body");
        check(!planning::yard_detail::rect_clear(g,0,0,0,6,6,1.3,0,.25),"rect_clear: a patch inside the body, margin 0");
        check(planning::yard_detail::rect_clear(g,0,3,0,6,6,1.3,.15,.25),"rect_clear: the body beside the patch");
    }
}

// ---------------------------------------------------------------- (c) the study's yards
std::vector<std::string> split(const std::string& s) {
    std::vector<std::string> out;std::stringstream ss(s);std::string x;
    while(std::getline(ss,x,',')) if(!x.empty()) out.push_back(x);
    return out;
}

int study(const fs::path& dir,const fs::path& out_csv,const std::vector<std::string>& models,const std::vector<std::string>& modes,
          const std::string& yard_filter,const std::vector<std::string>& spot_filter,const fs::path& trace_dir,double time_scale) {
    const auto scen_dir=dir/"out"/"scen";
    std::vector<fs::path> files;
    if(fs::is_directory(scen_dir)) for(const auto& f:fs::directory_iterator(scen_dir)) if(f.path().extension()==".json") files.push_back(f.path());
    std::sort(files.begin(),files.end());
    if(files.empty()) {std::cout<<"study: no scenarios in "<<scen_dir.string()<<" (git-ignored; make_scenarios.py makes them), skipped\n";return 0;}
    std::ofstream out(out_csv);
    out<<"yard,mode,spot,depot,difficulty,variant,success,planned,why,first_plan_ms,plan_ms,expansions,cl_tries,plans,replans,plan_cusps,plan_length_m,cusps,distance_m,time_s,"
         "max_beta_deg,max_penetration_m,max_lat_m,err_lon_m,err_lat_m,err_th_deg,err_beta_deg,field_ms,heur_ms,first_stage,invalid_trajectories,max_point_gap_m\n";
    for(const auto& f:files) {
        const auto name=f.stem().string();
        if(!yard_filter.empty() && name.find(yard_filter)==std::string::npos) continue;
        const auto scen=read_json(f);
        const auto map=read_scenario(scen);
        const auto& g=scen["grid"];
        planning::YardGridSettings gs;
        gs.extent=std::array<double,4>{g["x0"].get<double>(),g["y0"].get<double>(),g["nx"].get<double>(),g["ny"].get<double>()};
        const auto grid=planning::build_yard_grid(map,gs);
        // The study's raster for comparison.
        {
            std::ifstream in(f.parent_path()/g["file"].get<std::string>(),std::ios::binary);
            std::vector<std::uint8_t> theirs(grid.blocked.size());
            in.read(reinterpret_cast<char*>(theirs.data()),std::streamsize(theirs.size()));
            std::size_t diff=0;
            for(std::size_t k=0;k<theirs.size();++k) diff+=(theirs[k]!=0)!=(grid.blocked[k]!=0);
            std::printf("%s: grid %dx%d, %zu of %zu cells differ from make_scenarios.py (%.4f %%)%s\n",name.c_str(),grid.nx,grid.ny,diff,theirs.size(),100.0*double(diff)/double(theirs.size()),in?"":" (short .grid)");
        }
        const planning::YardStart start{scen["start"]["x"].get<double>(),scen["start"]["y"].get<double>(),scen["start"]["th"].get<double>(),0,0};
        for(const auto& mode:modes) {
            const bool couple=mode=="couple";
            for(const auto& spot:map.spots) {
                if(couple!=(spot.depot==planning::YardDepot::Load)) continue;
                if(!spot_filter.empty() && std::find(spot_filter.begin(),spot_filter.end(),std::to_string(spot.index))==spot_filter.end()) continue;
                for(const auto& mname:models) {
                    const auto plant=mname=="s24"?PlantConfig::s24():PlantConfig::measured();
                    const auto& model=plant.rig;
                    const auto tw=std::chrono::steady_clock::now();
                    auto world=std::make_shared<planning::YardWorld>(planning::build_yard_world(grid,map,spot,couple,model.trailer_rear_m));
                    const double field_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-tw).count();
                    planning::YardPlannerSettings ps;   // time budgets scaled (a loaded machine searches fewer nodes per second)
                    ps.fine_time_s*=time_scale;ps.time_limit_s*=time_scale;ps.replan_time_limit_s*=time_scale;
                    if(g_first_goal) {ps.cheapest_goal_couple=false;ps.reverse_turn_max_couple_rad=std::numeric_limits<double>::infinity();}
                    planning::YardPlanner planner(model,ps);
                    planning::YardGoal goal;goal.yaw_rad=spot.yaw;
                    if(couple) {goal.mode=planning::YardMode::Couple;goal.x_m=spot.x+model.trailer_rear_m*std::cos(spot.yaw);goal.y_m=spot.y+model.trailer_rear_m*std::sin(spot.yaw);}
                    else {goal.mode=planning::YardMode::Park;goal.x_m=spot.x;goal.y_m=spot.y;}
                    planner.prepare(world,goal);
                    RunSetup R;R.planner=&planner;R.plant=plant;
                    R.truth.trailer=!couple;R.truth.spot_x=spot.x;R.truth.spot_y=spot.y;R.truth.spot_yaw=spot.yaw;
                    std::unique_ptr<std::ofstream> trace,plans;
                    const std::string variant="header_"+mname;
                    if(!trace_dir.empty()) {
                        fs::create_directories(trace_dir);
                        const auto base=(trace_dir/(name+"__"+mode+"_"+std::to_string(spot.index)+"__"+variant)).string();
                        trace=std::make_unique<std::ofstream>(base+"__run.csv");*trace<<"t,x,y,th,beta,v,applied,mode,seg,plan,ax,ay\n";
                        plans=std::make_unique<std::ofstream>(base+"__plans.csv");*plans<<"plan,seg,dir,x,y,th,beta,alpha,ax,ay\n";
                    }
                    const auto r=run_case(R,start,trace.get(),plans.get());
                    char line[1400];
                    std::snprintf(line,sizeof line,"%s,%s,%d,%s,%s,%s,%d,%d,%s,%.1f,%.1f,%d,%d,%d,%d,%d,%.1f,%d,%.1f,%.1f,%.1f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.0f,%.0f,%d,%d,%.3f\n",
                                  name.c_str(),mode.c_str(),spot.index,couple?"Load":"Unload",spot.difficulty.c_str(),variant.c_str(),int(r.success),int(r.planned),r.why.c_str(),
                                  r.first_plan_ms,r.plan_ms,r.expansions,r.cl_tries,r.plans,r.replans,r.plan_cusps,r.plan_length,r.cusps,r.distance,r.time,r.max_beta/deg,r.max_pen,
                                  r.max_lat,r.err_lon,r.err_lat,r.err_th/deg,r.err_beta/deg,field_ms,planner.prepare_ms(),r.first_stage,r.invalid_trajectories,r.max_point_gap);
                    out<<line;out.flush();
                    std::printf("%s %s spot %d %s %s: %s%s plan %.0f ms (stage %d), replans %d, err lon %+.2f lat %+.2f yaw %+.1f, hitch max %.0f, pen %.2f%s\n",name.c_str(),mode.c_str(),spot.index,
                                spot.difficulty.c_str(),mname.c_str(),r.success?"ok":"FAIL ",r.why.c_str(),r.first_plan_ms,r.first_stage,r.replans,r.err_lon,r.err_lat,r.err_th/deg,r.max_beta/deg,r.max_pen,
                                r.invalid_trajectories?(" INVALID: "+r.invalid_text).c_str():"");
                    std::fflush(stdout);
                    if(r.invalid_trajectories) check(false,name+" "+mode+" "+std::to_string(spot.index)+": invalid trajectory");
                }
            }
        }
    }
    return 0;
}

} // namespace

int main(int argc,char** argv) {
    try {
        fs::path fixture_file,study_dir,out_csv="yard_header_results.csv",trace_dir;
        std::vector<std::string> models{"s24","measured"},modes{"park","couple"},spots;
        std::string yards;
        double time_scale=1;
        for(int i=1;i<argc;++i) {
            const std::string a=argv[i];
            const auto next=[&] {if(i+1>=argc) throw std::runtime_error("Missing value for "+a);return std::string(argv[++i]);};
            if(a=="--fixture") fixture_file=next();
            else if(a=="--study") study_dir=next();
            else if(a=="--out") out_csv=next();
            else if(a=="--models") models=split(next());
            else if(a=="--modes") modes=split(next());
            else if(a=="--yards") yards=next();
            else if(a=="--spots") spots=split(next());
            else if(a=="--trace-dir") trace_dir=next();
            else if(a=="--debug") g_debug=true;
            else if(a=="--first-goal") g_first_goal=true;
            else if(a=="--time-scale") time_scale=std::stod(next());
            else throw std::runtime_error("Unknown option "+a);
        }
        if(!fixture_file.empty()) fixture(fixture_file);
        if(!study_dir.empty()) study(study_dir,out_csv,models,modes,yards,spots,trace_dir,time_scale);
        if(fixture_file.empty() && study_dir.empty()) {std::cerr<<"yard_parking_test --fixture <c6.json> | --study <research/yard_parking>\n";return 2;}
    } catch(const std::exception& e) {
        std::cerr<<"FAIL exception: "<<e.what()<<"\n";
        return 1;
    }
    if(failures) {std::cerr<<failures<<" check(s) failed\n";return 1;}
    std::cout<<"yard_parking: all checks passed\n";
    return 0;
}
