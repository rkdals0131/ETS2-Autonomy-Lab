// S40: the stack's yard planner and follower (S34 headers: planning/yard_map.hpp, planning/yard_planner.hpp,
// control/yard_follow.hpp) in closed loop on every company yard of the map (C6 files of the S33 provider).
// No ROS. The closed loop and both plants are tests/yard_parking_test.cpp's run_case (S34), copied here so
// the mass test builds against a fixed snapshot of the headers (STACK_SRC in CMakeLists.txt).
//
//   mass_yard --cases <cases.csv> --out <results.csv> [--shard i --shards n] [--trace-dir <dir> --trace <id,...>]
//             [--time-scale 1] [--exit-out 2] [--only <case id>] [--debug]
//             [--guide-cap <m>] [--margin <m>] [--max-expansions <n>]   (planner settings other than the header defaults)
//   mass_yard --check-only --cases <cases.csv> --out <checks.csv> [--shard i --shards n]
//       No planning: whether the start and the rig standing on the goal are free (margin 0 and the planner's 0.15 m).
//
// cases.csv (mass_test.py cases): case_id, shard, yard_file, scene (park | couple | exit), spot (C6 index),
// entrance (C6 index), model (measured | s24). Rows whose case_id is already in --out are skipped (resume).
//
// Scenes:
//   park    the coupled rig at the entrance (yard_start_at_entrance: straight along yaw_in, front bumper 3 m
//           inside the outline; the 24 m x 9 m straight corridor outside every entrance is free, A3), goal
//           the Unload spot; judged as S34: the parking reference point within 1.2 m (radius) and the
//           trailer yaw within 10 deg (S23 candidate).
//   couple  the tractor alone at the entrance, the job trailer on the Load spot (its rear end on the spot
//           point, kingpin trailer_rear_m ahead), goal the fifth wheel on the kingpin; judged as S34:
//           lateral 0.25 m, longitudinal 0.5 m, 5 deg.
//   exit    the coupled rig on the Load spot (kingpin trailer_rear_m ahead of the spot point, as couple
//           leaves it, hitch 0), goal outside the entrance facing out: the trailer's parking reference point
//           exit_out_m (2 m) outside the entrance point on the corridor axis, trailer yaw = yaw_in + pi; the
//           whole rig then stands in the corridor (front bumper about 19.3 m out of 24). Judged: that point
//           within 1.0 m (radius) and 10 deg. The world: the start spot's box cleared as a target's, no job
//           trailer on it, job trailers on the other Load spots.
// Plants: measured (control/rig_model.hpp defaults, steering table of turn-20261201-182135, pedal plant
// without creep, 0.6 s gear change) or s24 (research model, VirtualEps steering, 3 frame delay, 0.3 s lag).
#include "control/rig_model.hpp"
#include "control/trajectory.hpp"
#include "control/virtual_eps.hpp"
#include "control/yard_follow.hpp"
#include "planning/yard_map.hpp"
#include "planning/yard_planner.hpp"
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
#include <map>
#include <memory>
#include <numbers>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace {

namespace fs=std::filesystem;
using json=nlohmann::json;
constexpr double pi=std::numbers::pi;
constexpr double deg=pi/180;
bool g_debug=false;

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

// C6 yard file -> YardMap (as tests/yard_parking_test.cpp read_c6).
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

// ---------------------------------------------------------------- plant (tests/yard_parking_test.cpp, S34)
struct SteerPlant {
    std::vector<std::array<double,3>> table;   // signed speed m/s, rate a /s, centering c /s
    bool virtual_eps=false;
    std::pair<double,double> at(double v) const {
        if(virtual_eps) {const auto p=VirtualEps::plant(v);return {p.rate,p.centering};}
        if(v<=table.front()[0]) return {table.front()[1],table.front()[2]};
        for(std::size_t i=1;i<table.size();++i) if(v<=table[i][0]) {
            const double f=(v-table[i-1][0])/(table[i][0]-table[i-1][0]);
            return {table[i-1][1]+f*(table[i][1]-table[i-1][1]),table[i-1][2]+f*(table[i][2]-table[i-1][2])};
        }
        return {table.back()[1],table.back()[2]};
    }
};

struct PlantConfig {
    control::RigModel rig;
    SteerPlant steer;
    int delay_frames=0;
    bool pedals=true;
    double speed_tau=.3,accel_max=1.0;
    std::vector<std::array<double,2>> throttle_table{{0,0},{.02,0},{.05,.018},{.1,.32},{.15,.47},{.2,.64},{.3,.90},{1.0,2.7}};
    std::vector<std::array<double,2>> brake_table{{0,0},{.1,.85},{.2,2.2},{.3,3.2},{1.0,9.0}};
    double coast=.0185,engage_s=.35,throttle_dead_s=.1,throttle_tau_s=.2,brake_dead_s=.08;
    double shift_s=.6;

    static PlantConfig measured() {
        PlantConfig p;
        p.steer.table={{-3/3.6,.7331,.215},{0,.7367,.4853},{5/3.6,.6252,.2495},{10/3.6,.6031,.4809},{15/3.6,.6095,.7493},{20/3.6,.570,.939}};
        return p;
    }
    static PlantConfig s24() {
        PlantConfig p;p.rig=control::RigModel::research_s24();p.steer.virtual_eps=true;p.delay_frames=3;p.pedals=false;
        return p;
    }
};

double table_at(const std::vector<std::array<double,2>>& t,double x) {
    if(x<=t.front()[0]) return t.front()[1];
    for(std::size_t i=1;i<t.size();++i) if(x<=t[i][0]) return t[i-1][1]+(t[i][1]-t[i-1][1])*(x-t[i-1][0])/(t[i][0]-t[i-1][0]);
    return t.back()[1];
}

struct Truth {
    bool trailer=true;
    double spot_x=0,spot_y=0,spot_yaw=0;
    double tol_radius=1.2,tol_yaw=10*deg;
    double ctol_lat=.25,ctol_lon=.5,ctol_yaw=5*deg;
};

struct Result {
    bool success=false,planned=false;std::string why,first_why;
    double first_plan_ms=0,plan_ms=0;int first_stage=0,first_expansions=0,expansions=0,cl_tries=0,replans=0,plans=0;
    int plan_cusps=0;double plan_length=0;
    int cusps=0;double distance=0,time=0,max_beta=0,max_pen=0,max_lat=0;
    double err_lon=0,err_lat=0,err_th=0,err_beta=0;
    int invalid_trajectories=0;std::string invalid_text;
    double max_point_gap=0;
    std::string replan_reasons;   // the follower's reasons, ';'-joined
};

struct RunSetup {
    const planning::YardPlanner* planner=nullptr;
    control::YardFollowSettings follow;
    PlantConfig plant;
    Truth truth;
    double time_limit_s=900;int max_replans=4;
};

Result run_case(const RunSetup& R,const planning::YardStart& start,std::ostream* trace,std::ostream* plans) {
    Result r;
    const auto& model=R.planner->model();
    const auto& P=R.plant;
    const bool trailer=R.truth.trailer;
    control::YardFollower follower(model,R.follow);
    control::RigState s=control::state_from_base(start.x_m,start.y_m,start.yaw_rad,trailer?start.hitch_rad:0.0,P.rig);
    double applied=0,v=0,t=0,next_control=.003,command=0;
    int gear=1;double shift_timer=0;
    std::deque<double> pipe(std::size_t(P.delay_frames),0.0);
    VirtualEps eps;
    bool need_plan=true;int plan_id=0;
    control::YardPhase last_phase=control::YardPhase::Idle;std::size_t last_segment=99;
    double v_target=0;control::Pedals pedals{0,.3};
    std::deque<double> th_q(std::size_t(std::lround(P.throttle_dead_s*60)),0.0),br_q(std::size_t(std::lround(P.brake_dead_s*60)),0.0);
    double th_eff=0,engage=0;
    constexpr double game_dt=1.0/60,control_dt=.02;
    const auto final_errors=[&] {
        const double ux=std::cos(R.truth.spot_yaw),uy=std::sin(R.truth.spot_yaw);
        if(trailer) {
            const auto re=control::park_point_pose(s,P.rig);
            r.err_lon=(re.x-R.truth.spot_x)*ux+(re.y-R.truth.spot_y)*uy;r.err_lat=-(re.x-R.truth.spot_x)*uy+(re.y-R.truth.spot_y)*ux;
            r.err_th=control::wrap_angle(re.yaw-R.truth.spot_yaw);r.err_beta=s.hitch;
            return std::hypot(r.err_lat,r.err_lon)<=R.truth.tol_radius && std::abs(r.err_th)<=R.truth.tol_yaw;
        }
        const double kx=R.truth.spot_x+P.rig.trailer_rear_m*ux,ky=R.truth.spot_y+P.rig.trailer_rear_m*uy;
        const auto f=control::kingpin_pose(s,P.rig);
        r.err_lon=(f.x-kx)*ux+(f.y-ky)*uy;r.err_lat=-(f.x-kx)*uy+(f.y-ky)*ux;r.err_th=control::wrap_angle(s.yaw-R.truth.spot_yaw);r.err_beta=0;
        return std::abs(r.err_lat)<=R.truth.ctol_lat && std::abs(r.err_lon)<=R.truth.ctol_lon && std::abs(r.err_th)<=R.truth.ctol_yaw;
    };
    for(long n=0;t<R.time_limit_s;++n) {
        t=double(n)*game_dt;
        for(;next_control<=t;next_control+=control_dt) {
            const auto base=control::base_pose(s,P.rig);
            if(need_plan) {
                if(std::abs(v)>.01) {v_target=0;pedals={0,.3};command=eps.command(applied,0,applied,v,control_dt,{});continue;}
                need_plan=false;
                if(r.plans>0) ++r.replans;
                if(r.replans>R.max_replans) {r.why="too many replans";goto done;}
                const planning::YardStart st{base.x,base.y,base.yaw,trailer?s.hitch:0.0,applied*model.front_per_unit};
                const auto p=R.planner->plan(st,r.plans>0,std::uint64_t(++plan_id));
                ++r.plans;r.plan_ms+=p.ms;r.expansions+=p.expansions;r.cl_tries+=p.cl_tries;
                if(r.plans==1) {r.first_plan_ms=p.ms;r.planned=p.ok;r.first_stage=p.stage;r.first_expansions=p.expansions;r.first_why=p.ok?"":p.why;}
                if(!p.ok) {r.why=(r.plans>1?"replan: ":"plan: ")+p.why;goto done;}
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
                        const auto st2=control::state_from_base(q.x_m,q.y_m,q.yaw_rad,trailer?q.hitch_rad:0.0,model);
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
            if(o.phase==control::YardPhase::Replan && o.standing && !need_plan) {
                need_plan=true;r.why=control::to_string(o.reason);
                if(!r.replan_reasons.empty()) r.replan_reasons+=';';
                r.replan_reasons+=control::to_string(o.reason);
            }
            command=eps.command(o.steer_unit,0,applied,v,control_dt,{});
            v_target=o.speed_mps;pedals={o.throttle,o.brake};
            if(o.phase==control::YardPhase::ChangeGear && o.standing && gear!=o.direction) {
                shift_timer+=control_dt;
                if(shift_timer>=P.shift_s) {gear=o.direction;shift_timer=0;}
            } else shift_timer=0;
            if(!P.pedals) gear=o.direction!=0?o.direction:gear;
        }
        const double active=pipe.empty()?command:pipe.front();
        if(!pipe.empty()) {pipe.pop_front();pipe.push_back(command);}
        const auto [a,c]=P.steer.at(v);
        const double centering=P.steer.virtual_eps?.974*c:c;
        applied=std::clamp(applied+game_dt*(a*active-centering*applied),-P.rig.applied_max,P.rig.applied_max);
        double v_mid;
        if(!P.pedals) {
            const double dv=std::clamp((v_target-v)/P.speed_tau*game_dt,-P.accel_max*game_dt,P.accel_max*game_dt);
            v_mid=v+dv/2;v+=dv;
        } else {
            double u=pedals.throttle,b=pedals.brake;
            if(!th_q.empty()) {th_q.push_back(u);u=th_q.front();th_q.pop_front();}
            if(!br_q.empty()) {br_q.push_back(b);b=br_q.front();br_q.pop_front();}
            th_eff+=(u-th_eff)*game_dt/P.throttle_tau_s;
            const bool still=std::abs(v)<1e-4;
            if(still) engage=(th_eff>.02 && gear!=0)?engage+game_dt:0.0;
            const double drive=(gear!=0 && (!still || engage>=P.engage_s))?gear*table_at(P.throttle_table,th_eff):0.0;
            const double resist=table_at(P.brake_table,b)+P.coast;
            const double v0=v;
            if(still) {v=std::abs(drive)>resist?(drive-(drive>0?resist:-resist))*game_dt:0.0;}
            else {
                const double sg=v>0?1.0:-1.0;
                v+=(drive-sg*resist)*game_dt;
                if(v*sg<0 && std::abs(drive)<resist) v=0;
            }
            v_mid=(v0+v)/2;
        }
        if(std::abs(v_mid)>1e-9) control::rig_step(s,v_mid>0?1:-1,P.rig.front_per_unit*applied,std::abs(v_mid)*game_dt,P.rig,trailer);
        r.distance+=std::abs(v_mid)*game_dt;
        r.max_beta=std::max(r.max_beta,std::abs(s.hitch));
        if(n%6==0) {
            r.max_pen=std::max(r.max_pen,planning::YardPlanner::penetration(s,P.rig,trailer,*R.planner->world()));
            if(trace) {
                const auto ax=control::trailer_axle_pose(s,P.rig);
                *trace<<t<<','<<s.x<<','<<s.y<<','<<s.yaw<<','<<s.hitch<<','<<v<<','<<applied<<','<<0<<','<<0<<','<<plan_id-1<<','<<ax.x<<','<<ax.y<<'\n';
            }
        }
    }
    r.why="time limit (closed loop)";
done:
    r.time=t;
    if(!r.success) final_errors();
    if(r.success) r.why="";
    return r;
}

// ---------------------------------------------------------------- mass test
std::vector<std::string> split(const std::string& s,char sep=',') {
    std::vector<std::string> out;std::stringstream ss(s);std::string x;
    while(std::getline(ss,x,sep)) out.push_back(x);
    return out;
}

bool inside(const planning::YardPolygon& poly,double x,double y) {
    bool in=false;
    for(std::size_t a=0,b=poly.size()-1;a<poly.size();b=a++)
        if((poly[a][1]>y)!=(poly[b][1]>y) && x<(poly[b][0]-poly[a][0])*(y-poly[a][1])/(poly[b][1]-poly[a][1])+poly[a][0]) in=!in;
    return in;
}
bool in_outline(const planning::YardMap& m,double x,double y) {
    for(const auto& p:m.outlines) if(inside(p,x,y)) return true;
    return false;
}
// Fraction of the 13.6 m x 2.55 m trailer box on a spot (rear end on the spot point) whose sample points
// (0.5 m) are blocked in the base grid, and whether the points lie inside an outline.
std::pair<double,double> spot_box(const planning::YardGrid& g,const planning::YardMap& m,const planning::YardSpot& s) {
    const double c=std::cos(s.yaw),sn=std::sin(s.yaw);
    int n=0,blocked=0,out=0;
    for(double a=0;a<=13.6+1e-9;a+=.5) for(double b=-1.275;b<=1.275+1e-9;b+=.425) {
        const double x=s.x+a*c-b*sn,y=s.y+a*sn+b*c;
        ++n;blocked+=g.is_blocked(x,y);out+=!in_outline(m,x,y);
    }
    return {double(blocked)/n,double(out)/n};
}

struct YardCache {
    std::string file;json raw;planning::YardMap map;planning::YardGrid grid;double grid_ms=0;
};

struct Case {std::string id,shard,yard_file,scene,model;int spot=-1,entrance=0;};

}  // namespace

int main(int argc,char** argv) {
    try {
        fs::path cases_csv,out_csv,trace_dir;
        int shard=0,shards=1;
        double time_scale=1,exit_out_m=2.0,guide_cap_m=-1,margin_m=-1;
        int max_expansions=-1;
        bool check_only=false;
        std::set<std::string> trace_ids;
        std::string only;
        for(int i=1;i<argc;++i) {
            const std::string a=argv[i];
            const auto next=[&] {if(i+1>=argc) throw std::runtime_error("Missing value for "+a);return std::string(argv[++i]);};
            if(a=="--cases") cases_csv=next();
            else if(a=="--out") out_csv=next();
            else if(a=="--shard") shard=std::stoi(next());
            else if(a=="--shards") shards=std::stoi(next());
            else if(a=="--trace-dir") trace_dir=next();
            else if(a=="--trace") {for(const auto& x:split(next())) trace_ids.insert(x);}
            else if(a=="--only") only=next();
            else if(a=="--time-scale") time_scale=std::stod(next());
            else if(a=="--exit-out") exit_out_m=std::stod(next());
            else if(a=="--guide-cap") guide_cap_m=std::stod(next());
            else if(a=="--margin") margin_m=std::stod(next());
            else if(a=="--max-expansions") max_expansions=std::stoi(next());
            else if(a=="--debug") g_debug=true;
            else if(a=="--check-only") check_only=true;
            else throw std::runtime_error("Unknown option "+a);
        }
        if(cases_csv.empty() || out_csv.empty()) {std::cerr<<"mass_yard --cases <csv> --out <csv> [--shard i --shards n]\n";return 2;}
        // Cases.
        std::vector<Case> cases;
        {
            std::ifstream in(cases_csv);if(!in) throw std::runtime_error("Cannot open "+cases_csv.string());
            std::string line;std::getline(in,line);
            const auto head=split(line);
            std::map<std::string,std::size_t> col;for(std::size_t k=0;k<head.size();++k) col[head[k]]=k;
            for(const char* need:{"case_id","shard","yard_file","scene","spot","entrance","model"}) if(!col.count(need)) throw std::runtime_error(std::string("cases.csv lacks ")+need);
            while(std::getline(in,line)) {
                if(!line.empty() && line.back()=='\r') line.pop_back();
                if(line.empty()) continue;
                const auto f=split(line);
                Case c;c.id=f[col["case_id"]];c.shard=f[col["shard"]];c.yard_file=f[col["yard_file"]];c.scene=f[col["scene"]];c.model=f[col["model"]];
                c.spot=std::stoi(f[col["spot"]]);c.entrance=std::stoi(f[col["entrance"]]);
                if(!only.empty()) {if(only.find(","+c.id+",")==std::string::npos && only!=c.id) continue;}
                else if(std::stoi(c.shard)%shards!=shard) continue;
                cases.push_back(c);
            }
        }
        // Resume.
        std::set<std::string> done_ids;
        const bool exists=fs::exists(out_csv);
        if(exists) {
            std::ifstream in(out_csv);std::string line;std::getline(in,line);
            while(std::getline(in,line)) {const auto p=line.find(',');if(p!=std::string::npos) done_ids.insert(line.substr(0,p));}
        }
        std::ofstream out(out_csv,std::ios::app);
        if((!exists || done_ids.empty()) && check_only) {
            if(exists) {out.close();out.open(out_csv,std::ios::trunc);}
            out<<"case_id,scene,start_clear,start_margin_ok,goal_clear,goal_margin_ok,goal_penetration_m,start_penetration_m,spot_box_blocked,spot_box_outside,world_ms,goal_tractor_penetration_m,goal_bent_penetration_m,goal_bent_deg\n";
        } else if(!exists || done_ids.empty()) {
            if(exists) {out.close();out.open(out_csv,std::ios::trunc);}
            out<<"case_id,yard,scene,model,spot,depot,difficulty,trailer_length_m,entrance,entrances,entrance_how,success,planned,why,first_why,"
                 "first_plan_ms,first_stage,first_expansions,plan_ms,expansions,cl_tries,plans,replans,replan_reasons,plan_cusps,plan_length_m,cusps,distance_m,time_s,"
                 "max_beta_deg,max_penetration_m,max_lat_m,err_lon_m,err_lat_m,err_th_deg,err_beta_deg,grid_nx,grid_ny,grid_ms,world_ms,prepare_ms,"
                 "spot_in_outline,spot_box_blocked,spot_box_outside,start_clear,start_margin_ok,start_penetration_m,goal_dist_m,invalid_trajectories,max_point_gap_m,wall_s\n";
        }
        std::cout<<"mass_yard: "<<cases.size()<<" case(s) in this shard, "<<done_ids.size()<<" already done\n";
        YardCache cache;
        int n_done=0;
        for(const auto& c:cases) {
            if(done_ids.count(c.id)) continue;
            const auto tw0=std::chrono::steady_clock::now();
            if(cache.file!=c.yard_file) {
                cache=YardCache{};cache.file=c.yard_file;cache.raw=read_json(c.yard_file);cache.map=read_c6(cache.raw);
                const auto t0=std::chrono::steady_clock::now();
                cache.grid=planning::build_yard_grid(cache.map);
                cache.grid_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
            }
            const auto& map=cache.map;
            const auto it=std::find_if(map.spots.begin(),map.spots.end(),[&](const planning::YardSpot& s) {return s.index==c.spot;});
            if(it==map.spots.end()) throw std::runtime_error(c.id+": no spot "+std::to_string(c.spot));
            if(c.entrance<0 || std::size_t(c.entrance)>=map.entrances.size()) throw std::runtime_error(c.id+": no entrance");
            const auto& spot=*it;
            const auto& e=map.entrances[std::size_t(c.entrance)];
            const auto plant=c.model=="s24"?PlantConfig::s24():PlantConfig::measured();
            const auto& model=plant.rig;
            planning::YardPlannerSettings ps;
            ps.fine_time_s*=time_scale;ps.time_limit_s*=time_scale;ps.replan_time_limit_s*=time_scale;
            if(guide_cap_m>0) ps.guide_cap_m=guide_cap_m;
            if(margin_m>=0) ps.margin_m=margin_m;
            if(max_expansions>0) ps.max_expansions=max_expansions;
            planning::YardGoal goal;
            planning::YardStart start;
            Truth truth;
            std::shared_ptr<planning::YardWorld> world;
            const auto tw=std::chrono::steady_clock::now();
            if(c.scene=="park") {
                world=std::make_shared<planning::YardWorld>(planning::build_yard_world(cache.grid,map,spot,false,model.trailer_rear_m));
                goal.mode=planning::YardMode::Park;goal.x_m=spot.x;goal.y_m=spot.y;goal.yaw_rad=spot.yaw;
                start=planning::yard_start_at_entrance(e,model);
                truth.trailer=true;truth.spot_x=spot.x;truth.spot_y=spot.y;truth.spot_yaw=spot.yaw;
            } else if(c.scene=="couple") {
                world=std::make_shared<planning::YardWorld>(planning::build_yard_world(cache.grid,map,spot,true,model.trailer_rear_m));
                goal.mode=planning::YardMode::Couple;goal.x_m=spot.x+model.trailer_rear_m*std::cos(spot.yaw);goal.y_m=spot.y+model.trailer_rear_m*std::sin(spot.yaw);goal.yaw_rad=spot.yaw;
                start=planning::yard_start_at_entrance(e,model);
                truth.trailer=false;truth.spot_x=spot.x;truth.spot_y=spot.y;truth.spot_yaw=spot.yaw;
            } else if(c.scene=="exit") {
                // Goal spot outside the entrance, facing out.
                const double out_yaw=control::wrap_angle(e.yaw_in+pi);
                planning::YardSpot target;target.index=-1;target.depot=planning::YardDepot::Unload;
                target.x=e.x+exit_out_m*std::cos(out_yaw);target.y=e.y+exit_out_m*std::sin(out_yaw);target.yaw=out_yaw;
                // The world: build_yard_world's rules with the start spot cleared and without its job trailer.
                planning::YardMap others=map;
                others.spots.erase(std::remove_if(others.spots.begin(),others.spots.end(),[&](const planning::YardSpot& s) {return s.index==spot.index;}),others.spots.end());
                planning::YardGrid base=cache.grid;
                const planning::YardWorldSettings ws;
                base.fill(planning::yard_box_polygon({spot.x,spot.y,spot.yaw,ws.trailer_length_m+ws.clear_beyond_m,ws.clear_behind_m,ws.trailer_half_width_m+ws.clear_wider_m}),0);
                world=std::make_shared<planning::YardWorld>(planning::build_yard_world(base,others,target,false,model.trailer_rear_m));
                goal.mode=planning::YardMode::Park;goal.x_m=target.x;goal.y_m=target.y;goal.yaw_rad=target.yaw;
                const double kx=spot.x+model.trailer_rear_m*std::cos(spot.yaw),ky=spot.y+model.trailer_rear_m*std::sin(spot.yaw);
                const double back=model.fifth_wheel_behind_base_m();
                start={kx+back*std::cos(spot.yaw),ky+back*std::sin(spot.yaw),control::wrap_angle(spot.yaw),0,0};
                truth.trailer=true;truth.spot_x=target.x;truth.spot_y=target.y;truth.spot_yaw=target.yaw;truth.tol_radius=1.0;truth.tol_yaw=10*deg;
                ps.park_tol_long_m=1.0;ps.park_tol_lat_m=1.0;ps.park_tol_yaw_rad=10*deg;
            } else throw std::runtime_error("unknown scene "+c.scene);
            const double world_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-tw).count();
            if(check_only) {
                // The rig standing at the goal itself (park, exit: trailer straight on the goal, its parking
                // reference point on the goal point; couple: the fifth wheel on the kingpin), and the start.
                const planning::yard_detail::Bodies bodies(model);
                const double ux=std::cos(goal.yaw_rad),uy=std::sin(goal.yaw_rad);
                control::RigState g;
                if(truth.trailer) {
                    const double kx=goal.x_m+model.park_ref_behind_kingpin_m*ux,ky=goal.y_m+model.park_ref_behind_kingpin_m*uy;
                    g={kx+model.hitch_offset_m*ux,ky+model.hitch_offset_m*uy,goal.yaw_rad,0};
                } else g={goal.x_m+(model.hitch_offset_m+ps.couple_fifth_wheel_ahead_m)*ux,goal.y_m+(model.hitch_offset_m+ps.couple_fifth_wheel_ahead_m)*uy,goal.yaw_rad,0};
                const auto s0=control::state_from_base(start.x_m,start.y_m,start.yaw_rad,truth.trailer?start.hitch_rad:0.0,model);
                const auto [box_blocked,box_outside]=spot_box(cache.grid,map,spot);
                // "clear": no part of the body rectangles in a blocked cell or a coupling box (penetration 0).
                // collision_free(..., 0) cannot say this: clearance() is 0 inside blocked cells and the test is
                // clearance < margin, so with margin 0 it never fails on grid cells (only on the coupling boxes).
                const double gpen=planning::YardPlanner::penetration(g,model,truth.trailer,*world),spen=planning::YardPlanner::penetration(s0,model,truth.trailer,*world);
                // The tractor alone at the goal pose, and the least penetration with the trailer kept on the goal
                // and the tractor turned about the kingpin (hitch -50..50 deg in 5 deg steps; couple: as the goal).
                const double tpen=planning::YardPlanner::penetration(g,model,false,*world);
                double bent=gpen,bent_deg=0;
                if(truth.trailer) {
                    const double kx=g.x-model.hitch_offset_m*ux,ky=g.y-model.hitch_offset_m*uy;
                    for(int d=-50;d<=50;d+=5) {
                        const double b=d*std::numbers::pi/180,yaw=goal.yaw_rad+b;
                        const control::RigState gb{kx+model.hitch_offset_m*std::cos(yaw),ky+model.hitch_offset_m*std::sin(yaw),yaw,b};
                        const double pb=planning::YardPlanner::penetration(gb,model,true,*world);
                        if(pb<bent-1e-9 || (pb<=bent+1e-9 && std::abs(d)<std::abs(bent_deg))) {bent=pb;bent_deg=d;}
                    }
                }
                char line[700];
                std::snprintf(line,sizeof line,"%s,%s,%d,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.0f,%.3f,%.3f,%.0f\n",c.id.c_str(),c.scene.c_str(),
                              int(spen<=0),int(planning::yard_detail::collision_free(s0,model,bodies,truth.trailer,*world,ps.margin_m)),
                              int(gpen<=0),int(planning::yard_detail::collision_free(g,model,bodies,truth.trailer,*world,ps.margin_m)),
                              gpen,spen,box_blocked,box_outside,world_ms,tpen,bent,bent_deg);
                out<<line;out.flush();
                continue;
            }
            planning::YardPlanner planner(model,ps);
            planner.prepare(world,goal);
            // Start checks. The planner's own start check, collision_free(..., 0), never fails on grid cells
            // (clearance() is 0 inside blocked cells and the test is clearance < margin), so start_clear here is
            // the penetration depth being 0 (no part of the body in a blocked cell or a coupling box).
            const auto s0=control::state_from_base(start.x_m,start.y_m,start.yaw_rad,truth.trailer?start.hitch_rad:0.0,model);
            const planning::yard_detail::Bodies bodies(model);
            const double start_pen=planning::YardPlanner::penetration(s0,model,truth.trailer,*world);
            const bool start_clear=start_pen<=0;
            const bool start_margin=planning::yard_detail::collision_free(s0,model,bodies,truth.trailer,*world,ps.margin_m);
            const double goal_dist=std::hypot(goal.x_m-start.x_m,goal.y_m-start.y_m);
            const auto [box_blocked,box_outside]=spot_box(cache.grid,map,spot);
            RunSetup R;R.planner=&planner;R.plant=plant;R.truth=truth;
            std::unique_ptr<std::ofstream> trace,plans;
            if(!trace_dir.empty() && (trace_ids.empty() || trace_ids.count(c.id))) {
                fs::create_directories(trace_dir);
                const auto base=(trace_dir/c.id).string();
                trace=std::make_unique<std::ofstream>(base+"__run.csv");*trace<<"t,x,y,th,beta,v,applied,mode,seg,plan,ax,ay\n";
                plans=std::make_unique<std::ofstream>(base+"__plans.csv");*plans<<"plan,seg,dir,x,y,th,beta,alpha,ax,ay\n";
                json meta={{"case_id",c.id},{"yard_file",c.yard_file},{"scene",c.scene},{"model",c.model},{"spot",c.spot},{"entrance",c.entrance},
                           {"start",{start.x_m,start.y_m,start.yaw_rad}},{"goal",{goal.x_m,goal.y_m,goal.yaw_rad}},{"trailer",truth.trailer},
                           {"rig",{{"front_m",model.front_m},{"rear_m",model.rear_m},{"half_width_m",model.half_width_m},{"hitch_offset_m",model.hitch_offset_m},
                                   {"trailer_front_m",model.trailer_front_m},{"trailer_rear_m",model.trailer_rear_m},{"trailer_half_width_m",model.trailer_half_width_m},
                                   {"trailer_wheelbase_m",model.trailer_wheelbase_m},{"park_ref_behind_kingpin_m",model.park_ref_behind_kingpin_m}}},
                           {"grid",{{"x0",world->grid.x0},{"y0",world->grid.y0},{"nx",world->grid.nx},{"ny",world->grid.ny},{"res",world->grid.res}}}};
                if(world->low) meta["low"]={world->low->x,world->low->y,world->low->yaw,world->low->ahead,world->low->behind,world->low->half};
                if(world->nose) meta["nose"]={world->nose->x,world->nose->y,world->nose->yaw,world->nose->ahead,world->nose->behind,world->nose->half};
                std::ofstream(base+"__meta.json")<<meta.dump();
                std::ofstream(base+"__grid.bin",std::ios::binary).write(reinterpret_cast<const char*>(world->grid.blocked.data()),std::streamsize(world->grid.blocked.size()));
            }
            const auto r=run_case(R,start,trace.get(),plans.get());
            const double wall=std::chrono::duration<double>(std::chrono::steady_clock::now()-tw0).count();
            const std::string yard=fs::path(c.yard_file).stem().string();
            std::string reasons=r.replan_reasons;std::replace(reasons.begin(),reasons.end(),',',' ');
            std::string why=r.why;std::replace(why.begin(),why.end(),',',' ');
            std::string fwhy=r.first_why;std::replace(fwhy.begin(),fwhy.end(),',',' ');
            char line[2400];
            std::snprintf(line,sizeof line,
                "%s,%s,%s,%s,%d,%s,%s,%s,%d,%zu,%s,%d,%d,%s,%s,%.1f,%d,%d,%.1f,%d,%d,%d,%d,%s,%d,%.1f,%d,%.1f,%.1f,%.1f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%d,%d,%.0f,%.0f,%.0f,%d,%.3f,%.3f,%d,%d,%.3f,%.1f,%d,%.3f,%.1f\n",
                c.id.c_str(),yard.c_str(),c.scene.c_str(),c.model.c_str(),spot.index,spot.depot==planning::YardDepot::Load?"load":"unload",spot.difficulty.c_str(),
                std::isfinite(spot.trailer_length_m)?std::to_string(int(spot.trailer_length_m)).c_str():"",c.entrance,map.entrances.size(),e.how.c_str(),
                int(r.success),int(r.planned),why.c_str(),fwhy.c_str(),r.first_plan_ms,r.first_stage,r.first_expansions,r.plan_ms,r.expansions,r.cl_tries,r.plans,r.replans,reasons.c_str(),
                r.plan_cusps,r.plan_length,r.cusps,r.distance,r.time,r.max_beta/deg,r.max_pen,r.max_lat,r.err_lon,r.err_lat,r.err_th/deg,r.err_beta/deg,
                cache.grid.nx,cache.grid.ny,cache.grid_ms,world_ms,planner.prepare_ms(),int(in_outline(map,spot.x,spot.y)),box_blocked,box_outside,int(start_clear),int(start_margin),start_pen,goal_dist,
                r.invalid_trajectories,r.max_point_gap,wall);
            out<<line;out.flush();
            ++n_done;
            std::printf("[%d/%zu] %s %s %s spot %d %s: %s%s plan %.0f ms (stage %d) prep %.0f ms, replans %d, err lon %+.2f lat %+.2f yaw %+.1f, %.1f s\n",n_done,cases.size()-done_ids.size(),
                        c.id.c_str(),yard.c_str(),c.scene.c_str(),spot.index,c.model.c_str(),r.success?"ok":"FAIL ",r.why.c_str(),r.first_plan_ms,r.first_stage,planner.prepare_ms(),r.replans,
                        r.err_lon,r.err_lat,r.err_th/deg,wall);
            std::fflush(stdout);
        }
    } catch(const std::exception& e) {
        std::cerr<<"mass_yard: "<<e.what()<<"\n";
        return 1;
    }
    return 0;
}
