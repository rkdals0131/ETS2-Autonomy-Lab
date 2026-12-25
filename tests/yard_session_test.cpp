/// 검증 수준: 통합 시험
/// @covers ../ros2/src/ets2_autonomy/src/control/maneuver.hpp
/// @covers ../ros2/src/ets2_autonomy/src/control/rig_model.hpp
/// @covers ../ros2/src/ets2_autonomy/src/control/trajectory.hpp
/// @covers ../ros2/src/ets2_autonomy/src/control/virtual_eps.hpp
/// @covers ../ros2/src/ets2_autonomy/src/control/yard_follow.hpp
/// @covers ../ros2/src/ets2_autonomy/src/planning/yard_library.hpp
/// @covers ../ros2/src/ets2_autonomy/src/planning/yard_drive.hpp
/// @covers ../ros2/src/ets2_autonomy/src/planning/yard_map.hpp
/// @covers ../ros2/src/ets2_autonomy/src/planning/yard_planner.hpp
/// @covers ../ros2/src/ets2_autonomy/src/planning/yard_session.hpp
// S38: the yard library (planning/yard_library.hpp, C8), the maneuver executor (control/maneuver.hpp)
// and the yard session (planning/yard_session.hpp): unit tests and closed loops on the measured plant.
//
//   yard_session_test --fixtures tests/fixtures [--work <dir>] [--verbose] [--only <substring>]
//       Unit tests of the three headers on fixtures/yard_library (a synthetic depot with lanes and a
//       trigger, two small yards sharing a spot), the library read without index.json from a copy in
//       --work (default: the current folder), and closed loops: couple then exit (without and with a
//       route), arrival -> choice (easy, medium, hard) -> park -> drop -> delivered, the three skip cues,
//       the driver, a plan that fails, dropped but not delivered.
//   yard_session_test --study <dir of C6 files> [--out <csv>] [--yards <substring>] [--modes park,couple,service,service_solo]
//                     [--limit N] [--verbose]
//       Every Unload spot parked and every Load spot coupled then left (entrance 0, the rig straight at
//       it as yard_parking_test) on a folder of C6 files without index.json (S33's seven study yards:
//       %LOCALAPPDATA%\Temp\s33-provider\run1\yards). Run by hand at low priority.
//
// The plant is tests/rig_plant.hpp (yard_parking_test's measured steering through VirtualEps and pedals
// without creep) plus the game's controls as the maneuver needs them: gearreverse / gearup (R -> N -> D)
// presses shown after gear_delay_s, the parking brake (a press toggles it; on: 9 m/s^2), the engine, and
// GameConfig's coupling and delivery rules (S41's reading of the game, research/job_target 9). The
// simulated game publishes the JobTarget every 0.5 s and can play the three skip cues. The game's values
// are parameters here: the checks look at what the headers do with their own settings, not at the values.
#include "control/maneuver.hpp"
#include "control/rig_model.hpp"
#include "control/trajectory.hpp"
#include "control/virtual_eps.hpp"
#include "control/yard_follow.hpp"
#include "planning/yard_library.hpp"
#include "planning/yard_drive.hpp"
#include "planning/yard_map.hpp"
#include "planning/yard_planner.hpp"
#include "planning/yard_session.hpp"
#include "rig_plant.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <sstream>
#include <string>
#include <tuple>
#include <vector>

namespace {

namespace fs=std::filesystem;
using json=nlohmann::json;
using planning::YardSessionState;
using planning::YardTask;
using control::ManeuverState;
constexpr double pi=std::numbers::pi;
constexpr double deg=pi/180;
constexpr double kHook=5.066;   // trailer model origin to kingpin (research/job_target, box trailer)

int failures=0;
bool g_verbose=false;
std::string g_only;
void check(bool ok,const std::string& what) {
    if(!ok) {std::cerr<<"FAIL "<<what<<"\n";++failures;}
}
bool selected_test(const std::string& name) {return g_only.empty() || name.find(g_only)!=std::string::npos;}

// ---------------------------------------------------------------- the plant
// Coupling within attach_radius_m horizontally, below attach_speed_mps, articulation within
// attach_max_yaw_rad: coupled attach_delay_s after the press. A press while coupled drops the trailer after
// uncouple_s; at that moment the delivery check (check point within deliver_m, trailer within deliver_rad).
struct GameConfig {
    double gear_delay_s=.25;bool ignore_gear=false;
    double brake_delay_s=.2;bool ignore_parking_brake=false;
    double engine_start_s=1.0;bool ignore_engine=false;
    double attach_radius_m=1.0,attach_speed_mps=1/3.6,attach_max_yaw_rad=108*deg,attach_delay_s=3,uncouple_s=3;
    int ignore_attach=0;                 // couple presses ignored (-1: all)
    double deliver_m=1.2,deliver_rad=10*deg;
    // JobTarget's coupling values (S48): given to the maneuver when coupling_values; the press the game
    // disables does nothing; coupled (connected) state5_lag_s before the state reads 5 (3 until then).
    bool coupling_values=false,attach_disabled=false,detach_disabled=false;double state5_lag_s=0;
};

class Plant {
public:
    enum class Press {GearReverse,GearUp,ParkingBrake,Engine,Attach};
    control::RigModel rig;
    GameConfig g;
    rig_plant::SteerPlant steer=rig_plant::SteerPlant::measured();
    rig_plant::PedalPlant pedals;

    // State.
    control::RigState s;double applied=0,v=0;int gear=1;bool parking_brake=false,engine=true;
    bool coupled=false,trailer_present=true;
    double kx=0,ky=0,kyaw=0;          // the standing trailer's kingpin and yaw (uncoupled)
    double distance=0;
    // What the checks need.
    int uncouple_presses=0,drops=0,shift_moving=0,gear_presses_seen=0,couple_presses=0;double press_v_max=0;
    std::vector<std::string> log;

    void place_base(double x,double y,double yaw,double hitch) {s=control::state_from_base(x,y,yaw,hitch,rig);}
    control::RigPose base() const {return control::base_pose(s,rig);}
    // The trailer: coupled -> from the rig; else the standing one.
    control::RigPose kingpin() const {return coupled?control::kingpin_pose(s,rig):control::RigPose{kx,ky,kyaw};}
    control::RigPose fifth_wheel() const {const auto k=control::kingpin_pose(s,rig);return {k.x,k.y,s.yaw};}
    control::RigPose park_point() const {
        const auto k=kingpin();
        return {k.x-rig.park_ref_behind_kingpin_m*std::cos(k.yaw),k.y-rig.park_ref_behind_kingpin_m*std::sin(k.yaw),k.yaw};
    }
    double hitch() const {return coupled?s.hitch:std::numeric_limits<double>::quiet_NaN();}
    double rpm() const {return engine?650.0:0.0;}
    // The game's coupling state (JobTarget coupling_state): 1 dropping, 4 coupling, 3 then 5 coupled, 0 none.
    std::uint32_t coupling_state() const {
        if(uncouple_at_>=0) return 1;
        if(attach_at_>=0) return 4;
        if(coupled) return now_<coupled_at_+g.state5_lag_s?3:5;
        return 0;
    }

    void press(Press p,double t) {pending_.push_back({t+delay(p),p});}
    void controls(double t) {
        now_=t;
        for(auto it=pending_.begin();it!=pending_.end();) {
            if(it->first>t) {++it;continue;}
            apply(it->second,t);
            it=pending_.erase(it);
        }
        if(attach_at_>=0 && t>=attach_at_) {attach_at_=-1;couple_now();}
        if(engine_at_>=0 && t>=engine_at_) {engine_at_=-1;engine=true;log.push_back("plant: engine runs");}
        if(uncouple_at_>=0 && t>=uncouple_at_) {
            uncouple_at_=-1;const auto k=control::kingpin_pose(s,rig);kx=k.x;ky=k.y;kyaw=k.yaw;coupled=false;s.hitch=0;++drops;log.push_back("plant: dropped the trailer");
        }
    }
    // steer_unit: the desired applied steering (VirtualEps turns it into the stick, as drive_speed).
    void command(double steer_unit,double dt) {stick_=eps_.command(steer_unit,0,applied,v,dt,{});}
    void step(double dt,double throttle,double brake) {
        applied=steer.step(applied,stick_,v,dt,rig.applied_max);
        const double vm=pedals.step(v,dt,engine?throttle:0.0,brake,gear,parking_brake?9.0:0.0);
        if(std::abs(vm)>1e-9) control::rig_step(s,vm>0?1:-1,rig.front_per_unit*applied,std::abs(vm)*dt,rig,coupled);
        distance+=std::abs(vm)*dt;
    }
    void knock(double lateral) {s.x+=-lateral*std::sin(s.yaw);s.y+=lateral*std::cos(s.yaw);}

private:
    double delay(Press p) const {
        switch(p) {
        case Press::GearReverse:case Press::GearUp: return g.gear_delay_s;
        case Press::ParkingBrake: return g.brake_delay_s;
        case Press::Engine: return .1;
        case Press::Attach: return .1;
        }
        return 0;
    }
    void apply(Press p,double t) {
        switch(p) {
        case Press::GearReverse:case Press::GearUp:
            ++gear_presses_seen;
            if(std::abs(v)>.05) ++shift_moving;
            if(g.ignore_gear) return;
            if(p==Press::GearReverse) gear=-1;
            else if(gear<1) ++gear;
            return;
        case Press::ParkingBrake:
            if(!g.ignore_parking_brake) parking_brake=!parking_brake;
            return;
        case Press::Engine:
            if(g.ignore_engine) return;
            if(engine) engine=false;else engine_at_=t+g.engine_start_s;
            return;
        case Press::Attach: {
            if(coupled && g.detach_disabled) {log.push_back("plant: attach pressed, detaching disabled");return;}
            if(!coupled && g.attach_disabled) {log.push_back("plant: attach pressed, attaching disabled");return;}
            if(coupled) {
                ++uncouple_presses;log.push_back("plant: attach pressed while coupled: dropping the trailer");
                if(std::abs(v)<g.attach_speed_mps && uncouple_at_<0) uncouple_at_=t+g.uncouple_s;
                return;
            }
            if(!trailer_present) return;
            const auto f=fifth_wheel();
            const double dist=std::hypot(f.x-kx,f.y-ky),yaw=control::wrap_angle(s.yaw-kyaw);
            press_v_max=std::max(press_v_max,std::abs(v));
            char b[160];std::snprintf(b,sizeof b,"plant: attach pressed %.3f m from the kingpin, %.2f deg, v %.3f",dist,yaw/deg,v);
            log.push_back(b);
            const bool ignored=g.ignore_attach<0 || g.ignore_attach>couple_presses++;
            if(!ignored && dist<=g.attach_radius_m && std::abs(yaw)<=g.attach_max_yaw_rad && std::abs(v)<g.attach_speed_mps) attach_at_=t+g.attach_delay_s;
            return;
        }
        }
    }
    void couple_now() {
        // The trailer swings to the fifth wheel (the kingpin moves at most the window).
        coupled=true;s.hitch=control::wrap_angle(s.yaw-kyaw);coupled_at_=now_;
        log.push_back("plant: coupled");
    }
    std::vector<std::pair<double,Press>> pending_;
    VirtualEps eps_;double stick_=0;
    double attach_at_=-1,engine_at_=-1,uncouple_at_=-1,now_=0,coupled_at_=-1e9;
};

// The maneuver's press counters -> plant presses.
struct PressRelay {
    std::uint32_t engine=0,parking_brake=0,gear_reverse=0,gear_up=0,attach=0;
    void apply(const control::ManeuverOutput& o,Plant& p,double t) {
        for(;engine<o.engine_presses;++engine) p.press(Plant::Press::Engine,t);
        for(;parking_brake<o.parking_brake_presses;++parking_brake) p.press(Plant::Press::ParkingBrake,t);
        for(;gear_reverse<o.gear_reverse_presses;++gear_reverse) p.press(Plant::Press::GearReverse,t);
        for(;gear_up<o.gear_up_presses;++gear_up) p.press(Plant::Press::GearUp,t);
        for(;attach<o.attach_presses;++attach) p.press(Plant::Press::Attach,t);
    }
};

control::ManeuverInput maneuver_input(const Plant& p,double t,bool give_kingpin) {
    control::ManeuverInput in;
    const auto b=p.base();
    in.t_s=t;in.x_m=b.x;in.y_m=b.y;in.yaw_rad=b.yaw;in.speed_mps=p.v;in.steer_applied=p.applied;
    in.gear_known=true;in.gear_displayed=p.gear;in.hitch_rad=p.hitch();in.coupled=p.coupled;in.parking_brake=p.parking_brake;
    in.engine_rpm=p.rpm();
    if(p.g.coupling_values) {in.coupling_read=true;in.coupling_state=p.coupling_state();in.attach_disabled=p.g.attach_disabled;in.detach_disabled=p.g.detach_disabled;}
    if(give_kingpin && !p.coupled) {
        const auto f=p.fifth_wheel();
        in.fifth_wheel_x_m=f.x;in.fifth_wheel_y_m=f.y;
        in.kingpin_x_m=p.kx;in.kingpin_y_m=p.ky;in.kingpin_yaw_rad=p.kyaw;
    }
    return in;
}

// ---------------------------------------------------------------- hand-made trajectories
// Straight segments along yaw from (x0, y0): {direction, length}. trailer: hitch 0 on every point.
control::Trajectory line(double x0,double y0,double yaw,const std::vector<std::pair<int,double>>& segs,bool trailer,
                         control::TrajectorySource source=control::TrajectorySource::YardPark,std::uint64_t id=1) {
    control::Trajectory t;
    t.source=source;t.plan_id=id;t.stop_at_end=true;
    if(trailer) {const control::RigModel m;t.hitch_offset_m=m.hitch_offset_m;t.trailer_wheelbase_m=m.trailer_wheelbase_m;}
    double x=x0,y=y0,s=0;
    for(const auto& [dir,len]:segs) {
        const std::size_t begin=t.points.size();
        const int n=std::max(1,int(std::ceil(len/.25)));
        for(int k=0;k<=n;++k) {
            control::TrajectoryPoint p;
            const double d=len*k/n;
            p.x_m=x+dir*d*std::cos(yaw);p.y_m=y+dir*d*std::sin(yaw);p.yaw_rad=control::wrap_angle(yaw);p.s_m=s+d;
            p.direction=dir;p.steer_wheel_rad=0;p.curvature_per_m=0;p.hitch_rad=trailer?0.0:control::kTrajectoryNaN;
            t.points.push_back(p);
        }
        const double cruise=dir>0?1.5:1.0;
        for(std::size_t k=begin;k<t.points.size();++k) t.points[k].v_mps=std::min(cruise,std::sqrt(2*.4*(s+len-t.points[k].s_m)));
        t.points.back().v_mps=0;
        x=t.points.back().x_m;y=t.points.back().y_m;s+=len;
    }
    return t;
}

struct ManeuverRun {
    ManeuverState state=ManeuverState::Idle;std::string reason;double t=0;
    control::ManeuverReport report;
    std::vector<std::string> log;
};
// Runs a maneuver on the plant until it ends (or time_s). hook(t, maneuver, plant, input) may change things.
ManeuverRun run_maneuver(control::Maneuver& m,Plant& p,double time_s,bool give_kingpin,
                         const std::function<void(double,control::Maneuver&,Plant&,control::ManeuverInput&)>& hook={}) {
    ManeuverRun r;PressRelay relay;
    {const auto c=m.report();relay={c.engine_presses,c.parking_brake_presses,c.gear_reverse_presses,c.gear_up_presses,c.attach_presses};}   // a second run goes on
    constexpr double game_dt=1.0/60,control_dt=.02;
    double next=.003,thr=0,brk=0;
    for(long n=0;;++n) {
        const double t=double(n)*game_dt;
        if(t>time_s) break;
        p.controls(t);
        for(;next<=t;next+=control_dt) {
            auto in=maneuver_input(p,next,give_kingpin);
            if(hook) hook(next,m,p,in);
            const auto o=m.update(in);
            for(const auto& l:o.log) r.log.push_back(l);
            relay.apply(o,p,next);
            p.command(o.state==ManeuverState::Idle?p.applied:o.steer_unit,control_dt);
            thr=o.throttle;brk=o.brake;
            r.t=next;
        }
        if(control::maneuver_final(m.state())) break;   // after the parking brake (Arrival) or its give-up
        p.step(game_dt,thr,brk);
    }
    r.state=m.state();r.reason=m.reason();r.report=m.report();
    for(const auto& l:p.log) r.log.push_back(l);
    if(g_verbose) for(const auto& l:r.log) std::cout<<"      "<<l<<"\n";
    return r;
}

// ---------------------------------------------------------------- unit tests: the library
void library_tests(const fs::path& fixtures,const fs::path& work) {
    const fs::path dir=fixtures/"yard_library";
    planning::YardLibrary lib;
    check(lib.load(dir),"library: loads the fixture folder");
    check(lib.yards().size()==3,"library: three yards in index.json");
    check(lib.game_version()=="1.62.3.3","library: game version");
    check(lib.check_game_version("1.62.3.3").empty() && !lib.check_game_version("1.63.0.1").empty(),"library: another game version is a warning");
    int a=-1,b=-1,c=-1;
    for(std::size_t k=0;k<lib.yards().size();++k) {
        if(lib.yards()[k].company=="synthetic_depot") a=int(k);
        if(lib.yards()[k].company=="alpha") b=int(k);
        if(lib.yards()[k].company=="beta") c=int(k);
    }
    check(a>=0 && b>=0 && c>=0,"library: the three companies");
    // Rule 1.
    auto f=lib.find_by_spot({-24378.0,-23748.8,-1.570796});
    check(f.yard==a && f.spot==0,"library: the depot by its easy spot");
    f=lib.find_by_spot({-24378.03,-23748.8,-1.570796+.3*deg});
    check(f.yard==a,"library: within 0.05 m and 0.5 deg");
    f=lib.find_by_spot({-24378.1,-23748.8,-1.570796});
    check(!f.found(),"library: 0.1 m off is another spot");
    f=lib.find_by_spot({10,10,0});
    check(!f.found() && f.why.find("ambiguous")!=std::string::npos,"library: a spot in two yards without a company is ambiguous ("+f.why+")");
    f=lib.find_by_spot({10,10,0},"beta");
    check(f.yard==c && f.why=="spot and company","library: the company decides");
    f=lib.find_by_spot({10,10,0},"alpha","twin");
    check(f.yard==b,"library: company and city");
    f=lib.find_by_spot({10,10,0},"gamma");
    check(!f.found(),"library: no yard of that company: not found");
    f=lib.find_by_spot({30,10,0});
    check(f.yard==c && f.spot==1,"library: a spot only one yard has");
    std::vector<planning::YardPose> job{{1,1,0},{-24366.0,-23748.8,-1.570796}};
    f=lib.find_by_spots(job);
    check(f.yard==a && f.spot==1,"library: any of the job's spots");
    // Rule 2.
    f=lib.find_by_position(-24350,-23770);
    check(f.yard==a,"library: the depot by position");
    f=lib.find_by_position(-24290,-23780);
    check(f.yard==a,"library: 20 m outside the bbox still the depot");
    f=lib.find_by_position(-24250,-23780);
    check(!f.found(),"library: 60 m outside: none");
    f=lib.find_by_position(42,15);
    check(f.yard==c,"library: the nearest company point of two");
    // The map.
    const auto m=lib.map(a);
    check(m && m->spots.size()==5 && m->entrances.size()==1,"library: the depot's file");
    if(m) {
        check(m->entrances[0].lanes_in.size()==1 && m->entrances[0].lanes_out.size()==2,"library: lanes_in and lanes_out read");
        check(m->entrances[0].lanes_out[1].lane=="l_out_south" && m->entrances[0].lanes_out[1].pts.size()==21,"library: lane points");
        check(m->spots[2].difficulty.empty() && std::isnan(m->spots[2].trailer_length_m),"library: nulls");
        check(m->file=="synthetic_depot_testville_00000000000000p1.json","library: file name kept");
        check(lib.map(a).get()==m.get(),"library: read once");
    }
    const auto mb=lib.map(b);
    check(mb && mb->entrances[0].lanes_out.empty(),"library: a file without lanes has none");
    // Without index.json: a copy in work/.
    const fs::path copy=work/"s38_library_without_index";
    std::error_code ec;fs::remove_all(copy,ec);fs::create_directories(copy);
    for(const auto& e:fs::directory_iterator(dir)) if(e.path().filename()!="index.json") fs::copy_file(e.path(),copy/e.path().filename());
    {std::ofstream junk(copy/"notes.json");junk<<"{\"format\": \"something else\"}\n";}
    planning::YardLibrary lib2;
    check(lib2.load(copy),"library without index: loads");
    check(lib2.yards().size()==3,"library without index: three yards (the other file left out)");
    bool warned=false;for(const auto& w:lib2.warnings()) if(w.find("no index.json")!=std::string::npos) warned=true;
    check(warned,"library without index: a warning");
    for(const auto& e:lib.yards()) {
        const auto it=std::find_if(lib2.yards().begin(),lib2.yards().end(),[&](const planning::YardIndexEntry& q) {return q.file==e.file;});
        check(it!=lib2.yards().end(),"library without index: "+e.file);
        if(it==lib2.yards().end()) continue;
        bool same=true;for(int k=0;k<4;++k) same=same && std::abs(it->bbox[std::size_t(k)]-e.bbox[std::size_t(k)])<1e-6;
        check(same,"library without index: bbox by C8's rule as index.json's for "+e.file);
        check(it->spots.size()==e.spots.size(),"library without index: spots of "+e.file);
    }
    f=lib2.find_by_spot({10,10,0},"alpha");
    check(f.found() && lib2.yards()[std::size_t(f.yard)].company=="alpha","library without index: finds");
    // 목적지 프리팹이 일치할 때만 일감 없이 진입하고 단독 출차는 실제 차로를 목표로 한다.
    {
        auto site=nlohmann::json::parse(std::ifstream(fixtures/"yard_synthetic.json"));
        site["kind"]="service_station";site["company"]=nullptr;site["prefab_uid"]="0000000000001234";
        site["spots"][0]["depot"]="service";
        site["entrances"][0]["lanes_out"]={{{"lane","out"},{"pts",{{-24355.,-23800.},{-24355.,-23840.}}}}};
        std::ofstream(copy/"service.json")<<site;
        planning::YardLibrary sites;
        check(sites.load(copy),"service site loads");
        planning::YardSessionInput in;
        in.x_m=-24355;in.y_m=-23770;in.arrived=true;in.on_lane=true;in.start=true;in.coupled=false;
        in.destination_prefab="0000000000001235";
        planning::YardSession session(&sites,control::RigModel{});
        check(!session.update(in).plan,"service: no handover from another prefab");
        in.destination_prefab="0000000000001234";
        const auto entry=session.update(in);
        check(entry.plan && entry.task==YardTask::FreePark && !entry.plan->candidates.front().clear_target,
              "service: reach the assigned spot without clearing its obstacles");
        planning::YardSession leaving(&sites,control::RigModel{});
        in.arrived=false;in.on_lane=false;in.destination_prefab.clear();
        const auto exit=leaving.update(in);
        check(exit.plan && exit.task==YardTask::Exit && exit.plan->candidates.front().lane=="out" &&
              exit.plan->candidates.front().goal.mode==planning::YardMode::Couple,"service: tractor alone to the road");
    }
    fs::remove_all(copy,ec);
    planning::YardLibrary empty;
    check(!empty.load(work/"s38_no_such_folder"),"library: a missing folder has no yards");
    std::cout<<"library: "<<(failures?"see failures above":"ok")<<"\n";
}

// ---------------------------------------------------------------- unit tests: the maneuver
void maneuver_tests() {
    const control::RigModel model;
    const int before=failures;
    // Gears: reverse 6 m, forward 6 m, from D with the parking brake on.
    {
        Plant p;p.place_base(0,0,0,0);p.coupled=false;p.trailer_present=false;p.gear=1;p.parking_brake=true;
        control::Maneuver m(model);
        check(m.set(line(0,0,0,{{-1,6},{1,6}},false)).empty(),"maneuver gears: taken");
        const auto r=run_maneuver(m,p,120,false);
        check(r.state==ManeuverState::Done,"maneuver gears: done ("+r.reason+")");
        check(r.report.gear_reverse_presses==1 && r.report.gear_up_presses==2,"maneuver gears: one gearreverse, two gearup (R -> N -> D): "+
              std::to_string(r.report.gear_reverse_presses)+", "+std::to_string(r.report.gear_up_presses));
        check(p.shift_moving==0,"maneuver gears: every gear press at a standstill");
        check(r.report.parking_brake_presses==2 && r.report.parked && p.parking_brake,"maneuver gears: released, then set at the end");
        const auto b=p.base();
        check(std::abs(b.x)<.3 && std::abs(b.y)<.3,"maneuver gears: back at the start");
        check(p.gear==1,"maneuver gears: in D at the end");
    }
    // A reverse alone ending in D without parking (end_gear): one gearreverse, then R -> N -> D (two gearup), no
    // parking brake press.
    {
        Plant p;p.place_base(0,0,0,0);p.coupled=false;p.trailer_present=false;p.gear=1;p.parking_brake=false;
        control::ManeuverSettings ms;ms.end_gear=1;ms.park_at_end=false;
        control::Maneuver m(model,ms);
        check(m.set(line(0,0,0,{{-1,6}},false)).empty(),"maneuver end gear: taken");
        const auto r=run_maneuver(m,p,60,false);
        check(r.state==ManeuverState::Done,"maneuver end gear: done ("+r.reason+")");
        check(p.gear==1 && r.report.gear_reverse_presses==1 && r.report.gear_up_presses==2,"maneuver end gear: in D, presses "+
              std::to_string(r.report.gear_reverse_presses)+", "+std::to_string(r.report.gear_up_presses));
        check(r.report.parking_brake_presses==0 && !p.parking_brake,"maneuver end gear: no parking brake");
        check(p.shift_moving==0,"maneuver end gear: every gear press at a standstill");
        check(std::abs(p.base().x+6)<.3,"maneuver end gear: 6 m back");
    }
    // The end gear that does not change: fails.
    {
        Plant p;p.place_base(0,0,0,0);p.coupled=false;p.trailer_present=false;p.gear=1;
        control::ManeuverSettings ms;ms.end_gear=1;ms.park_at_end=false;ms.park_at_stop=false;
        control::Maneuver m(model,ms);
        m.set(line(0,0,0,{{-1,6}},false));
        const auto r=run_maneuver(m,p,60,false,[&](double,control::Maneuver& mm,Plant& pl,control::ManeuverInput&) {
            pl.g.ignore_gear=mm.state()==ManeuverState::Stopping;
        });
        check(r.state==ManeuverState::Failed && r.reason.find("gear")!=std::string::npos,"maneuver end gear fails: failed ("+r.reason+")");
    }
    // A gear that does not change: one more press, then fail.
    {
        Plant p;p.place_base(0,0,0,0);p.trailer_present=false;p.g.ignore_gear=true;
        control::Maneuver m(model);
        m.set(line(0,0,0,{{-1,6}},false));
        const auto r=run_maneuver(m,p,60,false);
        check(r.state==ManeuverState::Failed && r.reason.find("gear")!=std::string::npos,"maneuver gear fails: failed ("+r.reason+")");
        check(r.report.gear_reverse_presses==2,"maneuver gear fails: two gearreverse presses");
        check(p.distance<.05,"maneuver gear fails: did not move");
        check(r.report.parked,"maneuver gear fails: parking brake set");
    }
    // The driver: the stick at 4 s.
    for(const char* who:{"stick","throttle","brake"}) {
        Plant p;p.place_base(0,0,0,0);p.trailer_present=false;
        control::Maneuver m(model);
        m.set(line(0,0,0,{{1,25}},false));
        double moving_at=-1;
        const auto r=run_maneuver(m,p,60,false,[&](double t,control::Maneuver&,Plant& pl,control::ManeuverInput& in) {
            if(t>=4 && t<4.5) {
                if(moving_at<0) moving_at=pl.v;
                if(std::string(who)=="stick") in.driver_stick=.3;else if(std::string(who)=="throttle") in.driver_throttle=.2;else in.driver_brake=.2;
            }
        });
        check(r.state==ManeuverState::Aborted && r.reason=="the driver's "+std::string(who),std::string("maneuver driver ")+who+": aborted ("+r.reason+")");
        check(moving_at>.3,std::string("maneuver driver ")+who+": was driving");
        check(p.base().x<20 && std::abs(p.v)<.05,std::string("maneuver driver ")+who+": stopped short of the end");
        check(r.report.parked,std::string("maneuver driver ")+who+": parking brake set");
    }
    // A deviation: knocked 1 m at 5 s -> stop and ask; a new plan from there -> done.
    {
        Plant p;p.place_base(0,0,0,0);p.trailer_present=false;
        control::Maneuver m(model);
        m.set(line(0,0,0,{{1,30}},false));
        bool knocked=false,asked=false,replanned=false;
        const auto r=run_maneuver(m,p,120,false,[&](double t,control::Maneuver& mm,Plant& pl,control::ManeuverInput&) {
            if(t>=5 && !knocked) {knocked=true;pl.knock(1.0);}
            if(mm.state()==ManeuverState::ReplanWait && mm.report().replan && !replanned) {
                asked=true;replanned=true;
                const auto b=pl.base();
                mm.set(line(b.x,b.y,b.yaw,{{1,8}},false,control::TrajectorySource::YardPark,2));
            }
        });
        check(asked,"maneuver deviation: asked for a new plan standing");
        check(r.state==ManeuverState::Done && r.report.replans==1 && r.report.plan_id==2,"maneuver deviation: done on the new plan, one replan ("+r.reason+")");
    }
    // Still off: the same plan again and again -> fails after max_replans (3).
    {
        Plant p;p.place_base(0,0,0,0);p.trailer_present=false;
        control::Maneuver m(model);
        const auto plan=line(0,0,0,{{1,30}},false);
        m.set(plan);
        bool knocked=false;int sets=0;
        const auto r=run_maneuver(m,p,200,false,[&](double t,control::Maneuver& mm,Plant& pl,control::ManeuverInput&) {
            if(t>=5 && !knocked) {knocked=true;pl.knock(1.0);}
            if(mm.state()==ManeuverState::ReplanWait && mm.report().replan) {++sets;mm.set(plan);}
        });
        check(r.state==ManeuverState::Failed && r.reason.find("replans")!=std::string::npos,"maneuver replans: fails after the limit ("+r.reason+")");
        check(sets==3 && r.report.replans==4,"maneuver replans: three new plans taken ("+std::to_string(sets)+", "+std::to_string(r.report.replans)+")");
    }
    // Hitch angle over the limit stops the maneuver: reversing over hitch_limit_rad; forward over the larger of
    // that and the plan's first hitch angle plus forward_hitch_extra_rad (10 deg).
    for(const auto& [dir,bend,stops]:{std::tuple{-1,8.0,true},std::tuple{1,8.0,false},std::tuple{1,16.0,true}}) {
        Plant p;p.place_base(0,0,0,0);p.coupled=true;
        control::ManeuverSettings ms;ms.hitch_limit_rad=5*deg;ms.follow.replan_hitch_rad=pi;ms.follow.replan_lateral_m=100;ms.follow.replan_yaw_rad=pi;
        control::Maneuver m(model,ms);
        m.set(line(0,0,0,{{dir,30}},true));
        bool bent=false;
        const auto r=run_maneuver(m,p,60,false,[&](double t,control::Maneuver& mm,Plant& pl,control::ManeuverInput&) {
            if(t>=4 && !bent) {bent=true;pl.s.hitch=bend*deg;}
            if(t>=12 && mm.controlling()) mm.cancel("test over");
        });
        bool said=false;for(const auto& l:r.log) if(l.find("hitch angle")!=std::string::npos) said=true;
        check(said==stops && r.state==ManeuverState::Cancelled,std::string("maneuver hitch limit, ")+(dir<0?"reversing":"forward")+" bent to "+std::to_string(int(bend))+" deg: "+
              (stops?"stopped for a new plan":"drives on")+" ("+r.reason+")");
    }
    // Coupling: reverse to the kingpin at (kx, ky), the trajectory's goal at (0, 0); the checks follow the settings.
    const control::ManeuverSettings ms0;
    struct AttachCase {const char* name;double kx,ky;int ignore,presses;ManeuverState end;};
    const AttachCase attach_cases[]={{"on the kingpin",0,0,0,1,ManeuverState::Done},{"short",-.8,0,0,1,ManeuverState::Done},{"retry",0,0,1,2,ManeuverState::Done},
                                     {"beside",0,.8,0,0,ManeuverState::ReplanWait},{"never",0,0,-1,ms0.attach_presses,ManeuverState::Failed}};
    for(const auto& ac:attach_cases) {
        Plant p;p.trailer_present=true;p.coupled=false;p.kx=ac.kx;p.ky=ac.ky;p.kyaw=0;p.g.ignore_attach=ac.ignore;
        p.place_base(12,0,0,0);
        control::Maneuver m(model);
        auto t=line(12,0,0,{{-1,12-model.hitch_offset_m}},false,control::TrajectorySource::YardCouple);
        t.goal_kind=control::TrajectoryGoal::Kingpin;t.goal_x_m=0;t.goal_y_m=0;t.goal_yaw_rad=0;t.tol_long_m=.5;t.tol_lat_m=.25;t.tol_yaw_rad=5*deg;
        const std::string n=std::string("maneuver attach ")+ac.name;
        check(m.set(t).empty(),n+": taken");
        bool stopped_for_plan=false;
        const auto r=run_maneuver(m,p,120,true,[&](double,control::Maneuver& mm,Plant&,control::ManeuverInput&) {
            if(mm.state()==ManeuverState::ReplanWait && mm.report().replan && !stopped_for_plan) {stopped_for_plan=true;mm.cancel("test over");}
        });
        const auto f=p.fifth_wheel();
        std::printf("  %s: %s (%s), %u attach press(es), fifth wheel %.3f m ahead, %.3f m beside the kingpin, %.1f s\n",n.c_str(),control::to_string(r.state),
                    r.reason.c_str(),r.report.attach_presses,f.x-p.kx,f.y-p.ky,r.t);
        if(ac.end==ManeuverState::ReplanWait) check(stopped_for_plan && r.report.attach_presses==0,n+": stopped for a new plan without pressing");
        else {
            check(r.state==ac.end,n+": "+control::to_string(ac.end)+" ("+r.reason+")");
            check(int(r.report.attach_presses)==ac.presses,n+": attach presses "+std::to_string(r.report.attach_presses));
        }
        if(ac.end==ManeuverState::Done) check(p.coupled && r.reason=="coupled" && std::hypot(f.x-p.kx,f.y-p.ky)<=ms0.attach_press_m,n+": coupled within attach_press_m");
        check(p.press_v_max<ms0.attach_standing_mps && p.uncouple_presses==0,n+": pressed below attach_standing_mps, never while coupled");
    }
    // The game's coupling values (S48): done only at state 5 with connected; a press that starts nothing (the
    // state not 3, 4 or 5 after attach_started_s) approaches again at once; attach_disabled: no press.
    struct ValueCase {const char* name;int ignore;bool disabled;};
    for(const ValueCase vc:{ValueCase{"coupled",0,false},ValueCase{"press starts nothing",-1,false},ValueCase{"attach disabled",0,true}}) {
        Plant p;p.trailer_present=true;p.coupled=false;p.kx=0;p.ky=0;p.kyaw=0;p.g.ignore_attach=vc.ignore;
        p.g.coupling_values=true;p.g.attach_disabled=vc.disabled;p.g.state5_lag_s=.5;
        p.place_base(12,0,0,0);
        control::Maneuver m(model);
        auto t=line(12,0,0,{{-1,12-model.hitch_offset_m}},false,control::TrajectorySource::YardCouple);
        t.goal_kind=control::TrajectoryGoal::Kingpin;t.goal_x_m=0;t.goal_y_m=0;t.goal_yaw_rad=0;t.tol_long_m=.5;t.tol_lat_m=.25;t.tol_yaw_rad=5*deg;
        const std::string n=std::string("maneuver coupling values, ")+vc.name;
        m.set(t);
        double press_t=-1,replan_t=-1,done_state=-1;bool in_attach=false;
        const auto r=run_maneuver(m,p,120,true,[&](double tt,control::Maneuver& mm,Plant& pl,control::ManeuverInput& in) {
            if(press_t<0 && mm.report().attach_presses>0) press_t=tt;
            if(mm.state()==ManeuverState::ReplanWait && replan_t<0) {replan_t=tt;mm.cancel("test over");}
            if(in_attach && mm.state()!=ManeuverState::Attach && done_state<0) done_state=in.coupling_state;   // the state when it left Attach
            in_attach=mm.state()==ManeuverState::Attach;
            (void)pl;
        });
        if(vc.disabled) check(r.state==ManeuverState::Failed && r.report.attach_presses==0 && r.reason.find("attach_disabled")!=std::string::npos,n+": no press, failed ("+r.reason+")");
        else if(vc.ignore<0) check(replan_t>0 && press_t>0 && replan_t-press_t<ms0.attach_wait_s && r.report.attach_presses==1,n+": approach again before attach_wait_s ("+r.reason+")");
        else check(r.state==ManeuverState::Done && p.coupled && done_state==5 && r.report.attach_presses==1,n+": done at state 5 ("+r.reason+")");
    }
    for(const bool disabled:{false,true}) {
        Plant p;p.place_base(0,0,0,0);p.coupled=true;p.g.coupling_values=true;p.g.detach_disabled=disabled;
        control::Maneuver m(model);
        const std::string n=std::string("maneuver drop by the coupling values")+(disabled?", detach disabled":"");
        m.set(line(0,0,0,{{1,5}},true));
        run_maneuver(m,p,60,false);
        m.uncouple("in the spot");
        const auto r=run_maneuver(m,p,60,false);
        if(disabled) check(r.state==ManeuverState::Failed && r.report.attach_presses==0 && p.coupled,n+": no press, failed ("+r.reason+")");
        else check(r.state==ManeuverState::Done && r.report.uncoupled && !p.coupled && p.coupling_state()==0,n+": uncoupled at state 0 ("+r.reason+")");
    }
    // Dropping the trailer after Done: one attach press; the trailer off -> done (uncoupled), on -> failed.
    for(const bool drops:{true,false}) {
        Plant p;p.place_base(0,0,0,0);p.coupled=true;if(!drops) p.g.uncouple_s=1e9;
        control::Maneuver m(model);
        const std::string n=std::string("maneuver drop (")+(drops?"drops":"stays")+")";
        check(!m.uncouple("idle"),n+": refused before done");
        m.set(line(0,0,0,{{1,5}},true));
        run_maneuver(m,p,60,false);
        check(m.uncouple("in the spot") && !m.uncouple("twice"),n+": taken once after done");
        const auto r=run_maneuver(m,p,60,false);
        check(r.state==(drops?ManeuverState::Done:ManeuverState::Failed) && r.report.uncoupled==drops && p.coupled!=drops,n+": "+(drops?"uncoupled":"failed")+" ("+r.reason+")");
        check(p.uncouple_presses==1 && r.report.attach_presses==1,n+": one attach press");
    }
    // Engine off and the parking brake on before driving.
    {
        Plant p;p.place_base(0,0,0,0);p.trailer_present=false;p.engine=false;p.parking_brake=true;
        control::Maneuver m(model);
        m.set(line(0,0,0,{{1,5}},false));
        const auto r=run_maneuver(m,p,60,false);
        check(r.state==ManeuverState::Done && r.report.engine_presses==1 && r.report.parking_brake_presses==2,"maneuver prepare: engine started, brake released and set ("+r.reason+")");
    }
    // The parking brake that does not release: one more press, then fail.
    {
        Plant p;p.place_base(0,0,0,0);p.trailer_present=false;p.parking_brake=true;p.g.ignore_parking_brake=true;
        control::Maneuver m(model);
        m.set(line(0,0,0,{{1,5}},false));
        const auto r=run_maneuver(m,p,60,false);
        check(r.state==ManeuverState::Failed && r.reason.find("parking brake")!=std::string::npos,"maneuver prepare: the brake stays on -> failed ("+r.reason+")");
    }
    // Cancel (an empty trajectory) while driving.
    {
        Plant p;p.place_base(0,0,0,0);p.trailer_present=false;
        control::Maneuver m(model);
        m.set(line(0,0,0,{{1,25}},false));
        const auto r=run_maneuver(m,p,60,false,[&](double t,control::Maneuver& mm,Plant&,control::ManeuverInput&) {
            if(t>=4 && mm.state()==ManeuverState::Follow) mm.set(control::Trajectory{});
        });
        check(r.state==ManeuverState::Cancelled && r.report.parked,"maneuver cancel: cancelled, parking brake set ("+r.reason+")");
    }
    // An invalid trajectory.
    {
        control::Maneuver m(model);
        auto t=line(0,0,0,{{1,5}},false);t.points[3].x_m+=3;
        check(!m.set(t).empty() && m.state()==ManeuverState::Failed,"maneuver: an invalid trajectory is refused");
    }
    // The report over JSON.
    {
        control::ManeuverReport r;r.plan_id=7;r.state=ManeuverState::ReplanWait;r.replan=true;r.replans=2;r.attach_presses=3;r.end_lat_m=.12;r.reason="x";
        const auto q=control::maneuver_report_from_json(json::parse(control::to_json(r).dump()));
        check(q.plan_id==7 && q.state==ManeuverState::ReplanWait && q.replan && q.replans==2 && q.attach_presses==3 && std::abs(q.end_lat_m-.12)<1e-12 && std::isnan(q.end_long_m) && q.reason=="x",
              "maneuver report: JSON round trip");
    }
    std::cout<<"maneuver: "<<(failures==before?"ok":"see failures above")<<"\n";
}

// ---------------------------------------------------------------- unit tests: the session (inputs by hand)
struct DepotFixture {
    planning::YardLibrary lib;int depot=-1;std::shared_ptr<const planning::YardMap> map;
    explicit DepotFixture(const fs::path& fixtures) {
        lib.load(fixtures/"yard_library");
        for(std::size_t k=0;k<lib.yards().size();++k) if(lib.yards()[k].company=="synthetic_depot") depot=int(k);
        map=lib.map(depot);
    }
    const planning::YardSpot& spot(int index) const {return map->spots[std::size_t(index)];}
};

planning::YardJobSpot job_spot(const planning::YardSpot& s) {return {true,s.x,s.y,s.yaw};}

// A job: pick up the trailer on Load spot 2 of the depot (drop at the beta yard) or deliver to the depot.
planning::YardSessionInput couple_input(const DepotFixture& d) {
    planning::YardSessionInput in;
    const auto& load=d.spot(2);
    in.job.available=true;in.job.job=true;in.job.source_company_id="synthetic_depot";in.job.target_company_id="beta";
    in.job.source_spot=job_spot(load);
    in.job.spots[0]={true,30,10,0};
    in.job.trailer_present=true;in.job.trailer_coupled=false;
    const double rear=control::RigModel{}.trailer_rear_m;   // the Load spot point is the trailer's check point (S48: one value)
    const double kx=load.x+rear*std::cos(load.yaw),ky=load.y+rear*std::sin(load.yaw);
    in.job.trailer_x=kx-kHook*std::cos(load.yaw);in.job.trailer_y=ky-kHook*std::sin(load.yaw);in.job.trailer_yaw=load.yaw;
    in.x_m=-24316;in.y_m=-23780;in.yaw_rad=pi;in.coupled=false;
    return in;
}
planning::YardSessionInput park_input(const DepotFixture& d) {
    planning::YardSessionInput in;
    in.job.available=true;in.job.job=true;in.job.source_company_id="alpha";in.job.target_company_id="synthetic_depot";
    in.job.spots[0]=job_spot(d.spot(0));in.job.spots[1]=job_spot(d.spot(1));in.job.spots[2]=job_spot(d.spot(4));
    in.job.trailer_present=true;in.job.trailer_coupled=true;
    in.x_m=-24296;in.y_m=-23778.25;in.yaw_rad=pi;in.hitch_rad=0;in.coupled=true;in.on_lane=true;in.arrived=true;
    const double kx=in.x_m+(.513+0)*1,ky=in.y_m;   // the trailer behind (yaw pi: nose west)
    in.job.trailer_x=kx+kHook;in.job.trailer_y=ky;in.job.trailer_yaw=pi;
    return in;
}

control::Trajectory dummy_plan(const planning::YardPlanRequest& r) {
    auto t=line(r.start.x_m,r.start.y_m,r.start.yaw_rad,{{1,2}},r.kind!=planning::YardPlanKind::Couple,
                r.kind==planning::YardPlanKind::Couple?control::TrajectorySource::YardCouple:control::TrajectorySource::YardPark,r.plan_id);
    return t;
}
planning::YardPlanResult fake_result(const planning::YardPlanRequest& r,bool ok,const std::string& why="") {
    planning::YardPlanResult res;res.plan_id=r.plan_id;res.ok=ok;res.why=why;res.ms=12;res.chosen=ok?0:-1;res.label=ok?"fake":"";
    if(ok) {res.plan.ok=true;res.plan.trajectory=dummy_plan(r);res.plan.length_m=2;}
    return res;
}

struct SessionDriver {
    planning::YardSession s;planning::YardSessionInput in;double t=0;
    std::optional<planning::YardPlanRequest> last_plan;std::optional<control::Trajectory> last_traj;planning::YardSessionOutput out;
    int plans=0;std::vector<std::string> logs;
    bool said(const std::string& text) const {for(const auto& l:logs) if(l.find(text)!=std::string::npos) return true;return false;}
    SessionDriver(const planning::YardLibrary& lib,const planning::YardSessionSettings& st,const planning::YardSessionInput& first):s(&lib,control::RigModel{},st),in(first) {}
    planning::YardSessionOutput& tick(double dt=.1) {
        t+=dt;in.t_s=t;
        out=s.update(in);
        if(out.plan) {last_plan=out.plan;++plans;}
        if(out.trajectory) last_traj=out.trajectory;
        in.start=false;in.cancel=false;in.events.clear();
        for(const auto& l:out.log) {logs.push_back(l);if(g_verbose) std::cout<<"      "<<l<<"\n";}
        return out;
    }
    void run(double seconds) {const double end=t+seconds;while(t<end-1e-9) tick();}
    void drive_to_end() {
        const auto& end=last_traj.value().points.back();
        in.x_m=end.x_m;in.y_m=end.y_m;in.yaw_rad=end.yaw_rad;
    }
    void report(ManeuverState st,const std::string& reason={},bool replan=false) {
        in.maneuver={};in.maneuver.plan_id=last_traj?last_traj->plan_id:0;in.maneuver.state=st;in.maneuver.reason=reason;in.maneuver.replan=replan;
    }
};

void session_tests(const fs::path& fixtures) {
    const int before=failures;
    const DepotFixture d(fixtures);
    if(!d.map) {check(false,"session: the depot fixture");return;}
    const planning::YardSessionSettings st;
    // Couple -> exit -> autopilot.
    {
        SessionDriver x(d.lib,st,couple_input(d));
        x.tick();
        check(x.out.task==YardTask::Couple && x.out.state==YardSessionState::Ready,"session couple: ready ("+x.out.reason+")");
        check(!x.out.plan,"session couple: no plan without the start request");
        x.in.start=true;x.tick();
        check(x.out.state==YardSessionState::Planning && x.out.plan && x.out.plan->kind==planning::YardPlanKind::Couple,"session couple: planning on the start request");
        if(x.out.plan) {
            const auto& r=*x.out.plan;
            check(r.candidates.size()==1 && r.candidates[0].goal.mode==planning::YardMode::Couple,"session couple: one kingpin goal");
            check(std::abs(r.candidates[0].goal.x_m-(x.in.job.trailer_x+st.kingpin_ahead_m))<1e-6 && std::abs(r.candidates[0].goal.y_m-d.spot(2).y)<1e-6,"session couple: the kingpin from the trailer origin + kingpin_ahead_m");
            check(!r.extras.keep_free.empty(),"session couple: the trailer to couple kept free");
            check(r.map && r.map->file==d.map->file,"session couple: the depot's file");
            x.s.on_plan(fake_result(r,true));
        }
        x.tick();
        check(x.out.state==YardSessionState::Executing && x.out.trajectory && !x.out.trajectory->points.empty(),"session couple: executing with a trajectory");
        x.report(ManeuverState::Follow);x.tick();
        check(x.out.state==YardSessionState::Executing,"session couple: still executing while following");
        // The LiDAR memory still holds the trailer's left side wall seen before coupling: the 2026-12-10 02:37
        // drive's cells 1.26 to 1.39 m left of the trailer's centreline (refreshed until the coupling began; the
        // exit plan then failed "start in collision"). And a thing 3 m beside the trailer.
        const double tyaw=x.in.job.trailer_yaw,kx=x.in.job.trailer_x+st.kingpin_ahead_m*std::cos(tyaw),ky=x.in.job.trailer_y+st.kingpin_ahead_m*std::sin(tyaw);
        const auto beside=[&](double back,double left) {return planning::YardXy{kx-back*std::cos(tyaw)-left*std::sin(tyaw),ky-back*std::sin(tyaw)+left*std::cos(tyaw)};};
        std::vector<planning::YardXy> wall;
        for(const double back:{1.0,4.0,8.0,12.0}) for(const double left:{1.26,1.39}) wall.push_back(beside(back,left));
        const auto other=beside(6,1.275+3);
        x.in.lidar_cells=wall;x.in.lidar_cells.push_back(other);
        x.report(ManeuverState::Done,"coupled");x.in.coupled=true;x.in.job.trailer_coupled=true;x.in.hitch_rad=0;x.tick();
        check(x.out.task==YardTask::Exit && x.out.state==YardSessionState::Planning && x.out.plan && x.out.plan->kind==planning::YardPlanKind::Exit,
              "session couple: coupled -> planning the exit");
        check(x.out.forget_cells.size()==1,"session couple: the coupled trailer's box to forget in the LiDAR memory");
        if(x.out.forget_cells.size()==1) {
            bool all=true;for(const auto& c:wall) all=all && planning::yard_detail::inside_box(x.out.forget_cells[0],c[0],c[1]);
            check(all && !planning::yard_detail::inside_box(x.out.forget_cells[0],other[0],other[1]),"session couple: the box holds the side wall's cells, not the thing beside");
        }
        if(x.out.plan) {
            const auto& r=*x.out.plan;
            check(r.extras.cells.size()==1 && r.extras.cells[0]==other,"session exit: the side wall's cells are no obstacle of the exit plan");
            check(r.candidates.size()==2,"session exit: a goal per lanes_out branch");
            bool tol=true;for(const auto& c:r.candidates) tol=tol && !c.clear_target && std::abs(c.tol_lat_m-.6)<1e-9 && std::abs(c.tol_yaw_rad-.08)<1e-9;
            check(tol,"session exit: lane tolerances, no spot cleared");
            if(!r.candidates.empty()) {
                // 20 m along l_out_east: base_link at (-24290, -23781.75), the check point behind it.
                const auto& c=r.candidates[0];
                const double back=.513+12.111;
                check(std::abs(c.goal.x_m-(-24290-back))<.05 && std::abs(c.goal.y_m-(-23781.75))<.05 && std::abs(c.goal.yaw_rad)<.01,"session exit: the goal 20 m out on the lane");
            }
            x.s.on_plan(fake_result(r,true));
        }
        x.tick();
        check(x.out.state==YardSessionState::Executing,"session exit: executing");
        x.report(ManeuverState::Done,"at the goal");x.in.on_lane=true;x.tick();
        check(x.out.state==YardSessionState::Done && x.out.autopilot_ready,"session exit: done, the autopilot may start");
        check(x.out.status.value("autopilot_ready",false) && x.out.status["task"]=="exit","session exit: status says so");
        x.in.speed_mps=5;x.tick();
        check(x.out.state==YardSessionState::Idle && !x.out.autopilot_ready,"session exit: driving away -> idle");
    }
    // Exit not reaching a lane: wait 3 s, then fail. Route preference.
    {
        auto first=couple_input(d);first.coupled=true;first.job.trailer_coupled=true;first.hitch_rad=0;
        first.x_m=-24384.6;first.y_m=-23778;first.yaw_rad=0;
        first.route.lane_ids={"l_out_south"};
        SessionDriver x(d.lib,st,first);
        x.tick();
        check(x.out.task==YardTask::Exit && x.out.state==YardSessionState::Ready,"session exit: ready when coupled off a lane ("+x.out.reason+")");
        x.in.start=true;x.tick();
        check(x.out.plan.has_value(),"session exit: planning on the start request");
        if(x.out.plan) {
            int on=0;std::string lane;for(const auto& c:x.out.plan->candidates) if(c.on_route) {++on;lane=c.lane;}
            check(on==1 && lane=="l_out_south","session exit: the branch on the route marked");
            x.s.on_plan(fake_result(*x.out.plan,true));
        }
        x.tick();x.report(ManeuverState::Done);x.tick();
        check(x.out.state==YardSessionState::WaitLane,"session exit: waiting for a lane");
        x.run(st.exit_lane_wait_s+.5);
        check(x.out.state==YardSessionState::Failed && x.out.reason.find("lane")!=std::string::npos,"session exit: no lane -> failed ("+x.out.reason+")");
    }
    // A yard file without lanes_out: the entrance axis.
    {
        planning::YardSessionInput first;first.x_m=20;first.y_m=15;first.yaw_rad=0;first.coupled=true;first.hitch_rad=0;
        SessionDriver x(d.lib,st,first);x.tick();
        check(x.out.task==YardTask::Exit && x.out.state==YardSessionState::Ready,"session exit without lanes: ready without a job ("+x.out.reason+")");
        x.in.start=true;x.tick();
        check(x.out.plan && x.out.plan->candidates.size()==1 && x.out.plan->candidates[0].label.find("axis")!=std::string::npos &&
              std::abs(x.out.plan->candidates[0].goal.yaw_rad)<1e-9,"session exit without lanes: out along the entrance axis");
        check(x.said("no lanes_out"),"session exit without lanes: said so");
    }
    // Arrival -> choice -> skip window -> park -> delivered.
    {
        SessionDriver x(d.lib,st,park_input(d));
        x.tick();
        check(x.out.task==YardTask::Park && x.out.state==YardSessionState::WaitChoice,"session park: waiting for the choice ("+x.out.reason+")");
        x.run(2);
        check(x.out.state==YardSessionState::WaitChoice && x.plans==0,"session park: no plan without a choice");
        x.in.job.selected=1;x.tick();
        check(x.out.state==YardSessionState::SkipCheck,"session park: the choice -> watching for a skip");
        x.run(st.skip_window_s-.5);
        check(x.out.state==YardSessionState::SkipCheck && x.plans==0,"session park: still watching at 3.5 s");
        x.run(.7);   // past skip_window_s
        check(x.out.state==YardSessionState::Planning && x.last_plan && x.last_plan->kind==planning::YardPlanKind::Park,"session park: planning after the skip window");
        if(x.last_plan) {
            const auto& c=x.last_plan->candidates.at(0);
            check(c.world_target.index==1 && c.world_target.difficulty=="medium" && c.label=="spot 1 medium","session park: paired with the C6 spot");
            check(std::abs(c.goal.x_m-d.spot(1).x)<1e-9 && c.goal.mode==planning::YardMode::Park,"session park: the spot's goal");
            x.s.on_plan(fake_result(*x.last_plan,true));
        }
        x.tick();
        check(x.out.state==YardSessionState::Executing,"session park: executing");
        check(x.last_plan && std::abs(x.last_plan->candidates.at(0).tol_lat_m-st.park_target_m)<1e-9,"session park: park_target_m as the plan's tolerance");
        // The check point inside park_accept: drop the trailer, then wait for the delivery.
        x.in.job.park_ref_x=d.spot(1).x+st.park_accept_m/2;x.in.job.park_ref_y=d.spot(1).y;x.in.job.park_ref_yaw=d.spot(1).yaw+st.park_accept_rad/2;
        x.report(ManeuverState::Done);x.tick();
        check(x.out.state==YardSessionState::Uncoupling && x.out.uncouple,"session park: inside park_accept -> drop the trailer");
        check(std::abs(x.out.status["parking"]["distance_m"].get<double>()-st.park_accept_m/2)<1e-6,"session park: status parking");
        x.report(ManeuverState::Done);x.in.maneuver.uncoupled=true;x.in.coupled=false;x.in.job.trailer_coupled=false;x.tick();
        check(x.out.state==YardSessionState::WaitDelivery && !x.out.uncouple,"session park: dropped -> waiting for the delivery");
        x.run(st.deliver_wait_s-1);
        check(x.out.state==YardSessionState::WaitDelivery,"session park: waits up to deliver_wait_s");
        x.in.events.push_back(planning::parse_game_event(R"({"seq":5,"id":"job.delivered","attributes":{"auto.park.used":false,"revenue":1000}})"));
        x.tick();
        check(x.out.state==YardSessionState::Done && x.out.reason.rfind("delivered",0)==0,"session park: delivered -> done");
        x.in.job.job=false;x.tick();x.tick();
        check(x.out.state==YardSessionState::Idle,"session park: the job gone -> idle");
    }
    // The three skip cues.
    for(const std::string cue:{"job_gone","trailer_jump","auto_park_used"}) {
        SessionDriver x(d.lib,st,park_input(d));
        x.tick();x.in.job.selected=0;x.tick();
        x.run(.5);
        if(cue=="job_gone") {x.in.job.job=false;x.in.job.selected=planning::kYardSelectedNone;}
        else if(cue=="trailer_jump") {x.in.job.trailer_x-=60;x.in.job.trailer_y+=30;}
        else x.in.events.push_back(planning::parse_game_event(R"({"seq":9,"id":"job.delivered","attributes":{"auto.park.used":true}})"));
        x.tick();x.run(st.skip_window_s);
        check(x.plans==0,"session skip "+cue+": nothing planned");
        check(x.said("skipped"),"session skip "+cue+": skipped ("+std::string(to_string(x.out.state))+": "+x.out.reason+")");
        check(cue=="job_gone"?x.out.state==YardSessionState::Idle:x.out.state==YardSessionState::Done,"session skip "+cue+": then "+(cue=="job_gone"?"idle":"done"));
    }
    // auto_start_parking off: waits for the start request.
    {
        auto s2=st;s2.auto_start_parking=false;
        SessionDriver x(d.lib,s2,park_input(d));
        x.tick();x.in.job.selected=2;x.tick();x.run(s2.skip_window_s+.5);
        check(x.out.state==YardSessionState::Ready && x.plans==0,"session park manual: ready after the window");
        x.in.start=true;x.tick();
        check(x.out.state==YardSessionState::Planning && x.last_plan && x.last_plan->candidates.at(0).world_target.difficulty=="hard","session park manual: planning the hard spot");
    }
    // Cancel while executing; a plan failing; the driver; a replan.
    {
        SessionDriver x(d.lib,st,park_input(d));
        x.in.job.selected=0;x.tick();x.run(st.skip_window_s+.5);
        if(x.last_plan) x.s.on_plan(fake_result(*x.last_plan,true));
        x.tick();x.report(ManeuverState::Follow);x.tick();
        check(x.out.state==YardSessionState::Executing,"session cancel: executing");
        x.drive_to_end();
        x.in.cancel=true;x.tick();
        check(x.out.state==YardSessionState::Cancelled && x.out.trajectory && x.out.trajectory->points.empty(),"session cancel: cancelled, the empty trajectory sent");
        // Start again: plans the same spot.
        x.in.start=true;x.tick();
        check(x.out.state==YardSessionState::Planning,"session cancel: the start request plans again");
        // Stale result ignored, then a failure.
        auto stale=fake_result(*x.last_plan,true);stale.plan_id=999;x.s.on_plan(stale);x.tick();
        check(x.out.state==YardSessionState::Planning,"session: a result of another plan is ignored");
        x.s.on_plan(fake_result(*x.last_plan,false,"time limit"));x.tick();
        check(x.out.state==YardSessionState::Failed && x.out.reason.find("time limit")!=std::string::npos,"session plan failure: failed with the reason ("+x.out.reason+")");
        check(x.out.status["plan"]["ok"]==false && x.out.status["plan"]["why"]=="time limit","session plan failure: status plan");
        x.in.start=true;x.tick();
        check(x.out.refused && !x.out.plan && x.out.reason.find("time limit")!=std::string::npos,"session: same start and traffic retain the failed plan's reason");
        x.in.x_m=x.last_plan->start.x_m+1;
        x.in.start=true;x.tick();
        check(x.out.plan.has_value(),"session: moving to a new start requests a fresh plan");
        x.s.on_plan(fake_result(*x.last_plan,true));x.tick();
        x.report(ManeuverState::ReplanWait,"the follower: lateral",true);x.tick();
        check(x.out.state==YardSessionState::Replanning && x.out.plan && x.out.plan->replan && x.out.plan->candidates.size()==1,"session replan: a replan request");
        x.s.on_plan(fake_result(*x.out.plan,true));x.tick();
        check(x.out.state==YardSessionState::Executing && x.out.trajectory,"session replan: executing the new plan");
        x.report(ManeuverState::Aborted,"the driver's stick");x.tick();
        check(x.out.state==YardSessionState::Aborted && x.out.reason=="the driver's stick","session driver: aborted with the reason");
        check(x.out.status["exec"]["state"]=="aborted","session driver: status exec");
    }
    // Outside park_accept: park again park_retries times, then fail without a drop.
    {
        SessionDriver x(d.lib,st,park_input(d));
        x.in.job.selected=1;x.tick();x.run(st.skip_window_s+.5);
        x.in.job.park_ref_x=d.spot(1).x+st.park_accept_m+.2;x.in.job.park_ref_y=d.spot(1).y;x.in.job.park_ref_yaw=d.spot(1).yaw;
        bool dropped=false;
        for(int k=0;k<=st.park_retries;++k) {
            if(x.last_plan) x.s.on_plan(fake_result(*x.last_plan,true));
            x.tick();x.drive_to_end();x.report(ManeuverState::Done);x.tick();dropped=dropped || x.out.uncouple;
        }
        check(!dropped && x.plans==1+st.park_retries && x.out.state==YardSessionState::Failed,"session park outside park_accept: park_retries more plans, failed, no drop ("+x.out.reason+")");
    }
    // The player's own trailer: done standing. A company trailer never dropped: failed after deliver_wait_s.
    for(const bool own:{true,false}) {
        auto first=park_input(d);first.job.company_trailer=!own;first.job.selected=0;
        first.job.park_ref_x=d.spot(0).x;first.job.park_ref_y=d.spot(0).y;first.job.park_ref_yaw=d.spot(0).yaw;
        SessionDriver x(d.lib,st,first);x.tick();x.run(st.skip_window_s+.5);
        if(x.last_plan) x.s.on_plan(fake_result(*x.last_plan,true));
        x.tick();x.report(ManeuverState::Done);x.tick();
        if(own) check(x.out.state==YardSessionState::Done && !x.out.uncouple,"session park own trailer: done standing, no drop ("+x.out.reason+")");
        else {
            x.run(st.deliver_wait_s+.5);
            check(x.out.state==YardSessionState::Failed,"session park: no drop within deliver_wait_s -> failed ("+x.out.reason+")");
        }
    }
    // Not in a yard; the couple conditions gone.
    {
        auto first=couple_input(d);first.x_m=5000;first.y_m=5000;
        SessionDriver x(d.lib,st,first);x.tick();
        check(x.out.state==YardSessionState::Idle && x.out.task==YardTask::None,"session: not in a yard -> idle ("+x.out.reason+")");
        x.in=couple_input(d);x.tick();
        check(x.out.state==YardSessionState::Ready,"session: in the yard -> ready");
        x.in.job.job=false;x.tick();
        check(x.out.state==YardSessionState::Idle,"session: the job gone -> idle");
    }
    // Status JSON fields.
    {
        SessionDriver x(d.lib,st,park_input(d));x.tick();
        const auto& s=x.out.status;
        bool fields=true;for(const char* k:{"v","t","task","state","reason","autopilot_ready","yard","target","plan","exec","choice","parking"}) fields=fields && s.contains(k);
        check(fields,"session status: every field ("+s.dump()+")");
        check(s["yard"]["file"]==d.map->file && s["choice"]["selected"]=="none","session status: yard and choice");
    }
    std::cout<<"session: "<<(failures==before?"ok":"see failures above")<<"\n";
}

// ---------------------------------------------------------------- closed loops
struct LoopConfig {
    std::string name;
    planning::YardSessionSettings session;
    control::ManeuverSettings maneuver;
    GameConfig game;
    double time_limit_s=900;
    bool give_kingpin=false;
};

struct LoopResult {
    bool finished=false;
    YardSessionState state=YardSessionState::Idle;YardTask task=YardTask::None;std::string reason;
    double t=0;int plans=0,failed_plans=0;double plan_ms=0,plan_ms_max=0;int replans=0,preplans=0;
    double err_m=std::numeric_limits<double>::quiet_NaN(),err_yaw=std::numeric_limits<double>::quiet_NaN();
    bool delivered=false,coupled=false,autopilot_ready=false;std::string delivered_how;
    std::vector<std::string> notes;
    json last_status;
};

// The simulated game and the stack: session (10 Hz) -> planner (inline, the result after its time) ->
// maneuver (50 Hz) -> plant (60 Hz).
class Loop {
public:
    Plant P;
    planning::YardJobTarget job;      // the game's job (truth), published every 0.5 s
    bool arrived=false,start=false,cancel=false;
    double driver_stick=0;
    planning::YardRoute route;
    std::vector<planning::YardTrafficBox> traffic;
    std::vector<planning::YardGameEvent> events;
    // A drum on the yard floor, in the LiDAR cells once a body came this near.
    struct Drum {double x,y,radius,seen_from_m;bool seen=false;};
    std::vector<Drum> drums;
    int touched=0;                            // frames in which a body touched a drum or a vehicle
    std::function<void(Loop&,const planning::YardSessionOutput&)> hook;
    double t=0;
    const planning::YardMap* lanes=nullptr;   // on_lane: base_link on one of its entrance lanes

    Loop(const planning::YardLibrary& lib,const LoopConfig& c):cfg_(c),man_(control::RigModel{},c.maneuver),ses_(&lib,control::RigModel{},c.session) {P.g=c.game;}
    control::Maneuver& maneuver() {return man_;}

    bool on_lane() const {
        if(!lanes) return false;
        const auto b=P.base();
        for(const auto& e:lanes->entrances) for(const auto* set:{&e.lanes_in,&e.lanes_out}) for(const auto& l:*set) {
            for(std::size_t k=0;k+1<l.pts.size();++k) {
                const double ax=l.pts[k][0],ay=l.pts[k][1],dx=l.pts[k+1][0]-ax,dy=l.pts[k+1][1]-ay,l2=dx*dx+dy*dy;
                if(!(l2>0)) continue;
                const double u=((b.x-ax)*dx+(b.y-ay)*dy)/l2;
                if(u<0 || u>1) continue;
                const double lat=std::abs(-(b.x-ax)*dy+(b.y-ay)*dx)/std::sqrt(l2);
                if(lat<=.8 && std::abs(control::wrap_angle(b.yaw-std::atan2(dy,dx)))<=.15) return true;
            }
        }
        return false;
    }

    LoopResult run() {
        LoopResult r;PressRelay relay;
        constexpr double game_dt=1.0/60,control_dt=.02,session_dt=.1;
        double next_control=.003,next_session=.005,next_job=0,thr=0,brk=0;int drops_seen=0;
        planning::YardJobTarget published=job;
        std::vector<std::pair<double,planning::YardPlanResult>> pending;   // plans and pre-plans, each after its time
        for(long n=0;;++n) {
            t=double(n)*game_dt;
            if(t>cfg_.time_limit_s) {r.reason="time limit";break;}
            P.controls(t);
            // The game: the trailer dropped inside the check delivers.
            if(P.drops>drops_seen && job.job && job.selected<=3 && job.spots[job.selected].valid) {
                const auto& sp=job.spots[job.selected];const auto pp=P.park_point();
                r.err_m=std::hypot(pp.x-sp.x,pp.y-sp.y);r.err_yaw=control::wrap_angle(pp.yaw-sp.yaw);
                if(r.err_m<=cfg_.game.deliver_m && std::abs(r.err_yaw)<=cfg_.game.deliver_rad) {
                    r.delivered=true;r.delivered_how="dropped";job.job=false;job.selected=planning::kYardSelectedNone;
                    events.push_back(planning::parse_game_event(R"({"id":"job.delivered","attributes":{"auto.park.used":false}})"));
                } else note(r,"game: dropped outside the check, no delivery");
            }
            drops_seen=P.drops;
            if(t>=next_job) {next_job+=.5;published=job;publish_trailer(published);}
            for(;next_control<=t;next_control+=control_dt) {
                auto mi=maneuver_input(P,next_control,cfg_.give_kingpin);
                mi.driver_stick=driver_stick;
                control::ManeuverOutput mo;
                if(man_.state()!=ManeuverState::Idle) {
                    mo=man_.update(mi);
                    relay.apply(mo,P,next_control);
                    for(const auto& l:mo.log) note(r,l);
                }
                const bool active=man_.state()!=ManeuverState::Idle;
                P.command(active?mo.steer_unit:P.applied,control_dt);
                thr=active?mo.throttle:0.0;brk=active?mo.brake:0.0;
                if(next_control>=next_session) {
                    next_session+=session_dt;
                    for(auto it=pending.begin();it!=pending.end();) {
                        if(it->first<=next_control) {ses_.on_plan(std::move(it->second));it=pending.erase(it);}
                        else ++it;
                    }
                    planning::YardSessionInput in;
                    in.t_s=next_control;in.job=published;in.events.swap(events);
                    const auto b=P.base();
                    in.x_m=b.x;in.y_m=b.y;in.yaw_rad=b.yaw;in.speed_mps=P.v;in.hitch_rad=P.hitch();in.steer_applied=P.applied;in.coupled=P.coupled;
                    if(cfg_.give_kingpin && !P.coupled && P.trailer_present) {in.kingpin_x_m=P.kx;in.kingpin_y_m=P.ky;}
                    in.on_lane=on_lane();in.arrived=arrived;in.start=start;in.cancel=cancel;start=false;cancel=false;
                    in.route=route;in.traffic=traffic;in.maneuver=man_.report();
                    look(in.lidar_cells);
                    const auto o=ses_.update(in);
                    for(const auto& l:o.log) note(r,l);
                    if(o.plan) {
                        const auto res=planning::run_yard_plan(*o.plan);
                        ++r.plans;r.plan_ms+=res.ms;r.plan_ms_max=std::max(r.plan_ms_max,res.ms);if(o.plan->replan) ++r.replans;
                        if(!res.ok) ++r.failed_plans;
                        for(const auto& q:res.notes) note(r,"  plan "+std::to_string(res.plan_id)+" "+q);
                        if(res.ok) {const auto v=control::validate(res.plan.trajectory);check(v.empty(),cfg_.name+": plan valid: "+v);}
                        pending.emplace_back(next_control+std::max(.1,res.ms/1000),res);
                    }
                    if(o.preplan) {   // the node runs these on a thread too (S48)
                        const auto res=planning::run_yard_plan(*o.preplan);
                        ++r.preplans;
                        for(const auto& q:res.notes) note(r,"  pre-plan "+std::to_string(res.plan_id)+" "+q);
                        pending.emplace_back(next_control+std::max(.1,res.ms/1000),res);
                    }
                    if(o.trajectory) {
                        const auto why=o.take_over?man_.take_over(*o.trajectory):man_.set(*o.trajectory);
                        if(!why.empty()) note(r,"maneuver refused: "+why);
                    }
                    man_.stop_at(o.driven_plan,o.stop_point);
                    if(o.uncouple && !man_.uncouple(o.reason)) note(r,"maneuver refused the drop");
                    r.last_status=o.status;r.state=o.state;r.task=o.task;r.reason=o.reason;r.autopilot_ready=r.autopilot_ready || o.autopilot_ready;
                    if(hook) hook(*this,o);
                    if(stop_) {r.finished=true;break;}
                }
            }
            if(stop_) break;
            P.step(game_dt,thr,brk);
            touched+=touching();
        }
        r.t=t;r.coupled=P.coupled;
        for(const auto& l:P.log) note(r,l);
        if(P.uncouple_presses>(r.task==YardTask::Park?1:0)) check(false,cfg_.name+": "+std::to_string(P.uncouple_presses)+" attach press(es) while coupled");
        if(P.shift_moving) check(false,cfg_.name+": a gear press while moving");
        return r;
    }
    void finish() {stop_=true;}
    // The job's trailer as the JobTarget shows it.
    void publish_trailer(planning::YardJobTarget& j) const {
        j.trailer_present=P.trailer_present && job.trailer_present;
        j.trailer_coupled=P.coupled;
        if(!j.trailer_present) {j.trailer_x=j.trailer_y=j.trailer_yaw=j.park_ref_x=j.park_ref_y=j.park_ref_yaw=planning::kYardNaN;return;}
        const auto k=P.kingpin();
        j.trailer_x=k.x-kHook*std::cos(k.yaw);j.trailer_y=k.y-kHook*std::sin(k.yaw);j.trailer_yaw=k.yaw;
        const auto pp=P.park_point();
        j.park_ref_x=pp.x;j.park_ref_y=pp.y;j.park_ref_yaw=pp.yaw;
    }
    // The truth of the trailer pose override (skip: the game moves the trailer into the spot).
    void teleport_trailer(double kx,double ky,double kyaw) {P.coupled=false;P.kx=kx;P.ky=ky;P.kyaw=kyaw;P.s.hitch=0;}

private:
    // The distance from a point to a body's rectangle, worked out here from the plant's own poses.
    static double outside(const control::RigPose& p,double front,double rear,double half,double x,double y) {
        const double c=std::cos(p.yaw),s=std::sin(p.yaw),a=(x-p.x)*c+(y-p.y)*s,b=std::abs(-(x-p.x)*s+(y-p.y)*c);
        return std::hypot(std::max({0.0,a-front,-rear-a}),std::max(0.0,b-half));
    }
    double clearance(double x,double y) const {
        const auto& m=P.rig;
        double d=outside(P.base(),m.front_m,m.rear_m,m.half_width_m,x,y);
        if(P.coupled) d=std::min(d,outside(P.kingpin(),m.trailer_front_m,m.trailer_rear_m,m.trailer_half_width_m,x,y));
        return d;
    }
    bool touching() const {
        for(const auto& q:drums) if(clearance(q.x,q.y)<q.radius) return true;
        for(const auto& v:traffic) for(double a=-v.length_m/2;a<=v.length_m/2;a+=.25) for(double b=-v.width_m/2;b<=v.width_m/2;b+=.25)
            if(clearance(v.x+a*std::cos(v.yaw)-b*std::sin(v.yaw),v.y+a*std::sin(v.yaw)+b*std::cos(v.yaw))<=0) return true;
        return false;
    }
    void look(std::vector<planning::YardXy>& cells) {
        for(auto& q:drums) {
            q.seen=q.seen || clearance(q.x,q.y)<=q.seen_from_m;
            if(!q.seen) continue;
            for(double x=std::floor((q.x-q.radius)*4)/4+.125;x<q.x+q.radius+.125;x+=.25) for(double y=std::floor((q.y-q.radius)*4)/4+.125;y<q.y+q.radius+.125;y+=.25)
                if(std::hypot(x-q.x,y-q.y)<=q.radius+.125) cells.push_back({x,y});
        }
    }
    void note(LoopResult& r,const std::string& l) {
        if(g_verbose) std::printf("      %7.2f %s\n",t,l.c_str());
        r.notes.push_back(l);
    }
    LoopConfig cfg_;
    control::Maneuver man_;planning::YardSession ses_;
    bool stop_=false;
};

bool maneuver_final_session(YardSessionState s) {
    return s==YardSessionState::Done || s==YardSessionState::Failed || s==YardSessionState::Aborted || s==YardSessionState::Cancelled;
}

void print_loop(const std::string& name,const LoopResult& r) {
    std::printf("  %-34s %-9s %-10s %5.0f s, plans %d (failed %d, replans %d, %.0f ms, longest %.0f ms)",name.c_str(),to_string(r.task),to_string(r.state),r.t,r.plans,r.failed_plans,
                r.replans,r.plan_ms,r.plan_ms_max);
    if(std::isfinite(r.err_m)) std::printf(", check point %.2f m %.1f deg from the spot",r.err_m,r.err_yaw/deg);
    std::printf("%s%s\n",r.reason.empty()?"":": ",r.reason.c_str());
    std::fflush(stdout);
}

// The runtime values (S48): the drop by the marker's colour, the skip by auto_park_used, only dropped, the
// drive to the marker (a copy of the fixture library whose depot has a marker), activate at 14.
void runtime_value_tests(const fs::path& fixtures,const fs::path& work) {
    const int before=failures;
    const DepotFixture d(fixtures);
    if(!d.map) {check(false,"runtime values: the depot fixture");return;}
    const planning::YardSessionSettings st;
    const auto parked=[&](SessionDriver& x) {   // chosen spot 1, planned, driven: the maneuver done
        x.in.job.selected=1;x.tick();x.run(st.skip_window_s+.5);
        if(x.last_plan) x.s.on_plan(fake_result(*x.last_plan,true));
        x.tick();
        x.in.job.park_ref_x=d.spot(1).x+st.park_accept_m/2;x.in.job.park_ref_y=d.spot(1).y;x.in.job.park_ref_yaw=d.spot(1).yaw;
    };
    // The marker read: white (the computed check would drop) -> no drop, park again; green -> drop.
    {
        SessionDriver x(d.lib,st,park_input(d));parked(x);
        x.drive_to_end();
        x.in.job.marker_read=true;x.in.job.parking_marker=planning::kMarkerWhite;
        x.report(ManeuverState::Done);x.tick();
        check(x.out.state==YardSessionState::Executing && !x.out.uncouple,"runtime marker white: waits marker_settle_s, no drop");
        x.run(st.marker_settle_s+.2);
        check(!x.out.uncouple && x.plans==2 && x.out.status["judged"]["drop"]["drop"]==false,"runtime marker white: parked again, no drop");
        if(x.last_plan) x.s.on_plan(fake_result(*x.last_plan,true));
        x.tick();x.in.job.parking_marker=planning::kMarkerGreen;x.report(ManeuverState::Done);x.tick();
        check(x.out.state==YardSessionState::Uncoupling && x.out.uncouple,"runtime marker green: drop");
        // Dropped (coupling state none), the job still running past deliver_grace_s: only dropped; then delivered after all.
        x.report(ManeuverState::Done);x.in.maneuver.uncoupled=true;x.in.coupled=false;x.in.job.trailer_coupled=false;
        x.in.job.coupling_read=true;x.in.job.coupling_state=planning::kCouplingNone;x.tick();
        check(x.out.state==YardSessionState::WaitDelivery,"runtime only dropped: waiting for the delivery");
        x.run(st.deliver_grace_s+.3);
        check(x.out.state==YardSessionState::Failed && x.out.status["judged"]["delivery"]["delivered"]==false,"runtime only dropped: failed after deliver_grace_s ("+x.out.reason+")");
        x.in.events.push_back(planning::parse_game_event(R"({"id":"job.delivered","attributes":{"auto.park.used":false}})"));x.tick();
        check(x.out.state==YardSessionState::Done,"runtime only dropped: a late job.delivered -> done");
    }
    // The skip by the job's auto_park_used (job flags), nothing planned.
    {
        SessionDriver x(d.lib,st,park_input(d));
        x.in.job.job_flags_read=true;x.in.job.selected=0;x.tick();x.run(1);
        x.in.job.auto_park_used=true;x.tick();
        check(x.out.state==YardSessionState::Done && x.plans==0 && x.out.status["judged"]["skip"]["skipped"]==true,"runtime skip: auto_park_used -> done, no plan");
    }
    // The drive to the company's marker: a library copy with a marker in the depot.
    const fs::path lib_dir=work/"s48_marker_library";
    fs::remove_all(lib_dir);fs::create_directories(lib_dir);
    for(const auto& e:fs::directory_iterator(fixtures/"yard_library")) fs::copy_file(e.path(),lib_dir/e.path().filename());
    {
        const auto f=lib_dir/(d.map->file);
        std::ifstream in(f);json j=json::parse(in);in.close();
        j["marker"]={{"x",-24330.0},{"y",-23772.0},{"z",0.0},{"source","comp_off"}};
        std::ofstream(f)<<j.dump(1);
    }
    planning::YardLibrary lib;
    check(lib.load(lib_dir),"runtime marker drive: the library copy loads");
    for(const int c:{0,1,2}) {   // 0: activation 14, Enter pressed; 1: activation 0, the human; 2: HUD unread
        auto stc=st;stc.press_enter_at_marker=c==0;stc.preplan=true;
        auto first=park_input(d);first.on_lane=false;
        SessionDriver x(lib,stc,first);x.tick();
        const std::string n=std::string("runtime marker drive (")+(c==0?"activation 14":c==1?"activation 0":"HUD unread")+")";
        check(x.out.state==YardSessionState::WaitChoice && x.out.marker_drive && x.out.status["marker"]["source"]=="comp_off",n+": offered");
        check(planning::yard_button({true,true,false,false,true,x.out.task,x.out.state,x.out.reason,x.out.marker_drive}).action==planning::YardButton::Start,n+": the start button starts it");
        x.in.start=true;x.tick();
        check(x.out.state==YardSessionState::Planning && x.out.plan && x.out.plan->kind==planning::YardPlanKind::Marker && !x.out.plan->candidates.empty(),n+": a marker plan");
        if(!x.out.plan) continue;
        bool inside=true;   // each goal puts the marker inside the tractor's box
        for(const auto& g:x.out.plan->candidates) {
            const control::RigModel m;const double back=m.fifth_wheel_behind_base_m()+m.park_ref_behind_kingpin_m;
            const double bx=g.goal.x_m+back*std::cos(g.goal.yaw_rad),by=g.goal.y_m+back*std::sin(g.goal.yaw_rad);
            const double dx=-24330-bx,dy=-23772-by,ahead=dx*std::cos(g.goal.yaw_rad)+dy*std::sin(g.goal.yaw_rad),left=-dx*std::sin(g.goal.yaw_rad)+dy*std::cos(g.goal.yaw_rad);
            inside=inside && ahead<=m.front_m-stc.marker_inside_m && ahead>=-m.rear_m+stc.marker_inside_m && std::abs(left)<=m.half_width_m-stc.marker_inside_m;
        }
        check(inside,n+": every goal puts the marker inside the tractor's box");
        x.s.on_plan(fake_result(*x.out.plan,true));x.tick();
        check(x.out.state==YardSessionState::Executing && x.out.preplan && x.out.preplan->kind==planning::YardPlanKind::Park && x.out.preplan->preplan,n+": the spots pre-planned while it drives");
        // At the marker (the truck stands on it).
        x.in.x_m=-24330+2;x.in.y_m=-23772;x.in.yaw_rad=pi;x.in.speed_mps=0;
        x.in.job.hud_read=c!=2;x.in.job.hud_activation=c==0?planning::kActivationJobDelivery:0;
        x.report(ManeuverState::Done);x.tick();
        int presses=x.out.press_activate?1:0;
        x.run(stc.marker_wait_s+.5);
        for(const auto& l:x.logs) (void)l;
        presses+=x.out.press_activate?1:0;
        check(x.out.state==YardSessionState::WaitChoice && !x.out.reason.empty(),n+": back to the choice with the reason");
        if(c==0) check(x.said("pressing Enter") && presses<=1,n+": activate pressed once");
        else check(!x.said("pressing Enter"),n+": no activate press");
        if(c==1) check(x.out.status["judged"].contains("marker"),n+": judged by the activation");
        // The choice: the park plan (the pre-plan, not answered here, is waited for or planned again).
        x.in.job.selected=1;x.tick();
        check(x.out.state==YardSessionState::SkipCheck,n+": the choice -> skip check");
    }
    std::cout<<"runtime values: "<<(failures==before?"ok":"see failures above")<<"\n";
}

// ---------------------------------------------------------------- the free park, the LiDAR cells, the hand-over
// A bare tractor without a job (JobTarget available, no job, no trailer).
planning::YardSessionInput bare_input(double x,double y,double yaw) {
    planning::YardSessionInput in;
    in.job.available=true;in.job.job=false;in.job.trailer_present=false;in.job.trailer_coupled=false;
    in.x_m=x;in.y_m=y;in.yaw_rad=yaw;in.coupled=false;
    return in;
}
// The tractor's rear end when the planner's tractor-only goal holds: the fifth wheel on the goal point with
// the tractor along the goal's yaw (yard_planner.hpp), base_link fifth_wheel_behind_base_m ahead of it, the rear
// bumper rear_m behind base_link.
std::array<double,2> rear_end_of_couple_goal(const planning::YardGoal& g,const control::RigModel& m) {
    const double ux=std::cos(g.yaw_rad),uy=std::sin(g.yaw_rad),a=m.fifth_wheel_behind_base_m()-m.rear_m;
    return {g.x_m+a*ux,g.y_m+a*uy};
}
bool any_log(const std::vector<std::string>& logs,const std::string& a,const std::string& b="") {
    for(const auto& l:logs) if(l.find(a)!=std::string::npos && l.find(b)!=std::string::npos) return true;
    return false;
}

void free_park_tests(const fs::path& fixtures) {
    const int before=failures;
    const DepotFixture d(fixtures);
    if(!d.map) {check(false,"free park: the depot fixture");return;}
    const planning::YardSessionSettings st;
    const control::RigModel model;
    // The depot's Unload spots, all along y = -23748.8 with yaw -90 deg: 0 easy x = -24378, 1 medium -24366,
    // 4 hard -24354. From (-24378, -23775): 26.2 m, 28.8 m, 35.5 m; ranked with 25 m per difficulty step
    // 26.2, 53.8, 85.5. A parked car in spot 0, three LiDAR cells in spot 1, one in spot 4 (below two):
    // spot 4 is the only free one.
    {
        auto first=bare_input(-24378,-23775,pi/2);
        first.traffic.push_back({77,-24378,-23755,-pi/2,4.5,1.8,0,"parked_vehicle"});
        first.lidar_cells={{-24366,-23752},{-24366,-23752.25},{-24366.25,-23752},{-24354,-23755}};
        SessionDriver x(d.lib,st,first);
        x.tick();
        check(x.out.task==YardTask::FreePark && x.out.state==YardSessionState::Ready,"free park: a bare tractor without a job standing in a yard -> ready ("+x.out.reason+")");
        planning::YardButtonInputs b;b.enabled=true;b.library=true;b.in_yard=true;b.task=x.out.task;b.state=x.out.state;b.reason=x.out.reason;
        check(planning::yard_button(b).action==planning::YardButton::Start,"free park: the start button starts it off a lane");
        b.on_lane=true;
        check(planning::yard_button(b).action==planning::YardButton::Autopilot,"free park: on a lane the button is the autopilot's");
        x.in.start=true;x.tick();
        check(x.out.state==YardSessionState::Planning && x.out.plan && x.out.plan->kind==planning::YardPlanKind::FreePark,"free park: planning on the start request");
        if(x.out.plan) {
            const auto& r=*x.out.plan;
            check(r.first_ok && r.candidates.size()==1,"free park: one free spot, the first plan wins ("+std::to_string(r.candidates.size())+" candidates)");
            if(!r.candidates.empty()) {
                const auto& c=r.candidates[0];
                check(c.label=="spot 4 hard (35.5 m)","free park: spot 4 ("+c.label+")");
                check(c.goal.mode==planning::YardMode::Couple && c.world_target.index==4 && c.clear_target,"free park: the tractor alone, spot 4's box cleared");
                const auto rear=rear_end_of_couple_goal(c.goal,model);
                check(std::abs(rear[0]-(-24354))<1e-6 && std::abs(rear[1]-(-23748.8))<1e-6 && std::abs(c.goal.yaw_rad+pi/2)<1e-5,
                      "free park: the tractor's rear end on spot 4's point along its yaw");
            }
            check(r.extras.cells.size()==4 && r.extras.blocked.size()==1,"free park: the LiDAR cells and the parked car in the plan's world");
            check(any_log(x.logs,"spot 0 easy (26.2 m): a parked_vehicle (id 77)") && any_log(x.logs,"spot 1 medium (28.8 m): 3 LiDAR obstacle cells"),
                  "free park: the log says why spots 0 and 1 were skipped");
            x.s.on_plan(fake_result(r,true));
        }
        x.tick();
        check(x.out.state==YardSessionState::Executing && any_log(x.logs,"spot 4 hard (35.5 m) chosen","parked_vehicle"),"free park: executing, the choice logged");
        // The maneuver ends with the rear end 0.3 m from the spot point (inside 0.9 m): done.
        x.in.x_m=-24354;x.in.y_m=-23748.8-model.rear_m-.3;x.in.yaw_rad=-pi/2;
        x.report(ManeuverState::Done);x.tick();
        check(x.out.state==YardSessionState::Done && x.out.reason.find("parked in spot 4")!=std::string::npos,"free park: done in the spot ("+x.out.reason+")");
        check(x.out.status["parking"]["spot"]==4 && std::abs(x.out.status["parking"]["distance_m"].get<double>()-.3)<1e-6,"free park: the status has the spot and the distance");
    }
    // Ending 2 m short: parked again on the same spot (a replan), then failed.
    {
        SessionDriver x(d.lib,st,bare_input(-24378,-23775,pi/2));
        x.tick();x.in.start=true;x.tick();
        if(x.out.plan) x.s.on_plan(fake_result(*x.out.plan,true));
        x.tick();
        check(x.out.plan.has_value() || x.out.state==YardSessionState::Executing,"free park retry: executing");
        x.in.x_m=-24378;x.in.y_m=-23748.8-model.rear_m-2;x.in.yaw_rad=-pi/2;
        x.report(ManeuverState::Done);x.tick();
        check(x.out.state==YardSessionState::Replanning && x.out.plan && x.out.plan->replan && x.out.plan->candidates.size()==1 &&
              x.out.plan->candidates[0].world_target.index==0,"free park retry: 2 m off -> the same spot planned again");
        if(x.out.plan) x.s.on_plan(fake_result(*x.out.plan,true));
        x.tick();x.report(ManeuverState::Done);x.tick();
        check(x.out.state==YardSessionState::Failed,"free park retry: still 2 m off -> failed ("+x.out.reason+")");
    }
    // Coupled without a job, off a lane: the exit; at the route's end (arrived): the free park with the trailer.
    {
        auto first=bare_input(-24378,-23775,pi/2);first.coupled=true;first.job.trailer_present=true;first.job.trailer_coupled=true;first.hitch_rad=0;
        SessionDriver x(d.lib,st,first);x.tick();
        check(x.out.task==YardTask::Exit,"free park: coupled off a lane without the arrival -> exit ("+std::string(planning::to_string(x.out.task))+")");
        auto second=first;second.arrived=true;
        SessionDriver y(d.lib,st,second);y.tick();
        check(y.out.task==YardTask::FreePark && y.out.state==YardSessionState::Ready,"free park: coupled at the route's end -> free park");
        y.in.start=true;y.tick();
        check(y.out.plan && !y.out.plan->candidates.empty() && y.out.plan->candidates[0].goal.mode==planning::YardMode::Park &&
              y.out.plan->candidates[0].label.rfind("spot 0 easy",0)==0,"free park: coupled, the trailer's check point on the nearest easy spot");
    }
    // Moving, or where a job just ended: no free park.
    {
        auto first=bare_input(-24378,-23775,pi/2);first.speed_mps=2;
        SessionDriver x(d.lib,st,first);x.tick();
        check(x.out.task==YardTask::None && x.out.reason=="no job, moving","free park: not while moving ("+x.out.reason+")");
        SessionDriver y(d.lib,st,park_input(d));y.tick();
        y.in.job.job=false;y.in.coupled=false;y.in.arrived=false;y.tick();y.tick();y.tick();
        check(y.out.task==YardTask::None && y.out.reason.find("the job ended in this yard")!=std::string::npos,"free park: not in the yard the job just ended in ("+y.out.reason+")");
        y.in.x_m=5000;y.tick();y.in.x_m=-24296;y.tick();
        check(y.out.task==YardTask::FreePark,"free park: offered again after the truck was elsewhere");
    }
    // The LiDAR cells in the planning world: blocked, except inside the cleared target box and the keep-free boxes.
    {
        auto base=planning::build_yard_grid(*d.map);
        const auto& sp=d.spot(0);
        planning::YardWorldExtras x;
        x.cells={{-24378,-23755},{-24340,-23785},{-24330,-23785}};   // in spot 0's box, free yard floor, inside a keep-free box
        x.keep_free.push_back({-24330,-23785,0,2,2,2});
        check(!base.is_blocked(-24340,-23785) && !base.is_blocked(-24330,-23785),"lidar cells: the test points are free yard floor");
        const auto w=planning::build_yard_world(base,*d.map,sp,false,0,{},x);
        check(!w.grid.is_blocked(-24378,-23755),"lidar cells: a single cell in the target spot's box stays free");
        auto drum=x;drum.cells={{-24378,-23755},{-24378,-23755.25},{-24379.1,-23755}};   // two on the floor, one 0.17 m from its side
        const auto w3=planning::build_yard_world(base,*d.map,sp,false,0,{},drum);
        check(w3.grid.is_blocked(-24378,-23755) && w3.grid.is_blocked(-24378,-23755.25) && !w3.grid.is_blocked(-24379.1,-23755),
              "lidar cells: an object on the spot's floor blocks, its rim stays free");
        check(w.grid.is_blocked(-24340,-23785) && w.grid.is_blocked(-24340+.05,-23785-.05) && !w.grid.is_blocked(-24340+.2,-23785),
              "lidar cells: a cell elsewhere blocks its 0.25 m square");
        check(!w.grid.is_blocked(-24330,-23785),"lidar cells: a cell in a keep-free box stays free");
        planning::YardWorldSettings no_clear;no_clear.clear_target=false;
        const auto w2=planning::build_yard_world(base,*d.map,sp,false,0,no_clear,x);
        check(w2.grid.is_blocked(-24378,-23755),"lidar cells: without the target cleared the cell blocks");
    }
    // The hand-over at the route's end.
    {
        planning::YardHandoverInputs h;h.pending=true;h.enabled=true;h.handover=true;h.library=true;h.in_yard=true;
        h.task=YardTask::FreePark;h.state=YardSessionState::Ready;
        check(planning::yard_handover(h).action==planning::YardHandover::Start,"hand-over: standing at the route's end in a yard, free park ready -> start");
        auto m=h;m.speed_mps=.4;   // 1.4 km/h
        check(planning::yard_handover(m).action==planning::YardHandover::Wait,"hand-over: waits while moving at 1.4 km/h ("+planning::yard_handover(m).why+")");
        m=h;m.speed_mps=.2;
        check(planning::yard_handover(m).action==planning::YardHandover::Start,"hand-over: 0.7 km/h counts as standing");
        m=h;m.handover=false;
        check(planning::yard_handover(m).action==planning::YardHandover::None,"hand-over: off -> none");
        m=h;m.enabled=false;
        check(planning::yard_handover(m).action==planning::YardHandover::None,"hand-over: yard mode off -> none");
        m=h;m.pending=false;
        check(planning::yard_handover(m).action==planning::YardHandover::None,"hand-over: without the arrival -> none");
        m=h;m.in_yard=false;
        check(planning::yard_handover(m).action==planning::YardHandover::None,"hand-over: not in a known yard -> none");
        m=h;m.task=YardTask::Couple;
        check(planning::yard_handover(m).action==planning::YardHandover::Start,"hand-over: couple ready -> start");
        m=h;m.task=YardTask::Park;m.state=YardSessionState::WaitChoice;
        check(planning::yard_handover(m).action==planning::YardHandover::None,"hand-over: the park before the choice -> none");
        m=h;m.task=YardTask::Park;m.state=YardSessionState::SkipCheck;
        check(planning::yard_handover(m).action==planning::YardHandover::Wait,"hand-over: the choice checked for a skip -> wait");
        m=h;m.task=YardTask::None;m.state=YardSessionState::Idle;
        check(planning::yard_handover(m).action==planning::YardHandover::Wait,"hand-over: idle -> wait for the session");
    }
    std::cout<<"free park: "<<(failures==before?"ok":"see failures above")<<"\n";
}

// The 2026-12-08 15:37 recording (bag 20261208-153754-6833c65e): a bare tractor without a job standing in
// euroacres' Erfurt yard at 15:43:28.3, where LB+RT said "nothing to start (no job)". Its Unload spots from
// (1628.30, 2931.12): 3 easy (1646.04, 2935.02) 18.2 m, 4 medium 32.1 m, 5 hard 47.2 m; the traffic within
// 150 m was moving (none standing): spot 3 first. The plan is the real planner's on the real yard file.
void recorded_bare_tractor(const fs::path& fixtures) {
    const int before=failures;
    const fs::path dir=fixtures/"yard_erfurt";
    planning::YardLibrary lib;
    if(!lib.load(dir)) {check(false,"recorded bare tractor: the Erfurt fixture");return;}
    std::ifstream f(dir/"bare_tractor_154328.json");
    const auto j=json::parse(f);
    auto in=bare_input(j["x_m"].get<double>(),j["y_m"].get<double>(),j["yaw_rad"].get<double>());
    in.speed_mps=j["speed_mps"].get<double>();
    for(const auto& t:j["traffic"])
        in.traffic.push_back({t["id"].get<std::uint64_t>(),t["x"].get<double>(),t["y"].get<double>(),t["yaw"].get<double>(),t["length_m"].get<double>(),
                              t["width_m"].get<double>(),t["speed_mps"].get<double>(),t["kind"].get<std::string>()});
    {
        planning::YardSessionSettings off;off.free_park=false;
        SessionDriver x(lib,off,in);x.tick();
        check(x.out.task==YardTask::None && x.out.reason=="no job","recorded bare tractor: without the free park, as recorded: no job ("+x.out.reason+")");
    }
    const planning::YardSessionSettings st;
    SessionDriver x(lib,st,in);x.tick();
    check(x.out.task==YardTask::FreePark && x.out.state==YardSessionState::Ready,"recorded bare tractor: free park ready ("+x.out.reason+")");
    x.in.start=true;x.tick();
    if(!x.out.plan) {check(false,"recorded bare tractor: a plan request");return;}
    const auto& r=*x.out.plan;
    check(!r.candidates.empty() && r.candidates[0].label=="spot 3 easy (18.2 m)","recorded bare tractor: spot 3 first ("+(r.candidates.empty()?std::string():r.candidates[0].label)+")");
    const auto res=planning::run_yard_plan(r);
    std::cout<<"  recorded bare tractor: "<<(res.ok?"planned "+res.label:"no plan: "+res.why)<<", "<<std::lround(res.ms)<<" ms\n";
    for(const auto& n:res.notes) std::cout<<"    "<<n<<"\n";
    check(res.ok && res.chosen==0,"recorded bare tractor: spot 3 planned");
    if(res.ok && !res.plan.trajectory.points.empty()) {
        const auto& t=res.plan.trajectory;
        check(t.goal_kind==control::TrajectoryGoal::None && t.source==control::TrajectorySource::YardPark && std::isnan(t.points.front().hitch_rad),
              "recorded bare tractor: a tractor trajectory without the attach goal");
        const auto& e=t.points.back();
        const auto& sp=*std::find_if(lib.map(0)->spots.begin(),lib.map(0)->spots.end(),[](const planning::YardSpot& s) {return s.index==3;});
        const double rx=e.x_m-control::RigModel{}.rear_m*std::cos(e.yaw_rad),ry=e.y_m-control::RigModel{}.rear_m*std::sin(e.yaw_rad);
        const double dist=std::hypot(rx-sp.x,ry-sp.y),dyaw=std::abs(control::wrap_angle(e.yaw_rad-sp.yaw));
        std::cout<<"  plan end: rear end "<<dist<<" m, "<<dyaw/deg<<" deg from spot 3, "<<res.plan.length_m<<" m, "<<res.plan.cusps<<" change(s) of direction\n";
        check(dist<=.3 && dyaw<=3*deg,"recorded bare tractor: the plan ends with the rear end on spot 3 (0.3 m, 3 deg)");
    }
    std::cout<<"recorded bare tractor: "<<(failures==before?"ok":"see failures above")<<"\n";
}

void closed_loops(const fs::path& fixtures) {
    const int before=failures;
    const DepotFixture d(fixtures);
    if(!d.map) {check(false,"loop: the depot fixture");return;}
    const control::RigModel model;
    const auto& entrance=d.map->entrances[0];
    int ok_count=0,runs=0;
    std::vector<double> park_err,park_yaw,times;
    // Couple -> exit, without and with a route; the kingpin from the trailer origin (+5.066 m) and given.
    const std::tuple<const char*,const char*,bool> couple_cases[]={{"couple -> exit",nullptr,false},{"couple -> exit (route south)","l_out_south",true}};
    for(const auto& [label,route_lane,give_kingpin]:couple_cases) {
        const std::string name=label;
        if(!selected_test(name)) continue;
        LoopConfig c;c.name=name;c.give_kingpin=give_kingpin;
        Loop L(d.lib,c);L.lanes=d.map.get();
        const auto& load=d.spot(2);
        const auto st=planning::yard_start_at_entrance(entrance,model);
        L.P.place_base(st.x_m,st.y_m,st.yaw_rad,0);L.P.coupled=false;L.P.trailer_present=true;L.P.gear=1;L.P.parking_brake=true;
        L.P.kx=load.x+model.trailer_rear_m*std::cos(load.yaw);L.P.ky=load.y+model.trailer_rear_m*std::sin(load.yaw);L.P.kyaw=load.yaw;
        L.job.available=true;L.job.job=true;L.job.source_company_id="synthetic_depot";L.job.target_company_id="beta";
        L.job.source_spot=job_spot(load);L.job.spots[0]={true,30,10,0};L.job.trailer_present=true;
        if(route_lane) L.route.lane_ids={route_lane};
        bool started=false;
        bool exit_source=false;
        L.hook=[&](Loop& l,const planning::YardSessionOutput& o) {
            if(o.trajectory && o.task==YardTask::Exit && !o.trajectory->points.empty()) exit_source=o.trajectory->source==control::TrajectorySource::YardExit;
            if(!started && o.state==YardSessionState::Ready && o.task==YardTask::Couple) {started=true;l.start=true;}
            if(o.task==YardTask::Exit && (o.state==YardSessionState::Done || o.state==YardSessionState::Failed)) l.finish();
            if(o.state==YardSessionState::Failed || o.state==YardSessionState::Aborted) l.finish();
        };
        const auto r=L.run();
        print_loop(name,r);
        ++runs;times.push_back(r.t);
        const bool ok=r.task==YardTask::Exit && r.state==YardSessionState::Done && r.autopilot_ready && r.coupled;
        ok_count+=ok;
        check(ok,name+": coupled, left the yard, autopilot ready ("+r.reason+")");
        check(exit_source,name+": the exit plan's source is yard_exit");
        if(route_lane) {
            const auto& tgt=r.last_status["target"];
            check(tgt.is_object() && tgt.value("lane","")==route_lane,name+": the branch on the route ("+tgt.dump()+")");
        }
    }
    // A bare tractor without a job at the entrance: the free park (the nearest easy spot, 0) on the plant, its
    // rear end inside the game's 1.2 m, 10 deg of the spot point.
    if(selected_test("free park bare tractor")) {
        const std::string name="free park bare tractor";
        LoopConfig c;c.name=name;
        Loop L(d.lib,c);L.lanes=d.map.get();
        const auto st=planning::yard_start_at_entrance(entrance,model);
        L.P.place_base(st.x_m,st.y_m,st.yaw_rad,0);L.P.coupled=false;L.P.trailer_present=false;L.P.gear=1;L.P.parking_brake=true;
        L.job.available=true;L.job.job=false;L.job.trailer_present=false;
        bool started=false;
        L.hook=[&](Loop& l,const planning::YardSessionOutput& o) {
            if(!started && o.state==YardSessionState::Ready && o.task==YardTask::FreePark) {started=true;l.start=true;}
            if(started && (o.state==YardSessionState::Done || o.state==YardSessionState::Failed || o.state==YardSessionState::Aborted)) l.finish();
        };
        const auto r=L.run();
        print_loop(name,r);
        ++runs;times.push_back(r.t);
        const auto& sp=d.spot(0);
        const auto b=L.P.base();
        const double rx=b.x-model.rear_m*std::cos(b.yaw),ry=b.y-model.rear_m*std::sin(b.yaw);
        const double err=std::hypot(rx-sp.x,ry-sp.y),yaw=std::abs(control::wrap_angle(b.yaw-sp.yaw));
        std::cout<<"    rear end "<<err<<" m, "<<yaw/deg<<" deg from spot 0\n";
        const bool ok=r.task==YardTask::FreePark && r.state==YardSessionState::Done && err<=1.2 && yaw<=10*deg && !L.P.coupled;
        ok_count+=ok;
        check(ok,name+": parked in spot 0 ("+r.reason+")");
    }
    // Parking in spot 0 with something on the way that only shows when it is near.
    enum class Block {ForwardDrum,YardDrum,SpotDrum,SpotTaken,Crossing};
    const std::pair<const char*,Block> block_cases[]={{"blocked: drum ahead",Block::ForwardDrum},{"blocked: drum behind in the yard",Block::YardDrum},{"blocked: drum behind by the spot",Block::SpotDrum},
                                                      {"blocked: spot taken",Block::SpotTaken},{"blocked: crossing vehicle",Block::Crossing}};
    for(const auto& [label,block]:block_cases) {
        const std::string name=label;
        if(!selected_test(name)) continue;
        LoopConfig c;c.name=name;c.time_limit_s=600;
        Loop L(d.lib,c);L.lanes=d.map.get();
        L.P.place_base(-24296,-23778.25,pi,0);L.P.coupled=true;L.P.trailer_present=true;L.P.gear=1;L.P.parking_brake=true;
        L.job.available=true;L.job.job=true;L.job.source_company_id="alpha";L.job.target_company_id="synthetic_depot";
        L.job.spots[0]=job_spot(d.spot(0));L.job.trailer_present=true;L.job.selected=0;
        L.arrived=true;
        const auto& sp=d.spot(0);
        if(block==Block::SpotTaken) L.drums.push_back({sp.x+6*std::cos(sp.yaw),sp.y+6*std::sin(sp.yaw),.4,14});
        int joined=0,fresh=0;double crossing_t=-1,stood_planning=0;bool waited=false;
        L.hook=[&](Loop& l,const planning::YardSessionOutput& o) {
            if(o.trajectory && !o.trajectory->points.empty()) {
                ++(o.take_over?joined:fresh);
                const auto& p=o.trajectory->points;
                if(joined+fresh==1) {
                    if(block==Block::ForwardDrum) {   // 12 m on under the tractor
                        const auto q=std::find_if(p.begin(),p.end(),[](const auto& v) {return v.s_m>=12;});
                        l.drums.push_back({q->x_m+.4*std::sin(q->yaw_rad),q->y_m-.4*std::cos(q->yaw_rad),.3,5});
                    } else if(block==Block::Crossing) {
                        // A van at 2 m/s across the way, over it when the truck would be there.
                        const auto q=std::find_if(p.begin(),p.end(),[](const auto& v) {return v.s_m>=14;});
                        const double yaw=q->yaw_rad+pi/2;
                        l.traffic={{7,q->x_m-24*std::cos(yaw),q->y_m-24*std::sin(yaw),yaw,5,2,2,"vehicle"}};
                    }
                }
            }
            // Beside the straight way into the spot, hidden until the trailer reverses to it.
            if(l.drums.empty() && l.maneuver().report().segment>=1) {
                if(block==Block::YardDrum) l.drums.push_back({-24384,-23772,.3,3});
                if(block==Block::SpotDrum) l.drums.push_back({-24380,-23760,.3,3});
            }
            if(!l.traffic.empty() && crossing_t>=0) {
                l.traffic[0].x+=2*(l.t-crossing_t)*std::cos(l.traffic[0].yaw);l.traffic[0].y+=2*(l.t-crossing_t)*std::sin(l.traffic[0].yaw);
            }
            if(!l.traffic.empty()) crossing_t=l.t;
            if(const auto& path=o.status["path"];path.is_object()) {
                waited=waited || !path["crossing"].is_null();
                if(path["planning"].get<bool>() && std::abs(l.P.v)<.05) stood_planning+=.1;
            }
            if(maneuver_final_session(o.state)) l.finish();
        };
        const auto r=L.run();
        print_loop(name,r);
        ++runs;times.push_back(r.t);
        std::printf("    %d plan(s) driven on into, %d from standing, stood %.1f s while planning, touching frames %d\n",joined,fresh,stood_planning,L.touched);
        check(L.touched==0,name+": nothing touched");
        const bool ok=block==Block::SpotTaken?r.state==YardSessionState::Failed && !r.delivered:r.state==YardSessionState::Done && r.delivered;
        ok_count+=ok;
        check(ok,name+": "+(block==Block::SpotTaken?"given back to the driver":"delivered")+" ("+r.reason+")");
        if(block==Block::ForwardDrum || block==Block::YardDrum || block==Block::SpotDrum) check(joined+fresh>=2,name+": planned around the drum");
        if(block==Block::Crossing) check(waited && fresh==1,name+": waited for the van on the same plan");
    }
    // The bare tractor again: the nearest easy spot turns out taken when it is near.
    if(selected_test("blocked: free spot taken")) {
        const std::string name="blocked: free spot taken";
        LoopConfig c;c.name=name;c.time_limit_s=600;
        Loop L(d.lib,c);L.lanes=d.map.get();
        const auto st=planning::yard_start_at_entrance(entrance,model);
        L.P.place_base(st.x_m,st.y_m,st.yaw_rad,0);L.P.coupled=false;L.P.trailer_present=false;L.P.gear=1;L.P.parking_brake=true;
        L.job.available=true;L.job.job=false;L.job.trailer_present=false;
        L.drums.push_back({d.spot(0).x+3*std::cos(d.spot(0).yaw),d.spot(0).y+3*std::sin(d.spot(0).yaw),.4,12});
        bool started=false;
        L.hook=[&](Loop& l,const planning::YardSessionOutput& o) {
            if(!started && o.state==YardSessionState::Ready && o.task==YardTask::FreePark) {started=true;l.start=true;}
            if(started && maneuver_final_session(o.state)) l.finish();
        };
        const auto r=L.run();
        print_loop(name,r);
        ++runs;times.push_back(r.t);
        const auto b=L.P.base();
        const double rx=b.x-model.rear_m*std::cos(b.yaw),ry=b.y-model.rear_m*std::sin(b.yaw);
        int in_spot=-1;
        for(const auto& sp:d.map->spots) if(std::hypot(rx-sp.x,ry-sp.y)<=1.2 && std::abs(control::wrap_angle(b.yaw-sp.yaw))<=10*deg) in_spot=sp.index;
        const bool ok=r.state==YardSessionState::Done && in_spot>0 && L.touched==0;
        ok_count+=ok;
        check(ok,name+": parked in another spot ("+std::to_string(in_spot)+"), nothing touched ("+r.reason+")");
    }
    // Arrival -> choice -> park (easy, medium, hard).
    const std::pair<const char*,std::uint32_t> park_cases[]={{"park easy",0},{"park medium",1},{"park hard",2}};
    for(const auto& [label,selected]:park_cases) {
        const std::string name=label;
        if(!selected_test(name)) continue;
        LoopConfig c;c.name=name;
        Loop L(d.lib,c);L.lanes=d.map.get();
        L.P.place_base(-24296,-23778.25,pi,0);L.P.coupled=true;L.P.trailer_present=true;L.P.gear=1;L.P.parking_brake=true;
        L.job.available=true;L.job.job=true;L.job.source_company_id="alpha";L.job.target_company_id="synthetic_depot";
        L.job.spots[0]=job_spot(d.spot(0));L.job.spots[1]=job_spot(d.spot(1));L.job.spots[2]=job_spot(d.spot(4));L.job.trailer_present=true;
        L.arrived=true;
        const std::uint32_t sel=selected;
        L.hook=[&,sel](Loop& l,const planning::YardSessionOutput& o) {
            if(l.t>=2 && l.job.job && l.job.selected==planning::kYardSelectedNone) l.job.selected=sel;
            if(maneuver_final_session(o.state)) l.finish();
        };
        const auto r=L.run();
        print_loop(name,r);
        ++runs;times.push_back(r.t);
        const bool ok=r.task==YardTask::Park && r.state==YardSessionState::Done && r.delivered;
        ok_count+=ok;
        check(ok,name+": delivered ("+r.reason+")");
        if(selected==0) check(r.plans==0 && r.preplans>=1,name+": the pre-plan made before the choice is driven ("+std::to_string(r.plans)+" plan(s))");
        if(r.delivered) {park_err.push_back(r.err_m);park_yaw.push_back(std::abs(r.err_yaw));}   // reported, not scored (the game's rule is unknown)
    }
    // The three skip cues: nothing planned, done.
    for(const std::string cue:{"job_gone","trailer_jump","auto_park_used"}) {
        const std::string name="skip ("+cue+")";
        if(!selected_test(name)) continue;
        LoopConfig c;c.name=name;
        Loop L(d.lib,c);L.lanes=d.map.get();
        L.P.place_base(-24296,-23778.25,pi,0);L.P.coupled=true;L.P.parking_brake=true;
        L.job.available=true;L.job.job=true;L.job.target_company_id="synthetic_depot";
        L.job.spots[0]=job_spot(d.spot(0));L.job.spots[1]=job_spot(d.spot(1));L.job.trailer_present=true;
        L.arrived=true;
        bool skipped=false;double done_at=-1;
        L.hook=[&](Loop& l,const planning::YardSessionOutput& o) {
            if(l.t>=2 && l.job.selected==planning::kYardSelectedNone && !skipped) l.job.selected=0;   // "autopark" sets 0
            if(l.t>=2.6 && !skipped) {
                skipped=true;
                if(cue=="job_gone") {l.job.job=false;l.job.selected=planning::kYardSelectedNone;l.P.coupled=false;l.P.trailer_present=false;}
                else if(cue=="trailer_jump") {
                    const auto& sp=d.spot(0);const double a=model.park_ref_behind_kingpin_m;
                    l.teleport_trailer(sp.x+a*std::cos(sp.yaw),sp.y+a*std::sin(sp.yaw),sp.yaw);
                } else l.events.push_back(planning::parse_game_event(R"({"id":"job.delivered","attributes":{"auto.park.used":true}})"));
            }
            if((o.state==YardSessionState::Done || o.state==YardSessionState::Idle) && skipped && done_at<0) done_at=l.t;
            if(done_at>=0 && l.t>done_at+1) l.finish();
            if(l.t>12) l.finish();
        };
        const auto r=L.run();
        print_loop(name,r);
        ++runs;
        bool said=false;for(const auto& q:r.notes) if(q.find("skipped")!=std::string::npos) said=true;
        const bool ok=r.plans==0 && said && L.P.distance<.01;
        ok_count+=ok;
        check(ok,name+": skipped without a plan ("+r.reason+")");
    }
    // The driver takes the stick while parking.
    if(selected_test("driver")) {
        LoopConfig c;c.name="driver";
        Loop L(d.lib,c);L.lanes=d.map.get();
        L.P.place_base(-24296,-23778.25,pi,0);L.P.coupled=true;L.P.parking_brake=true;
        L.job.available=true;L.job.job=true;L.job.target_company_id="synthetic_depot";
        L.job.spots[0]=job_spot(d.spot(0));L.job.trailer_present=true;L.arrived=true;
        double moving_since=-1;
        L.hook=[&](Loop& l,const planning::YardSessionOutput& o) {
            if(l.t>=1 && l.job.selected==planning::kYardSelectedNone) l.job.selected=0;
            if(moving_since<0 && std::abs(l.P.v)>.5) moving_since=l.t;
            l.driver_stick=(moving_since>=0 && l.t>=moving_since+3 && l.t<moving_since+3.5)?.4:0.0;
            if(o.state==YardSessionState::Aborted && std::abs(l.P.v)<1e-6 && l.P.parking_brake) l.finish();
            if(maneuver_final_session(o.state) && o.state!=YardSessionState::Aborted) l.finish();
        };
        const auto r=L.run();
        print_loop("driver",r);
        ++runs;
        const bool ok=r.state==YardSessionState::Aborted && r.reason.find("driver")!=std::string::npos && L.P.parking_brake;
        ok_count+=ok;
        check(ok,"driver: aborted, stopped, parking brake on ("+r.reason+")");
    }
    // A plan that fails: a parked trailer across the way in (traffic GT), the planner's limit 1.5 s.
    if(selected_test("plan failure")) {
        LoopConfig c;c.name="plan failure";
        c.session.planner.time_limit_s=1.5;c.session.planner.fine_time_s=1.0;
        Loop L(d.lib,c);L.lanes=d.map.get();
        L.P.place_base(-24296,-23778.25,pi,0);L.P.coupled=true;L.P.parking_brake=true;
        L.job.available=true;L.job.job=true;L.job.target_company_id="synthetic_depot";
        L.job.spots[0]=job_spot(d.spot(0));L.job.trailer_present=true;L.arrived=true;
        L.traffic.push_back({1,-24318,-23780,pi/2,13.6,2.55,0,"parked_trailer"});
        L.traffic.push_back({2,-24318,-23766,pi/2,13.6,2.55,0,"car"});           // standing: also an obstacle
        L.traffic.push_back({3,-24318,-23794,pi/2,13.6,2.55,0,"parked_vehicle"});
        L.hook=[&](Loop& l,const planning::YardSessionOutput& o) {
            if(l.t>=1 && l.job.selected==planning::kYardSelectedNone) l.job.selected=0;
            if(maneuver_final_session(o.state)) l.finish();
        };
        const auto r=L.run();
        print_loop("plan failure",r);
        ++runs;
        const bool ok=r.state==YardSessionState::Failed && r.reason.find("plan park failed")!=std::string::npos && L.P.distance<.01 && L.P.parking_brake;
        ok_count+=ok;
        check(ok,"plan failure: failed with the planner's reason, the truck did not move ("+r.reason+")");
    }
    // Dropped but the game does not deliver (its check narrower than park_accept): failed after deliver_wait_s.
    if(selected_test("not delivered")) {
        LoopConfig c;c.name="not delivered";c.game.deliver_m=.01;c.session.deliver_wait_s=5;
        Loop L(d.lib,c);L.lanes=d.map.get();
        L.P.place_base(-24296,-23778.25,pi,0);L.P.coupled=true;L.P.parking_brake=true;
        L.job.available=true;L.job.job=true;L.job.target_company_id="synthetic_depot";
        L.job.spots[1]=job_spot(d.spot(1));L.job.trailer_present=true;L.arrived=true;
        L.hook=[&](Loop& l,const planning::YardSessionOutput& o) {
            if(l.t>=1 && l.job.selected==planning::kYardSelectedNone) l.job.selected=1;
            if(maneuver_final_session(o.state)) l.finish();
        };
        const auto r=L.run();
        print_loop("not delivered",r);
        ++runs;
        const bool ok=r.state==YardSessionState::Failed && !r.delivered && L.P.drops==1 && r.reason.find("not delivered")!=std::string::npos;
        ok_count+=ok;
        check(ok,"not delivered: dropped once, failed after deliver_wait_s ("+r.reason+")");
    }
    if(runs) {
        double emax=0,ymax=0;for(double e:park_err) emax=std::max(emax,e);for(double y:park_yaw) ymax=std::max(ymax,y);
        std::printf("closed loops: %d of %d as expected; parked check point at most %.2f m and %.1f deg from the spot (%zu parks)\n",ok_count,runs,emax,ymax/deg,park_err.size());
    }
    std::cout<<"closed loops: "<<(failures==before?"ok":"see failures above")<<"\n";
}

// ---------------------------------------------------------------- the study yards
std::vector<std::string> split(const std::string& s) {
    std::vector<std::string> out;std::stringstream in(s);std::string x;
    while(std::getline(in,x,',')) if(!x.empty()) out.push_back(x);
    return out;
}

void study(const fs::path& dir,const fs::path& out_csv,const std::string& filter,const std::vector<std::string>& modes,int limit) {
    planning::YardLibrary lib;
    if(!lib.load(dir)) {std::cout<<"study: no yards in "<<dir.string()<<" (skipped)\n";return;}
    for(const auto& w:lib.warnings()) std::cout<<"study: warning: "<<w<<"\n";
    const control::RigModel model;
    std::ofstream out(out_csv);
    out<<"yard,mode,spot,difficulty,ok,task,state,reason,sim_s,plans,failed_plans,replans,plan_ms,plan_ms_max,err_m,err_yaw_deg,coupled,autopilot_ready\n";
    int total=0,good=0;std::map<std::string,std::pair<int,int>> by_mode;
    std::vector<double> errs,yaws;
    for(std::size_t y=0;y<lib.yards().size();++y) {
        const auto& e=lib.yards()[y];
        if(!filter.empty() && e.file.find(filter)==std::string::npos) continue;
        const auto map=lib.map(int(y));
        if(map && map->kind!="company") {
            // 첫 자리 출차는 독립적으로 재고, 진입이 끝난 자세에서 이어지는 출차는 따로 기록한다.
            for(const auto& mode:modes) {
                if(mode!="service" && mode!="service_solo") continue;
                std::optional<control::TrajectoryPoint> parked;
                int selected=-1;
                for(const std::string leg:{"in","out","return"}) {
                    const bool entering=leg=="in",leaving=leg=="return";
                    if(leaving && !parked) continue;
                    if(limit>0 && total>=limit) break;
                    planning::YardSession session(&lib,model);
                    planning::YardSessionInput in;
                    in.coupled=mode=="service";in.hitch_rad=0;in.arrived=entering;in.start=true;
                    if(entering) in.destination_prefab=e.prefab_uid;
                    std::string error;
                    if(map->spots.empty()) error="no spawn point";
                    else if(entering) {
                        auto gate=std::find_if(map->entrances.begin(),map->entrances.end(),[](const auto& g){return !g.lanes_in.empty();});
                        if(gate==map->entrances.end()) error="no entrance lane";
                        else {
                            const auto st=planning::yard_start_at_entrance(*gate,model,-2);
                            in.x_m=st.x_m;in.y_m=st.y_m;in.yaw_rad=st.yaw_rad;
                        }
                    } else if(leaving) {
                        in.x_m=parked->x_m;in.y_m=parked->y_m;in.yaw_rad=parked->yaw_rad;
                        in.hitch_rad=parked->hitch_rad;in.following_hitches=parked->following_hitches;
                    } else {
                        const auto sp=planning::service_base(map->spots.front(),map->kind,model,*in.coupled);
                        in.x_m=sp.x;in.y_m=sp.y;in.yaw_rad=sp.yaw;
                    }
                    planning::YardPlanResult res;
                    const auto task=entering?YardTask::FreePark:YardTask::Exit;
                    const auto direction=mode+"_"+leg;
                    double dist=0,angle=0;
                    int spot=leaving?selected:-1;
                    if(error.empty()) {
                        auto o=session.update(in);
                        if(!o.plan || o.task!=task || o.plan->map->prefab_uid!=map->prefab_uid) error=o.reason.empty()?"wrong site":o.reason;
                        else {
                            res=planning::run_yard_plan(*o.plan);
                            if(!res.ok) error=res.why;
                            else if(entering) {
                                const auto& target=o.plan->candidates.at(std::size_t(res.chosen)).world_target;
                                spot=target.index;
                                const auto& end=res.plan.trajectory.points.back();
                                dist=std::hypot(end.x_m-target.x,end.y_m-target.y);
                                angle=std::abs(control::wrap_angle(end.yaw_rad-target.yaw));
                                const planning::YardSessionSettings settings;
                                if(dist>settings.park_accept_m || angle>settings.park_accept_rad) error="tractor outside spot tolerance";
                                else {parked=end;selected=spot;}
                            }
                        }
                    }
                    const bool ok=error.empty();
                    auto& bm=by_mode[direction];++total;++bm.first;if(ok){++good;++bm.second;}
                    out<<e.file<<","<<direction<<","<<spot<<","<<map->kind<<","<<ok<<","<<to_string(task)<<",plan,\""<<error<<"\",0,1,"<<!ok<<",0,"<<res.ms<<","<<res.ms<<","<<dist<<","<<angle/deg<<","<<*in.coupled<<",0"<<std::endl;
                }
            }
            continue;
        }
        if(!map || map->entrances.empty()) {std::cout<<"study: "<<e.file<<": no entrance\n";continue;}
        const auto& ent=map->entrances[0];
        for(const auto& sp:map->spots) {
            if(limit>0 && total>=limit) break;
            const bool couple=sp.depot==planning::YardDepot::Load;
            const std::string mode=couple?"couple":"park";
            if(std::find(modes.begin(),modes.end(),mode)==modes.end()) continue;
            LoopConfig c;c.name=e.file+" "+mode+" "+std::to_string(sp.index);c.time_limit_s=1200;
            Loop L(lib,c);L.lanes=map.get();
            L.job.available=true;L.job.job=true;L.job.trailer_present=true;
            std::uint32_t slot=0;
            if(couple) {
                const auto st=planning::yard_start_at_entrance(ent,model);
                L.P.place_base(st.x_m,st.y_m,st.yaw_rad,0);L.P.coupled=false;L.P.parking_brake=true;
                L.P.kx=sp.x+model.trailer_rear_m*std::cos(sp.yaw);L.P.ky=sp.y+model.trailer_rear_m*std::sin(sp.yaw);L.P.kyaw=sp.yaw;
                L.job.source_company_id=map->company;L.job.source_spot=job_spot(sp);L.job.spots[0]={true,1e6,1e6,0};
            } else {
                const auto st=planning::yard_start_at_entrance(ent,model);
                L.P.place_base(st.x_m,st.y_m,st.yaw_rad,0);L.P.coupled=true;L.P.parking_brake=true;
                slot=sp.difficulty=="medium"?1:sp.difficulty=="hard"?2:sp.difficulty=="rigid"?3:0;
                L.job.target_company_id=map->company;L.job.spots[slot]=job_spot(sp);L.arrived=true;
            }
            bool started=false;
            L.hook=[&](Loop& l,const planning::YardSessionOutput& o) {
                if(couple) {
                    if(!started && o.state==YardSessionState::Ready && o.task==YardTask::Couple) {started=true;l.start=true;}
                    if(o.task==YardTask::Exit && (o.state==YardSessionState::Done || o.state==YardSessionState::WaitLane)) l.finish();
                    // Without lanes_out the exit ends off a lane: WaitLane, then failed (no lane): counted by the exit's maneuver.
                } else if(l.t>=1 && l.job.job && l.job.selected==planning::kYardSelectedNone) l.job.selected=slot;
                if(o.state==YardSessionState::Failed || o.state==YardSessionState::Aborted || (!couple && o.state==YardSessionState::Done)) l.finish();
                if(!started && couple && l.t>5 && o.state==YardSessionState::Idle) l.finish();
            };
            const auto r=L.run();
            bool ok;
            if(couple) ok=r.coupled && r.task==YardTask::Exit && (r.state==YardSessionState::Done || r.state==YardSessionState::WaitLane);
            else ok=r.delivered;
            ++total;good+=ok;auto& bm=by_mode[mode];++bm.first;bm.second+=ok;
            if(!couple && r.delivered) {errs.push_back(r.err_m);yaws.push_back(std::abs(r.err_yaw));}
            print_loop(c.name,r);
            char line[1200];
            std::snprintf(line,sizeof line,"%s,%s,%d,%s,%d,%s,%s,\"%s\",%.1f,%d,%d,%d,%.0f,%.0f,%.3f,%.2f,%d,%d\n",e.file.c_str(),mode.c_str(),sp.index,sp.difficulty.c_str(),int(ok),
                          to_string(r.task),to_string(r.state),r.reason.c_str(),r.t,r.plans,r.failed_plans,r.replans,r.plan_ms,r.plan_ms_max,r.err_m,r.err_yaw/deg,int(r.coupled),int(r.autopilot_ready));
            out<<line;out.flush();
        }
    }
    double emax=0,ymax=0,emean=0;for(double x:errs) {emax=std::max(emax,x);emean+=x;}for(double x:yaws) ymax=std::max(ymax,x);
    if(!errs.empty()) emean/=double(errs.size());
    std::printf("study: %d of %d as expected",good,total);
    for(const auto& [m,c]:by_mode) std::printf("; %s %d of %d",m.c_str(),c.second,c.first);
    std::printf("; parked check point mean %.2f m, at most %.2f m and %.1f deg (%zu parks)\n",emean,emax,ymax/deg,errs.size());
}

} // namespace

int main(int argc,char** argv) {
    try {
        fs::path fixtures,study_dir,out_csv="yard_session_study.csv",work=fs::current_path();
        std::vector<std::string> modes{"park","couple"};std::string yards;int limit=0;
        for(int i=1;i<argc;++i) {
            const std::string a=argv[i];
            const auto next=[&] {if(i+1>=argc) throw std::runtime_error("Missing value for "+a);return std::string(argv[++i]);};
            if(a=="--fixtures") fixtures=next();
            else if(a=="--work") work=next();
            else if(a=="--study") study_dir=next();
            else if(a=="--out") out_csv=next();
            else if(a=="--yards") yards=next();
            else if(a=="--modes") modes=split(next());
            else if(a=="--limit") limit=std::stoi(next());
            else if(a=="--only") g_only=next();
            else if(a=="--verbose") g_verbose=true;
            else throw std::runtime_error("Unknown option "+a);
        }
        if(!fixtures.empty()) {
            const auto t0=std::chrono::steady_clock::now();
            if(selected_test("library")) library_tests(fixtures,work);
            if(selected_test("maneuver")) maneuver_tests();
            if(selected_test("session")) session_tests(fixtures);
            if(selected_test("runtime")) runtime_value_tests(fixtures,work);
            if(selected_test("free")) free_park_tests(fixtures);
            if(selected_test("recorded")) recorded_bare_tractor(fixtures);
            closed_loops(fixtures);
            std::printf("fixtures: %.1f s\n",std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count());
        }
        if(!study_dir.empty()) study(study_dir,out_csv,yards,modes,limit);
        if(fixtures.empty() && study_dir.empty()) {std::cerr<<"yard_session_test --fixtures <tests/fixtures> | --study <dir of C6 files>\n";return 2;}
    } catch(const std::exception& e) {
        std::cerr<<"FAIL exception: "<<e.what()<<"\n";
        return 1;
    }
    if(failures) {std::cerr<<failures<<" check(s) failed\n";return 1;}
    std::cout<<"yard_session: all checks passed\n";
    return 0;
}
