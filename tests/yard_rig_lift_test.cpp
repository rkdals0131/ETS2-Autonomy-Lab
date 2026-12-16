/// 검증 수준: 구성요소 시험
/// @covers ../ros2/src/ets2_autonomy/src/control/kinematic_axles.hpp
/// @covers ../ros2/src/ets2_autonomy/src/control/rig_model.hpp
/// @covers ../ros2/src/ets2_autonomy/src/control/trajectory.hpp
/// @covers ../ros2/src/ets2_autonomy/src/control/virtual_eps.hpp
/// @covers ../ros2/src/ets2_autonomy/src/control/yard_follow.hpp
/// @covers ../ros2/src/ets2_autonomy/src/control/maneuver.hpp
// The yard's rig model chosen from the tractor's tag axle, against two recorded parks
// (fixtures/yard_tag_lowered.json, make_yard_tag_lowered.py):
//   2026-12-08 13:28 drive (bag 20261208-132816-b7063dfc), tag axle lowered the whole drive, park failed;
//   2026-12-07 03:08 drive (bag 20261207-030828-b303b1c8), tag axle raised, park succeeded.
// Expected values from the game: the yaw-rate/speed curvature of steady turns in those drives (lowered:
// 0.2195 1/m at applied steering -1; raised: 0.2335 1/m at 0.911) and the recorded hitch angle at the end of
// plan 8's reverse (14:00:24.5-33.3 KST: -22.4 deg -> 50.1 deg).
//
//   yard_rig_lift_test <fixtures dir>
#include "control/kinematic_axles.hpp"
#include "control/rig_model.hpp"
#include "control/trajectory.hpp"
#include "control/virtual_eps.hpp"
#include "control/yard_follow.hpp"
#include "control/maneuver.hpp"
#include "rig_plant.hpp"
#include <nlohmann/json.hpp>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <numbers>
#include <string>

namespace {

namespace fs=std::filesystem;
using json=nlohmann::json;
constexpr double deg=std::numbers::pi/180;

int failures=0;
void check(bool ok,const std::string& what) {
    std::cout<<(ok?"ok   ":"FAIL ")<<what<<"\n";
    if(!ok) ++failures;
}

struct Wheels {std::map<uint32_t,AxleWheel> wheels;std::map<uint32_t,bool> grounded;std::map<uint32_t,double> lift;};
Wheels wheels_of(const json& d) {
    Wheels w;
    for(const auto& x:d["wheels"]) w.wheels[x["index"].get<uint32_t>()]={x["x_m"].get<double>(),x["steerable"].get<bool>(),x["liftable"].get<bool>()};
    for(const auto& [k,v]:d["on_ground"].items()) w.grounded[uint32_t(std::stoul(k))]=v.get<bool>();
    for(const auto& [k,v]:d["lift"].items()) w.lift[uint32_t(std::stoul(k))]=v.get<double>();
    return w;
}

// Curvature of base_link's path at an applied steering unit (the stack's yaw rate / speed at base_link).
double base_curvature_at(const control::RigModel& m,double unit) {return m.base_curvature(m.curvature(m.front_per_unit*unit));}

// (a) The lift states pick the model whose steady curvature matches the drive's.
void model_from_lift(const json& f) {
    const auto low=wheels_of(f["lowered"]),high=wheels_of(f["raised"]);
    const bool low_down=lift_axle_down(low.wheels,low.grounded,low.lift),high_down=lift_axle_down(high.wheels,high.grounded,high.lift);
    check(low_down && !high_down,"lift values: tag axle down in the 12-08 drive, up in the 12-07 drive");
    check(lift_axle_down(low.wheels,low.grounded) && !lift_axle_down(high.wheels,high.grounded),"ground contact alone: the same");
    const auto lm=control::rig_model_for_tag_axle(low_down),hm=control::rig_model_for_tag_axle(high_down);
    const double kl=base_curvature_at(lm,-1),kh=base_curvature_at(hm,.911);
    char text[200];
    std::snprintf(text,sizeof text,"12-08 lowered: curvature at -1 %.4f 1/m, the drive's 0.2195 (+-3 %%)",std::abs(kl));
    check(std::abs(std::abs(kl)-.2195)<=.03*.2195,text);
    std::snprintf(text,sizeof text,"12-07 raised: curvature at 0.911 %.4f 1/m, the drive's 0.2335 (+-3 %%)",kh);
    check(std::abs(kh-.2335)<=.03*.2335,text);
    // The other model misses each drive by more than the tolerance.
    check(std::abs(std::abs(base_curvature_at(hm,-1))-.2195)>.03*.2195 && std::abs(base_curvature_at(lm,.911)-.2335)>.03*.2335,"the other model misses both drives");
}

// (b) rig_step on the recorded applied steering and speed ends at the recorded hitch angle.
double replay_hitch(const json& r,const control::RigModel& m) {
    control::RigState s{0,0,0,r["hitch_start_rad"].get<double>()};
    const auto& rows=r["rows_t_speed_applied"];
    for(std::size_t i=1;i<rows.size();++i) {
        const double dt=rows[i][0].get<double>()-rows[i-1][0].get<double>(),v=rows[i-1][1].get<double>(),u=rows[i-1][2].get<double>();
        if(std::abs(v)<1e-6) continue;
        control::rig_step(s,v>0?1:-1,m.front_per_unit*u,std::abs(v)*dt,m,true);
    }
    return s.hitch;
}
void replay(const json& f) {
    const auto& r=f["replay"];
    const auto low=wheels_of(f["lowered"]);
    const auto m=control::rig_model_for_tag_axle(lift_axle_down(low.wheels,low.grounded,low.lift));
    const double end=replay_hitch(r,m),want=r["hitch_end_rad"].get<double>(),raised=replay_hitch(r,control::RigModel{});
    char text[200];
    std::snprintf(text,sizeof text,"plan 8's reverse replayed with the chosen model: hitch %.1f deg at the end, recorded %.1f deg (+-3 deg; raised model %.1f deg)",
                  end/deg,want/deg,raised/deg);
    check(std::abs(end-want)<=3*deg,text);
}

// (c) The follower with the lowered model drives plan 8's reverse on the lowered rig.
struct LoopResult {double max_hitch_error=0,max_lateral=0;double remaining=1e9;std::string end;};
LoopResult drive(const control::Trajectory& t,const control::RigModel& follower_model,const control::RigModel& rig,const json& start) {
    LoopResult r;
    control::YardFollower follower(follower_model,control::maneuver_follow_settings());
    if(const auto problem=follower.set(t);!problem.empty()) {r.end="refused: "+problem;return r;}
    auto s=control::state_from_base(start["x_m"].get<double>(),start["y_m"].get<double>(),start["yaw_rad"].get<double>(),start["hitch_rad"].get<double>(),rig);
    double applied=start["steer_applied"].get<double>(),v=0,command=0,v_target=0,next_control=0;
    const auto steer=rig_plant::SteerPlant::measured();
    VirtualEps eps;
    constexpr double game_dt=1.0/60,control_dt=.02,speed_tau=.3;
    for(long n=0;n<long(180/game_dt);++n) {
        const double time=double(n)*game_dt;
        for(;next_control<=time;next_control+=control_dt) {
            const auto b=control::base_pose(s,rig);
            control::YardFollowInput in;
            in.t_s=next_control;in.x_m=b.x;in.y_m=b.y;in.yaw_rad=b.yaw;in.hitch_rad=s.hitch;in.speed_mps=v;in.steer_applied=applied;in.gear=-1;
            const auto o=follower.update(in);
            if(o.phase==control::YardPhase::Drive) {
                r.max_hitch_error=std::max(r.max_hitch_error,std::abs(o.hitch_error_rad));r.max_lateral=std::max(r.max_lateral,std::abs(o.lateral_m));r.remaining=o.remaining_m;
            }
            if(o.phase==control::YardPhase::Replan) {r.end=std::string("replan: ")+control::to_string(o.reason);return r;}
            if(o.phase==control::YardPhase::Done) {r.end="at the end";return r;}
            command=eps.command(o.steer_unit,0,applied,v,control_dt,{});
            v_target=o.speed_mps;
        }
        applied=steer.step(applied,command,v,game_dt,rig.applied_max);
        const double dv=(v_target-v)/speed_tau*game_dt,v_mid=v+dv/2;
        v+=dv;
        if(std::abs(v_mid)>1e-9) control::rig_step(s,v_mid>0?1:-1,rig.front_per_unit*applied,std::abs(v_mid)*game_dt,rig,true);
    }
    r.end="time limit";
    return r;
}
void follow_plan8(const json& f) {
    const auto& p=f["plan8"];
    const auto lowered=control::RigModel::tag_axle_lowered();
    control::Trajectory t;
    t.source=control::TrajectorySource::YardPark;t.plan_id=8;t.stop_at_end=true;
    for(const auto& q:p["reverse_points_s_x_y_yaw_hitch_curvature_steer_v"]) {
        control::TrajectoryPoint x;
        x.s_m=q[0];x.x_m=q[1];x.y_m=q[2];x.yaw_rad=q[3];x.hitch_rad=q[4];x.curvature_per_m=q[5];x.v_mps=q[7];x.direction=-1;
        t.points.push_back(x);
    }
    t.hitch_offset_m=lowered.hitch_offset_m;t.trailer_wheelbase_m=lowered.trailer_wheelbase_m;t.model=lowered;
    // The recorded feed-forward (steer_wheel_rad) is the raised model's front angle: the follower takes it
    // from the path's curvature with its own model instead.
    const auto r=drive(t,lowered,lowered,p["start"]);
    char text[240];
    std::snprintf(text,sizeof text,"plan 8's reverse (56 m) followed with the lowered model on the lowered rig: %s, %.1f m left, hitch error up to %.1f deg (< 12), lateral up to %.2f m",
                  r.end.c_str(),r.remaining,r.max_hitch_error/deg,r.max_lateral);
    check(r.end=="at the end" && r.max_hitch_error<12*deg,text);
    // As driven on 12-08: the raised model and the recorded feed-forward; the game asked for a new plan
    // (hitch error over 12 deg) 8.8 m into this reverse.
    auto raised=t;
    raised.model=control::RigModel{};raised.hitch_offset_m=p["hitch_offset_m"];raised.trailer_wheelbase_m=p["trailer_wheelbase_m"];
    const auto& pts=p["reverse_points_s_x_y_yaw_hitch_curvature_steer_v"];
    for(std::size_t k=0;k<raised.points.size();++k) raised.points[k].steer_wheel_rad=pts[k][6];
    const auto old=drive(raised,control::RigModel{},lowered,p["start"]);
    std::snprintf(text,sizeof text,"the same reverse with the raised model (as on 12-08): %s, %.1f m left, hitch error up to %.1f deg",old.end.c_str(),old.remaining,old.max_hitch_error/deg);
    check(old.end=="replan: hitch error",text);
}

// The maneuver takes the trajectory's model.
void maneuver_model() {
    control::Maneuver m(control::RigModel{});
    control::Trajectory t;
    t.source=control::TrajectorySource::YardPark;t.plan_id=1;t.model=control::RigModel::tag_axle_lowered();
    for(int k=0;k<5;++k) {control::TrajectoryPoint q;q.s_m=k*.5;q.x_m=-k*.5;q.hitch_rad=0;q.direction=-1;q.v_mps=k<4?1:0;t.points.push_back(q);}
    check(m.set(t).empty() && m.model()==control::RigModel::tag_axle_lowered(),"the maneuver drives with the trajectory's model");
    check(m.replan("the tag axle is raised") && m.state()==control::ManeuverState::ReplanWait && m.replans()==0,"replan(): stops for a new plan, not counted");
    t.model.reset();
    check(m.set(t).empty() && m.model()==control::RigModel{},"a trajectory without a model: the maneuver's own");
}

}  // namespace

int main(int argc,char** argv) {
    if(argc<2) {std::cerr<<"usage: yard_rig_lift_test <fixtures dir>\n";return 2;}
    std::ifstream in(fs::path(argv[1])/"yard_tag_lowered.json");
    if(!in) {std::cerr<<"cannot open yard_tag_lowered.json in "<<argv[1]<<"\n";return 2;}
    json f;in>>f;
    model_from_lift(f);
    replay(f);
    follow_plan8(f);
    maneuver_model();
    std::cout<<(failures?"FAILED ":"passed ")<<failures<<" failure(s)\n";
    return failures?1:0;
}
