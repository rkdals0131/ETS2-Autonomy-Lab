/// 검증 수준: 구성요소 시험
// The curve lead (control/curve_lead.hpp) and the curve speed settings (control/driving_style.hpp) on the
// 2026-12-07 drive's loop ramp (test/data/drive-20261207-loop-ramp-ahead.json, bag
// 20261207-021022-6a40681f): the lane drive_speed steered on right after the route's lane change to
// the right at 02:14:52.526, when the ramp ahead first showed, the truck's pose and speed (no trailer)
// and the recorded target and a_des. On the drive the set speed came down at the ACC's ramp
// (a_des -0.55 to -0.67) and the truck entered the ramp at 16 m/s; it ran off at 02:15:04.
#include "control/acc_leads.hpp"
#include "control/acc_mpc.hpp"
#include "control/curve_lead.hpp"
#include "control/curve_speed.hpp"
#include "control/defaults.hpp"
#include "control/path_following.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <numbers>
#include <vector>

namespace {
const nlohmann::json& ramp() {
    static const nlohmann::json data=[] {
        std::ifstream in(ETS2_TEST_DATA "/drive-20261207-loop-ramp-ahead.json");
        return nlohmann::json::parse(in);
    }();
    return data;
}
LanePath ramp_lane() {
    std::vector<std::array<double,2>> xy;
    for(const auto& p:ramp().at("lane")) xy.push_back({p.at(0).get<double>(),p.at(1).get<double>()});
    return LanePath(xy,4.5);
}
// The sample's lane distance, searched from the last one on (the ramp loops over itself).
double lane_s(const LanePath& lane,const nlohmann::json& sample,double from) {
    return lane.project(sample.at("x").get<double>(),sample.at("y").get<double>(),from,from+60).s;
}
// The ramp's curve speed at s: sqrt(a / |kappa|), kappa the lane's mean over 10 m (curve_speed.hpp).
double curve_at(const LanePath& lane,double s,double a) {
    const double k=std::abs(lane.curvature(s,10));
    return k>1e-6?std::sqrt(a/k):INFINITY;
}
} // namespace

// Hand values of the gap: e = ((12 - 8 + 1.5625)^2 - 1.5625^2) / 2.5 = 11.400 m, gap = 5 + 1.3 * 8 + e;
// the ACC's closing-speed reference there (acc_leads::profile_speed) is the 12 m/s asked for.
/// @brief 목표 속도에 따른 곡선 전방 감속 여유 거리 계산
TEST(CurveLead,GapOfTheAskedSpeed) {
    EXPECT_NEAR(curve_lead::gap_for(8,12,1.3),5+10.4+11.400,.001);
    EXPECT_NEAR(acc_leads::profile_speed(curve_lead::gap_for(8,12,1.3),8,0,1.3),12,1e-9);
    EXPECT_NEAR(curve_lead::gap_for(8,8,1.3),15.4,1e-12);
    // Points 100 m (8 m/s) and 20 m (11 m/s) ahead at b = 1: sqrt(64 + 200) = 16.25 and sqrt(121 + 40) = 12.69.
    const auto lead=curve_lead::choose({{100,8},{20,11}},1,1.3);
    ASSERT_TRUE(lead.found());
    EXPECT_NEAR(lead.asks,std::sqrt(161.0),1e-9);EXPECT_DOUBLE_EQ(lead.aim,lead.asks);
    EXPECT_DOUBLE_EQ(lead.speed,11);EXPECT_DOUBLE_EQ(lead.distance,20);
    EXPECT_NEAR(lead.gap,curve_lead::gap_for(11,std::sqrt(161.0),1.3),1e-12);
    // Aimed 1.5 s early: 100 - 12 = 88 m and 20 - 16.5 = 3.5 m, sqrt(64 + 176) = 15.49 and sqrt(121 + 7) = 11.31.
    const auto early=curve_lead::choose({{100,8},{20,11}},1,1.3,1.5);
    EXPECT_NEAR(early.aim,std::sqrt(128.0),1e-9);EXPECT_NEAR(early.asks,std::sqrt(161.0),1e-9);
    EXPECT_NEAR(early.gap,curve_lead::gap_for(11,std::sqrt(128.0),1.3),1e-12);
    EXPECT_FALSE(curve_lead::choose({},1,1.3).found());
    // Given while the truck is more than 0.3 m/s faster than 12.69 m/s, kept to 0.5 m/s below aim.
    curve_lead::Gate gate;
    EXPECT_FALSE(gate.update(lead,12.9));
    EXPECT_TRUE(gate.update(lead,13.1));
    EXPECT_TRUE(gate.update(lead,12.3));
    EXPECT_FALSE(gate.update(lead,12.1));
    EXPECT_FALSE(gate.update({},20));
}

// The recorded drive: from the lane change the truck kept far above the ramp's curve speed (no
// trailer, 3 m/s^2) on the ramp's first 200 m, and left the lane there.
/// @brief 기록된 진입로 과속 상황 검출
TEST(CurveLead,RecordedDriveEnteredTheRampTooFast) {
    const auto lane=ramp_lane();
    double over=0,s=0;
    for(const auto& sample:ramp().at("samples")) {
        s=lane_s(lane,sample,std::max(0.0,s-5));
        if(s>200) break;
        over=std::max(over,sample.at("speed").get<double>()-curve_at(lane,s,3));
    }
    EXPECT_GT(over,6);
}

namespace {
struct CurveRun {double worst=-INFINITY,worst_s=NAN,peak=0;bool emergency=false,followed=false,given=false;};
CurveRun drive_curve(const LanePath& lane,double s,double v,double set,bool trailer,bool curve_lead,double turn_from,double turn_to,
                     const driving_style::Values& style) {
    DrivingParameters p;
    const double a_lat=driving_style::curve_lateral(style,trailer),th=p.following_time_s;
    double a=0;
    CurveRun r;AccMpc acc;curve_lead::Gate gate;
    const double dt=.02;
    const auto input=[&](double set_speed) {
        AccMpc::Input in;
        in.enable=true;in.set_speed_mps=set_speed;in.time_gap_s=th;in.ego_speed_mps=v;in.ego_accel_mps2=a;
        in.engine_rpm=1200;in.gear=12;in.accel_max_mps2=style.accel_mps2;in.set_speed_down_mps2=style.set_speed_down_mps2;
        return in;
    };
    int k=0;
    for(;k<3*50;++k) acc.update(input(v),k*dt);
    for(const int end=k+120*50;k<end && s<turn_to;++k) {
        auto in=input(std::min(set,curve_speed(lane,s,a_lat,style.curve_deceleration_mps2,700,5,10,p.curve_early_s)));
        if(curve_lead) {
            std::vector<curve_lead::Point> points;
            curve_lead::lane_points(lane,s,a_lat,points);
            const auto lead=curve_lead::choose(points,style.curve_braking_mps2,th,p.curve_early_s);
            if(gate.update(lead,v)) {in.lead_valid=true;in.lead_gap_m=lead.gap;in.lead_speed_mps=lead.speed;in.lead_accel_mps2=0;r.given=true;}
        }
        const auto& out=acc.update(in,k*dt);
        r.emergency|=out.mode==AccMpc::Emergency;r.followed|=out.mode==AccMpc::Follow;
        a+=(out.a_des_mps2-a)*dt/.4;v=std::max(0.0,v+a*dt);s+=v*dt;r.peak=std::max(r.peak,-a);
        if(s>=turn_from && v-curve_at(lane,s,a_lat)>r.worst) {r.worst=v-curve_at(lane,s,a_lat);r.worst_s=s;}
    }
    return r;
}
// From the recorded state at the lane change (20.55 m/s, the set speed 24.2 m/s, no trailer) through
// the ramp's turns (s 170-340).
CurveRun drive_ramp(bool curve_lead,const driving_style::Values& style) {
    const auto lane=ramp_lane();
    const auto& first=ramp().at("samples").at(0);
    return drive_curve(lane,lane_s(lane,first,0),first.at("speed").get<double>(),ramp().at("set_speed_mps").get<double>(),
                       ramp().at("trailer").get<bool>(),curve_lead,170,340,style);
}
} // namespace

// With the curve lead the truck is at or below the ramp's curve speed all through it (0.3 m/s for
// the plant's lag), without an emergency stop; the set speed alone on the ACC's ramp is not. Both styles.
/// @brief 루프 진입 전 감속 기능 유무에 따른 곡선 진입 속도 비교
TEST(CurveLead,LoopRampReachedAtItsCurveSpeed) {
    for(const auto& style:{driving_style::relaxed,driving_style::brisk}) {
        const auto with=drive_ramp(true,style),without=drive_ramp(false,style);
        EXPECT_TRUE(with.followed);EXPECT_FALSE(with.emergency);
        EXPECT_LE(with.worst,.3)<<"at s "<<with.worst_s;
        EXPECT_GT(without.worst,1)<<"at s "<<without.worst_s;
        std::printf("a_lat %.1f: curve lead: peak deceleration %.2f m/s^2, at most %.2f m/s over the curve speed (s %.0f); "
                    "set speed alone: %.2f m/s^2, %.2f m/s over (s %.0f)\n",style.curve_lateral_solo_mps2,with.peak,with.worst,with.worst_s,without.peak,without.worst,without.worst_s);
    }
}

// A curve seen early: 800 m straight, then a quarter circle of R 60 m, with a trailer at 80 km/h. The
// relaxed set speed's ramp alone brings the truck to sqrt(2.5 * 60) = 12.2 m/s (0.3 m/s for the plant's
// lag): the curve lead is not given and the ACC brakes no harder than its ramp (0.5 m/s^2 and the lag).
// Brisk: sqrt(3.0 * 60) = 13.4 m/s, no harder than its curve lead's braking (1.2 m/s^2 and the lag).
/// @brief 가속 도중 가까운 곡선을 감지하면 목표 속도 조정
TEST(CurveLead,EarlyCurveOnTheSetSpeedRamp) {
    std::vector<std::array<double,2>> xy;
    for(int i=0;i<=160;++i) xy.push_back({5.0*i,0});
    for(int i=1;i<=30;++i) {const double t=i*(std::numbers::pi/2)/30;xy.push_back({800+60*std::sin(t),60-60*std::cos(t)});}
    const LanePath lane(xy,4.5);
    const auto r=drive_curve(lane,0,80/3.6,80/3.6,true,true,810,840,driving_style::relaxed);
    EXPECT_FALSE(r.given);EXPECT_FALSE(r.emergency);
    EXPECT_LE(r.worst,.3)<<"at s "<<r.worst_s;
    EXPECT_LE(r.peak,.6);std::printf("relaxed: peak %.2f worst %.2f\n",r.peak,r.worst);
    EXPECT_NEAR(curve_at(lane,825,2.5),std::sqrt(2.5*60),.2);
    const auto b=drive_curve(lane,0,80/3.6,80/3.6,true,true,810,840,driving_style::brisk);
    EXPECT_FALSE(b.emergency);
    EXPECT_LE(b.worst,.3)<<"at s "<<b.worst_s;
    EXPECT_LE(b.peak,1.3);std::printf("brisk: peak %.2f worst %.2f, curve lead %s\n",b.peak,b.worst,b.given?"given":"not given");
}

// The 2026-12-11 drive (bag 20261211-010236-4a1fdefe, brisk, 24 t with a trailer), neural driving: two junction
// approaches where the curve lead (the junction's span speed) was given while the recorded policy asked for about a third of
// the braking its own speed reference needed, and the ACC went to its emergency at 01:19:07 (5.0 m/s^2) and
// 01:20:37. From the frame the curve lead was given: the speed, the junction's distance and span speed, and
// the recorded policy's request every 0.3 s from its log (the last one held). Without the curve lead's floor the ACC goes
// to its emergency as on the drive; with it, it does not.
namespace {
struct Approach {double v,distance,span;std::vector<double> requested_accel;};
struct ApproachRun {bool emergency=false;double peak=0,at_span=NAN;};
ApproachRun approach(const Approach& rec,bool with_floor) {
    DrivingParameters p;
    const auto style=driving_style::brisk;
    const double th=p.following_time_s,dt=.02;
    double v=rec.v,s=0,a=0;
    AccMpc acc;curve_lead::Gate gate;ApproachRun r;
    const auto input=[&](double set_speed) {
        AccMpc::Input in;
        in.enable=true;in.set_speed_mps=set_speed;in.time_gap_s=th;in.ego_speed_mps=v;in.ego_accel_mps2=a;
        in.engine_rpm=1200;in.gear=12;in.accel_max_mps2=style.accel_mps2;in.set_speed_down_mps2=style.set_speed_down_mps2;
        return in;
    };
    int k=0;
    for(;k<3*50;++k) acc.update(input(v),k*dt);
    const int first=k;
    for(;s<rec.distance && k<first+60*50;++k) {
        const double d=rec.distance-s;
        auto in=input(std::sqrt(rec.span*rec.span+2*style.curve_deceleration_mps2*std::max(0.0,d-p.curve_early_s*rec.span)));
        const auto lead=curve_lead::choose({{d,rec.span}},style.curve_braking_mps2,th,p.curve_early_s);
        if(gate.update(lead,v)) {in.lead_valid=true;in.lead_gap_m=lead.gap;in.lead_speed_mps=lead.speed;in.lead_accel_mps2=0;}
        if(acc.output().mode!=AccMpc::Emergency) {
            const size_t i=std::min(rec.requested_accel.size()-1,size_t((k-first)*dt/.3));
            in.accel_request_mps2=rec.requested_accel[i];
            const double f=gate.on?curve_lead::request_floor(lead,v,p.curve_early_s,AccMpc::comfort_decel_mps2):NAN;
            if(with_floor && f<in.accel_request_mps2) in.accel_request_mps2=f;
        }
        const auto& out=acc.update(in,k*dt);
        r.emergency|=out.mode==AccMpc::Emergency;
        a+=(out.a_des_mps2-a)*dt/.4;v=std::max(0.0,v+a*dt);s+=v*dt;r.peak=std::max(r.peak,-a);
    }
    r.at_span=v;
    return r;
}
} // namespace

/// @brief 기록된 교차로에 기록된 가속 요청으로 접근할 때 긴급 감속 발생 여부 비교
TEST(CurveLead,RecordedJunctionApproachUnderMppi) {
    const Approach first{19.91,141.6,6.38,{-.531,-.637,-.725,-.635,-.598,-.664,-.564,-.515,-.493,-.540,-.436,-.461,-.547,-.203,-.207,-.307,-.351,-.430,-.417,-.347,-.406}};
    const Approach second{16.35,85.8,6.32,{-.363,-.286,-.343,-.339,-.391,-.368,-.298,-.336,-.360,-.262,-.379,-.376,-.396,-.483,-.502}};
    for(const auto& rec:{first,second}) {
        const auto without=approach(rec,false),with=approach(rec,true);
        EXPECT_TRUE(without.emergency);
        EXPECT_FALSE(with.emergency);
        std::printf("%.2f m/s, %.1f m to %.2f m/s: the recorded policy's request alone: emergency %d, peak %.2f m/s^2, %.2f m/s at the span; "
                    "with the floor: emergency %d, peak %.2f m/s^2, %.2f m/s at the span\n",rec.v,rec.distance,rec.span,
                    without.emergency,without.peak,without.at_span,with.emergency,with.peak,with.at_span);
    }
}

// The style at the rig's mass: as named up to 30 t, halfway at 37 t, the relaxed values from 44 t with the
// curve decelerations at 44 t / m of them (a 88 t rig: half); an unknown mass as 44 t.
/// @brief 차량 질량에 따라 곡선 진입 속도와 가속 기준 보간
TEST(DrivingStyle,MassBlend) {
    const auto light=driving_style::at_mass(driving_style::brisk,20300);
    EXPECT_DOUBLE_EQ(light.curve_lateral_mps2,3.0);EXPECT_DOUBLE_EQ(light.accel_mps2,1.2);EXPECT_DOUBLE_EQ(light.curve_deceleration_mps2,driving_style::brisk.curve_deceleration_mps2);
    const auto mid=driving_style::at_mass(driving_style::brisk,37000);
    EXPECT_NEAR(mid.curve_lateral_mps2,2.75,1e-12);EXPECT_NEAR(mid.accel_mps2,1.0,1e-12);EXPECT_NEAR(mid.junction_wide_mps2,2.75,1e-12);
    const auto heavy=driving_style::at_mass(driving_style::brisk,88000);
    EXPECT_DOUBLE_EQ(heavy.curve_lateral_mps2,2.5);EXPECT_DOUBLE_EQ(heavy.accel_mps2,.8);
    EXPECT_NEAR(heavy.curve_deceleration_mps2,.225,1e-12);EXPECT_NEAR(heavy.curve_braking_mps2,.5,1e-12);
    const auto unknown=driving_style::at_mass(driving_style::brisk,NAN);
    EXPECT_DOUBLE_EQ(unknown.curve_lateral_mps2,2.5);EXPECT_DOUBLE_EQ(unknown.curve_deceleration_mps2,.45);
    // Relaxed stays relaxed up to 44 t.
    EXPECT_DOUBLE_EQ(driving_style::at_mass(driving_style::relaxed,20300).curve_lateral_mps2,2.5);
    // Never looser than relaxed from 44 t on, for either style.
    for(double m=44000;m<=120000;m+=4000) for(const auto& s:{driving_style::brisk,driving_style::relaxed}) {
        const auto v=driving_style::at_mass(s,m);
        EXPECT_LE(v.curve_lateral_mps2,driving_style::relaxed.curve_lateral_mps2);EXPECT_LE(v.accel_mps2,driving_style::relaxed.accel_mps2);
        EXPECT_LE(v.curve_deceleration_mps2,driving_style::relaxed.curve_deceleration_mps2);EXPECT_LE(v.junction_wide_mps2,driving_style::relaxed.junction_wide_mps2);
    }
    EXPECT_DOUBLE_EQ(driving_style::rig_mass_kg(0,20300),20300);EXPECT_DOUBLE_EQ(driving_style::rig_mass_kg(60000,20300),60000);
    EXPECT_TRUE(std::isnan(driving_style::rig_mass_kg(0,NAN)));
    EXPECT_FALSE(driving_style::named("fast"));
}
