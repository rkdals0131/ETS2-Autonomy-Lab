// The curve lead (control/curve_lead.hpp) and the curve speed settings (control/defaults.hpp) on the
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
CurveRun drive_curve(const LanePath& lane,double s,double v,double set,bool trailer,bool curve_lead,double turn_from,double turn_to) {
    DrivingParameters p;
    const double a_lat=curve_lateral_acceleration(p,trailer),th=p.following_time_s;
    double a=0;
    CurveRun r;AccMpc acc;curve_lead::Gate gate;
    const double dt=.02;
    const auto input=[&](double set_speed) {
        AccMpc::Input in;
        in.enable=true;in.set_speed_mps=set_speed;in.time_gap_s=th;in.ego_speed_mps=v;in.ego_accel_mps2=a;
        in.engine_rpm=1200;in.gear=12;
        return in;
    };
    int k=0;
    for(;k<3*50;++k) acc.update(input(v),k*dt);
    for(const int end=k+120*50;k<end && s<turn_to;++k) {
        auto in=input(std::min(set,curve_speed(lane,s,a_lat,p.curve_deceleration_mps2,700,5,10,p.curve_early_s)));
        if(curve_lead) {
            std::vector<curve_lead::Point> points;
            curve_lead::lane_points(lane,s,a_lat,points);
            const auto lead=curve_lead::choose(points,p.curve_braking_mps2,th,p.curve_early_s);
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
CurveRun drive_ramp(bool curve_lead) {
    const auto lane=ramp_lane();
    const auto& first=ramp().at("samples").at(0);
    return drive_curve(lane,lane_s(lane,first,0),first.at("speed").get<double>(),ramp().at("set_speed_mps").get<double>(),
                       ramp().at("trailer").get<bool>(),curve_lead,170,340);
}
} // namespace

// With the curve lead the truck is at or below the ramp's curve speed all through it (0.3 m/s for
// the plant's lag), without an emergency stop; the set speed alone on the ACC's ramp is not.
TEST(CurveLead,LoopRampReachedAtItsCurveSpeed) {
    const auto with=drive_ramp(true),without=drive_ramp(false);
    EXPECT_TRUE(with.followed);EXPECT_FALSE(with.emergency);
    EXPECT_LE(with.worst,.3)<<"at s "<<with.worst_s;
    EXPECT_GT(without.worst,1)<<"at s "<<without.worst_s;
    std::printf("curve lead: peak deceleration %.2f m/s^2, at most %.2f m/s over the curve speed (s %.0f); "
                "set speed alone: %.2f m/s^2, %.2f m/s over (s %.0f)\n",with.peak,with.worst,with.worst_s,without.peak,without.worst,without.worst_s);
}

// A curve seen early: 800 m straight, then a quarter circle of R 60 m, with a trailer at 80 km/h. The
// set speed's ramp alone brings the truck to sqrt(2.5 * 60) = 12.2 m/s (0.3 m/s for the plant's lag):
// the curve lead is not given and the ACC brakes no harder than its ramp (0.5 m/s^2 and the lag).
TEST(CurveLead,EarlyCurveOnTheSetSpeedRamp) {
    std::vector<std::array<double,2>> xy;
    for(int i=0;i<=160;++i) xy.push_back({5.0*i,0});
    for(int i=1;i<=30;++i) {const double t=i*(std::numbers::pi/2)/30;xy.push_back({800+60*std::sin(t),60-60*std::cos(t)});}
    const LanePath lane(xy,4.5);
    const auto r=drive_curve(lane,0,80/3.6,80/3.6,true,true,810,840);
    EXPECT_FALSE(r.given);EXPECT_FALSE(r.emergency);
    EXPECT_LE(r.worst,.3)<<"at s "<<r.worst_s;
    EXPECT_LE(r.peak,.6);std::printf("early: peak %.2f worst %.2f\n",r.peak,r.worst);
    EXPECT_NEAR(curve_at(lane,825,2.5),std::sqrt(2.5*60),.2);
}
