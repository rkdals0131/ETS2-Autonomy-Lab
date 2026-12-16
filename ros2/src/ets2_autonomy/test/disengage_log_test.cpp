/// 검증 수준: 단위 시험
// The disengagement event log (control/disengage_log.hpp): the ring keeps the last 10 s at
// 10 Hz, the event line carries the reason and the history, the summary names the driver's input.
#include "control/disengage_log.hpp"
#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>

/// @brief 설정된 시간과 주기로 최근 주행 상태 보존
TEST(DisengageLog,RingKeepsTheLastSecondsAtItsPeriod) {
    DisengageLog log("");
    log.start(80/3.6);
    for(int i=0;i<=1500;++i) {DisengageSample s;s.t=i*.02;s.speed=20;log.sample(s);}   // 30 s at 50 Hz
    const auto& h=log.history();
    EXPECT_NEAR(h.back().t,30,1e-9);
    EXPECT_LE(h.back().t-h.front().t,10+1e-9);
    EXPECT_NEAR(double(h.size()),101,1);
    EXPECT_NEAR(h[1].t-h[0].t,.1,1e-9);
}

/// @brief 제어 해제 사유가 사건 기록과 요약에 일치
/// [단위 시험](../../../../docs/requirements.md#req-ets-fallback)
TEST(DisengageLog,EventAndSummaryNameTheCause) {
    const auto file=std::filesystem::temp_directory_path()/"disengage_log_test.jsonl";
    std::filesystem::remove(file);
    DisengageLog log(file.string());
    log.start(25);
    for(int i=0;i<50;++i) {
        DisengageSample s;s.t=i*.1;s.speed=24;s.lcc=1;s.lead_gap=40;
        if(i>=45) s.driver_brake=.3;   // the last half second: the driver's brake
        // turn_conflicts (docs/43): the last second waiting at a junction turn's wait line for vehicle 4711.
        if(i>=40) {s.turn_plan="wait";s.turn_phase="waiting";s.turn_vehicle=4711;s.turn_waited_s=.1*(i-40);}
        log.sample(s);
    }
    const auto line=log.write("driver_brake","",{{"paused",false}});
    EXPECT_NE(line.find("Disengaged: driver_brake after 4.9 s at 86.4 km/h"),std::string::npos)<<line;
    EXPECT_NE(line.find("brake 0.30"),std::string::npos)<<line;
    EXPECT_NE(line.find("lead 40.0 m"),std::string::npos)<<line;
    log.start(25);
    EXPECT_NE(log.write("error","The armed state did not arrive within 1 s").find("before any control frame"),std::string::npos);
    std::ifstream in(file);std::string first,second;
    ASSERT_TRUE(std::getline(in,first) && std::getline(in,second));
    const auto event=nlohmann::json::parse(first);
    EXPECT_EQ(event["reason"],"driver_brake");
    EXPECT_EQ(event["history"].size(),50u);
    EXPECT_EQ(event["history"].back()["driver_brake"],.3);
    EXPECT_TRUE(event["history"].back()["lane_offset"].is_null());   // NaN: no lane value
    EXPECT_EQ(event["at_end"]["paused"],false);
    EXPECT_FALSE(event["history"].front().contains("turn_plan"));  // no turn decision: the sample as before
    EXPECT_EQ(event["history"].back()["turn_plan"],"wait");
    EXPECT_EQ(event["history"].back()["turn_vehicle"],4711);
    EXPECT_DOUBLE_EQ(event["history"].back()["turn_waited_s"].get<double>(),.9);
    EXPECT_DOUBLE_EQ(event["set_speed_kmh"].get<double>(),90);
    EXPECT_EQ(nlohmann::json::parse(second)["detail"],"The armed state did not arrive within 1 s");
    in.close();std::filesystem::remove(file);
}

// The yard mode keeps its whole epoch (the 2026-12-08 13:28 park failed 60 s after the reverse that went
// wrong, beyond a 10 s ring) and each sample carries the maneuver's part.
/// @brief 같은 야드 세션 안에서 조작 단계와 기록 주기 유지
TEST(DisengageLog,YardKeepsTheEpochWithTheManeuversPart) {
    DisengageLog log("");
    log.start(NAN,DisengageLog::kYardKeepS);
    for(int i=0;i<=1200;++i) {   // 120 s at 10 Hz
        DisengageSample s;s.t=i*.1;s.speed=-.95;
        DisengageYardSample y;y.hitch=.5;y.planned_hitch=.25;y.hitch_error=.25;y.want_steer=-.8;y.state="follow";y.phase="drive";y.plan_id=8;y.point=120;y.direction=-1;
        s.yard=y;log.sample(s);
    }
    EXPECT_NEAR(log.history().front().t,0,1e-9);
    const auto event=log.event("yard_failed","the maneuver failed: still off after 3 replans (hitch angle 61 deg)");
    const auto& y=event["history"].back()["yard"];
    EXPECT_NEAR(y["hitch_deg"].get<double>(),28.65,.01);          // 0.5 rad
    EXPECT_NEAR(y["planned_hitch_deg"].get<double>(),14.32,.01);  // 0.25 rad
    EXPECT_EQ(y["plan_id"],8);EXPECT_EQ(y["point"],120);EXPECT_EQ(y["direction"],-1);EXPECT_EQ(y["phase"],"drive");
    EXPECT_DOUBLE_EQ(y["want_steer"].get<double>(),-.8);
    EXPECT_TRUE(y["lateral_m"].is_null());
    EXPECT_NE(log.summary("yard_failed","").find("yard plan 8 follow/drive (replans 0), hitch 28.6 deg (plan 14.3)"),std::string::npos)<<log.summary("yard_failed","");
    log.start(25);   // the next session keeps 10 s again
    for(int i=0;i<=300;++i) {DisengageSample s;s.t=i*.1;log.sample(s);}
    EXPECT_NEAR(log.history().back().t-log.history().front().t,10,1e-9);
    EXPECT_FALSE(nlohmann::json(log.event("x",""))["history"].front().contains("yard"));
}
