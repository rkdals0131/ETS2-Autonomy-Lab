/// 검증 수준: 구성요소 시험
// drive_speed's debug record (control/drive_debug.hpp, P1-10): which cap wins with the PID and with the
// MPC, the JSON's fields (applied caps only, rounded, the leads, the lane against its file, the stop
// point), the log's held changes and words, the lead selection's nearest vehicle beside the lead, the
// PID's lead cap taken from an infinite target, the disengage log's new fields, and the record's cost.
#include "control/drive_debug.hpp"
#include "control/disengage_log.hpp"
#include "control/lead_selection.hpp"
#include <gtest/gtest.h>
#include <chrono>
#include <cstdio>
#include <random>

using namespace drive_debug;

namespace {
LanePath straight_lane(double y,double width=3.5) {
    std::vector<std::array<double,2>> xy;
    for(double x=-100;x<=600;x+=5) xy.push_back({x,y});
    return LanePath(xy,width);
}
// A full record as a session on the MPC writes it (every block filled).
Frame full_frame() {
    Frame f;
    f.t=123.456;f.sequence=98765;f.stamp_ns=1796090899055508700LL;f.axes=7;f.cruise_mps=25.27;
    f.acc=true;f.mpc=true;f.speed=21.3456;f.target=19.444;f.acc_mode=AccMpc::Cruise;
    f.caps.set(Set,25.27);f.caps.set(RoadLimit,24.31);f.caps.set(Curve,19.444);f.caps.set(Junction,8.1);f.caps.set(LimitPreview,22.2);
    f.junction_prefab="40c8c8047a4f20f4";f.junction_radius_m=25.04;f.junction_distance_m=120.3;
    f.preview_limit_mps=16.67;f.preview_s=1234.5;f.preview_distance_m=180.2;
    f.lead=LeadKind::Vehicle;f.vehicle_id=1234567;f.vehicle_gap=45.67;f.vehicle_speed=18.2;f.stop_line_gap=60.1;
    f.speed_limit_mps=22.22;
    f.lcc=true;f.steer="mpc";f.mpc_status=1;f.baseline_wheel_rad=.012345;f.wheel_rad=.011;f.on_lane=f.settled=true;
    f.merge_length_m=80;f.merge_left_m=20.5;f.wide_turn="4cd14de4 +1.25 m right";f.trailer=true;f.hitch_rad=.12;
    f.lane=true;f.path_id=32;f.revision=5;f.side=0;f.end_reason="road_end";f.start_s=100;f.progress_m=189.3;f.provider_s=289.3;
    f.distance_m=.0123;f.remaining_m=176.8;f.width_m=3.5;
    f.file_problem="Lane file belongs to another path";f.files_checked=true;f.file_path_id={0,33,34};
    f.request=1;f.waiting="a vehicle in the gap";f.planner_signal=1;
    f.stop=true;f.stop_reason=1;f.stop_prefab=0x4cd14de4d9269cbfULL;f.stop_number=1;f.stop_path_id=32;f.stop_s=400.2;f.stop_ahead_m=110.9;f.stop_line_m=111.4;f.stop_on_path=true;
    f.frame_ms=.41;f.frame_ms_max=1.234;f.debug_ms=.03;f.rig_path_ms=.87;
    return f;
}
} // namespace

/// @brief PID 제어에서는 가장 낮은 속도 상한을 제한 사유로 선택
TEST(DriveDebug,WinnerWithThePidIsTheLowestCap) {
    SpeedCaps caps;
    caps.set(Set,25);caps.set(RoadLimit,22);caps.set(Curve,18);caps.set(Lead,15);
    EXPECT_EQ(winner(caps,true,false,0,LeadKind::Vehicle),"lead");
    caps.set(StopLine,12);
    EXPECT_EQ(winner(caps,true,false,0,LeadKind::Vehicle),"stop_line");
    caps.set(LaneEnd,12);   // equal: the one applied first
    EXPECT_EQ(winner(caps,true,false,0,LeadKind::None),"lane_end");
    EXPECT_EQ(winner(caps,false,false,0,LeadKind::None),"");   // ACC off: no winner
    SpeedCaps none;
    EXPECT_EQ(none.lowest(),-1);EXPECT_EQ(winner(none,true,false,0,LeadKind::None),"");
}

/// @brief MPC 동작 모드와 선행차 종류에 따른 제한 사유 선택
TEST(DriveDebug,WinnerWithTheMpcFollowsItsMode) {
    SpeedCaps caps;
    caps.set(Set,25);caps.set(RoadLimit,22);caps.set(Curve,18);caps.set(LimitPreview,20);
    // Cruise: the lowest speed cap (leads are no speed caps for the MPC).
    EXPECT_EQ(winner(caps,true,true,AccMpc::Cruise,LeadKind::Vehicle),"curve");
    // Following a vehicle, stopping behind the lane end's or the stop point's car.
    EXPECT_EQ(winner(caps,true,true,AccMpc::Follow,LeadKind::Vehicle),"lead");
    EXPECT_EQ(winner(caps,true,true,AccMpc::Stop,LeadKind::LaneEnd),"lane_end");
    EXPECT_EQ(winner(caps,true,true,AccMpc::Hold,LeadKind::StopLine),"stop_line");
    EXPECT_EQ(winner(caps,true,true,AccMpc::Go,LeadKind::Vehicle),"lead");
    EXPECT_EQ(winner(caps,true,true,AccMpc::Emergency,LeadKind::Vehicle),"emergency");
    // Following without a lead (it went this frame): the caps.
    EXPECT_EQ(winner(caps,true,true,AccMpc::Follow,LeadKind::None),"curve");
    EXPECT_EQ(lead_kind(std::nullopt),LeadKind::None);
    EXPECT_EQ(lead_kind(lane_end_lead_id),LeadKind::LaneEnd);EXPECT_EQ(lead_kind(stop_point_lead_id),LeadKind::StopLine);
    EXPECT_EQ(lead_kind(uint64_t(42)),LeadKind::Vehicle);
}

/// @brief 우회 정지선이 기존 정지선을 대체하면 최종 ACC 간격과 원래 간격, 정지할 거리를 구분한다.
/// [구성요소 시험](../../../../docs/safety_basis.md#req-ets-port-obstacle)
TEST(DriveDebug,ZoneHoldReplacesPlannerGap) {
    Frame f;
    f.zone_hold_m=15.;f.zone_override=true;f.previous_stop_gap=36.5;f.stop_line_gap=20.;
    const auto line=to_json(f).at("speed").at("leads").at("stop_line");
    EXPECT_EQ(line.at("source"),"zone_detour");
    EXPECT_DOUBLE_EQ(line.at("gap").get<double>(),20.);
    EXPECT_DOUBLE_EQ(line.at("previous_gap").get<double>(),36.5);
    EXPECT_DOUBLE_EQ(line.at("zone_hold_m").get<double>(),15.);
}

/// @brief 현재 적용 중인 제어 사유와 수치만 기록
TEST(DriveDebug,JsonCarriesTheReasonsRoundedAndOnlyWhatApplies) {
    auto f=full_frame();
    f.winner=winner(f.caps,f.acc,f.mpc,f.acc_mode,f.lead);
    const auto text=to_json(f).dump();
    const auto j=nlohmann::json::parse(text);
    EXPECT_EQ(j["seq"],98765);EXPECT_EQ(j["armed"],true);EXPECT_DOUBLE_EQ(j["t"].get<double>(),123.46);
    EXPECT_EQ(j["stamp_ns"].get<int64_t>(),1796090899055508700LL);
    const auto& speed=j["speed"];
    EXPECT_EQ(speed["winner"],"junction");EXPECT_EQ(speed["acc_mode"],"cruise");EXPECT_EQ(speed["lead"],"lead");
    EXPECT_DOUBLE_EQ(speed["caps"]["curve"].get<double>(),19.44);
    EXPECT_EQ(speed["caps"].size(),5u);                                   // not lane_end, stop_line, lead (MPC)
    EXPECT_FALSE(speed["caps"].contains("lane_end"));
    EXPECT_EQ(speed["leads"]["vehicle"]["id"],1234567);EXPECT_DOUBLE_EQ(speed["leads"]["vehicle"]["gap"].get<double>(),45.7);
    EXPECT_DOUBLE_EQ(speed["leads"]["stop_line"]["gap"].get<double>(),60.1);EXPECT_FALSE(speed["leads"].contains("lane_end"));
    EXPECT_EQ(speed["junction"]["prefab"],"40c8c8047a4f20f4");EXPECT_DOUBLE_EQ(speed["preview"]["limit_mps"].get<double>(),16.67);
    EXPECT_EQ(j["steer"]["source"],"mpc");EXPECT_EQ(j["steer"]["mpc_status"],"mpc");EXPECT_DOUBLE_EQ(j["steer"]["baseline_wheel_rad"].get<double>(),.0123);
    EXPECT_DOUBLE_EQ(j["steer"]["merge"]["left_m"].get<double>(),20.5);EXPECT_EQ(j["steer"]["trailer"],true);
    const auto& lane=j["lane"];
    EXPECT_EQ(lane["path_id"],32);EXPECT_EQ(lane["revision"],5);EXPECT_EQ(lane["side"],"main");EXPECT_EQ(lane["end_reason"],"road_end");
    EXPECT_DOUBLE_EQ(lane["provider_s"].get<double>(),289.3);EXPECT_EQ(lane["file_problem"],"Lane file belongs to another path");
    EXPECT_TRUE(lane["files"]["left"].is_null());EXPECT_EQ(lane["files"]["main"],33);EXPECT_EQ(lane["files"]["right"],34);
    EXPECT_EQ(j["lane_change"]["waiting"],"a vehicle in the gap");EXPECT_EQ(j["lane_change"]["planner_signal"],1);
    EXPECT_EQ(j["stop"]["reason"],"traffic_light");EXPECT_EQ(j["stop"]["prefab"],"4cd14de4d9269cbf");EXPECT_EQ(j["stop"]["number"],1);
    EXPECT_DOUBLE_EQ(j["stop"]["line_m"].get<double>(),111.4);
    EXPECT_DOUBLE_EQ(j["timing"]["frame_ms_max"].get<double>(),1.234);EXPECT_DOUBLE_EQ(j["timing"]["rig_path_ms"].get<double>(),.87);
    // A full record stays small (it goes out 20 times a second): about 1.3 KB.
    EXPECT_LT(text.size(),1800u)<<text;
    std::printf("full debug record: %zu bytes\n",text.size());
    // A bare one: no lane, no stop, no lane change, nothing infinite or NaN written.
    Frame bare;bare.speed=3;bare.caps.set(Set,10);bare.lane_problem="no path_file";
    const auto b=to_json(bare);
    EXPECT_FALSE(b.contains("stop"));EXPECT_FALSE(b.contains("lane_change"));EXPECT_FALSE(b["speed"].contains("leads"));
    EXPECT_EQ(b["lane"]["in_use"],false);EXPECT_EQ(b["lane"]["problem"],"no path_file");EXPECT_FALSE(b["lane"].contains("path_id"));
    EXPECT_EQ(b["steer"]["source"],"off");EXPECT_EQ(b["speed"]["caps"].size(),1u);
    EXPECT_EQ(b.dump().find("NaN"),std::string::npos);EXPECT_EQ(b.dump().find("Infinity"),std::string::npos);
    EXPECT_FALSE(b.contains("prediction"));EXPECT_FALSE(b["speed"].contains("turn_wait_m"));
    // turn_conflicts (docs/43): the conflict cap, a junction turn's wait line given instead of the planner's
    // line, the C9-5 record.
    Frame turn;turn.acc=true;turn.caps.set(Set,10);turn.caps.set(Conflict,1);turn.turn_wait=true;turn.turn_line_m=12.34;
    turn.prediction={{"c9",1},{"plan","wait"}};
    const auto t=to_json(turn);
    EXPECT_DOUBLE_EQ(t["speed"]["caps"]["conflict"].get<double>(),1);
    EXPECT_DOUBLE_EQ(t["speed"]["turn_wait_m"].get<double>(),12.3);
    EXPECT_EQ(t["prediction"]["plan"],"wait");
}

/// @brief 대기와 종료 상태 기록 구분
TEST(DriveDebug,StandbyAndEndRecords) {
    const auto standby=standby_json(0,"lane_end","stopped at the lane end",12.34);
    EXPECT_EQ(standby["armed"],false);EXPECT_EQ(standby["cruise_mps"],0);
    EXPECT_EQ(standby["last_end"]["reason"],"lane_end");EXPECT_DOUBLE_EQ(standby["last_end"]["ago_s"].get<double>(),12.3);
    EXPECT_FALSE(standby_json(NAN,"","",NAN).contains("last_end"));
    const auto end=end_json(35.5,"driver_brake","");
    EXPECT_EQ(end["event"],"disengaged");EXPECT_EQ(end["reason"],"driver_brake");EXPECT_FALSE(end.contains("detail"));
}

/// @brief 제한 사유 유지와 긴급 제동을 동시에 기록
TEST(DriveDebug,HeldChangeSaysAWinnerThatHoldsAndAnEmergencyAtOnce) {
    HeldChange said;
    EXPECT_FALSE(said.update(0,"set"));EXPECT_FALSE(said.update(.5,"set"));
    EXPECT_TRUE(said.update(1.0,"set"));EXPECT_EQ(said.said,"set");
    EXPECT_FALSE(said.update(1.2,"set"));
    // Curve for 0.4 s, then set again: never said.
    EXPECT_FALSE(said.update(2.0,"curve"));EXPECT_FALSE(said.update(2.4,"curve"));EXPECT_FALSE(said.update(2.5,"set"));
    EXPECT_FALSE(said.update(3.4,"curve"));EXPECT_TRUE(said.update(4.4,"curve"));
    EXPECT_TRUE(said.update(4.5,"emergency",true));EXPECT_EQ(said.said,"emergency");
    said.reset();EXPECT_TRUE(said.said.empty());
}

/// @brief 속도 제한의 원인을 운전자에게 전달할 문구로 변환
TEST(DriveDebug,WinnerWords) {
    auto f=full_frame();
    f.winner="curve";EXPECT_EQ(winner_text(f),"curve 70 km/h");
    f.winner="junction";EXPECT_EQ(winner_text(f),"junction 40c8c8047a4f20f4 29 km/h");
    f.winner="lead";EXPECT_EQ(winner_text(f),"lead 1234567 46 m ahead at 66 km/h");
    f.winner="emergency";EXPECT_EQ(winner_text(f),"emergency (lead 1234567 46 m ahead at 66 km/h)");
    f.winner="lane_end";EXPECT_EQ(winner_text(f),"lane end in 177 m (path 32 revision 5, road_end)");
    f.winner="stop_line";EXPECT_EQ(winner_text(f),"stop line (traffic_light 4cd14de4d9269cbf:1) in 111 m");
    f.winner="";EXPECT_EQ(winner_text(f),"none");
}

/// @brief 가상 정지 목표와 실제 최근접 차량을 별도 추적
TEST(DriveDebug,LeadSelectionKeepsTheNearestVehicleBesideAVirtualLead) {
    auto lane=straight_lane(0);
    lane.track(-.5,0);
    const LeadView view{&lane,true,0,0,0,0,0,0};
    const std::vector<TrafficObject> actors{{1,80,0,0,20,12,2.5},{2,40,.3,0,18,4.5,1.8}};
    const LeadFollowing mpc{true,5.7,20,3.7,5,1.8,.3};
    // A stop line's car nearer than car 2 stays the lead; car 2 is still the nearest vehicle.
    const auto near=select_lead(actors,view,mpc,{25,stop_point_lead_id,10,15.7,0});
    ASSERT_TRUE(near.id && near.vehicle_id);EXPECT_EQ(*near.id,stop_point_lead_id);EXPECT_EQ(*near.vehicle_id,2u);
    EXPECT_DOUBLE_EQ(near.vehicle_gap,38.25-5.7);EXPECT_EQ(near.vehicle_speed,18);
    // Farther: car 2 is both.
    const auto far=select_lead(actors,view,mpc,{25,stop_point_lead_id,90,95.7,0});
    EXPECT_EQ(*far.id,2u);EXPECT_EQ(*far.vehicle_id,2u);EXPECT_DOUBLE_EQ(far.vehicle_gap,far.gap);
    EXPECT_FALSE(select_lead({},view,mpc,{25}).vehicle_id);
}

/// @brief 기준 속도가 무한대여도 기존 PID 추종 목표와 일치
TEST(DriveDebug,PidLeadCapFromAnInfiniteTargetGivesTheSameTarget) {
    // drive_speed now asks select_lead from an infinite target and takes the lower of it and the target so
    // far (the lead cap for the record): the same target and lead as asking from the target so far.
    std::mt19937 random(7);
    std::uniform_real_distribution<double> x(-20,300),y(-3,3),speed(0,35),target(0,30);
    auto lane=straight_lane(0);
    lane.track(-.5,0);
    const LeadView view{&lane,true,0,0,0,0,0,0};
    const LeadFollowing pid{false,0,20,3.7,5,1.3,.5};
    for(int trial=0;trial<2000;++trial) {
        std::vector<TrafficObject> actors;
        const int n=int(random()%6);
        for(int i=0;i<n;++i) actors.push_back({uint64_t(i+1),x(random),y(random),0,speed(random),4.5,1.8});
        const double so_far=target(random);
        const auto before=select_lead(actors,view,pid,{so_far});
        const auto now=select_lead(actors,view,pid,{std::numeric_limits<double>::infinity()});
        ASSERT_EQ(std::min(so_far,now.speed_target),before.speed_target);
        ASSERT_EQ(now.id,before.id);ASSERT_EQ(now.gap,before.gap);
    }
}

/// @brief 제어 해제 시점의 실제 판단 사유 보존
TEST(DriveDebug,DisengageLogKeepsTheReasons) {
    DisengageLog log("");
    log.start(25);
    for(int i=0;i<30;++i) {
        DisengageSample s;s.t=i*.1;s.speed=5-i*.15;s.lcc=1;s.lead_gap=10;
        s.limit="lane_end";s.lead_kind="lane_end";s.lane_path_id=32;s.lane_revision=5;s.lane_distance=.01;
        if(i>25) s.file_problem="Lane file belongs to another path";
        s.stop_reason=1;s.stop_ahead=40-i;
        log.sample(s);
    }
    const auto line=log.summary("lane_end","stopped at the lane end");
    EXPECT_NE(line.find("speed set by lane_end"),std::string::npos)<<line;
    EXPECT_NE(line.find("lane path 32 revision 5"),std::string::npos)<<line;
    EXPECT_NE(line.find("lane file: Lane file belongs to another path"),std::string::npos)<<line;
    EXPECT_NE(line.find("stop point traffic light 11 m ahead"),std::string::npos)<<line;
    const auto event=log.event("lane_end","stopped at the lane end");
    const auto& last=event["history"].back();
    EXPECT_EQ(last["limit"],"lane_end");EXPECT_EQ(last["lane_path_id"],32);EXPECT_EQ(last["lane_revision"],5);EXPECT_EQ(last["lane_side"],0);
    EXPECT_EQ(last["file_problem"],"Lane file belongs to another path");EXPECT_EQ(last["stop_reason"],1);EXPECT_DOUBLE_EQ(last["stop_ahead"].get<double>(),11);
    EXPECT_TRUE(event["history"].front()["file_problem"].is_null());
    // A sample without a lane: no path id or revision.
    DisengageLog bare("");bare.start(10);DisengageSample s;bare.sample(s);
    EXPECT_TRUE(bare.event("x","")["history"][0]["lane_path_id"].is_null());EXPECT_TRUE(bare.event("x","")["history"][0]["limit"].is_null());
}

/// @brief 판단 기록 생성과 쓰기의 시간 예산 확인
TEST(DriveDebug,BuildingAndWritingARecordIsCheap) {
    // The 50 Hz loop builds and writes one record every 50 ms: its cost per record.
    auto f=full_frame();
    f.winner=winner(f.caps,f.acc,f.mpc,f.acc_mode,f.lead);
    size_t bytes=0;
    constexpr int n=5000;
    const auto start=std::chrono::steady_clock::now();
    for(int i=0;i<n;++i) {f.t+=.05;f.sequence+=3;bytes+=to_json(f).dump().size();}
    const double us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count()/n;
    std::printf("debug record: %.1f us each (%zu bytes)\n",us,bytes/n);
    EXPECT_LT(us,1000.0);   // a loose bound (a debug build, a busy machine); measured ~20-40 us in Release
}
