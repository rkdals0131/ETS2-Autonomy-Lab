/// 검증 수준: 단위 시험
#include "control/make_room.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <vector>

namespace {

using control::MakeRoom;
using control::MakeRoomCall;

// The truck drove along +x from 0 to 40 m (points every 0.5 m, so the trail's s equals x) and stands there.
MakeRoom driven(double to_x=40) {
    MakeRoom r;
    for(int i=0;i<=int(std::lround(to_x*2));++i) r.record(i*.5,0,0,0,5);
    return r;
}
TrafficObject car(std::uint64_t id,double x,double y,double speed=0) {return {id,x,y,0,speed,4.5,2.0};}

// Decisions every 0.1 s from t0 to t1 with the truck standing at x and vehicle 7 standing ahead in its turn.
control::MakeRoomDecision wait(MakeRoom& r,double t0,double t1,double x,const std::vector<TrafficObject>& extra={},const std::string& plan="blocked") {
    std::vector<TrafficObject> actors{car(7,x+20,3)};
    actors.insert(actors.end(),extra.begin(),extra.end());
    control::MakeRoomDecision d;
    for(int k=0;t0+k*.1<=t1+1e-9;++k) {
        d=r.decide(t0+k*.1,x,0,0,0,0,plan,false,7,"turn A",actors);
        if(d.call!=MakeRoomCall::None) return d;
    }
    return d;
}

/// 두 차량이 정지한 지 5초가 되면 후진 경로 생성
/// [단위 시험](../../../../docs/requirements.md#req-ets-make-room)
TEST(MakeRoom,ReversesAfterBothStoodFiveSeconds) {
    auto r=driven();
    EXPECT_EQ(wait(r,0,4.9,40).call,MakeRoomCall::None);
    const auto d=wait(r,5.0,5.0,40);
    ASSERT_EQ(d.call,MakeRoomCall::Reverse);
    EXPECT_NEAR(d.step_m,8.0,1e-9);
    EXPECT_TRUE(control::validate(d.reverse).empty());
    EXPECT_NEAR(d.reverse.points.front().x_m,40,1e-9);
    EXPECT_NEAR(d.reverse.points.back().x_m,32,1e-9);
    EXPECT_EQ(d.reverse.points.back().v_mps,0);
    for(const auto& p:d.reverse.points) EXPECT_EQ(p.direction,-1);
}

/// 통과 중이거나 회전 구역 밖에서 기다리면 후진하지 않음
/// [단위 시험](../../../../docs/requirements.md#req-ets-make-room)
TEST(MakeRoom,NotForAGoOrAWaitOutsideTheSpace) {
    auto r=driven();
    EXPECT_EQ(wait(r,0,20,40,{},"go").call,MakeRoomCall::None);
    EXPECT_EQ(wait(r,20,40,40,{},"wait").call,MakeRoomCall::None);
}

/// 뒤차가 있을 때 후진 거리 단축
/// [단위 시험](../../../../docs/requirements.md#req-ets-make-room)
TEST(MakeRoom,ShorterForAVehicleBehind) {
    // A car centred at x 12 reaches back to x 14.25; the body (12.6 m behind base_link) must stay 4 m clear of
    // the trail point within 1.9 m of it (x 16.0): the reverse may end at 16.0 + 4 + 12.6 = 32.6, on the trail
    // at 33.0, 7.0 m back.
    auto r=driven();
    const auto d=wait(r,0,6,40,{car(9,12,0)});
    ASSERT_EQ(d.call,MakeRoomCall::Reverse);
    EXPECT_NEAR(d.step_m,7.0,1e-9);
    EXPECT_NEAR(d.reverse.points.back().x_m,33.0,1e-9);
}

/// 바로 뒤에 차량이 있으면 후진 중단
/// [단위 시험](../../../../docs/requirements.md#req-ets-make-room)
TEST(MakeRoom,StuckWithAVehicleRightBehind) {
    auto r=driven();
    const auto d=wait(r,0,6,40,{car(9,20,0)});
    ASSERT_EQ(d.call,MakeRoomCall::Stuck);
    EXPECT_NE(d.text.find("vehicle 9 behind"),std::string::npos);
    EXPECT_EQ(wait(r,6.1,12,40,{car(9,20,0)}).call,MakeRoomCall::None);   // said once
}

/// 한 회전에서 누적 후진 거리 16 m 제한
/// [단위 시험](../../../../docs/requirements.md#req-ets-make-room)
TEST(MakeRoom,AtMostSixteenMetresAtOneTurn) {
    auto r=driven();
    ASSERT_EQ(wait(r,0,6,40).call,MakeRoomCall::Reverse);
    r.finished(32,0);
    ASSERT_EQ(wait(r,10,16,32).call,MakeRoomCall::Reverse);
    r.finished(24,0);
    const auto d=wait(r,20,26,24);
    ASSERT_EQ(d.call,MakeRoomCall::Stuck);
    EXPECT_NE(d.text.find("16.0"),std::string::npos);
}

/// 후진 중 뒤에서 접근하는 차량 식별
/// [단위 시험](../../../../docs/requirements.md#req-ets-make-room)
TEST(MakeRoom,AVehicleComingUpBehindWhileReversing) {
    auto r=driven();
    ASSERT_EQ(wait(r,0,6,40).call,MakeRoomCall::Reverse);
    EXPECT_EQ(r.behind_now(38,0,{car(9,5,0)}),0u);
    // At x 38 the rest of the way back ends with the body's rear at 32 - 12.6 = 19.4, 2 m beyond: 17.4.
    EXPECT_EQ(r.behind_now(38,0,{car(9,14,0)}),9u);
}

/// 지나온 경로가 짧으면 후진 금지
/// [단위 시험](../../../../docs/requirements.md#req-ets-make-room)
TEST(MakeRoom,NoDrivenPathNoReverse) {
    auto r=driven(10);
    const auto d=wait(r,0,6,10);
    ASSERT_EQ(d.call,MakeRoomCall::Stuck);
}

} // namespace
