// The rig model and the ACC for a truck other than the reference one: the Volvo FH6 8x4 of ETS2 1.62.4.2
// (/ets2/sensors/config and /ets2/vehicle/boxes as the relay sent them).
#include "control/acc_mpc.hpp"
#include "control/powertrain.hpp"
#include "control/truck_rig.hpp"
#include <gtest/gtest.h>
#include <numbers>

namespace {
const auto volvo=nlohmann::json::parse(R"({"vehicle":{"truck_id":"vehicle.volvo.fh_2024","base_origin_model_m":[0,-0.004,2.104],
"powertrain":{"differential_ratio":3.08,"retarder_steps":4,"forward_ratios":[32.04,19.38,11.73,9.21,7.09,5.57,4.35,3.41,2.70,2.12,1.63,1.28,1.0,0.78]},
"wheels":[{"index":0,"position_base_m":[3.897,1,0.5],"radius_m":0.506,"steerable":true,"liftable":false},
{"index":2,"position_base_m":[1.373,1,0.5],"radius_m":0.506,"steerable":true,"liftable":true},
{"index":4,"position_base_m":[0,1,0.5],"radius_m":0.506,"steerable":false,"liftable":false},
{"index":6,"position_base_m":[-1.345,1,0.5],"radius_m":0.506,"steerable":false,"liftable":false}]}})");
}

/// @brief 볼보 FH6 8×4의 축 위치·연결점·충돌 상자로 차량 형상 계산
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-vehicle)
TEST(TruckRigTest,VolvoFromItsAxlesFifthWheelAndBox) {
    const auto boxes=control::vehicle_boxes(nlohmann::json::parse(R"({"truck":[-1.539,0.259,-3.374,1.507,3.867,4.256],"trailers":[[-1.268,0.34,-6.826,1.268,2.297,13.377]]})"));
    const auto m=control::truck_rig(control::truck_geometry(volvo),{},{},-.328,boxes.truck);
    // The turning point is midway between the two driven axles.
    EXPECT_NEAR(m.wheelbase_m,3.897+.6725,1e-6);EXPECT_NEAR(m.rear_point_behind_base_m,.6725,1e-6);
    EXPECT_NEAR(m.fifth_wheel_behind_base_m(),.328,1e-6);
    EXPECT_NEAR(m.front_m,5.478,1e-3);EXPECT_NEAR(m.rear_m,2.152,1e-3);
    ASSERT_EQ(boxes.trailers.size(),1u);
}

/// @brief 레퍼런스 스카니아는 태그축 상태별 실측 모델 유지
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-vehicle)
TEST(TruckRigTest,ReferenceTractorKeepsItsMeasuredModel) {
    const std::map<uint32_t,AxleWheel> scania{{0,{3.158,true,false}},{2,{0,false,false}},{4,{-1.295,false,true}}};
    EXPECT_TRUE(control::truck_rig({{3.158,scania}},{},{{4,1.}},NAN)==control::RigModel{});
    EXPECT_TRUE(control::truck_rig({{3.158,scania}},{},{{4,0.}},NAN)==control::RigModel::tag_axle_lowered());
}

/// @brief 정책의 조향을 다른 트럭에서도 같은 곡률로 변환
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-vehicle)
TEST(TruckRigTest,SteeringCrossesAsTheSameCurvature) {
    const auto truck=control::truck_rig(control::truck_geometry(volvo),{},{},-.328);
    const control::RigModel reference;
    EXPECT_EQ(control::same_curvature(.3,reference,reference),.3);
    // tan(d) = 4.5695 / (3.126 + 0.276 * 0.1396^2) * tan(0.1396)
    EXPECT_NEAR(control::same_curvature(.2,reference,truck),std::atan(4.5695/3.13138*std::tan(.1396))/.698,1e-4);
    EXPECT_NEAR(control::same_curvature(1.,reference,truck),1.,1e-9);
}

/// @brief 정상 원선회의 굴절각에서 트레일러 유효 축간거리 추정
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-vehicle)
TEST(TruckRigTest,TrailerWheelbaseFromASteadyCircle) {
    // On a steady circle sin(hitch) = curvature (L2 + c cos(hitch)): 10.6 m, c = -0.344 m, hitch 0.3 rad.
    const double curvature=std::sin(.3)/(10.6-.344*std::cos(.3)),v=5;
    control::TrailerWheelbase fit;
    double yaw=0;
    for(int i=0;i<600;++i,yaw+=curvature*v*.05) fit.update(i*.05,v,std::remainder(yaw,2*std::numbers::pi),std::remainder(yaw-.3,2*std::numbers::pi),-.344);
    EXPECT_NEAR(fit.value(),10.6,.01);
}

/// @brief 엔진 토크와 가속도에서 94톤 조합의 질량을 추정하고 다음 제어기에 전달
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-vehicle)
TEST(TruckRigTest,AccLearnsTheHeavyRigsMassFromTheMeasuredTorque) {
    const auto powertrain=acc_powertrain(volvo);
    ASSERT_TRUE(powertrain);
    EXPECT_EQ(powertrain->gears,14);EXPECT_EQ(powertrain->retarder_steps,4);
    // Gear 12 at 15 m/s with 2,500 Nm on the level: 94 t of truck, trailer and cargo and the engine's 4.6 kg m^2.
    const double mass=94000,v=15,g=9.81,overall=1.28*3.08/.506;
    const double accel=(.972*overall*2500-3*v*v-.0072*mass*g)/(mass+4.6*overall*overall);
    AccMpc acc;
    AccMpc::Input in;in.ego_speed_mps=v;in.ego_accel_mps2=accel;in.gear=12;in.engine_rpm=v*overall*60/(2*std::numbers::pi);
    in.pitch_rad=0;in.mass_prior_kg=80000;in.powertrain=powertrain;in.engine_torque_nm=2500;
    in.actuation_valid=true;in.throttle_applied=.8;in.brake_applied=0;in.retarder_applied=0;
    for(int i=0;i<1200;++i) acc.update(in,i*.05);
    EXPECT_NEAR(acc.output().mass_kg,mass,.03*mass);
    AccMpc next;next.keep_learnt(acc);
    next.update(in,0);
    EXPECT_NEAR(next.output().mass_kg,acc.output().mass_kg,1);
}
