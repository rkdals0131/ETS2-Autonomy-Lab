/// 검증 수준: 구성요소 시험
// The neural policy scene (planning/neural_scene.hpp) from a small hand-made state: every expected value below is worked
// out by hand from the inputs (the ego frame: x = (y - 50), y = -(x - 100) for the ego at (100, 50) heading north).
#include "planning/neural_scene.hpp"
#include <gtest/gtest.h>
#include <numbers>

namespace {
namespace S=planning::scene;

LanePath north(double from,double to) {
    std::vector<std::array<double,2>> xy;
    for(double y=from;y<=to+1e-9;y+=10) xy.push_back({100,y});
    return LanePath(xy,3.5);
}

struct Fixture {
    planning::Context c;
    S::Ego ego;
    Fixture() {
        c.w.lane=north(0,200);
        planning::TrafficLight light;light.s=80;light.known=true;light.state=2;light.time_remaining_s=4.2;
        c.w.lights.push_back(light);
        planning::Junction j;j.s=90;j.s_end=110;j.turn_deg=45;j.prefab_uid=7;
        c.w.junctions.push_back(j);
        planning::Conflict k;k.s=100;k.prefab_uid=7;k.own_priority=1;
        planning::ConflictFlow a;a.priority=2;planning::ConflictFlow b;b.priority=3;k.others={a,b};
        c.w.conflicts.push_back(k);
        planning::RouteGoal goal;goal.goal={100,300};goal.polyline={{100,0},{100,300}};
        c.w.route_goal=goal;
        ego.t=12.0;ego.x=100;ego.y=50;ego.yaw=std::numbers::pi/2;ego.v=8.004;ego.set_speed=13.9;ego.speed_limit=NAN;
        ego.trailer_c_m=.5;ego.trailer_l2_m=7.8;ego.trailer_length_m=13.6;
    }
    nlohmann::json build(const std::vector<S::Lane>& lanes,const std::vector<S::Object>& objects,const S::Past& past={}) {
        S::Settings s;s.route_behind_m=4;s.route_ahead_m=10;s.past_match_s=.06;
        return S::build(c,ego,*c.w.lane,50,50,55.2,lanes,objects,past,s);
    }
};
} // namespace

/// @brief 녹색 접근 때 황색 구간 안의 통과와 정지 가능 속도가 겹치게 한다. 남은 시간은 사용하지 않는다. [REQ-ETS-STOP]
TEST(NeuralScene,PrepareForAnAmberChangeWithoutTheCountdown) {
    Fixture f;
    auto& light=f.c.w.lights.front();
    light.s=55.2+54.3;light.state=planning::signal_state::green;light.amber_s=3.;
    f.c.w.semaphores_age_s=0;f.c.signals=true;f.ego.v=61.45/3.6;
    const auto initial=f.build({},{});
    const auto& ego=initial.at("ego");
    ASSERT_TRUE(ego.contains("green_approach"));
    const auto& guard=ego.at("green_approach");
    const double v=guard.at("speed_mps"),d=guard.at("clear_m");
    EXPECT_LT(v,f.ego.v);
    EXPECT_GT(v,0.);
    EXPECT_LE(stop_line_decel_after_reaction(v,d,2.,.6),3.2+1e-6);
    EXPECT_LE(d+2.,v*light.amber_s);
    light.time_remaining_s=.01;
    EXPECT_EQ(f.build({},{}).at("ego").at("green_approach"),guard);
    light.s=55.2+5.;
    EXPECT_FALSE(f.build({},{}).at("ego").contains("green_approach"));
    light.s=55.2+54.3;light.amber_s=NAN;
    EXPECT_FALSE(f.build({},{}).at("ego").contains("green_approach"));
}

/// @brief 관측 범위 밖의 저속 구역도 시작 거리와 속도를 전하고, 제한속도 목록에는 넣지 않음
TEST(NeuralScene,ALowSpeedZonePastTheReachIsAnnounced) {
    Fixture f;
    f.c.zone_settings.speed_mps=30/3.6;f.c.zone_settings.approach_decel_mps2=.44;
    f.c.zones.spans={{planning::ZoneKind::barrier,355.2,555.2,"toll"}};
    const auto scene=f.build({},{});
    const auto& zone=scene.at("ego").at("zone_approach");
    EXPECT_NEAR(zone.at("distance_m").get<double>(),300,1e-9);
    EXPECT_NEAR(zone.at("speed_mps").get<double>(),8.333,1e-9);
    EXPECT_NEAR(zone.at("deceleration_mps2").get<double>(),.44,1e-9);
    EXPECT_TRUE(scene.at("speed_limits").empty());
    f.c.zones.spans={{planning::ZoneKind::barrier,20,120,"toll"}};
    EXPECT_FALSE(f.build({},{}).at("ego").contains("zone_approach"));
}

/// @brief 마지막 트레일러까지 장면과 경로에 포함
TEST(NeuralScene,RearmostTrailerIsInTheSceneAndOnTheRoute) {
    Fixture f;
    f.ego.trailer_l2_m=7;f.ego.trailer_length_m=8;f.ego.second_hitch=-.25;
    f.ego.lead={.5,7,-1,9,1.25,{1.5,9.3,.7}};
    f.ego.tail={1.5,8,1.5,12,1.25};
    const auto scene=f.build({},{});
    const auto& t=scene["ego"]["trailer"];
    EXPECT_DOUBLE_EQ(t["front_m"].get<double>(),-1.);
    EXPECT_DOUBLE_EQ(t["chassis"]["half_width_m"].get<double>(),.7);
    EXPECT_DOUBLE_EQ(t["second"]["hitch"].get<double>(),-.25);
    // Rear bumper at 0.5 + 7 + 1.5 + 12 metres behind the drive axle.
    EXPECT_LE(scene["route"][0][0].get<double>(),-21.);
}

/// @brief 자차 속도와 도로 규칙을 변환하고, 교차로 대기 시간에 따른 신경망 입력을 유지한다.
TEST(NeuralScene,EgoRouteAndRules) {
    Fixture f;
    const auto scene=f.build({},{});
    EXPECT_EQ(scene.at("v"),2);
    EXPECT_DOUBLE_EQ(scene.at("t").get<double>(),12.0);
    EXPECT_DOUBLE_EQ(scene.at("ego").at("v").get<double>(),8.0);
    EXPECT_DOUBLE_EQ(scene.at("ego").at("speed_limit").get<double>(),-1.0);
    EXPECT_DOUBLE_EQ(scene.at("ego").at("trailer").at("l2_m").get<double>(),7.8);
    EXPECT_EQ(scene.at("ego").at("lane_change").at("state"),"none");
    // Route: d = -4, -2, ..., 10 from s 50: eight points on the ego's x axis.
    const auto& route=scene.at("route");
    ASSERT_EQ(route.size(),8u);
    EXPECT_NEAR(route.front()[0].get<double>(),-4,1e-9);EXPECT_NEAR(route.front()[1].get<double>(),0,1e-9);
    EXPECT_NEAR(route.back()[0].get<double>(),10,1e-9);
    // No stop in force.
    EXPECT_EQ(scene.at("stop").at("reason"),0);EXPECT_DOUBLE_EQ(scene.at("stop").at("distance_m").get<double>(),-1.0);
    // The light at s 80 from the front bumper at 55.2: 24.8 m, state 2, 4.2 s.
    ASSERT_EQ(scene.at("lights").size(),1u);
    EXPECT_NEAR(scene.at("lights")[0][0].get<double>(),24.8,1e-9);
    EXPECT_EQ(scene.at("lights")[0][1],2);
    EXPECT_NEAR(scene.at("lights")[0][2].get<double>(),4.2,1e-9);
    // The junction 40 m from the drive axle, turning left; its conflict 50 m ahead at (50, 0), priorities 1 and 3.
    ASSERT_EQ(scene.at("junctions").size(),1u);
    const auto& j=scene.at("junctions")[0];
    EXPECT_NEAR(j.at("d_m").get<double>(),40,1e-9);EXPECT_EQ(j.at("turn"),"left");
    ASSERT_EQ(j.at("conflicts").size(),1u);
    EXPECT_NEAR(j.at("conflicts")[0][0].get<double>(),50,1e-9);
    EXPECT_NEAR(j.at("conflicts")[0][1].get<double>(),50,1e-9);EXPECT_NEAR(j.at("conflicts")[0][2].get<double>(),0,1e-9);
    EXPECT_EQ(j.at("conflicts")[0][3],1);EXPECT_EQ(j.at("conflicts")[0][4],3);
    // The goal: 250 m of route left, 250 m straight ahead.
    EXPECT_NEAR(scene.at("goal").at("d_m").get<double>(),250,1e-9);
    EXPECT_NEAR(scene.at("goal").at("x").get<double>(),250,1e-9);EXPECT_NEAR(scene.at("goal").at("y").get<double>(),0,1e-9);
    EXPECT_EQ(scene.at("teacher").at("want_side"),0);EXPECT_EQ(scene.at("teacher").at("yield_wait"),false);
    EXPECT_DOUBLE_EQ(scene.at("yield_courtesy").at("decel_mps2").get<double>(),1);
    f.c.junction_wait={1,55.2,7,0};
    f.c.wait_since=0;
    f.c.w.t=10;
    const auto waiting=f.build({},{});
    EXPECT_TRUE(waiting.at("teacher").at("yield_wait").get<bool>());
    EXPECT_DOUBLE_EQ(waiting.at("yield_courtesy").at("decel_mps2").get<double>(),1.5);
    f.c.w.t=20;
    EXPECT_DOUBLE_EQ(f.build({},{}).at("yield_courtesy").at("decel_mps2").get<double>(),2);
}

/// @brief 고속도로 합류를 교차 충돌 지점에서 제외
TEST(NeuralScene,MotorwayMergeIsNoConflictPoint) {
    // The recorded motorway merge of prefab 55b1108c1b270001: a merge zone of radius 43.2 m on a path straight
    // through, no turn signal span. The tree's yield passes it (JunctionYield.MotorwayMergesAreNotStops), so the
    // scene has no conflict point there; a crossing at the same place, and a short merge, stay.
    Fixture f;
    auto& j=f.c.w.junctions[0];j.turn_deg=0;
    auto& k=f.c.w.conflicts[0];k.kind="merge";k.radius_m=43.2;
    EXPECT_TRUE(f.build({},{}).at("junctions")[0].at("conflicts").empty());
    k.kind="cross";
    EXPECT_EQ(f.build({},{}).at("junctions")[0].at("conflicts").size(),1u);
    k.kind="merge";k.radius_m=6;
    EXPECT_EQ(f.build({},{}).at("junctions")[0].at("conflicts").size(),1u);
}

/// @brief 차량별 현재 위치와 과거 관측 정렬
TEST(NeuralScene,ObjectsAndTheirPast) {
    Fixture f;
    // A car 3 m right of the route 20 m ahead (x 97 is right of a truck heading north), one 150 m away.
    std::vector<TrafficObject> traffic{{11,97,70,std::numbers::pi/2,5.006,4.5,1.8},{12,100,200,0,0,12,2.5}};
    traffic[0].blinker_state=2;
    const auto objects=S::traffic_objects(traffic);
    ASSERT_EQ(objects.size(),2u);
    EXPECT_EQ(objects[0].kind,0);EXPECT_EQ(objects[1].kind,1);EXPECT_EQ(objects[0].a,0);
    S::Past past;
    past.push_back({11.47,{{11,97,67.5,std::numbers::pi/2,5}}});
    past.push_back({11.2,{{11,97,66,std::numbers::pi/2,5}}});   // not within 0.06 s of 11.5 or 11.0
    const auto scene=f.build({},objects,past);
    ASSERT_EQ(scene.at("objects").size(),1u);
    const auto& o=scene.at("objects")[0];
    EXPECT_EQ(scene.at("blinker_state").at("11"),2);
    EXPECT_NEAR(o[0].get<double>(),20,1e-9);EXPECT_NEAR(o[1].get<double>(),3,1e-9);EXPECT_NEAR(o[2].get<double>(),0,1e-9);
    EXPECT_NEAR(o[3].get<double>(),5.01,1e-9);EXPECT_EQ(o[7],0);EXPECT_EQ(o[8],11);
    const auto& seen=scene.at("objects_past").at("11");
    ASSERT_EQ(seen.size(),1u);
    EXPECT_NEAR(seen[0][0].get<double>(),-.5,1e-9);EXPECT_NEAR(seen[0][1].get<double>(),17.5,1e-9);EXPECT_NEAR(seen[0][2].get<double>(),3,1e-9);
}

/// @brief 다른 높이의 도로 위 차량 제외
TEST(NeuralScene,ObjectsOnAnotherLevelLeftOut) {
    Fixture f;
    f.ego.z=0;f.ego.grade=0;
    // Boxes 20 m ahead: centre 9.0 and height 3.0 (underside 7.5, an overpass), centre 1.75 and height 1.5
    // (underside 1.0); one without heights.
    std::vector<TrafficObject> traffic{{21,100,70,std::numbers::pi/2,10,4.5,1.8,9.0,3.0},{22,99,70,std::numbers::pi/2,10,4.5,1.8,1.75,1.5},
                                       {23,98,70,std::numbers::pi/2,10,4.5,1.8}};
    const auto objects=S::traffic_objects(traffic);
    EXPECT_DOUBLE_EQ(objects[0].z,7.5);EXPECT_DOUBLE_EQ(objects[1].z,1.0);EXPECT_TRUE(std::isnan(objects[2].z));
    S::Past past;
    past.push_back({11.5,{{21,100,65,std::numbers::pi/2,10},{22,99,65,std::numbers::pi/2,10}}});
    const auto scene=f.build({},objects,past);
    ASSERT_EQ(scene.at("objects").size(),2u);
    EXPECT_EQ(scene.at("objects")[0][8],22);EXPECT_EQ(scene.at("objects")[1][8],23);
    EXPECT_FALSE(scene.at("objects_past").contains("21"));
    EXPECT_TRUE(scene.at("objects_past").contains("22"));
}

/// @brief 도로 경사를 반영해 다른 층의 차량 구별
TEST(NeuralScene,OtherLevelAlongTheGrade) {
    Fixture f;
    // A 5 % climb (tan grade 0.05) from road height 0: the road 100 m ahead is at 5.0 m.
    f.ego.z=0;f.ego.grade=std::atan(.05);
    S::Object on;on.x=100;on.y=150;on.yaw=std::numbers::pi/2;on.length=4.5;on.width=1.8;on.id=31;on.z=5.0;
    S::Object below=on;below.id=32;below.z=0.0;   // 5 m under the road there
    S::Object behind=on;behind.id=33;behind.y=10;behind.z=-1.5;   // 40 m behind: the road at -2.0
    const auto scene=S::build(f.c,f.ego,*f.c.w.lane,50,50,55.2,{},{on,below,behind},{},S::policy_settings());
    ASSERT_EQ(scene.at("objects").size(),2u);
    EXPECT_EQ(scene.at("objects")[0][8],31);EXPECT_EQ(scene.at("objects")[1][8],33);
}

/// @brief 경로 길이가 짧을 때 정책이 참조할 수 있는 범위 계산
TEST(NeuralScene,PolicyReachRouteLine) {
    Fixture f;
    // The policies' reach: from 20 m behind to 260 m ahead on a 400 m lane, from s 50.
    f.c.w.lane=north(0,400);
    const auto s=S::policy_settings();
    EXPECT_GE(s.route_ahead_m,260);EXPECT_GE(s.lane_radius_m,220);EXPECT_GE(s.object_radius_m,200);EXPECT_GE(s.curve_ahead_m,350);
    // A mapped road continuing to the last observed station must not acquire
    // a false stopping boundary 40 m before the route horizon.
    S::Lane road;road.id="main";road.width_m=4.5;road.pts={{100,50},{100,270},{100,310}};
    const auto scene=S::build(f.c,f.ego,*f.c.w.lane,50,50,55.2,{road},{},{},s);
    ASSERT_FALSE(scene.at("lanes").empty());
    EXPECT_NEAR(scene.at("lanes")[0].at("pts").back()[0].get<double>(),260,1e-9);
    ASSERT_FALSE(scene.at("route").empty());
    EXPECT_NEAR(scene.at("route").front()[0].get<double>(),-20,1e-9);EXPECT_NEAR(scene.at("route").back()[0].get<double>(),260,1e-9);
    // The lane ends 150 m ahead: the line stops there (86 points).
    f.c.w.lane=north(0,200);
    const auto short_lane=S::build(f.c,f.ego,*f.c.w.lane,50,50,55.2,{},{},{},s);
    ASSERT_EQ(short_lane.at("route").size(),86u);
    EXPECT_NEAR(short_lane.at("route").back()[0].get<double>(),150,1e-9);
}

namespace {
void nulls(const nlohmann::json& j,const std::string& path,std::vector<std::string>& out) {
    if(j.is_null()) out.push_back(path);
    else if(j.is_object()) for(const auto& [k,v]:j.items()) nulls(v,path+"."+k,out);
    else if(j.is_array()) for(size_t i=0;i<j.size();++i) nulls(j[i],path+"["+std::to_string(i)+"]",out);
}
} // namespace

/// @brief 속도나 조향각이 NaN이나 무한대일 때 주행 장면에 0으로 기록
TEST(NeuralScene,NoNullFromNonFiniteInputs) {
    Fixture f;
    // The vehicle state as the relay sends it with the game paused: speed, acceleration and yaw rate NaN.
    f.ego.v=NAN;f.ego.a=NAN;f.ego.yaw_rate=NAN;f.ego.hitch=NAN;f.ego.steer=INFINITY;f.ego.set_speed=NAN;
    f.ego.trailer_c_m=NAN;f.ego.z=NAN;
    planning::TrafficLight light;light.s=NAN;light.known=true;
    f.c.w.lights.push_back(light);
    planning::Conflict k;k.s=NAN;k.prefab_uid=7;f.c.w.conflicts.push_back(k);
    S::Object a;a.x=100;a.y=60;a.yaw=std::numbers::pi/2;a.v=NAN;a.length=4.5;a.width=1.8;a.id=41;
    S::Object b=a;b.id=42;b.v=5;b.a=NAN;
    S::Lane lane;lane.id="l";lane.width_m=NAN;lane.pts={{100,40},{100,60}};
    const auto scene=f.build({lane},{a,b});
    std::vector<std::string> found;
    nulls(scene,"",found);
    // Only the fields whose contract allows null: a lane's rel.
    EXPECT_EQ(found,std::vector<std::string>{".lanes[0].rel"});
    EXPECT_DOUBLE_EQ(scene.at("ego").at("v").get<double>(),0.0);
    EXPECT_DOUBLE_EQ(scene.at("ego").at("steer").get<double>(),0.0);
    EXPECT_DOUBLE_EQ(scene.at("ego").at("set_speed").get<double>(),0.0);
    // The light without an s and the object without a speed are left out; the conflict too.
    EXPECT_EQ(scene.at("lights").size(),1u);
    ASSERT_EQ(scene.at("objects").size(),1u);
    EXPECT_EQ(scene.at("objects")[0][8],42);EXPECT_DOUBLE_EQ(scene.at("objects")[0][6].get<double>(),0.0);
    EXPECT_EQ(scene.at("junctions")[0].at("conflicts").size(),1u);
}

/// @brief 경로 끝 너머의 곡선 정보 전달
TEST(NeuralScene,CurvesPastTheRouteLine) {
    Fixture f;
    // North to y 300, a right turn of radius 50 m through 90 degrees (s 300-378.5), east on; 1 m points. From s 50
    // the arc is 250-328.5 m ahead: rows every 5 m with |curvature| 1/50, its curve speed sqrt(2 / 0.02) = 10 m/s.
    std::vector<std::array<double,2>> xy;
    for(int y=0;y<=300;++y) xy.push_back({100,double(y)});
    for(int i=1;i<=78;++i) {const double a=i/50.0;xy.push_back({150-50*std::cos(a),300+50*std::sin(a)});}
    for(int x=150;x<=450;++x) xy.push_back({double(x),350});
    f.c.w.lane=LanePath(xy,3.5);
    f.ego.rule.curve_lateral_mps2=2;
    const auto rows=S::build(f.c,f.ego,*f.c.w.lane,50,50,55.2,{},{},{},S::policy_settings()).at("curves");
    int inside=0;
    for(const auto& r:rows) {
        const double d=r[0].get<double>(),k=r[1].get<double>();
        EXPECT_GE(d,245);EXPECT_LE(d,335);
        EXPECT_NEAR(std::fmod(d,5),0,1e-9);
        if(d>=260 && d<=320) {EXPECT_NEAR(k,.02,.001);++inside;}
    }
    EXPECT_EQ(inside,13);
    // At 9 m/s the style permits the bend, but the policy needs the 8.66 m/s cap.
    f.ego.set_speed=9;
    EXPECT_TRUE(f.build({},{}).at("curves").empty());
    EXPECT_FALSE(S::build(f.c,f.ego,*f.c.w.lane,50,50,55.2,{},{},{},S::policy_settings()).at("curves").empty());
    f.ego.rule.curve_lateral_mps2=NAN;
    const auto every=S::build(f.c,f.ego,*f.c.w.lane,50,50,55.2,{},{},{},S::policy_settings()).at("curves");
    EXPECT_GT(every.size(),rows.size());
    for(const auto& r:every) {EXPECT_GE(r[0].get<double>(),240);EXPECT_LE(r[0].get<double>(),340);}
}

/// @brief 일정한 커브에서 차가 조금씩 움직여도 전달한 경로의 방향 변화가 흔들리지 않는다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-curve)
TEST(NeuralScene,RouteKeepsTheCurvatureOfABend) {
    Fixture f;
    // Radius 220 m, the bend in which the curve speed moved between 19.0 and 21.5 m/s.
    std::vector<std::array<double,2>> xy;
    for(int i=0;i<=300;++i) {const double a=i/220.0;xy.push_back({100+220*(1-std::cos(a)),220*std::sin(a)});}
    f.c.w.lane=LanePath(xy,3.5);
    for(int step=0;step<20;++step) {
        const double s=50+.4*step;
        const auto at=f.c.w.lane->at(s);
        f.ego.x=at.x;f.ego.y=at.y;f.ego.yaw=std::numbers::pi/2-s/220;
        const auto route=S::build(f.c,f.ego,*f.c.w.lane,s,s,s+5.2,{},{},{},S::policy_settings()).at("route");
        const auto heading=[&](size_t i) {
            return std::atan2(route[i+1][1].get<double>()-route[i][1].get<double>(),route[i+1][0].get<double>()-route[i][0].get<double>());
        };
        for(size_t i=0;i+7<route.size();++i) EXPECT_NEAR((heading(i)-heading(i+5))/10,1/220.0,5e-5)<<step<<' '<<i;
    }
}

/// @brief 다음 출구까지 필요한 차로 수와 이동 마감 거리를 보존한다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-trajectory)
TEST(NeuralScene,ExitBeyondNeighbour) {
    Fixture f;
    auto& w=f.c.w;
    w.path_s=10;
    w.route={{180,{2,3},0,150}};
    nlohmann::json data;
    S::exit_requirement(data,w);
    EXPECT_EQ(data["exit_need"]["delta"],2);
    EXPECT_EQ(data["exit_need"]["distance_m"],140);
    w.route={{180,{0},3,150}};
    S::exit_requirement(data,w);
    EXPECT_EQ(data["exit_need"]["delta"],-3);
}

/// @brief 경로 시작점 뒤로도 같은 도로의 차로 폭을 관측한다. 주행 기준선과 정지선의 원점은 유지한다. [REQ-ETS-TRAJECTORY]
TEST(NeuralScene,RearLaneAfterPathReset) {
    nlohmann::json file={{"frame_id","world"},{"lane_width_m",4.5},{"start_s",0.},
                         {"points",{{0.,0.},{40.,0.}}},{"rear_points",{{-15.,.4},{-6.,.1}}}};
    const auto lane=LanePath::of_data(file);
    const auto road=S::lane_file_pieces(lane,{},"l",-1,true);
    ASSERT_FALSE(road.empty());
    EXPECT_DOUBLE_EQ(road.front().pts.front()[0],-15.);
    EXPECT_DOUBLE_EQ(road.front().pts.front()[1],.4);
    EXPECT_NEAR(lane.project(3.4,0.).s,3.4,1e-6);
    file.erase("rear_points");
    EXPECT_DOUBLE_EQ(S::lane_file_pieces(LanePath::of_data(file),{},"l",-1,true).front().pts.front()[0],0.);
}

/// 하노버 고속도로에서 18 km/h 앞차를 만난 곳은 출구 1,680 m 앞이다. 왼쪽 차로는 그 출구로 나가지 못하지만
/// 추월하고 돌아올 거리가 남아 있으므로 경로에 든다. 출구가 가까우면 들지 않는다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-trajectory)
TEST(NeuralScene,LaneThatMissesAFarExitStaysOnTheRoute) {
    Fixture f;
    auto left=*f.c.w.lane;
    f.c.w.speed=16;f.c.w.set_speed=25;
    const double here=left.start_s+left.project(f.c.w.x,f.c.w.y).s;
    left.route_needs={{here+1680,{1},0}};
    EXPECT_DOUBLE_EQ(S::on_route_until(f.c.w,left,{}),here+1680);
    // 출구까지 두 차로를 건너야 하면 1,500 m부터 옮기기 시작하므로 추월할 20초(500 m)가 남지 않는다.
    left.route_needs={{here+1680,{2},0}};
    EXPECT_EQ(S::on_route_until(f.c.w,left,{}),-INFINITY);
    left.route_needs={{here+800,{1},0}};
    EXPECT_EQ(S::on_route_until(f.c.w,left,{}),-INFINITY);
}

/// @brief 교차로 경계에서 차로 선분 분할
TEST(NeuralScene,LaneFilePiecesSplitAtJunctions) {
    Fixture f;
    // The lane 0-200 m with a junction span 90-110: road 0-90, junction 90-110, road 110-200, cut at the span's ends.
    const auto pieces=S::lane_file_pieces(*f.c.w.lane,f.c.w.junctions,"f",0,true);
    ASSERT_EQ(pieces.size(),3u);
    EXPECT_FALSE(pieces[0].junction);EXPECT_TRUE(pieces[1].junction);EXPECT_FALSE(pieces[2].junction);
    EXPECT_EQ(pieces[0].pts.size(),46u);EXPECT_NEAR(pieces[0].pts.back()[1],90,1e-9);
    EXPECT_NEAR(pieces[1].pts.front()[1],90,1e-9);EXPECT_NEAR(pieces[1].pts.back()[1],110,1e-9);EXPECT_EQ(pieces[1].pts.size(),11u);
    EXPECT_NEAR(pieces[2].pts.front()[1],110,1e-9);EXPECT_NEAR(pieces[2].pts.back()[1],200,1e-9);EXPECT_EQ(pieces[2].pts.size(),46u);
    EXPECT_EQ(pieces[1].id,"f:0:1");EXPECT_EQ(*pieces[2].rel,0);EXPECT_TRUE(pieces[2].on_route);
    // In the scene: points within 80 m of the ego only (y -30..130), the junction piece kind "junction".
    const auto scene=f.build(pieces,{});
    ASSERT_EQ(scene.at("lanes").size(),3u);
    EXPECT_EQ(scene.at("lanes")[1].at("kind"),"junction");
    EXPECT_EQ(scene.at("lanes")[2].at("pts").size(),11u);   // y 110..130
    EXPECT_NEAR(scene.at("lanes")[0].at("width_m").get<double>(),3.5,1e-9);
    // A span off the 2 m samples, 91-109.3: its ends are points of both pieces beside them (the prefab curves of the
    // junction end there), the samples 92..108 inside.
    auto junctions=f.c.w.junctions;
    junctions[0].s=91;junctions[0].s_end=109.3;
    const auto off=S::lane_file_pieces(*f.c.w.lane,junctions,"f",0,true);
    ASSERT_EQ(off.size(),3u);
    EXPECT_EQ(off[0].pts.size(),47u);EXPECT_NEAR(off[0].pts.back()[1],91,1e-9);
    EXPECT_EQ(off[1].pts.size(),11u);EXPECT_NEAR(off[1].pts.front()[1],91,1e-9);EXPECT_NEAR(off[1].pts[1][1],92,1e-9);
    EXPECT_NEAR(off[1].pts.back()[1],109.3,1e-9);
    EXPECT_EQ(off[2].pts.size(),47u);EXPECT_NEAR(off[2].pts.front()[1],109.3,1e-9);EXPECT_NEAR(off[2].pts[1][1],110,1e-9);
}

/// @brief 지도 파일의 교차로 곡선과 폭 복원
TEST(NeuralScene,SceneFileJunctionCurves) {
    const auto scene=nlohmann::json::parse(R"({"lines":[{"kind":"edge","points":[[0,0,0],[1,0,0]]},
        {"kind":"junction","s0":0,"points":[[0,0,0],[2,0,0],[4,1,0]],"prefab":"4ba1","curve":3},{"kind":"junction","points":[[0,0,0]]}]})");
    const auto lanes=S::scene_file_lanes(scene,3.2);
    ASSERT_EQ(lanes.size(),1u);
    EXPECT_EQ(lanes[0].id,"j:4ba1:3");EXPECT_TRUE(lanes[0].junction);EXPECT_FALSE(lanes[0].rel);EXPECT_EQ(lanes[0].pts.size(),3u);
    EXPECT_DOUBLE_EQ(lanes[0].width_m,3.2);
}

// The near grid field (apps/learn/sim_world/near.py's contract): obstacle cells put into the local map through
// 0.25 m world-aligned frames; block corners, sizes, origins, bit numbers and base64 strings worked out by hand.
namespace {
constexpr double kCell=.25;
// Hits on world cell (i, j): each adds 1 to its evidence, an obstacle from 1.5.
void hit(perception::LocalObstacleMap& map,long long i,long long j,int hits,double ego_x,double ego_y) {
    const std::vector<std::int8_t> one{perception::kCellObstacle};
    perception::GridFrame f;f.nx=1;f.ny=1;f.cell=kCell;f.origin_x=double(i)*kCell;f.origin_y=double(j)*kCell;f.cells=one;f.ego_x=ego_x;f.ego_y=ego_y;
    for(int k=0;k<hits;++k) map.integrate(f,0);
}
std::vector<uint8_t> unbase64(const std::string& text) {
    const std::string digits="ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::vector<uint8_t> out;uint32_t acc=0;int n=0;
    for(const char ch:text) {
        if(ch=='=') break;
        acc=acc<<6|uint32_t(digits.find(ch));n+=6;
        if(n>=8) {n-=8;out.push_back(uint8_t(acc>>n&0xFF));}
    }
    return out;
}
std::vector<long long> set_bits(const std::vector<uint8_t>& bytes) {
    std::vector<long long> out;
    for(size_t b=0;b<bytes.size();++b) for(int k=0;k<8;++k) if(bytes[b]&(0x80>>k)) out.push_back((long long)(b*8)+k);
    return out;
}
} // namespace

/// @brief 작은 점유 격자 비트와 Base64 표현 대조
TEST(NeuralNear,SmallBlockBitsAndBase64) {
    // Ego (1, 2) heading +x, window x -0.9..-0.1, y -1.9..-1.6: world x 0.1..0.9, y 0.1..0.4, cells i 0..3, j 0..1.
    perception::LocalObstacleMap map;
    S::Ego ego;ego.x=1;ego.y=2;ego.yaw=0;
    hit(map,1,0,2,1,2);   // bit 0 * 4 + 1 = 1
    hit(map,2,1,2,1,2);   // bit 1 * 4 + 2 = 6
    hit(map,3,0,1,1,2);   // evidence 1: not an obstacle
    hit(map,4,0,2,1,2);   // i 4: outside the block
    S::NearSettings s;s.x_min=-.9;s.x_max=-.1;s.y_min=-1.9;s.y_max=-1.6;
    const auto grid=S::near_field(map,0,ego,s);
    EXPECT_EQ(grid.at("nx").get<int>(),4);EXPECT_EQ(grid.at("ny").get<int>(),2);
    EXPECT_DOUBLE_EQ(grid.at("cell").get<double>(),.25);
    // The corner (0, 0) less the ego: (-1, -2); no turn.
    EXPECT_DOUBLE_EQ(grid.at("x").get<double>(),-1.0);EXPECT_DOUBLE_EQ(grid.at("y").get<double>(),-2.0);
    EXPECT_DOUBLE_EQ(grid.at("yaw").get<double>(),0.0);
    // Bits 1 and 6 of one byte: 0100 0010 = 0x42, base64 "Qg==".
    EXPECT_EQ(grid.at("bits").get<std::string>(),"Qg==");
}

/// @brief 회전한 자차 기준으로 근접 격자 영역 배치
TEST(NeuralNear,TurnedEgoDefaultWindow) {
    // Ego (100.1, 50.1) with cos yaw 0.8, sin yaw 0.6. The window's corners (u, v) -> (100.1 + 0.8 u - 0.6 v,
    // 50.1 + 0.6 u + 0.8 v): (-15, -20) (100.1, 25.1), (50, -20) (152.1, 64.1), (-15, 20) (76.1, 57.1), (50, 20)
    // (128.1, 96.1). Cells i 304..608 (nx 305), j 100..384 (ny 285).
    perception::LocalObstacleMap map;
    S::Ego ego;ego.x=100.1;ego.y=50.1;ego.yaw=std::atan2(.6,.8);
    hit(map,432,224,2,ego.x,ego.y);   // world (108.1, 56.1), ego (10, 0): block (128, 124), bit 124 * 305 + 128 = 37948
    hit(map,240,200,2,ego.x,ego.y);   // world (60, 50): left of the block
    const auto grid=S::near_field(map,0,ego,{});
    const int nx=grid.at("nx").get<int>(),ny=grid.at("ny").get<int>();
    EXPECT_EQ(nx,305);EXPECT_EQ(ny,285);
    // The corner (76, 25) less the ego, (-24.1, -25.1), turned by -yaw: (-24.1 * 0.8 - 25.1 * 0.6, 24.1 * 0.6 - 25.1 * 0.8).
    const double x0=grid.at("x").get<double>(),y0=grid.at("y").get<double>(),yaw=grid.at("yaw").get<double>();
    EXPECT_NEAR(x0,-34.34,1e-9);EXPECT_NEAR(y0,-5.62,1e-9);EXPECT_NEAR(yaw,-.643501,1e-9);
    const auto text=grid.at("bits").get<std::string>();
    EXPECT_EQ(text.size(),14488u);   // ceil(305 * 285 / 8) = 10866 bytes, 3622 groups of 3
    const auto bytes=unbase64(text);
    ASSERT_EQ(bytes.size(),10866u);
    EXPECT_EQ(bytes[4743],0x08);     // 37948 = 8 * 4743 + 4
    ASSERT_EQ(set_bits(bytes),std::vector<long long>{37948});
    // The contract's cell centre (x, y) + R(yaw) ((i + 0.5) cell, (j + 0.5) cell) of that bit: the cell's world
    // centre (108.125, 56.125) in the ego frame, (10.035, 0.005).
    const long long k=37948,i=k%nx,j=k/nx;
    const double gu=(double(i)+.5)*kCell,gv=(double(j)+.5)*kCell;
    EXPECT_NEAR(x0+gu*std::cos(yaw)-gv*std::sin(yaw),10.035,1e-3);
    EXPECT_NEAR(y0+gu*std::sin(yaw)+gv*std::cos(yaw),.005,1e-3);
}

/// @brief 유효 시간 안의 근접 격자만 사용
TEST(NeuralNear,OnlyWithAFreshGrid) {
    perception::LocalObstacleMap map;
    S::Ego ego;ego.x=100.1;ego.y=50.1;
    hit(map,432,224,2,ego.x,ego.y);
    EXPECT_FALSE(S::near_if_fresh(map,0,1.5,ego));
    EXPECT_FALSE(S::near_if_fresh(map,0,INFINITY,ego));
    const auto grid=S::near_if_fresh(map,0,.2,ego);
    ASSERT_TRUE(grid);
    EXPECT_EQ(*grid,S::near_field(map,0,ego));
}

// The lever command (planning::lever_command, shared by the planner's neural drive and sim_city's trajectory policy):
// the neural policy's lever in place of the tree's lane change; the tree's junction turn signal while the neural policy keeps its lane; the
// tree's lane change while drive_speed moves over.
/// @brief 실제 제어와 관찰 전용 및 비활성 상태에서 제어 주체 구분
TEST(NeuralLever,SourceInDriveAgainstShadowAndOff) {
    using B=planning::LeverBy;
    const auto is=[](planning::LeverCommand c,int command,B by) {return c.command==command && c.by==by;};
    // Shadow and off (no planner lever): the tree's command, whoever's it is.
    EXPECT_TRUE(is(planning::lever_command(-1,std::nullopt,false),-1,B::Tree));
    EXPECT_TRUE(is(planning::lever_command(2,std::nullopt,false),2,B::Junction));
    EXPECT_TRUE(is(planning::lever_command(0,std::nullopt,false),0,B::None));
    // Drive: the neural policy's side, also over the tree's other side or a junction's turn signal.
    EXPECT_TRUE(is(planning::lever_command(0,-1,false),-1,B::Neural));
    EXPECT_TRUE(is(planning::lever_command(1,-1,false),-1,B::Neural));
    EXPECT_TRUE(is(planning::lever_command(-2,1,false),1,B::Neural));
    // The neural policy keeps its lane: the tree's lane change is dropped, its junction turn signal stays.
    EXPECT_TRUE(is(planning::lever_command(-1,0,false),0,B::None));
    EXPECT_TRUE(is(planning::lever_command(-2,0,false),-2,B::Junction));
    // drive_speed moving over: the tree's lane change stays on until done. The 2026-12-10 02:57:07.918 planner log
    // ("Lever: 0 by none; the tree's command 1, the neural policy's lever 0 (branch lane/go, drive)") was 0.8 s into the change.
    EXPECT_TRUE(is(planning::lever_command(1,0,true),1,B::Tree));
    EXPECT_TRUE(is(planning::lever_command(-1,1,true),-1,B::Tree));
    // The state machine holds a second lane change to the same side until the lever is off: the tree's 0 goes out.
    // sim_city sd-koln l0 seed 16000 with the neural policy driving held "another lane to the right is needed: turn signal off
    // first" from 10.1 s to 96.4 s while the neural policy's lever stayed 1.
    EXPECT_TRUE(is(planning::lever_command(0,1,false,true),0,B::None));
    EXPECT_TRUE(is(planning::lever_command(2,1,false,true),2,B::Junction));
    EXPECT_TRUE(is(planning::lever_command(0,1,true),1,B::Neural));
    EXPECT_TRUE(is(planning::lever_command(2,0,true),2,B::Junction));
    // The Context: the tree idle with turn_blinkers off commands 0; the neural policy's lever is what goes out.
    planning::Context c;
    EXPECT_TRUE(is(planning::published_lever(c),0,B::None));
    c.planner_lever=1;
    EXPECT_TRUE(is(planning::published_lever(c),1,B::Neural));
    c.turn_blinkers=true;c.junction_side=-1;c.planner_lever=0;
    EXPECT_TRUE(is(planning::published_lever(c),-2,B::Junction));
    c.planner_lever.reset();
    EXPECT_TRUE(is(planning::published_lever(c),-2,B::Junction));
}

/// 2026-12-24 02:34:49 고속도로 왼쪽 차로에서 정책이 차로를 유지하는 동안 규칙의 우측 복귀가 취소됐다.
/// 우측 복귀만 규칙의 점등이 나가고, 정책이 고른 방향과 경로에 따른 변경은 정책을 따른다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-trajectory)
TEST(NeuralLever,ReturnToTheRightLaneStaysWithTheTree) {
    using B=planning::LeverBy;
    const auto lever=[](const char* reason,std::optional<int> policy) {
        planning::Context c;
        planning::LaneChangeFsm::Input in{};
        in.wanted=true;in.side=1;in.target_lane=true;
        c.fsm.update(in);
        c.active_reason=reason;c.planner_lever=policy;
        const auto out=planning::published_lever(c);
        return std::pair{out.command,out.by};
    };
    EXPECT_EQ(lever("keep right",0),(std::pair{1,B::Tree}));
    EXPECT_EQ(lever("keep right",-1),(std::pair{-1,B::Neural}));
    EXPECT_EQ(lever("route",0),(std::pair{0,B::None}));
}
