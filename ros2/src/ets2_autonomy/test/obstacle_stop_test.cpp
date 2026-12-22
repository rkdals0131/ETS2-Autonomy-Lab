/// 검증 수준: 구성요소 시험
// The obstacle stop (planning/obstacle_stop.hpp) over the LiDAR's blocked distance as recorded on
// the 2026-12-07 drive (bag 20261207-145353-a583db94, logs 20261207-144712): the obstacle the truck
// hit at a port entrance, the returns on the motorway that never were an obstacle, and the stop's
// place against drive_speed's stop line (control/stop_point.hpp); the 21:35 drive's seven false stops
// replayed through the occupancy (perception/occupancy.hpp) and the low-speed zones; the driver's throttle.
#include "control/defaults.hpp"
#include "control/stop_point.hpp"
#include "perception/occupancy.hpp"
#include "planning/behavior.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <optional>
#include <string>
#include <vector>

using planning::ObstacleStopDecision;

namespace {
// A straight lane along x from 0 to 1200 m at y; its local arc length is x.
LanePath lane_at(double y,long long path_id=111,double start_s=0) {
    std::vector<std::array<double,2>> xy;
    for(double x=0;x<=1200;x+=5) xy.push_back({x,y});
    LanePath lane(xy,4.5);lane.path_id=path_id;lane.start_s=start_s;
    return lane;
}
// The truck on lane_at(0) at path_s with drive_speed's front bumper 5.3 m ahead (the occupancy
// node's default and the crash's geometry: contact after 35.8 m from a 41 m reading).
struct Tracker {
    planning::World w;
    planning::ObstacleStopSettings settings;
    ObstacleStopDecision d;
    Tracker() {w.lane=lane_at(0);w.gap_front_m=5.3;}
    const ObstacleStopDecision& tick(double t,double path_s,double blocked,double speed=0) {
        w.t=t;w.path_s=path_s;w.x=path_s;w.blocked_m=blocked;w.speed=speed;
        d=planning::obstacle_stop(w,settings,d);
        return d;
    }
};
constexpr double clear=INFINITY;
// One recorded planner tick: time (s), path_s and the blocked distance (NaN: the decision words had
// none, the lane clear).
struct Logged {double t,path_s,blocked;};
} // namespace

// 15:08:00.137 "Path blocked at 65 m" with the planner's path_s 474.11 (15:08:00.2), continuously to
// 15:08:05.135 "Path clear"; 15:08:05.334 "Path blocked at 41 m" with path_s 497.88 (15:08:05.4) to the
// crash at path_s 533.44 (15:08:13.7). Between the logged path_s the truck goes at a steady speed.
/// @brief 항만 충돌 기록의 장애물 위치보다 앞에 정지 목표 생성
TEST(ObstacleStop,TheCrashAtThePortEntranceBecomesAStopBeforeIt) {
    Tracker r;
    const double first=474.11+65,second=497.88+41;      // 539.11 and 538.88: one thing standing there
    const double rate=(497.88-474.11)/5.2;
    std::optional<double> confirmed_at;
    for(int k=0;k<=52;++k) {
        const double t=k*.1,path_s=474.11+rate*t;
        const double blocked=t<5-1e-9?first-path_s:t<5.2-1e-9?clear:second-path_s;
        const auto& d=r.tick(t,path_s,blocked,4.6);
        if(t<1-1e-9) {EXPECT_FALSE(d.stop) << t;continue;}
        if(!confirmed_at) confirmed_at=t;
        EXPECT_TRUE(d.stop) << "the 0.2 s clear at 5.0 s must not release it: " << t;
    }
    EXPECT_DOUBLE_EQ(*confirmed_at,1.0);
    // The line 3 m before the nearest first point seen (the 41 m reading's 538.88).
    EXPECT_NEAR(r.d.obstacle_s,second,1e-9);
    EXPECT_NEAR(r.d.s,second-3,1e-9);
    // drive_speed's place for the front bumper: its stop_margin_m before the line, the MPC's virtual
    // lead put so. From the reference point at path_s 497.88: the line 38.0 m ahead.
    const double margin=DrivingParameters{}.stop_margin_m;
    const double line_ahead=r.d.s-497.88;
    const auto lead=stop_line_lead(line_ahead,5.3,margin);
    const double bumper_stops_at=lead.ahead-acc_standstill_gap_m;   // from the reference point at 497.88
    EXPECT_LE(bumper_stops_at,41-4.9);                              // the bumper 5 m short of the 41 m obstacle
    EXPECT_LE(4.04*4.04/(2*(bumper_stops_at-5.3)),.3);             // 4.04 m/s then: 0.26 m/s^2 by hand
    // Held to the contact (path_s 533.44: the bumper 0.14 m short of 538.88), the obstacle in front.
    for(int k=53;k*.1<=13.6;++k) {
        const double t=k*.1,path_s=std::min(533.44,497.88+(533.44-497.88)*(t-5.2)/8.4);
        EXPECT_TRUE(r.tick(t,path_s,second-path_s,4.45).stop) << t;
    }
}

/// @brief 한 번의 빈 관측을 무시하고 2초간 장애물이 없을 때 해제
TEST(ObstacleStop,HoldsThroughOneClearTickAndEndsAfterTwoSecondsClear) {
    Tracker r;
    for(int k=0;k<=10;++k) r.tick(k*.1,500,40);
    ASSERT_TRUE(r.d.stop);
    EXPECT_TRUE(r.tick(11*.1,500,clear).stop);
    EXPECT_TRUE(r.tick(12*.1,500,40).stop);
    for(int k=13;k<=31;++k) EXPECT_TRUE(r.tick(k*.1,500,clear).stop) << k;   // 1.3 .. 3.1 s: 1.8 s clear
    EXPECT_TRUE(r.tick(32*.1,500,clear).stop);                                  // 1.9 s
    const auto& d=r.tick(33*.1,500,clear);                                      // 2.0 s
    EXPECT_FALSE(d.stop);
    EXPECT_EQ(d.ended,"the lane clear for 2.0 s");
}

/// @brief 관측이 끊기면 장애물 확인 시간을 다시 계산
TEST(ObstacleStop,ATickWithoutTheObstacleRestartsTheConfirmation) {
    Tracker r;
    for(int k=0;k<=9;++k) EXPECT_FALSE(r.tick(k*.1,500,40).stop);   // 0.9 s
    EXPECT_FALSE(r.tick(10*.1,500,clear).stop);
    for(int k=11;k<=20;++k) EXPECT_FALSE(r.tick(k*.1,500,40).stop) << k;
    EXPECT_TRUE(r.tick(21*.1,500,40).stop);                           // 1.0 s since 1.1 s
}

// Without LiDAR (NaN) the stop holds for unknown_s, and a tick without LiDAR restarts the clear count.
/// @brief 라이다 입력이 끊긴 뒤 3초간 정지 유지
TEST(ObstacleStop,WithoutLiDARItHoldsThreeSeconds) {
    Tracker r;
    for(int k=0;k<=10;++k) r.tick(k*.1,500,40);
    ASSERT_TRUE(r.d.stop);
    for(int k=11;k<=39;++k) EXPECT_TRUE(r.tick(k*.1,500,NAN).stop) << k;   // 2.9 s after the last LiDAR tick at 1.0 s
    const auto& d=r.tick(40*.1,500,NAN);
    EXPECT_FALSE(d.stop);
    EXPECT_EQ(d.ended,"no LiDAR for 3.0 s");

    Tracker q;
    for(int k=0;k<=10;++k) q.tick(k*.1,500,40);
    for(int k=11;k<=25;++k) q.tick(k*.1,500,clear);                         // 1.5 s clear (1.1 .. 2.5)
    q.tick(26*.1,500,NAN);                                                    // the count restarts
    for(int k=27;k<=46;++k) EXPECT_TRUE(q.tick(k*.1,500,clear).stop) << k;  // 1.9 s clear (2.7 .. 4.6)
    EXPECT_FALSE(q.tick(47*.1,500,clear).stop);
}

// The motorway at 24 m/s (15:00-15:02): "Path blocked" 70-100 m ahead for 0.1-1.4 s that the truck
// drove through. Per tick, from the planner's decision words ("obstacle on the lane N m ahead", the
// whole range within its distance to stop at that speed) and path_s from its debug record.
/// @brief 고속도로 반사점을 정지 장애물로 처리하지 않음
TEST(ObstacleStop,MotorwayReturnsAreNoStop) {
    const std::vector<std::vector<Logged>> runs={
        // 15:00:35.944 - 15:00:37.437: 1.3 s on every tick, keeping its distance (the place moves 16 m/s).
        {{0,1539.82,NAN},{.093,1542.25,90},{.218,1544.68,88},{.298,1546.7,78},{.391,1549.13,80},{.502,1551.97,80},{.595,1554.4,86},
         {.703,1557.24,86},{.797,1559.27,81},{.889,1561.3,78},{.998,1564.54,90},{1.091,1566.57,88},{1.199,1569.0,88},{1.304,1571.43,82},
         {1.399,1573.87,79},{1.493,1576.3,NAN}},
        // 15:00:30.136 - 15:00:32.442: standing near s 1503-1515 but coming and going.
        {{0,1401.47,NAN},{.11,1404.28,99},{.203,1406.69,97},{.31,1409.1,NAN},{.404,1411.1,92},{.512,1413.51,98},{.608,1415.92,88},
         {.699,1417.12,94},{.818,1419.93,NAN},{.903,1421.94,NAN},{1.012,1424.35,NAN},{1.104,1426.76,78},{1.199,1428.37,NAN},
         {1.309,1431.59,NAN},{1.403,1434.0,78},{1.511,1436.81,78},{1.607,1438.42,NAN},{1.7,1441.24,NAN},{1.82,1443.65,NAN},
         {1.903,1446.06,NAN},{1.999,1448.48,NAN},{2.105,1450.89,NAN},{2.198,1452.91,72},{2.306,1455.32,NAN}},
        // 15:01:37.040 - 15:01:37.550: standing at s 3108 for four ticks.
        {{0,3014.13,NAN},{.094,3016.55,92},{.202,3018.97,89},{.294,3021.8,86},{.402,3024.22,84},{.51,3026.24,NAN}},
    };
    for(size_t i=0;i<runs.size();++i) {
        Tracker r;
        for(const auto& l:runs[i]) {
            const auto& d=r.tick(l.t,l.path_s,std::isnan(l.blocked)?clear:l.blocked,24.3);
            EXPECT_FALSE(d.stop) << "run " << i << " at " << l.t;
        }
    }
}

// 14:56:40.066 "Path blocked at 0 m" for 0.89 s at 4.4 m/s: nothing ahead of the front bumper.
/// @brief 앞범퍼 뒤에 있는 물체를 전방 장애물에서 제외
TEST(ObstacleStop,BlockedBehindTheFrontBumperIsNoObstacleAhead) {
    Tracker r;
    for(int k=0;k<=30;++k) EXPECT_FALSE(r.tick(k*.1,500+.44*k,0,4.4).stop) << k;
}

// 12-13 01:43:32. A confirmed point at s=72.9 and a nearer one at 56.4
// used to keep the nearer line in force even after driving well beyond it.
/// @brief 서로 다른 장애물의 정지 유지 시간을 구분
TEST(ObstacleStop,SeparateObstaclesCannotKeepEachOthersLineInForce) {
    Tracker r;
    for(int k=0;k<=10;++k) r.tick(k*.1,44,72.9-44);
    ASSERT_TRUE(r.d.acts);
    EXPECT_NEAR(r.tick(1.1,44,56.4-44).s,53.4,1e-6);
    // One clear scan still holds a stop. While it holds the nearer line,
    // the original, farther obstacle is independently reconfirmed.
    ASSERT_TRUE(r.tick(1.2,44,clear).stop);
    for(int k=13;k<=32;++k) r.tick(k*.1,44,72.9-44);
    ASSERT_TRUE(r.d.acts);
    EXPECT_NEAR(r.d.s,69.9,1e-6);
    r.tick(3.3,44,56.4-44);
    EXPECT_FALSE(r.tick(3.4,56,clear).stop);
}

/// @brief 경로 갱신 후 기존 장애물 위치의 유효성 판단
TEST(ObstacleStop,ALaneFileChangeKeepsItsPlaceOrDropsIt) {
    Tracker r;
    for(int k=0;k<=10;++k) r.tick(k*.1,500,40);
    ASSERT_TRUE(r.d.stop);
    EXPECT_NEAR(r.d.s,537,1e-9);
    // The same road in another file: its local s = x, provider s 2000 + x.
    r.w.lane=lane_at(0,112,2000);
    EXPECT_TRUE(r.tick(11*.1,2500,40).stop);
    EXPECT_NEAR(r.d.s,2537,1e-6);
    // A file 10 m beside the obstacle: not on that lane.
    r.w.lane=lane_at(10,113,0);
    const auto& d=r.tick(12*.1,500,clear);
    EXPECT_FALSE(d.stop);
    EXPECT_EQ(d.ended,"the obstacle is not on the new lane");
}

// What the planner publishes: the obstacle's line as reason 6 on the followed path, the nearer of it
// and the other stops; with obstacle_stop off, shown only. The lane inside a company yard's area (a
// low-speed zone).
/// @brief 장애물 정지 목표와 행동 트리의 사유 일치
TEST(ObstacleStop,StopPointAndTreeWords) {
    planning::Context c;
    BT::BehaviorTreeFactory factory;
    planning::register_nodes(factory,c);
    auto tree=factory.createTreeFromFile(ETS2_BEHAVIOR_TREE);
    c.yards={planning::YardArea{{-10,-50,1300,50},"test yard"}};
    c.obstacles=true;c.w.lane=lane_at(0);c.w.gap_front_m=5.3;c.w.acc=c.w.lcc=true;c.w.set_speed=11.1;
    const auto tick=[&](double t,double path_s,double blocked,double speed) {
        c.w.t=t;c.w.path_s=path_s;c.w.x=path_s;c.w.blocked_m=blocked;c.w.speed=speed;
        c.begin();tree.tickOnce();c.end();return c.decision;
    };
    // 41 m ahead at 4.04 m/s: no emergency yet (35.7 m from the bumper, 4.04 + 2.0 + 8 m to stop).
    for(int k=0;k<10;++k) EXPECT_EQ(tick(k*.1,497.88,41,4.04),"keep lane") << k;
    EXPECT_EQ(tick(10*.1,497.88,41,4.04),"keep lane; obstacle: stop");
    auto point=planning::stop_output(c);
    ASSERT_TRUE(point);
    EXPECT_EQ(point->reason,stop_reason::obstacle);EXPECT_EQ(point->path_id,111u);
    EXPECT_NEAR(point->s,497.88+41-3,1e-9);
    EXPECT_TRUE(point->other_path_id.empty());
    // 14 m (15:08:11.89 "emergency: obstacle on the lane 14 m ahead" at 4.42 m/s): 8.7 m from the bumper.
    EXPECT_EQ(tick(11*.1,524.88,14,4.42),"emergency: obstacle on the lane");
    // Slower, the distance to stop shrinks below the obstacle's: the words stay.
    EXPECT_EQ(tick(12*.1,524.88,14,0),"emergency: obstacle on the lane");
    c.obstacles=false;
    EXPECT_EQ(tick(13*.1,524.88,14,0),"emergency: obstacle on the lane [shown only]");
    EXPECT_FALSE(planning::stop_output(c).has_value());   // every stop kind off
}

// ---- The 21:35 drive's seven false stops (bag 20261207-213520-df755633) and the 15:08 port entrance.
namespace {
// A fixture of test/data/obstacle-<case>: the LiDAR returns of the second before the stop started (int16 cm
// from the ego pose, the truck's own returns already removed), the ego pose, trailer yaw, speed, the lane
// ahead and the GT boxes, relative to the ego pose's x, y.
struct Case {
    double x=0,y=0,z=0,yaw=0,trailer_yaw=NAN,speed=0;
    std::vector<perception::Point> points;
    std::vector<std::array<double,2>> path;
    std::vector<perception::Box> boxes;
};
Case load_case(const std::string& name) {
    Case c;
    std::ifstream meta(std::string(ETS2_TEST_DATA)+"/obstacle-"+name+".json");
    const auto j=nlohmann::json::parse(meta);
    c.yaw=j.at("ego")[3].get<double>();c.trailer_yaw=j.at("trailer_yaw").get<double>();c.speed=j.at("speed_mps").get<double>();
    for(const auto& p:j.at("path")) c.path.push_back({p[0].get<double>(),p[1].get<double>()});
    for(const auto& b:j.at("gt_boxes")) c.boxes.push_back({b[0].get<double>(),b[1].get<double>(),b[2].get<double>(),b[3].get<double>(),b[4].get<double>()});
    std::ifstream pts(std::string(ETS2_TEST_DATA)+"/obstacle-"+name+".pts",std::ios::binary);
    int16_t q[3];
    while(pts.read(reinterpret_cast<char*>(q),sizeof q)) c.points.push_back({q[0]/100.0,q[1]/100.0,q[2]/100.0});
    EXPECT_EQ(c.points.size(),j.at("points").get<size_t>()) << name;
    return c;
}
perception::Result analyze_case(const Case& c) {
    const control::RigModel rig;
    const auto body=perception::sweep(c.path,0,0,c.yaw,c.trailer_yaw,rig);
    return perception::analyze(c.points,0,0,c.yaw,c.boxes,{},body,rig.front_m);
}
} // namespace

// What the occupancy node now reports for each false stop, against an independent computation from the same
// fixture (numpy: the same ground, the columns standing below 1.2 m, the swept body + 0.15 m): the overhanging branches (F, G's canopy over the lane: lowest returns 3.65-4.2 m) and the
// roadside trees beside the swept body (C, D, E: 0.2-0.5 m outside it, passed at 0.68-1.74 m) are gone. Left:
// the sign the followed lane's curve passes 0.8 m from (A: the rig really passed it at 0.09 m inside its own
// footprint while the driver steered 1.5 m off the lane), the pole 1.34 m beside the lane (B: 0.1 m from the
// swept body), and the low plants on the lane the truck drove through (G: 0.3-1.1 m high). The old band
// (+-1.6 m of the lane centre, up to 4.2 m) had all seven.
/// @brief 기존 오정지 사례를 차체 통과 영역과 기둥 위치로 재평가
TEST(ObstacleStop,TheFalseStopsAgainstTheSweptBodyAndTheColumns) {
    const std::vector<std::pair<std::string,double>> expected={
        {"A",63.66},{"B",18.66},{"C",INFINITY},{"D",INFINITY},{"E",INFINITY},{"F",INFINITY},{"G",16.66}};
    for(const auto& [name,blocked]:expected) {
        const auto c=load_case(name);
        const auto r=analyze_case(c);
        if(std::isinf(blocked)) EXPECT_TRUE(std::isinf(r.blocked_m)) << name << " " << r.blocked_m;
        else EXPECT_NEAR(r.blocked_m,blocked,.01) << name;
    }
    // The overhanging branches are overhead, not counted: F's over the lane and G's canopy.
    EXPECT_GT(analyze_case(load_case("F")).overhead.size(),2000u);
}

// The same seven through the obstacle stop: none is in a low-speed zone (the planner had no barrier, the route's
// end was 722 m on at 21:53:50, the nearest company yard 188 m from A and more from the others), and C (45.8
// km/h) and F (40.8) were above 30 km/h. The stop acts at any speed and outside the zones, false stops
// included: one still made is shown only when its line is out of reach.
/// @brief 도달 가능한 정지선에서 실제 제어 요청이 나오는지 확인
TEST(ObstacleStop,TheFalseStopsActWhereverTheLineIsReachable) {
    for(const std::string name:{"A","B","C","D","E","F","G"}) {
        const auto c=load_case(name);
        const double blocked=analyze_case(c).blocked_m;
        planning::Context ctx;
        ctx.obstacles=true;
        std::vector<std::array<double,2>> xy(c.path.begin(),c.path.end());
        ctx.w.lane=LanePath(xy,3.5);ctx.w.lane->path_id=1;ctx.w.gap_front_m=4.658;ctx.w.speed=c.speed;
        for(int k=0;k<=30;++k) {
            ctx.w.t=k*.1;ctx.w.path_s=ctx.w.lane->project(0,0).s;ctx.w.blocked_m=blocked;
            ctx.zones=planning::zone_map(ctx.w,ctx.yards,ctx.zone_settings);
            ctx.obstacle_stop=planning::obstacle_stop(ctx.w,ctx.obstacle_settings,ctx.obstacle_stop,ctx.zones);
            if(ctx.obstacle_stop.stop) EXPECT_TRUE(ctx.obstacle_acts() || ctx.obstacle_stop.shown_why.rfind("needs ",0)==0) << name << " " << ctx.obstacle_stop.shown_why;
            EXPECT_EQ(ctx.stop_in_force().reason==stop_reason::obstacle,ctx.obstacle_acts()) << name;
        }
        EXPECT_EQ(ctx.obstacle_stop.stop,std::isfinite(blocked)) << name;
    }
}

namespace {
// The 15:08 port entrance (test/data/obstacle-port.json): the lane drive_speed had and the GT poses every 0.1 s
// from 15:08:00.0 (t -5.4) to the contact (t 8.3), relative to the pose at 15:08:05.4 (t 0), where the
// planner's path_s was 497.88; the gate's stop at provider s 571.2 (planner.log 15:07:49 "barrier at
// s=571.2"). The object is in no recording (no LiDAR then): at the contact the front bumper was at provider
// s 538.1 (path_s 533.44 + 4.658) on the lane (0.01 m off it), so here it is a column 1 m deep from 538.1 and
// 1.2 m wide, 0.3-1.5 m high (it stopped the truck at its bumper), offset across the lane by `lateral`, on
// flat road. Returns: per tick the decision.
struct Port {
    LanePath lane{std::vector<std::array<double,2>>{{0,0},{1,0}},3.5};
    struct Pose {double t,x,y,yaw,trailer_yaw,speed;};
    std::vector<Pose> poses;
    double start_s=0;
    Port() {
        std::ifstream in(std::string(ETS2_TEST_DATA)+"/obstacle-port.json");
        const auto j=nlohmann::json::parse(in);
        std::vector<std::array<double,2>> xy;
        for(const auto& p:j.at("lane")) xy.push_back({p[0].get<double>(),p[1].get<double>()});
        lane=LanePath(xy,3.5);lane.path_id=5;
        for(const auto& p:j.at("poses")) poses.push_back({p[0].get<double>(),p[1].get<double>(),p[2].get<double>(),p[3].get<double>(),p[4].get<double>(),p[5].get<double>()});
        lane.start_s=start_s=497.88-lane.project(0,0).s;
    }
    std::vector<perception::Point> scene(double lateral) const {
        std::vector<perception::Point> out;
        for(double s=start_s+5;s<=start_s+lane.points.back().s;s+=.5) {
            const auto p=lane.at(s-start_s);const double h=lane.heading(s-start_s),nx=-std::sin(h),ny=std::cos(h);
            for(double d=-8;d<=8;d+=.5) out.push_back({p.x+d*nx,p.y+d*ny,0});
            if(s>=538.1 && s<=539.1)
                for(double d=-.6;d<=.6;d+=.2) for(double z=.3;z<=1.5;z+=.2) out.push_back({p.x+(lateral+d)*nx,p.y+(lateral+d)*ny,z});
        }
        return out;
    }
    // The truck along its recorded poses with the LiDAR seeing the column, the gate's zone: the obstacle stop.
    std::vector<planning::ObstacleStopDecision> run(double lateral,double until_t=8.3) const {
        const auto points=scene(lateral);
        const control::RigModel rig;
        planning::World w;w.lane=lane;w.gap_front_m=rig.front_m;
        planning::Barrier gate;gate.s=571.2;gate.gate=true;w.barriers={gate};
        const auto zones=planning::zone_map(w,{},{});
        planning::ObstacleStopSettings settings;
        planning::ObstacleStopDecision d;
        std::vector<planning::ObstacleStopDecision> out;
        for(const auto& p:poses) {
            if(p.t>until_t+1e-9) break;
            std::vector<std::array<double,2>> path;
            const double s0=lane.project(p.x,p.y).s;
            for(double s=s0;s<=std::min(s0+120,lane.points.back().s);s+=1) {const auto q=lane.at(s);path.push_back({q.x,q.y});}
            const auto body=perception::sweep(path,p.x,p.y,p.yaw,p.trailer_yaw,rig);
            const auto own=perception::rig_boxes(p.x,p.y,p.yaw,p.trailer_yaw,rig);
            std::vector<perception::Box> own_boxes{own.tractor};if(own.trailer) own_boxes.push_back(*own.trailer);
            const auto r=perception::analyze(points,p.x,p.y,p.yaw,{},own_boxes,body,rig.front_m);
            w.t=p.t;w.x=p.x;w.y=p.y;w.speed=p.speed;w.path_s=start_s+s0;w.blocked_m=r.blocked_m;
            d=planning::obstacle_stop(w,settings,d,zones);
            out.push_back(d);
        }
        return out;
    }
};
} // namespace

// The true case: the stop starts 1 s after the truck first sees the column (15:08:00.0 + 1 s), acts (the gate's
// zone: the column 32 m before the gate's line; 19 km/h), and its line keeps the front bumper short of it.
/// 항만 입구 기둥 앞에 목표 정지 위치 설정
/// [통합 시험](../../../../docs/safety_basis.md#req-ets-port-obstacle)
TEST(ObstacleStop,ThePortEntranceObjectStopsTheTruckBeforeIt) {
    const Port port;
    const auto ticks=port.run(0);
    std::optional<size_t> started;
    for(size_t i=0;i<ticks.size();++i) if(ticks[i].stop && !started) started=i;
    ASSERT_TRUE(started);
    EXPECT_NEAR(port.poses[*started].t,-5.4+1,.05);
    const auto& d=ticks[*started];
    EXPECT_TRUE(d.acts) << d.shown_why;
    EXPECT_EQ(d.zone,"gate");
    // The body meets the column's near face (538.1) with its margin when the bumper is 0.15 m short of it, at
    // the first 1 m station that does: the place within 537.95 .. 538.95.
    EXPECT_GE(d.obstacle_s,538.1-.15-1e-6);EXPECT_LE(d.obstacle_s,538.1-.15+1+1e-6);
    // Held to the contact, the line 3 m before the place: drive_speed's bumper stop (its stop_margin_m before the
    // line) is short of the column's face by at least 2 + 3 - 0.85 m.
    for(size_t i=*started;i<ticks.size();++i) EXPECT_TRUE(ticks[i].stop && ticks[i].acts) << port.poses[i].t;
    const double bumper_stop=ticks.back().s-DrivingParameters{}.stop_margin_m;
    RecordProperty("stop_request_delay_s",std::to_string(port.poses[*started].t-port.poses.front().t));
    RecordProperty("planned_bumper_clearance_m",std::to_string(538.1-bumper_stop));
    EXPECT_LE(bumper_stop,538.1-4.1);
    // At the start (15:08:01.0: path_s 478.40 by the lane, the bumper at 483.06, 5.315 m/s) the line is 51.89 ..
    // 52.89 m ahead: 5.315^2 / (2 (51.89 - 2)) = 0.283 m/s^2 at most, by hand.
    EXPECT_GE(d.distance_m,51.89-.01);EXPECT_LE(d.distance_m,52.89+.01);
    EXPECT_LE(planning::stop_decel_mps2(port.poses[*started].speed,d.distance_m,2),.284);
}

// Across the front bumper (+-1.25 m) the column still stops the truck; beside the body it does not: the
// trailer's edge 1.275 m, its off-tracking in this curve (heading 28 to 51 deg over about 60 m, R ~150 m:
// 7.94^2 / (2 R) = 0.21 m), the margin 0.15 m and the column's half width 0.6 m make 2.24 m; 2.5 m off the lane.
/// 트럭 앞과 차체 옆에 있는 기둥 구분
/// [통합 시험](../../../../docs/safety_basis.md#req-ets-port-obstacle)
TEST(ObstacleStop,ThePortEntranceObjectAcrossTheBumperAndBesideTheBody) {
    const Port port;
    for(const double lateral:{-1.1,1.1}) {
        const auto ticks=port.run(lateral,0);
        EXPECT_TRUE(ticks.back().stop && ticks.back().acts) << lateral;
    }
    for(const double lateral:{-2.5,2.5}) {
        const auto ticks=port.run(lateral,0);
        EXPECT_FALSE(ticks.back().stop) << lateral;
    }
}

namespace {
// The obstacle stop in a yard (a zone) on lane_at(0), the obstacle at x 540, the truck at 500 (front bumper 505.3).
struct Yarded {
    planning::World w;planning::ObstacleStopSettings settings;planning::ObstacleStopDecision d;planning::ZoneMap zones;
    Yarded() {
        w.lane=lane_at(0);w.gap_front_m=5.3;
        const std::vector<planning::YardArea> yards{{{-10,-50,1300,50},"test yard"}};
        zones=planning::zone_map(w,yards,{});
    }
    const planning::ObstacleStopDecision& tick(double t,double path_s,double speed,bool throttle,double obstacle=540) {
        w.t=t;w.path_s=path_s;w.x=path_s;w.speed=speed;w.driver_throttle=throttle;w.blocked_m=obstacle-path_s;
        d=planning::obstacle_stop(w,settings,d,zones);
        return d;
    }
};
} // namespace

// The driver's throttle ends the stop in the tick it is seen and keeps the obstacle released while the truck
// drives up to it (no stop for it, the throttle let go or not), until the front bumper is still_m past it.
/// @brief 운전자가 가속하면 해당 장애물을 지날 때까지 정지 해제
TEST(ObstacleStop,TheDriversThrottleReleasesUntilTheObstacleIsPassed) {
    Yarded y;
    for(int k=0;k<=10;++k) y.tick(k*.1,500,3,false);
    ASSERT_TRUE(y.d.stop && y.d.acts);
    const auto& released=y.tick(1.1,500.3,3,true);
    EXPECT_FALSE(released.stop);
    EXPECT_EQ(released.ended,"the driver's throttle");
    EXPECT_TRUE(released.released);
    EXPECT_NEAR(released.released_s,540+3,1e-9);
    // Throttle let go, the truck rolls on at 3 m/s with the obstacle still seen: no stop.
    double s=500.3;int k=12;
    for(;s+.3+5.3<=543;++k) {s+=.3;EXPECT_FALSE(y.tick(k*.1,s,3,false,540).stop) << s;}
    // Past it (front bumper beyond 543): the release ends; a farther obstacle is a stop again.
    s+=.3;const auto& past=y.tick(k*.1,s,3,false,600);
    EXPECT_FALSE(past.released);
    EXPECT_EQ(past.released_ended,"the front bumper is past the released obstacle");
    for(int i=1;i<=10;++i) y.tick((k+i)*.1,s,3,false,600);
    EXPECT_TRUE(y.d.stop && y.d.acts);
}

// Released, the truck stops (below 0.1 m/s) and moves again (above 0.5 m/s): the obstacle is a stop again after
// confirm_s. Throttle held while a stop would start: it starts released.
/// @brief 정차 후 다시 출발할 때 운전자 해제 상태 초기화
TEST(ObstacleStop,TheReleaseEndsWhenTheTruckStopsAndMovesAgain) {
    Yarded y;
    for(int k=0;k<=10;++k) y.tick(k*.1,500,3,false);
    y.tick(1.1,500,3,true);
    ASSERT_TRUE(y.d.released);
    for(int k=12;k<=20;++k) EXPECT_FALSE(y.tick(k*.1,500,0,false).stop);   // standing
    EXPECT_TRUE(y.d.released && y.d.stood);
    const auto& moving=y.tick(2.1,500,.6,false);
    EXPECT_FALSE(moving.released);
    EXPECT_EQ(moving.released_ended,"the truck stopped and moves again");
    for(int k=22;k<=31;++k) y.tick(k*.1,500,.6,false);
    EXPECT_TRUE(y.d.stop && y.d.acts);

    Yarded held;
    for(int k=0;k<=9;++k) held.tick(k*.1,500,3,true);
    EXPECT_FALSE(held.tick(1.0,500,3,true).stop);
    EXPECT_TRUE(held.d.released);
}

// drive_speed's side (stop_point.hpp's ObstacleThrottleRelease): the line goes in the frame the throttle passes
// 0.2, stays gone while the planner's obstacle stop is that line or nearer (its next tick may still carry it),
// and ends with any other stop in force or an obstacle farther on.
/// @brief 장애물 정지 취소를 속도 제어기에 즉시 반영
TEST(ObstacleStop,DriveSpeedDropsTheObstacleLineAtOnce) {
    ObstacleThrottleRelease r;
    EXPECT_FALSE(r.update(true,537,.1).drop);                 // a light touch: no
    const auto first=r.update(true,537,.6);
    EXPECT_TRUE(first.drop && first.began);
    EXPECT_TRUE(r.update(true,537,0).drop);                   // let go, the planner's stop still in force
    EXPECT_TRUE(r.update(true,536,0).drop);                   // moved nearer
    const auto farther=r.update(true,560,0);                  // another obstacle farther on
    EXPECT_FALSE(farther.drop);EXPECT_TRUE(farther.ended);
    EXPECT_TRUE(r.update(true,560,.6).drop);
    const auto other=r.update(false,560,0);                   // the planner released it: a barrier's or none
    EXPECT_FALSE(other.drop);EXPECT_TRUE(other.ended);
    EXPECT_FALSE(r.update(false,NAN,.9).drop);                // throttle without an obstacle stop: nothing
}

// 2026-12-22 18:28:45: the toll barrier's stop line at 2359.7, closed; the LiDAR sees its arm at 2361.8, 68.5 m
// ahead of the bumper. The obstacle's line (2358.8) came before the barrier's and took the stop over.
/// @brief 닫힌 차단기 팔은 별도 장애물로 세지 않고, 차단기 앞의 물체와 열린 뒤 남은 물체에는 정지
TEST(ObstacleStop,AClosedTollArmIsTheBarriersStop) {
    planning::World w;w.lane=lane_at(0,5,1800);w.gap_front_m=5.3;w.path_s=2288;w.x=488;w.speed=8.33;
    const auto stops=[&w](double at,double barrier_line) {
        ObstacleStopDecision d;
        for(int k=0;k<=15;++k) {w.t=k*.1;w.blocked_m=at-w.path_s;d=planning::obstacle_stop(w,{},d,{},barrier_line);}
        return d.stop;
    };
    EXPECT_FALSE(stops(2361.8,2359.7));
    EXPECT_TRUE(stops(2350,2359.7));
    EXPECT_TRUE(stops(2361.8,NAN));
}
