/// 검증 수준: 구성요소 시험
/// @covers ../src/prediction/st_plan.hpp
/// @covers ../src/prediction/st_plan.cpp
/// @covers ../src/prediction/interaction.cpp
/// @covers ../src/prediction/ego_sweep.hpp
/// @covers ../src/prediction/ego_sweep.cpp
/// @covers ../src/prediction/predict.cpp
// Turn conflicts without ROS (prediction/*.hpp): the truck's occupancy on a path that
// leaves its lane (where it leaves, the space, the wait), the predictions (moving, standing near the space,
// parked, yielding, a trailer at its tractor's speed) and the distance-time decision (go when the other is
// far, wait at the wait until it has passed, blocked by a parked car on the path).
#include "prediction/st_plan.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <map>
#include <numbers>
#include <vector>

namespace pr=prediction;

namespace {
constexpr double pi=std::numbers::pi;
// A 3 m lane along +x (centre y 0) and the path followed: 1.5 m left from x 50 to 80 (10 m ramps).
std::vector<std::array<double,2>> straight_lane(double length=200) {
    std::vector<std::array<double,2>> out;
    for(double x=0;x<=length+1e-9;x+=.5) out.push_back({x,0});
    return out;
}
double shifted(double x) {
    if(x>40 && x<50) return 1.5*(1-std::cos(pi*(x-40)/10))/2;
    if(x>=50 && x<=80) return 1.5;
    if(x>80 && x<90) return 1.5*(1+std::cos(pi*(x-80)/10))/2;
    return 0;
}
// The road's centre line 1.5 m left of the lane: left of it is the oncoming lane.
pr::SceneSpace centre_line() {
    pr::SceneSpace s;
    s.centre.push_back({{-50,1.5},{250,1.5}});
    return s;
}
struct Case {
    LanePath lane{straight_lane(),3};
    pr::SceneSpace scene=centre_line();
    static pr::SweepOptions off() {pr::SweepOptions o;o.offset=shifted;return o;}
    pr::EgoSweep sweep(double from=0,double to=150) const {
        return pr::ego_sweep(lane,junction_geometry::Vehicle{},0,&scene,from,to,.5,off());
    }
};
TrafficObject car(uint64_t id,double x,double y,double yaw,double speed) {return {id,x,y,yaw,speed,4.5,1.9};}
} // namespace

/// @brief 계획 궤적이 원래 차로를 벗어나는 위치 계산
TEST(EgoSweep,WhereThePathLeavesItsLane) {
    const Case c;
    // The lane as it is: the body stays in its band (a straight path; the trailer follows it).
    const auto straight=pr::ego_sweep(c.lane,junction_geometry::Vehicle{},0,&c.scene,0,150);
    EXPECT_TRUE(std::isnan(straight.leave_s));
    EXPECT_TRUE(std::isnan(straight.wait_line_s));
    // Shifted 1.5 m left: the tractor's left side (1.25 m) crosses the centre line 1.5 m left on the ramp
    // ahead of the reference point (its front 4.66 m ahead); the trailer's rear comes back last (12.6 m behind).
    const auto w=c.sweep();
    ASSERT_TRUE(std::isfinite(w.leave_s));
    EXPECT_GT(w.leave_s,30);EXPECT_LT(w.leave_s,45);
    EXPECT_EQ(w.leave_space,pr::Space::Oncoming);
    ASSERT_TRUE(std::isfinite(w.back_s));
    EXPECT_GT(w.back_s,90);EXPECT_LT(w.back_s,110);
    // The wait: wait_back_m before leaving, as a StopPoint line (the front bumper stop_margin_m before it).
    EXPECT_NEAR(w.wait_s,w.leave_s-2,1e-9);
    EXPECT_NEAR(w.wait_line_s,w.wait_s+w.front_m+2,.05);
    for(const auto& st:w.stations) {
        if(st.s<w.leave_s) EXPECT_FALSE(pr::others(st.space))<<st.s;
        if(st.s>40+5 && st.s<80) {EXPECT_EQ(st.space,pr::Space::Oncoming)<<st.s;EXPECT_EQ(st.side,1);}
    }
    // Without scene lines the space out of the band is unknown, still someone else's.
    const auto unknown=pr::ego_sweep(c.lane,junction_geometry::Vehicle{},0,nullptr,0,150,.5,Case::off());
    EXPECT_EQ(unknown.leave_space,pr::Space::Unknown);
    EXPECT_NEAR(unknown.leave_s,w.leave_s,.6);
}

// A junction curve that comes in from the left and ends in the lane beside the own one, going its way (as the
// curves from the north at prefab 55b13bd36c270000, 2026-12-10 03:09: all 70 cars on them left the junction in
// the left lane, 3.6-4.5 m left of the truck's lane centre). The body reaching 2.75 m left into its band is
// beside that lane's traffic; the same curve carried on across the own lane is a crossing.
/// @brief 옆 차로로 이어지는 곡선을 교차 충돌과 구분
TEST(EgoSweep,ACurveIntoTheLaneBesideIsNotACrossing) {
    Case c;
    c.scene=pr::SceneSpace{};
    std::vector<std::array<double,2>> beside,across;
    for(int k=0;k<=9;++k) {
        const double a=pi/2*k/9;
        beside.push_back({70-10*std::cos(a),14.5-10*std::sin(a)});
    }
    across=beside;
    for(double x=72;x<=82;x+=2) across.push_back({x,4.5-(x-70)*1.2});
    const auto spaces=[&](const std::vector<std::array<double,2>>& curve) {
        c.scene.junction={curve};
        std::map<pr::Space,int> n;
        for(const auto& st:c.sweep().stations) ++n[st.space];
        return n;
    };
    auto n=spaces(beside);
    EXPECT_GT(n[pr::Space::SameWay],0);
    EXPECT_EQ(n[pr::Space::Junction],0);
    n=spaces(across);
    EXPECT_GT(n[pr::Space::Junction],0);
}

// Prefab 55b13bd36c270000 (2026-12-10 03:09) in the own lane's frame (its curve 4 from x 58, metres left of the
// lane's line): the truck's curves 3-4-5, the north curves 6-7 into the left lane and 0 on in it, and the north
// curves 1-2 into the truck's own lane (curve 2 ends where curve 5 starts). The left lane's curves are beside the
// truck; the curves into its own lane are a merge into its path, a conflict.
/// @brief 자차 차로에 진입하는 곡선을 충돌 대상으로 인식
TEST(EgoSweep,ACurveIntoTheOwnLaneIsAConflict) {
    Case c;
    c.scene=pr::SceneSpace{};
    using Line=std::vector<std::array<double,2>>;
    const auto at=[](Line l) {for(auto& q:l) q[0]+=58;return l;};
    const Line own3=at({{-1.44,-.42},{0,0}}),own4=at({{0,0},{1.93,.46},{3.88,.73},{5.87,.85},{7.88,.84},{9.88,.70},{11.88,.50},{13.85,.22}}),
               own5=at({{13.85,.22},{15.33,0}});
    const Line beside6=at({{2,9.6},{3.25,8.77}}),beside7=at({{3.25,8.77},{4.71,7.87},{6.24,7.09},{7.84,6.42},{9.48,5.84},{11.14,5.35},{12.82,4.97},{14.52,4.67}}),
               beside0=at({{14.52,4.67},{16,4.45}});
    const Line merge1=at({{-.49,5.85},{.76,5.02}}),merge2=at({{.76,5.02},{2.46,3.98},{4.24,3.06},{6.09,2.27},{7.99,1.59},{9.91,1.02},{11.88,.57},{13.85,.22}});
    const auto spaces=[&](std::vector<Line> lines) {
        c.scene.junction=std::move(lines);
        std::map<pr::Space,int> n;
        for(const auto& st:c.sweep().stations) ++n[st.space];
        return n;
    };
    auto n=spaces({own3,own4,own5,beside6,beside7,beside0});
    EXPECT_GT(n[pr::Space::SameWay],0);
    EXPECT_EQ(n[pr::Space::Junction],0);
    n=spaces({own3,own4,own5,beside6,beside7,beside0,merge1,merge2});
    EXPECT_GT(n[pr::Space::Junction],0);
}

/// @brief 주행과 일시정지 및 주차와 양보 상태별 예측 후보 구성
TEST(Predict,MovingStandingParkedYielding) {
    std::vector<pr::Actor> actors;
    auto a=[](uint64_t id,double x,double y,double yaw,double speed,uint8_t kind=pr::VehicleKind) {
        pr::Actor out;out.id=id;out.front=id;out.x=x;out.y=y;out.yaw=yaw;out.speed=speed;out.length=4.5;out.width=1.9;out.kind=kind;return out;
    };
    actors.push_back(a(1,100,3,pi,10));                    // moving toward the space
    actors.push_back(a(2,60,8,-pi/2,0));                   // standing 5 m from the space: stays or launches
    actors.push_back(a(3,58,6,-pi/2,0,pr::ParkedKind));    // parked: stays
    actors.push_back(a(4,40,20,-pi/2,0));                  // standing 17 m away: no launch, out of reach of the space
    actors.push_back(a(5,52,-3,pi/2,0));                   // the interaction confirmed it yields
    const std::vector<pr::Xy> zone{{50,2},{60,2},{60,3},{50,3}};
    pr::PredictContext ctx;ctx.zone=&zone;ctx.yielding={5};
    const auto p=pr::predict(actors,ctx,pr::PredictSettings{});
    std::map<uint64_t,std::vector<const pr::Hypothesis*>> of;
    for(const auto& h:p.hypotheses) of[h.actor].push_back(&h);
    ASSERT_EQ(of[1].size(),1u);
    EXPECT_EQ(of[1][0]->source,pr::Source::Velocity);
    ASSERT_EQ(of[1][0]->boxes.size(),121u);                // 0 to 30 s every 0.25 s
    EXPECT_NEAR(of[1][0]->boxes[8].x,100-10*2.0,1e-4);     // 2 s on
    ASSERT_EQ(of[2].size(),2u);
    EXPECT_EQ(of[2][0]->source,pr::Source::Standing);
    EXPECT_EQ(of[2][1]->source,pr::Source::Velocity);
    EXPECT_NEAR(of[2][1]->boxes[8].y,8-.5*1.5*4,1e-4);     // launched at 1.5 m/s^2: 3 m in 2 s
    ASSERT_EQ(of[3].size(),1u);EXPECT_EQ(of[3][0]->source,pr::Source::Standing);
    EXPECT_EQ(of[4].size(),0u);
    ASSERT_EQ(of[5].size(),1u);EXPECT_TRUE(of[5][0]->yields);
    // A trailer moves at its tractor's speed; another level is left out.
    std::vector<TrafficObject> objects{car(7,100,3,pi,8),{8,106,3,pi,0,9,2.5,NAN,NAN,7}};
    objects.push_back({9,50,3,0,10,4.5,1.9,20.0,1.5});
    const auto from=pr::actors_from(objects,nullptr,0);
    ASSERT_EQ(from.size(),3u);
    EXPECT_EQ(from[1].front,7u);EXPECT_DOUBLE_EQ(from[1].speed,8);EXPECT_EQ(from[1].kind,pr::TrailerKind);
    pr::PredictContext level;level.ego_z=0;level.ego_x=0;level.ego_y=0;level.ego_yaw=0;level.grade=0;
    const auto q=pr::predict(from,level,pr::PredictSettings{});
    for(const auto& h:q.hypotheses) EXPECT_NE(h.actor,9u);
    // How long each stood (the trailer by its tractor).
    pr::StandingTracker standing;
    standing.update(0,{car(1,0,0,0,0),car(2,0,0,0,3)});
    standing.update(2.5,{car(1,0,0,0,.2),car(2,0,0,0,3)});
    EXPECT_DOUBLE_EQ(standing.stopped_s(1,2.5),2.5);EXPECT_DOUBLE_EQ(standing.stopped_s(2,2.5),0);
}

/// @brief 진행 가능과 일시 대기 및 통행 차단 구별
TEST(SpeedDecision,GoWaitBlocked) {
    const Case c;
    const auto w=c.sweep();
    ASSERT_TRUE(std::isfinite(w.leave_s));
    pr::SpeedSettings set;
    pr::SpeedInputs in;in.t=0;in.speed=3;in.s_now=w.leave_s-13;in.caps={{0.f,3.f}};in.what="turn x";
    const auto decide=[&](std::vector<TrafficObject> traffic) {
        pr::PredictContext ctx;
        const auto p=pr::predict(pr::actors_from(traffic,nullptr,0),ctx,pr::PredictSettings{});
        return pr::decide(w,p,in,set);
    };
    // The oncoming car 600 m away: the space is free long before it comes.
    const auto far_away=decide({car(4711,600,3,pi,10)});
    EXPECT_EQ(far_away.plan,pr::Plan::Go);
    // 120 m away at 10 m/s: in the space when the truck would be; slower, the truck 13 m before it at 3 m/s
    // comes there after it has left (and the margin).
    const auto slow=decide({car(4711,120,3,pi,10)});
    ASSERT_EQ(slow.plan,pr::Plan::Slow)<<slow.text;
    EXPECT_LT(slow.cap_mps,3);EXPECT_GE(slow.cap_mps,1);
    ASSERT_GE(slow.deciding,0);
    {
        const auto& cell=slow.conflicts[size_t(slow.deciding)];
        EXPECT_GE(slow.ego_in,cell.t_out+cell.margin_s-1e-6);
        EXPECT_TRUE(std::isnan(slow.wait_line_s));
    }
    // At 5 m/s it is in the space for longer than the truck can take at 1 m/s to come there: it waits at the
    // wait and goes once the car has passed (and the margin), never in the space with it.
    const auto close=decide({car(4711,120,3,pi,5)});
    ASSERT_EQ(close.plan,pr::Plan::Wait)<<close.text;
    EXPECT_NEAR(close.wait_s,w.wait_s,1e-9);
    EXPECT_NEAR(close.wait_line_s,w.wait_line_s,1e-6);
    ASSERT_GE(close.deciding,0);
    const auto& cell=close.conflicts[size_t(close.deciding)];
    EXPECT_EQ(cell.front,4711u);EXPECT_EQ(cell.space,pr::Space::Oncoming);
    ASSERT_TRUE(std::isfinite(close.go_in_s));
    EXPECT_GE(close.ego_in,cell.t_out+cell.margin_s-1e-6);
    EXPECT_NE(close.text.find("wait at s"),std::string::npos);
    // Close behind it and slow, the truck cannot stop at the wait: inside the space it goes on.
    in.s_now=w.leave_s+1;
    EXPECT_EQ(decide({car(4711,120,3,pi,10)}).plan,pr::Plan::Go);
    EXPECT_TRUE(decide({car(4711,120,3,pi,10)}).inside);
    // A parked car on the path: blocked, waiting before the space.
    in.s_now=w.leave_s-13;
    std::vector<TrafficObject> parked{car(9,65,2.6,0,0)};parked[0].parked=true;
    const auto blocked=decide(parked);
    EXPECT_EQ(blocked.plan,pr::Plan::Blocked);
    EXPECT_LE(blocked.wait_s,w.wait_s);
    // 43-1b: standing short of that line, it stays where it stands.
    in.speed=0;
    const auto still=decide(parked);
    EXPECT_EQ(still.plan,pr::Plan::Blocked);
    EXPECT_NEAR(still.wait_s,in.s_now,1e-9);
}

// A new wait for an oncoming car already in the space (40 m into it at 5 m/s), the truck coming at 4-6 m/s.
// The wait is 2 m before leave_s, the last point before the space 0.05 m before it; the
// front bumper stops 2 m before the wait line. Stopping distances: 4 m/s 5.33 m at 1.5 m/s^2 and 3.2 m at
// 2.5 m/s^2; 6 m/s 12 m and 7.2 m.
/// @brief 새 대기 위치가 너무 가까울 때 실제 정지 목표 조정
TEST(SpeedDecision,ANewWaitTooNearMovesWhereTheTruckStops) {
    const Case c;
    const auto w=c.sweep();
    ASSERT_TRUE(std::isfinite(w.leave_s));
    pr::SpeedSettings set;
    ASSERT_EQ(set.approach_decel_mps2,1.5);ASSERT_EQ(set.wait_max_decel_mps2,2.5);
    pr::SpeedInputs in;in.t=0;in.caps={{0.f,8.f}};in.what="turn x";
    const auto p=pr::predict(pr::actors_from({car(4711,w.leave_s+40,3,pi,5)},nullptr,0),pr::PredictContext{},pr::PredictSettings{});
    const auto at=[&](double ahead_of_wait,double speed,const pr::EgoSweep& sweep) {
        in.s_now=sweep.wait_s-ahead_of_wait;in.speed=speed;
        return pr::decide(sweep,p,in,set);
    };
    // 4 m/s, 4 m before the wait: it stops 1.33 m past it, still 0.62 m before the space.
    auto d=at(4,4,w);
    ASSERT_EQ(d.plan,pr::Plan::Wait)<<d.text;
    EXPECT_NEAR(d.wait_s,w.wait_s+4./3,1e-6);
    // 6 m/s, 8 m before: 12 m at 1.5 m/s^2 ends in the space; 7.2 m at 2.5 m/s^2 is before the wait: at the wait.
    d=at(8,6,w);
    ASSERT_EQ(d.plan,pr::Plan::Wait)<<d.text;
    EXPECT_NEAR(d.wait_s,w.wait_s,1e-6);
    // 4 m/s, 2.5 m before: 3.2 m at 2.5 m/s^2 ends 0.7 m past the wait, before the space.
    d=at(2.5,4,w);
    ASSERT_EQ(d.plan,pr::Plan::Wait)<<d.text;
    EXPECT_NEAR(d.wait_s,w.wait_s+.7,1e-6);
    // 4 m/s, 1 m before: 3.2 m ends 1.25 m into the space: it goes on.
    d=at(1,4,w);
    EXPECT_EQ(d.plan,pr::Plan::Go)<<d.text;
    EXPECT_EQ(d.key,"late");
    // A wait 10 m before the space whose line the front bumper has passed by 0.5 m: it goes on; 0.5 m before
    // the line, it stops 5.33 m on, 3.17 m before the space.
    auto early=w;early.wait_s=w.leave_s-10;
    d=at(-2.5,4,early);
    EXPECT_EQ(d.plan,pr::Plan::Go)<<d.text;
    EXPECT_EQ(d.key,"late");
    d=at(-1.5,4,early);
    ASSERT_EQ(d.plan,pr::Plan::Wait)<<d.text;
    EXPECT_NEAR(d.wait_s,early.wait_s+1.5+16./3,1e-6);
}

/// @brief 차량 점유가 남은 충돌 구역에 감속만으로 진입하지 않음
TEST(SpeedDecision,NoSlowIntoTheSpaceWhileACellInItLasts) {
    // A car crossing the path 40 m into the space (the oncoming lane): slower, the truck would meet it after
    // it has crossed, but it would be in the space long before that, where it no longer stops. Able to stop
    // before the space, it waits at the wait instead.
    const Case c;
    const auto w=c.sweep();
    ASSERT_TRUE(std::isfinite(w.leave_s));
    pr::SpeedSettings set;
    pr::SpeedInputs in;in.t=0;in.speed=3;in.s_now=w.leave_s-13;in.caps={{0.f,3.f}};in.what="turn x";
    const auto p=pr::predict(pr::actors_from({car(4711,80,60,-pi/2,4)},nullptr,0),pr::PredictContext{},pr::PredictSettings{});
    const auto d=pr::decide(w,p,in,set);
    ASSERT_GE(d.deciding,0)<<d.text;
    EXPECT_GT(d.conflicts[size_t(d.deciding)].s_lo,w.leave_s+20)<<d.text;
    EXPECT_EQ(d.plan,pr::Plan::Wait)<<d.text;
    // Too close to stop before the space at 3 m/s: in it anyway, it goes slow enough to come after the car.
    in.s_now=w.leave_s-1;
    const auto late=pr::decide(w,p,in,set);
    EXPECT_EQ(late.plan,pr::Plan::Slow)<<late.text;
    ASSERT_GE(late.deciding,0)<<late.text;
    const auto& cell=late.conflicts[size_t(late.deciding)];
    EXPECT_GE(late.ego_in,cell.t_out+cell.margin_s-1e-6)<<late.text;
}

/// @brief 감속이 풀리면 다시 등속에 접근하고 강한 제동으로 멈추면 역주행하지 않는다.
TEST(Predict,BrakingEasesWithoutReversing) {
    pr::Actor a;a.id=1;a.front=1;a.x=100;a.y=3;a.yaw=pi;a.speed=8;a.accel=-2;a.length=4.5;a.width=1.9;
    const auto p=pr::predict({a},pr::PredictContext{},pr::PredictSettings{});
    ASSERT_EQ(p.hypotheses.size(),2u);
    EXPECT_NEAR(p.hypotheses[0].boxes[10].x,80,1e-3);
    const auto& b=p.hypotheses[1].boxes;
    // 2.25~2.5초 동안 8 m/s에서 시작한 차의 평균 속도. 가속도는 -2 × 2^(-t/2.5)이다.
    EXPECT_NEAR(b[10].speed,4.5212,1e-4);
    EXPECT_GT(b[10].x,80);
    EXPECT_LT(b[10].x,86.25);
    EXPECT_LT(b.back().x,b[16].x);
    a.accel=-.5;
    EXPECT_EQ(pr::predict({a},pr::PredictContext{},pr::PredictSettings{}).hypotheses.size(),2u);
    a.accel=-4;
    const auto stopped=pr::predict({a},pr::PredictContext{},pr::PredictSettings{});
    const auto& path=stopped.hypotheses.at(1).boxes;
    EXPECT_NEAR(path[16].x,path.back().x,1e-3);
    EXPECT_LT(path.back().x,92);
    EXPECT_DOUBLE_EQ(path.back().speed,0);
}

// 43-1b: a standing car queued behind another standing one cannot start first: no launch (the head's is the
// queue's).
/// @brief 대기 행렬 안의 차량이 독립적으로 출발할 가능성 제외
TEST(Predict,AQueuedCarDoesNotLaunch) {
    const auto launches=[](const std::vector<TrafficObject>& cars) {
        std::map<uint64_t,int> n;
        for(const auto& h:pr::predict(pr::actors_from(cars,nullptr,0),pr::PredictContext{},pr::PredictSettings{}).hypotheses)
            if(h.source!=pr::Source::Standing) ++n[h.actor];
        return n;
    };
    const auto queued=launches({car(1,10,0,0,0),car(2,3,0,0,0)});   // 2.5 m between them
    EXPECT_EQ(queued.count(1),1u);EXPECT_EQ(queued.count(2),0u);
    const auto apart=launches({car(1,30,0,0,0),car(2,3,0,0,0)});    // 22.5 m between them
    EXPECT_EQ(apart.count(2),1u);
    const auto beside=launches({car(1,10,3.5,0,0),car(2,3,0,0,0)}); // in the next lane
    EXPECT_EQ(beside.count(2),1u);
}

/// @brief 달려오는 차가 앞차를 지나가지 않고 그 뒤에 머문다고 예측
TEST(Predict,AMovingVehicleStaysBehindTheOneAheadOfIt) {
    const std::vector<pr::Xy> zone{{0,-3},{4,-3},{4,3},{0,3}};
    pr::PredictContext ctx;ctx.zone=&zone;
    // Where car 2 (4.5 m long, coming along y = 0 towards the zone at 10 m/s from x = -80) is after t seconds.
    const auto at=[&](const TrafficObject& ahead,double t) {
        for(const auto& h:pr::predict(pr::actors_from({ahead,car(2,-80,0,0,10)},nullptr,0),ctx,pr::PredictSettings{}).hypotheses)
            if(h.actor==2) return double(h.boxes[std::size_t(t*4)].x);
        return double(NAN);
    };
    // Standing 30 m short of the zone (no launch that far off): bumper to bumper behind it, 4.5 m between centres.
    EXPECT_NEAR(at(car(1,-30,0,0,0),4),-40,1e-3);
    EXPECT_NEAR(at(car(1,-30,0,0,0),10),-34.5,1e-3);
    // Ahead at 4 m/s: caught after (50-4.5)/(10-4) = 7.58 s, then behind it.
    EXPECT_NEAR(at(car(1,-30,0,0,4),7),-10,1e-3);
    EXPECT_NEAR(at(car(1,-30,0,0,4),10),-30+4*10-4.5,1e-3);
    // Standing 10 m short: it may launch at 1.5 m/s^2, 12 m on after 4 s, 48 m after 8 s.
    EXPECT_NEAR(at(car(1,-10,0,0,0),8),0,1e-3);
    EXPECT_NEAR(at(car(1,-10,0,0,0),4),-40,1e-3);
    // In the next lane, or coming the other way: not ahead of it.
    EXPECT_NEAR(at(car(1,-30,3.5,0,0),8),0,1e-3);
    EXPECT_NEAR(at(car(1,-30,0,pi,0),8),0,1e-3);
}

// 43-1b: a vehicle behind the truck going its way (its own box meets the truck's body now before any cell)
// gives no cells; the same vehicle without the truck's body there would.
/// @brief 자차 뒤를 따르는 차량을 양보 대상으로 오인하지 않음
TEST(SpeedDecision,AFollowerBehindTheTruckDoesNotMakeItWait) {
    const Case c;
    const auto w=c.sweep();
    ASSERT_TRUE(std::isfinite(w.leave_s));
    pr::SpeedSettings set;
    pr::SpeedInputs in;in.t=0;in.speed=3;in.s_now=w.leave_s-13;in.caps={{0.f,3.f}};in.what="turn x";
    const auto now=pr::ego_now(w,in.s_now);
    ASSERT_TRUE(now.valid && now.trailer_ok);
    // 4 m behind the trailer, half over the centre line, at 5 m/s: straight on it leaves the lane's band where
    // the truck's path does.
    const double rear=now.trailer.cx-now.trailer.hl;
    const auto p=pr::predict(pr::actors_from({car(77,rear-4-2.25,1.2,0,5)},nullptr,0),pr::PredictContext{},pr::PredictSettings{});
    bool cells=false;
    for(const auto& k:pr::st_conflicts(w,p)) cells|=k.front==77;
    EXPECT_TRUE(cells);
    const auto d=pr::decide(w,p,in,set);
    for(const auto& k:d.conflicts) EXPECT_NE(k.front,77u)<<d.text;
    EXPECT_EQ(d.plan,pr::Plan::Go)<<d.text;
}

/// @brief 트럭 옆면에 막혀 선 차가 먼저 지나가기를 기다리지 않음
TEST(SpeedDecision,AStandingVehicleHeldByTheTrailerDoesNotMakeItWait) {
    const Case c;
    const auto w=c.sweep();
    ASSERT_TRUE(std::isfinite(w.leave_s));
    pr::SpeedSettings set;
    // The trailer lies across the way of a car standing 1 m beside its middle, heading at it; the truck stands.
    pr::SpeedInputs in;in.t=0;in.speed=0;in.s_now=62;in.caps={{0.f,3.f}};in.what="turn x";in.last=pr::Plan::Wait;
    const auto now=pr::ego_now(w,in.s_now);
    ASSERT_TRUE(now.valid && now.trailer_ok);
    const auto front=[&](double x) {
        auto actors=pr::actors_from({car(56,x,now.trailer.cy-now.trailer.hw-1-2.25,pi/2,0)},nullptr,0);
        actors[0].stopped_s=2.5;
        return pr::decide(w,pr::predict(actors,pr::PredictContext{},pr::PredictSettings{}),in,set);
    };
    const auto held=front(now.trailer.cx);
    for(const auto& k:held.conflicts) EXPECT_TRUE(k.front!=56 || k.source==pr::Source::Standing)<<held.text;
    // The same car ahead of the tractor, its way free: its launch counts.
    const auto free=front(now.tractor.cx+now.tractor.hl+6);
    bool launch=false;
    for(const auto& k:free.conflicts) launch|=k.front==56 && k.source!=pr::Source::Standing;
    EXPECT_TRUE(launch)<<free.text;
}

// 43-1b: a standing vehicle counts only where its own box touches the path: touching, the truck is blocked
// (before the space, or inside it before the vehicle); near the path but clear of it, its launch is what counts,
// a Wait the interaction may creep out of (not a Blocked without a way out).
/// @brief 정차 차량은 실제로 경로와 겹칠 때만 진입 차단
TEST(SpeedDecision,AStandingVehicleBlocksOnlyWhereItTouchesThePath) {
    const Case c;
    const auto w=c.sweep();
    pr::SpeedSettings set;
    pr::SpeedInputs in;in.t=0;in.speed=3;in.s_now=w.leave_s-13;in.caps={{0.f,3.f}};in.what="turn x";
    std::vector<pr::Xy> zone;
    for(const auto& st:w.stations) if(pr::others(st.space)) for(const auto& q:st.tractor) zone.push_back(q);
    const auto decide=[&](double y) {
        auto actors=pr::actors_from({car(9,65,y,0,0)},nullptr,0);
        actors[0].stopped_s=5;
        pr::PredictContext ctx;ctx.zone=&zone;
        return pr::decide(w,pr::predict(actors,ctx,pr::PredictSettings{}),in,set);
    };
    // The body reaches y 2.75 at x 65 (1.5 m left, 1.25 m half width): the car's side at y 2.65 touches it.
    const auto touching=decide(3.6);
    EXPECT_EQ(touching.plan,pr::Plan::Blocked)<<touching.text;
    ASSERT_GE(touching.deciding,0);
    EXPECT_TRUE(std::isfinite(touching.conflicts[size_t(touching.deciding)].contact_s));
    // Its side at y 3.5, 0.75 m off the body (the prediction's growth and the tracking margin still meet it, its
    // own box grown 0.3 m does not): not blocked; its launch is what counts.
    const auto near=decide(4.45);
    EXPECT_NE(near.plan,pr::Plan::Blocked)<<near.text;
    for(const auto& k:near.conflicts) if(k.source==pr::Source::Standing) EXPECT_TRUE(std::isnan(k.contact_s));
    // Inside the space, the touching car ahead: the truck stops before it (where it would rather not).
    in.s_now=w.leave_s+3;in.speed=2;
    const auto inside=decide(3.6);
    EXPECT_TRUE(inside.inside);
    EXPECT_EQ(inside.plan,pr::Plan::Blocked)<<inside.text;
    ASSERT_GE(inside.deciding,0);
    EXPECT_LE(inside.wait_s,inside.conflicts[size_t(inside.deciding)].contact_s-set.blocked_back_m+1e-6)<<inside.text;
    EXPECT_NE(inside.text.find("inside the space: stopping before standing vehicle 9"),std::string::npos)<<inside.text;
}

// 43-1b: the wait does not slide away with the truck: one that was stopping and slid into the space still
// stops (as soon as it can); one that was going on goes on.
/// @brief 정지 중 구역 안으로 밀려도 제동 유지
TEST(SpeedDecision,AStopThatSlidIntoTheSpaceStillStops) {
    const Case c;
    const auto w=c.sweep();
    pr::SpeedSettings set;
    pr::SpeedInputs in;in.t=0;in.speed=.4;in.s_now=w.leave_s+.5;in.caps={{0.f,3.f}};in.what="turn x";
    const auto p=pr::predict(pr::actors_from({car(4711,120,3,pi,5)},nullptr,0),pr::PredictContext{},pr::PredictSettings{});
    in.last=pr::Plan::Wait;
    const auto held=pr::decide(w,p,in,set);
    EXPECT_TRUE(held.inside);
    EXPECT_EQ(held.plan,pr::Plan::Wait)<<held.text;
    EXPECT_NEAR(held.wait_s,in.s_now+.4*.4/(2*set.wait_max_decel_mps2),.05)<<held.text;
    in.last=pr::Plan::Go;
    const auto on=pr::decide(w,p,in,set);
    EXPECT_EQ(on.plan,pr::Plan::Go)<<on.text;
    EXPECT_EQ(on.key,"inside")<<on.text;
    // Slid further than hold_in_m: in the space, it goes on.
    in.last=pr::Plan::Wait;in.s_now=w.leave_s+set.hold_in_m+.5;
    EXPECT_EQ(pr::decide(w,p,in,set).plan,pr::Plan::Go);
}

// 43-1b: inside the space, a vehicle crossing the path ahead that the truck would meet with no margin at all,
// far enough to stop before: the truck stops before it.
/// @brief 구역 안에서 교차 차량을 만나기 전 정지
TEST(SpeedDecision,InsideTheSpaceItStopsBeforeACrossingVehicle) {
    const Case c;
    const auto w=c.sweep();
    pr::SpeedSettings set;set.inside_yield_decel_mps2=0;
    pr::SpeedInputs in;in.t=0;in.speed=3;in.s_now=w.leave_s+5;in.caps={{0.f,3.f}};in.what="turn x";
    // Crossing the path at x 75 from the left at 4 m/s, 40 m away: there in about 9-12 s, when the truck at 3 m/s
    // would be.
    const auto p=pr::predict(pr::actors_from({car(31,75,1.5+40,-pi/2,4)},nullptr,0),pr::PredictContext{},pr::PredictSettings{});
    const auto d=pr::decide(w,p,in,set);
    EXPECT_TRUE(d.inside);
    ASSERT_EQ(d.plan,pr::Plan::Wait)<<d.text;
    ASSERT_GE(d.deciding,0);
    const auto& cell=d.conflicts[size_t(d.deciding)];
    EXPECT_EQ(cell.front,31u);
    EXPECT_GE(d.wait_s,in.s_now+3.0*3/(2*set.wait_max_decel_mps2)-1e-6);
    EXPECT_LE(d.wait_s,cell.s_lo-set.blocked_back_m+1e-6);
    EXPECT_NE(d.text.find("inside the space: stopping"),std::string::npos)<<d.text;
    // Already past it in time (it crossed before): on.
    const auto gone=pr::predict(pr::actors_from({car(31,75,1.5-12,-pi/2,4)},nullptr,0),pr::PredictContext{},pr::PredictSettings{});
    EXPECT_EQ(pr::decide(w,gone,in,set).plan,pr::Plan::Go);
    // Braking to a stop well short of the path (2 m/s^2 from 4 m/s: 4 m, 36 m before it): it may stand there for
    // the truck; its grown box is no reason to stop in the space: on (drive4-road3). Braking to a stop on the path:
    // the truck stops before it.
    auto slowing=car(31,75,1.5+40,-pi/2,4);slowing.accel=-2;
    const auto on=pr::decide(w,pr::predict(pr::actors_from({slowing},nullptr,0),pr::PredictContext{},pr::PredictSettings{}),in,set);
    EXPECT_EQ(on.plan,pr::Plan::Go)<<on.text;
    EXPECT_TRUE(on.inside);
    auto onto=car(31,75,1.5+9,-pi/2,4);onto.accel=-1.5;   // stops 5.3 m on: 3.7 m from the lane's centre
    const auto stops=pr::decide(w,pr::predict(pr::actors_from({onto},nullptr,0),pr::PredictContext{},pr::PredictSettings{}),in,set);
    EXPECT_EQ(stops.plan,pr::Plan::Wait)<<stops.text;
}

/// @brief 회전 안쪽에서 시속 57.6 km로 오다가 32 m 뒤 정지할 차를 트럭이 쓸고 지나가지 않는다.
TEST(SpeedDecision,InsideAHeavyBrakeCanEndOnTheSweep) {
    const Case c;
    const auto w=c.sweep();
    pr::SpeedInputs in;in.speed=3;in.s_now=w.leave_s+5;in.caps={{0.f,3.f}};
    auto other=car(31,75,1.5+32,-pi/2,16);other.accel=-4;
    const auto p=pr::predict(pr::actors_from({other},nullptr,0),{},{});
    const auto d=pr::decide(w,p,in,{});
    EXPECT_TRUE(d.inside);
    EXPECT_EQ(d.plan,pr::Plan::Wait)<<d.text;
}

// Inside the space, a vehicle that can stop before the path at inside_yield_decel_mps2 (3) or less does not stop the
// truck: the crossing car 40 m away at 4 m/s needs 4^2 / (2 * ~38) = 0.2 m/s^2. Off (0), the same car stops it.
/// @brief 구역 안에서는 스스로 정지 가능한 상대에 불필요하게 양보하지 않음
TEST(SpeedDecision,InsideTheSpaceAVehicleThatCanStopDoesNotStopIt) {
    const Case c;
    const auto w=c.sweep();
    pr::SpeedInputs in;in.t=0;in.speed=3;in.s_now=w.leave_s+5;in.caps={{0.f,3.f}};in.what="turn x";
    const auto p=pr::predict(pr::actors_from({car(31,75,1.5+40,-pi/2,4)},nullptr,0),pr::PredictContext{},pr::PredictSettings{});
    const pr::SpeedSettings on;
    ASSERT_EQ(on.inside_yield_decel_mps2,3);
    const auto d=pr::decide(w,p,in,on);
    EXPECT_TRUE(d.inside);
    EXPECT_EQ(d.plan,pr::Plan::Go)<<d.text;
    pr::SpeedSettings off;off.inside_yield_decel_mps2=0;
    EXPECT_EQ(pr::decide(w,p,in,off).plan,pr::Plan::Wait);
}

// 43-1b: with a vehicle there about when the truck would be, it comes to the wait at no more than the approach
// cap (2 m/s there, rising at 0.7 m/s^2 before it); with none near in time, no cap.
/// @brief 대기 위치에서 정지할 수 있도록 접근 속도 제한
TEST(SpeedDecision,ApproachesTheWaitSoItCanStillStopThere) {
    const Case c;
    const auto w=c.sweep();
    pr::SpeedSettings set;
    pr::SpeedInputs in;in.t=0;in.speed=8;in.s_now=w.wait_s-20;in.caps={{0.f,8.f}};in.what="turn x";
    const auto decide=[&](double x,double speed) {
        return pr::decide(w,pr::predict(pr::actors_from({car(4711,x,3,pi,speed)},nullptr,0),pr::PredictContext{},pr::PredictSettings{}),in,set);
    };
    const auto far=decide(600,10);
    EXPECT_EQ(far.plan,pr::Plan::Go);EXPECT_FALSE(far.approach);EXPECT_TRUE(std::isinf(far.cap_mps));
    // The oncoming car nearer: every Go or Slow given is at the approach cap 8 m (1 s at 8 m/s) ahead, or slower.
    const double at=std::sqrt(set.approach_floor_mps*set.approach_floor_mps+2*set.approach_decel_mps2*(20-8*set.approach_lookahead_s));
    int capped=0;
    for(double x=60;x<=300;x+=10) {
        const auto d=decide(x,10);
        if(d.plan!=pr::Plan::Go && d.plan!=pr::Plan::Slow) continue;
        if(!d.approach && d.plan==pr::Plan::Go) continue;
        ++capped;
        EXPECT_LE(d.cap_mps,at+1e-6)<<x<<" "<<d.text;
    }
    EXPECT_GT(capped,0);
}

// 43-1b: while the truck waits, a sweep again from the truck that puts the wait a metre and a half further does
// not move the wait on (the truck crawled after it, drive4-rb); a truck that went past it waits where it stops.
/// @brief 대기 중 목표 정지선이 앞으로 이동하지 않음
TEST(SpeedDecision,TheWaitDoesNotMoveOnWhileTheTruckWaits) {
    const Case c;
    const auto w=c.sweep();
    auto later=w;later.leave_s+=1.5;later.wait_s+=1.5;
    pr::SpeedSettings set;
    pr::Interaction ia;
    pr::SpeedInputs in;in.t=0;in.speed=0;in.s_now=w.wait_s-.5;in.caps={{0.f,3.f}};in.what="turn x";
    const auto p=pr::predict(pr::actors_from({car(4711,100,3,pi,5)},nullptr,0),pr::PredictContext{},pr::PredictSettings{});
    const auto first=pr::plan_speed(w,p,in,ia,set);
    ASSERT_EQ(first.plan,pr::Plan::Wait)<<first.text;
    EXPECT_NEAR(first.wait_s,w.wait_s,1e-9);
    ASSERT_EQ(ia.phase,pr::Interaction::Waiting);
    in.t=.1;in.last=first.plan;
    const auto again=pr::plan_speed(later,p,in,ia,set);
    ASSERT_EQ(again.plan,pr::Plan::Wait)<<again.text;
    EXPECT_NEAR(again.wait_s,w.wait_s,1e-9)<<again.text;
    EXPECT_NEAR(again.wait_line_s,later.path_s_at(w.wait_s+later.front_m+in.stop_margin_m),1e-6);
    // Past it (the idle creep): where it stands.
    in.t=.2;in.s_now=w.wait_s+.6;
    const auto past=pr::plan_speed(later,p,in,ia,set);
    ASSERT_EQ(past.plan,pr::Plan::Wait)<<past.text;
    EXPECT_NEAR(past.wait_s,in.s_now,1e-9)<<past.text;
}

// 43-1b: the creeps and the truck's waiting time are the turn's: another vehicle to wait for keeps them.
/// @brief 회전마다 서행 진입 횟수를 별도로 관리
TEST(Interaction,CreepsAreCountedPerTurn) {
    pr::InteractionSettings s;
    pr::Interaction ia;
    const auto wait_for=[](uint64_t front) {
        pr::SpeedDecision d;d.plan=pr::Plan::Wait;d.wait_s=10;
        pr::StConflict k;k.front=front;d.conflicts={k};d.deciding=0;
        return d;
    };
    pr::InteractionInputs in;in.s_now=10;in.ego_speed=0;in.creep_to_s=13;in.other_speed=0;in.other_accel=0;in.other_space_m=5;
    double t=0;
    const auto step=[&](const pr::SpeedDecision& d,double speed=0) {in.t=t;in.other_speed=speed;in.other_stopped_s=speed>0?0:t;ia.update(d,pr::Prediction{},in,s);t+=.1;};
    // Vehicle 1: waited for, the truck creeps, it moves: creep 1 broken off.
    while(t<10 && ia.phase!=pr::Interaction::Creeping) step(wait_for(1));
    ASSERT_EQ(ia.phase,pr::Interaction::Creeping);
    step(wait_for(1),2);
    EXPECT_EQ(ia.creeps,1);
    EXPECT_EQ(ia.phase,pr::Interaction::Waiting);
    // Now vehicle 2 is the one waited for: the count goes on (it started over before).
    for(int k=0;k<5;++k) step(wait_for(2));
    EXPECT_EQ(ia.other,2u);
    EXPECT_EQ(ia.creeps,1);
    // A wait that ends and starts again in the same turn keeps it too.
    ia.reset();
    EXPECT_EQ(ia.creeps,1);
    EXPECT_EQ(ia.phase,pr::Interaction::None);
}

// At prefab 4c1f1c8af770001 (2026-12-25 01:16) a vehicle that had been standing for the truck was asked again each
// time another one passed.
/// @brief 양보를 확인한 차량은 움직일 때까지 기억
TEST(Interaction,AnotherVehicleDoesNotEndWhatOneConfirmed) {
    pr::InteractionSettings s;
    pr::Interaction ia;
    pr::SpeedDecision d;d.plan=pr::Plan::Wait;d.wait_s=10;
    pr::StConflict k;k.front=1;d.conflicts={k};d.deciding=0;
    pr::InteractionInputs in;in.s_now=10;in.ego_speed=0;in.creep_to_s=13;in.other_seen=true;in.other_speed=0;in.other_accel=0;in.other_space_m=5;
    double t=0;
    const auto step=[&] {in.t=t;in.other_stopped_s=t;ia.update(d,pr::Prediction{},in,s);t+=.1;};
    while(t<30 && ia.phase!=pr::Interaction::Going) {
        step();
        if(ia.phase==pr::Interaction::Creeping) in.s_now=std::min(13.0,in.s_now+.1);
    }
    ASSERT_EQ(ia.phase,pr::Interaction::Going)<<ia.why;
    EXPECT_EQ(ia.yielded,std::vector<std::uint64_t>{1});
    ia.reset();
    d.conflicts[0].front=2;step();
    EXPECT_EQ(ia.other,2u);
    EXPECT_EQ(ia.yielded,std::vector<std::uint64_t>{1});
    ia.forget_moved([&](std::uint64_t id) {return id==2;});
    EXPECT_EQ(ia.yielded.size(),1u);
    ia.forget_moved([&](std::uint64_t id) {return id==1;});
    EXPECT_TRUE(ia.yielded.empty());
}

// The truck standing at one turn's wait, the vehicle waited for changing through a short release each time (as at
// prefab 4fc8b245338d0001, 2026-12-10 03:09:34-03:11:17: "gone, leaving in 0.5 s (waited 0.0 s)", then a wait for
// the next car, the truck standing 103 s): its waiting time goes on, so the creep rule can act after creep_after_s.
/// @brief 잠깐의 해제에도 같은 회전의 누적 대기 시간 유지
TEST(Interaction,TheWaitingTimeIsTheTurnsThroughReleases) {
    pr::SpeedSettings set;
    pr::Interaction ia;
    const auto& s=set.interaction;
    pr::InteractionInputs in;in.s_now=10;in.ego_speed=0;in.creep_to_s=13;in.other_speed=0;in.other_accel=0;in.other_space_m=5;
    const auto wait_for=[](uint64_t front) {
        pr::SpeedDecision d;d.plan=pr::Plan::Wait;d.wait_s=10;
        pr::StConflict k;k.front=front;d.conflicts={k};d.deciding=0;
        return d;
    };
    pr::SpeedDecision go;go.plan=pr::Plan::Go;
    double t=0;
    // Each car: waited for 1.5 s, then gone; the release holds release_s, then the next car.
    for(uint64_t car_id=1;car_id<=4;++car_id) {
        for(int k=0;k<15;++k,t+=.1) {in.t=t;in.other_stopped_s=t;ia.update(wait_for(car_id),pr::Prediction{},in,s);}
        for(int k=0;k<6;++k,t+=.1) {in.t=t;ia.update(go,pr::Prediction{},in,s);}
        ia.release();
    }
    in.t=t;ia.update(wait_for(5),pr::Prediction{},in,s);
    EXPECT_GT(ia.waited(t),s.creep_after_s);
    // The truck went on past the wait: the next wait starts over.
    ia.release();
    in.s_now=10+s.at_line_m+1;in.t=t+=.1;ia.update(wait_for(6),pr::Prediction{},in,s);
    EXPECT_EQ(ia.waited(t),0);
}

// Turn waits of the drive of 2026-12-08 13:28 (bag 20261208-132816-b7063dfc), each vehicle placed on the oncoming lane so that
// its cell begins when the logged one did, at its logged speed; the expected plan is what the GT traffic showed.
namespace {
// A car on the oncoming lane (y 3, heading -x): in this scene its grown box first meets the truck's space with the car at
// about x 109, so a car at arrive_x + v t has its cell begin about t on (each test checks t_in against the logged value).
constexpr double arrive_x=109;
TrafficObject cruising(uint64_t id,double x,double speed) {auto o=car(id,x,3,pi,speed);o.accel=0;return o;}
const pr::StConflict* cell_of(const pr::SpeedDecision& d,uint64_t id) {
    for(const int i:d.live) if(d.conflicts[size_t(i)].front==id) return &d.conflicts[size_t(i)];
    return nullptr;
}
} // namespace

// 13:29:12.5, turn 4e20e164828f2618: the truck at the wait, vehicle 2161667113808 at 13.9 m/s, its cell in 15.5-17.0 s. In
// the GT it never came within the truck's later body in the next 30 s: the truck does not wait for it. Vehicle
// 2162010901120 at 13.7 m/s 3.0 s away (same tick) would need 13.7 / (2 * 3.0) = 2.3 m/s^2 to stop before the truck's path:
// a near conflict, still a wait.
/// @brief 멀리서 접근하며 멈출 수 있는 차량보다 먼저 통과
TEST(SpeedDecision,AFarMovingVehicleThatCanStopLetsTheTruckGoFirst) {
    const Case c;
    const auto w=c.sweep();
    pr::SpeedSettings set;
    pr::SpeedInputs in;in.t=0;in.speed=0;in.s_now=w.wait_s;in.caps={{0.f,3.f}};in.what="turn x";
    const auto decide=[&](const TrafficObject& o) {
        return pr::decide(w,pr::predict(pr::actors_from({o},nullptr,0),pr::PredictContext{},pr::PredictSettings{}),in,set);
    };
    const auto far=decide(cruising(2161667113808,arrive_x+13.9*15.5,13.9));
    const auto* fc=cell_of(far,2161667113808);
    ASSERT_NE(fc,nullptr)<<far.text;
    EXPECT_NEAR(fc->t_in,15.5,1.0);
    EXPECT_EQ(far.plan,pr::Plan::Go)<<far.text;
    EXPECT_NE(far.text.find("first before vehicle 2161667113808"),std::string::npos)<<far.text;
    pr::SpeedSettings off=set;off.first_yield_decel_mps2=0;
    EXPECT_EQ(pr::decide(w,pr::predict(pr::actors_from({cruising(2161667113808,arrive_x+13.9*15.5,13.9)},nullptr,0),pr::PredictContext{},pr::PredictSettings{}),in,off).plan,
              pr::Plan::Wait);
    const auto near=decide(cruising(2162010901120,arrive_x+13.7*3.0,13.7));
    const auto* nc=cell_of(near,2162010901120);
    ASSERT_NE(nc,nullptr)<<near.text;
    EXPECT_NEAR(nc->t_in,3.0,.75);
    EXPECT_EQ(near.plan,pr::Plan::Wait)<<near.text;
}

// 13:31:59.9-13:32:02, turn 4e20e168708f04a7: the truck standing at a traffic light's line (the planner's stop), vehicle
// 2144537284528 at 3.3 m/s whose cell begins 24.6 s on and is still in the truck's space at the horizon's end; the log
// said "in from 24.6 s on ... the truck there inf-inf s" and waited. In the GT it did not come within the truck's later body
// in 30 s. A moving vehicle does not stay: its cell ends, and the turn does not wait for it behind the line. A vehicle
// standing on the path stays (its cell has no end).
/// @brief 예측 종료 시점에 움직이던 차량을 정지 장애물로 고정하지 않음
TEST(SpeedDecision,AMovingVehicleAtTheHorizonsEndDoesNotStay) {
    const Case c;
    const auto w=c.sweep();
    pr::SpeedSettings set;
    pr::SpeedInputs in;in.t=0;in.speed=0;in.s_now=w.wait_s-5;in.caps={{0.f,3.f}};in.what="turn x";
    in.stop_line_s=w.path_s_at(in.s_now+w.front_m+in.stop_margin_m);
    const auto d=pr::decide(w,pr::predict(pr::actors_from({cruising(2144537284528,arrive_x+3.3*24.6,3.3)},nullptr,0),pr::PredictContext{},
                                          pr::PredictSettings{}),in,set);
    const auto* cell=cell_of(d,2144537284528);
    ASSERT_NE(cell,nullptr)<<d.text;
    EXPECT_NEAR(cell->t_in,24.6,1.0);
    EXPECT_TRUE(std::isfinite(cell->t_out));
    EXPECT_EQ(d.plan,pr::Plan::Go)<<d.text;
    const auto standing=pr::predict(pr::actors_from({car(5,65,2.6,0,0)},nullptr,0),pr::PredictContext{},pr::PredictSettings{});
    bool stays=false;
    for(const auto& k:pr::st_conflicts(w,standing)) stays|=k.front==5 && std::isinf(k.t_out);
    EXPECT_TRUE(stays);
}

/// @brief 현재 감속으로는 충돌 지점 전에 멈춰도 등속 경로가 겹치면 기다리고, 실제로 비켜 서면 출발한다.
TEST(SpeedDecision,BrakingBeforeTheCellIsNotAStop) {
    const Case c;
    const auto w=c.sweep();
    pr::SpeedSettings set;
    pr::SpeedInputs in;in.t=0;in.speed=0;in.s_now=w.wait_s;in.caps={{0.f,3.f}};in.what="turn x";
    const auto decide=[&](double t_in,double accel) {
        auto o=cruising(2463260767472,arrive_x+13.4*t_in,13.4);o.accel=accel;
        return pr::decide(w,pr::predict(pr::actors_from({o},nullptr,0),pr::PredictContext{},pr::PredictSettings{}),in,set);
    };
    const auto braking=decide(5.5,-1.6);
    EXPECT_EQ(braking.plan,pr::Plan::Wait)<<braking.text;
    const auto cruise=decide(5.5,0);
    const auto* cc=cell_of(cruise,2463260767472);
    ASSERT_NE(cc,nullptr)<<cruise.text;
    EXPECT_NEAR(cc->t_in,5.5,1.0);
    EXPECT_EQ(cruise.plan,pr::Plan::Wait)<<cruise.text;
    EXPECT_EQ(decide(3.0,-1.6).plan,pr::Plan::Wait);
    auto stopped=pr::actors_from({cruising(2463260767472,arrive_x+18,0)},nullptr,0);
    stopped.front().stopped_s=4;
    EXPECT_EQ(pr::decide(w,pr::predict(stopped,{},{}),in,set).plan,pr::Plan::Go);
}

/// @brief 같은 차라도 두 지점의 우선권이 다르며 둘을 덮는 칸은 상대가 먼저인 쪽을 따른다.
TEST(SpeedDecision,PriorityAtEachCrossing) {
    const pr::PointRights rights{
        {42,{39,45,pr::Right::Theirs,{{77,pr::Right::Theirs}}}},
        {58,{55,61,pr::Right::Theirs,{{77,pr::Right::Ours}}}}
    };
    const Case c;
    pr::SweepOptions opts;
    opts.zones={{55,61,false}};
    const auto w=pr::ego_sweep(c.lane,junction_geometry::Vehicle{},0,&c.scene,0,150,.5,opts);
    EXPECT_EQ(pr::right_at(rights,77,62,63,w),pr::Right::Ours);
    EXPECT_EQ(pr::right_at(rights,77,62,63,c.sweep()),pr::Right::Theirs);
    EXPECT_EQ(pr::right_at(rights,77,50,65,w),pr::Right::Ours);
    EXPECT_EQ(pr::right_at(rights,77,44,60,w),pr::Right::Theirs);
    EXPECT_EQ(pr::right_at(rights,78,50,65,w),pr::Right::Theirs);
    // 1217-023144, 18721: 다른 흐름의 기본 우선권은 확인된 상대의 우선권을 덮지 않는다.
    auto adjacent=rights;
    adjacent.at(42).actors.clear();
    EXPECT_EQ(pr::right_at(adjacent,77,44,60,w),pr::Right::Ours);
    // 18636: 다른 합류로에 예측 여유만 걸쳤다. 차체가 직접 걸린 경우와 구분한다.
    EXPECT_EQ(pr::right_at(adjacent,77,40,43,w,true),pr::Right::Ours);
    EXPECT_EQ(pr::right_at(adjacent,77,40,43,w,false),pr::Right::Theirs);
}

/// @brief 두 길 사이 10 m에는 트레일러까지 들어가지 않는다. 54 m이면 먼저 건넌 뒤 다음 길 앞에서 양보한다.
TEST(SpeedDecision,WaitBetweenCrossingsOnlyIfTheRigFits) {
    const Case c;
    const auto crossing=[&](double x,double s,double speed,double y) {
        pr::SweepOptions opts;
        opts.trailer=true;
        opts.zones={{39,45,true},{x-3,x+3,true}};
        const auto w=pr::ego_sweep(c.lane,junction_geometry::Vehicle{},0,&c.scene,0,150,.5,opts);
        const pr::PointRights rights{{42,{39,45,pr::Right::Theirs,{}}},{x,{x-3,x+3,pr::Right::Theirs,{}}}};
        pr::SpeedInputs in;
        in.s_now=s;in.speed=speed;in.caps={{0,8}};in.rights=&rights;
        const auto p=pr::predict(pr::actors_from({car(77,x,y,-pi/2,5)},nullptr,0),{},{});
        return pr::decide(w,p,in,{});
    };
    const auto joined=crossing(58,30,0,35);
    EXPECT_EQ(joined.plan,pr::Plan::Wait)<<joined.text;
    const auto split=crossing(102,30,0,65);
    EXPECT_EQ(split.plan,pr::Plan::Go)<<split.text;
    const auto inside=crossing(102,40,3,50);
    EXPECT_TRUE(inside.inside);
    EXPECT_NE(inside.plan,pr::Plan::Go)<<inside.text;
    const auto gap=crossing(102,92,0,20);
    ASSERT_EQ(gap.plan,pr::Plan::Wait)<<gap.text;
    EXPECT_GE(gap.wait_s,92);
    EXPECT_LT(gap.wait_s,99);
}

/// @brief 같은 지도 구역의 먼 교차 차량이 먼저 빠지면 출발하고 진입 뒤 실제로 시간이 겹치면 그 앞에서 멈춘다.
TEST(SpeedDecision,StopsForTheCrossingRatherThanTheStartOfTheMapZone) {
    const Case c;
    pr::SweepOptions opts;
    opts.zones.push_back({30,100,true});
    const auto w=pr::ego_sweep(c.lane,junction_geometry::Vehicle{},0,&c.scene,0,150,.5,opts);
    pr::SpeedInputs in;
    in.s_now=w.wait_s;in.speed=0;in.caps={{0,8}};
    const auto crossing=[&](double y) {
        const auto p=pr::predict(pr::actors_from({car(31,75,y,-pi/2,4)},nullptr,0),{},{});
        return pr::decide(w,p,in,{});
    };
    const auto early=crossing(24);
    EXPECT_EQ(early.plan,pr::Plan::Go)<<early.text;
    in.previous=&early;
    in.s_now=40;in.speed=3;
    const auto overlap=crossing(28);
    EXPECT_TRUE(overlap.inside);
    ASSERT_EQ(overlap.plan,pr::Plan::Wait)<<overlap.text;
    EXPECT_LT(overlap.wait_s,75);
}

/// @brief 트레일러까지 시간 여유를 두고 먼저 지나갈 수 있으면 진입 감속으로 충돌 시간을 만들지 않는다.
TEST(SpeedDecision,ClearsTheCrossingBeforeTrafficArrives) {
    const Case c;
    pr::SweepOptions opts;
    opts.zones.push_back({30,100,true});
    opts.trailer=true;
    const auto w=pr::ego_sweep(c.lane,junction_geometry::Vehicle{},0,&c.scene,0,150,.5,opts);
    pr::SpeedInputs in;
    in.speed=9;in.caps={{0,9}};
    const auto crossing=[&](double y) {
        const auto p=pr::predict(pr::actors_from({car(31,48,y,-pi/2,10)},nullptr,0),{},{});
        return pr::decide(w,p,in,{});
    };
    const auto early=crossing(100);
    ASSERT_EQ(early.plan,pr::Plan::Go)<<early.text;
    ASSERT_GE(early.deciding,0);
    const auto& hit=early.conflicts[size_t(early.deciding)];
    EXPECT_LT(early.ego_out,hit.t_in-hit.margin_s);
    EXPECT_FALSE(early.approach);
    // 한 차가 먼저 빠진 뒤 다음 차가 들어오기 전까지 같은 여유가 남는다.
    const auto gap=pr::predict(pr::actors_from({car(30,48,0,-pi/2,10),car(31,48,100,-pi/2,10)},nullptr,0),{},{});
    const auto between=pr::decide(w,gap,in,{});
    EXPECT_EQ(between.plan,pr::Plan::Go)<<between.text;
    EXPECT_FALSE(between.approach);
    const auto overlap=crossing(65);
    EXPECT_NE(overlap.plan,pr::Plan::Go)<<overlap.text;
}
