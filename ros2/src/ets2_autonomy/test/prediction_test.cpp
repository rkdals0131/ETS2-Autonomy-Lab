/// 검증 수준: 구성요소 시험
/// @covers ../src/prediction/st_plan.hpp
/// @covers ../src/prediction/st_plan.cpp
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

/// @brief 주행과 일시정지 및 주차 상태별 예측 후보 구성
TEST(Predict,MovingStandingParked) {
    std::vector<pr::Actor> actors;
    auto a=[](uint64_t id,double x,double y,double yaw,double speed,uint8_t kind=pr::VehicleKind) {
        pr::Actor out;out.id=id;out.front=id;out.x=x;out.y=y;out.yaw=yaw;out.speed=speed;out.length=4.5;out.width=1.9;out.kind=kind;return out;
    };
    actors.push_back(a(1,100,3,pi,10));                    // moving toward the space
    actors.push_back(a(2,60,8,-pi/2,0));                   // standing 5 m from the space: stays or launches
    actors.push_back(a(3,58,6,-pi/2,0,pr::ParkedKind));    // parked: stays
    actors.push_back(a(4,40,20,-pi/2,0));                  // standing 17 m away: no launch, out of reach of the space
    const std::vector<pr::Xy> zone{{50,2},{60,2},{60,3},{50,3}};
    pr::PredictContext ctx;ctx.zone=&zone;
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
    pr::SpeedInputs in;in.speed=3;in.s_now=w.leave_s-13;in.caps={{0.f,3.f}};in.what="turn x";
    const auto decide=[&](std::vector<TrafficObject> traffic) {
        pr::PredictContext ctx;
        const auto p=pr::predict(pr::actors_from(traffic,nullptr,0),ctx,pr::PredictSettings{});
        return pr::decide(w,p,in,set);
    };
    // The oncoming car 600 m away: the space is free long before it comes.
    const auto far_away=decide({car(4711,600,3,pi,10)});
    EXPECT_EQ(far_away.plan,pr::Plan::Go);
    // 13 m에서 출발해 3 m/s로 접근하면 간격을 맞추려면 정지해야 한다.
    const auto near=decide({car(4711,120,3,pi,10)});
    EXPECT_EQ(near.plan,pr::Plan::Wait)<<near.text;
    in.s_now=w.wait_s-20;
    // 접근 거리가 길어져도 같은 선에 양보하고, 비면 진행한다.
    const auto farther=decide({car(4711,120,3,pi,10)});
    ASSERT_EQ(farther.plan,pr::Plan::Wait)<<farther.text;
    EXPECT_NEAR(farther.wait_s,near.wait_s,1e-6);
    EXPECT_EQ(decide({}).plan,pr::Plan::Go);
    in.speed=0;
    in.s_now=w.wait_s;
    const auto close=decide({car(4711,120,3,pi,5)});
    ASSERT_EQ(close.plan,pr::Plan::Wait)<<close.text;
    EXPECT_NEAR(close.wait_s,w.wait_s,1e-9);
    EXPECT_NEAR(close.wait_line_s,w.wait_line_s,1e-6);
    EXPECT_EQ(decide({}).plan,pr::Plan::Go);
    in.speed=3;
    in.s_now=w.leave_s-13;
    std::vector<TrafficObject> parked{car(9,65,2.6,0,0)};parked[0].parked=true;
    const auto blocked=decide(parked);
    EXPECT_EQ(blocked.plan,pr::Plan::Blocked);
    EXPECT_LE(blocked.wait_s,w.wait_s);
    // 43-1b: standing short of that line, it stays where it stands.
    in.speed=0;
    const auto still=decide(parked);
    EXPECT_EQ(still.plan,pr::Plan::Blocked);
    EXPECT_EQ(still.accel_cap_mps2,0);
    EXPECT_TRUE(std::isinf(still.enter_s));
}

/// @brief 12 m/s 차량의 제동 시간 환산값은 2초다. 상대 우선이면 반응 1초를 더하고 통과 뒤에는 1초를 둔다.
TEST(SpeedDecision,OneRuleAtBothTimeBoundaries) {
    pr::StConflict cell;
    cell.t_in=8;cell.t_out=10;cell.arrival_mps=12;
    cell.hypothesis=0;
    pr::Prediction p;p.hypotheses.resize(1);
    const auto yields=[&](double arrival,bool inside=false) {
        p.hypotheses[0].boxes={{0,0,0,0,12},{float(cell.t_in),float(12*cell.t_in),0,0,12}};
        const pr::detail::Profile path{{0,20},{0,20},{1,1}};
        cell.s_lo=arrival;cell.s_hi=15;
        return pr::occupancy(cell,p,path,inside,{}).yields(cell,{});
    };
    EXPECT_FALSE(yields(5));
    EXPECT_TRUE(yields(5.1));
    EXPECT_TRUE(yields(10.9));
    EXPECT_FALSE(yields(11));
    cell.right=pr::Right::Equal;
    EXPECT_TRUE(yields(6));
    cell.t_in=3;
    EXPECT_FALSE(yields(1,true));
    cell.right=pr::Right::Ours;
    EXPECT_FALSE(yields(1));
    cell.t_in=2.9;
    EXPECT_TRUE(yields(1));

    // 상대가 3초 뒤 도착할 때 트레일러가 2초 이내에 벗어나면 제동을 요구하지 않는다.
    p.hypotheses[0].boxes={{0,0,0,0,12},{3,36,0,0,12}};
    cell.right=pr::Right::Theirs;cell.t_in=3;cell.s_lo=1;cell.s_hi=2;
    const pr::detail::Profile path{{0,2,3},{0,2.002f,3},{1,1,1}};
    EXPECT_FALSE(pr::occupancy(cell,p,path,false,{}).yields(cell,{}));
    cell.s_hi=2.1;
    EXPECT_TRUE(pr::occupancy(cell,p,path,false,{}).yields(cell,{}));
}

/// @brief 반응 중 11.5 m를 쓰고 남은 11.2 m에서 멈추려면 약 5.9 m/s²가 필요하다.
TEST(SpeedDecision,BrakingUsesSpeedAtOccupation) {
    pr::Prediction p;p.hypotheses.resize(1);
    p.hypotheses[0].boxes={{0,0,0,0,11.5},{2.33f,22.7f,0,0,8}};
    pr::StConflict cell;cell.hypothesis=0;cell.t_in=2.33f;cell.t_out=4;cell.s_hi=10;
    const pr::detail::Profile path{{0,10},{0,10},{1,1}};
    const auto t=pr::occupancy(cell,p,path,false,{});
    EXPECT_NEAR(t.required_decel_mps2,5.904,.001);
    EXPECT_TRUE(t.yields(cell,{}));
}

/// @brief UN R79 5.6.4.7: 10 m/s 트럭 앞 간격은 1초인 10 m다. 같은 속도로 9 m 뒤면 양보하고 11 m 뒤면 들어간다.
/// 15 m/s로 27.5 m 뒤에서 오면 반응 5 m와 간격 10 m를 뺀 12.5 m에서 5 m/s를 줄이므로 1 m/s²다.
/// 가로지르는 차는 27.5-15=12.5 m 안에 서야 하므로 9 m/s²다.
TEST(SpeedDecision,AMergingVehicleKeepsOneSecondBehindTheTruck) {
    pr::Prediction p;p.hypotheses.resize(1);
    const auto at=[&](double other,double distance,double along) {
        pr::StConflict cell;cell.hypothesis=0;cell.right=pr::Right::Equal;cell.s_hi=10;
        cell.t_in=float(distance/other);cell.t_out=cell.t_in+2;cell.arrival_mps=other;cell.along=along;
        p.hypotheses[0].boxes={{0,0,0,0,float(other)},{float(cell.t_in),float(distance),0,0,float(other)}};
        const pr::detail::Profile path{{0,10},{0,100},{10,10}};
        const auto t=pr::occupancy(cell,p,path,false,{});
        return std::pair{t.required_decel_mps2,t.yields(cell,{})};
    };
    EXPECT_TRUE(at(10,9,1).second);
    EXPECT_FALSE(at(10,11,1).second);
    EXPECT_NEAR(at(15,27.5,1).first,1,1e-4);
    EXPECT_NEAR(at(15,27.5,0).first,9,1e-3);
}

/// @brief 우선인 트럭이 2초 뒤 10 m/s로 40 m 앞에 뒤끝을 두고 들어온다. 15 m/s인 상대가 지금부터 반응하면
/// 1초 뒤 2.5 m/s²로 2초 줄여 3초에 40 m를 오고, 그때 50 m에 있는 뒤끝과 1초 간격 10 m가 남는다.
/// 트레일러가 16 m면 겹침 지점은 56 m 앞이고, 그 앞에 서려면 225/82=2.74 m/s²가 든다.
TEST(SpeedDecision,AVehicleThatSeesTheTruckEarlyBrakesFromThen) {
    pr::Prediction p;p.hypotheses.resize(1);
    pr::StConflict cell;cell.hypothesis=0;cell.right=pr::Right::Ours;cell.along=1;cell.behind_m=16;
    cell.s_lo=20;cell.s_hi=60;cell.t_in=float(56./15);cell.t_out=10;cell.arrival_mps=15;
    p.hypotheses[0].boxes={{0,0,0,0,15},{float(56./15),56,0,0,15}};
    const pr::detail::Profile path{{0,10},{0,100},{10,10}};
    EXPECT_NEAR(pr::occupancy(cell,p,path,false,{}).required_decel_mps2,2.5,1e-3);
}

/// @brief 옆길에서 돌아 나오는 8 m/s 차가 겹침 지점 24 m 앞에 있다. 트레일러 21 m 뒤로 붙을 간격은 없지만
/// 반응 8 m 뒤 남은 16 m에서 2 m/s²로 설 수 있으므로 트럭이 들어간다.
TEST(SpeedDecision,AVehicleWithoutRoomBehindTheTrailerMayStopBeforeTheOverlap) {
    pr::Prediction p;p.hypotheses.resize(1);
    pr::StConflict cell;cell.hypothesis=0;cell.right=pr::Right::Equal;cell.along=1;cell.behind_m=21;
    cell.s_hi=20;cell.t_in=3;cell.t_out=6;cell.arrival_mps=8;
    p.hypotheses[0].boxes={{0,0,0,0,8},{3,24,0,0,8}};
    const pr::detail::Profile path{{0,10},{0,80},{8,8}};
    const auto t=pr::occupancy(cell,p,path,false,{});
    EXPECT_NEAR(t.required_decel_mps2,2,1e-4);
    EXPECT_FALSE(t.yields(cell,{}));
}

/// @brief 한 시정수 뒤 가속도 오차는 처음의 1/e다. 구르기 전후 같은 응답을 쓰고 제동은 바로 적용한다.
TEST(SpeedDecision,AccelerationRisesFromTheMeasuredValue) {
    const auto next=[](double v,double a,double target) {
        return pr::detail::drive(0,v,.42,.42,10,.7,1,a,
                                 [target](double,double){return target;}).v.back();
    };
    const double gain=1-std::exp(-1.);
    for(double v:{0.,.09,.11}) EXPECT_NEAR(next(v,.2,8),v+.42*(.2+.5*gain),1e-6);
    EXPECT_NEAR(next(3,.7,0),3-.42,1e-6);
}

/// @brief 4 m/s로 4초 뒤 12 m에 닿는 감속은 0.5 m/s²다. 8 m에서는 정지 제동과 같다.
TEST(SpeedDecision,TimedArrivalAndStopUseTheSameAccelerationLimit) {
    EXPECT_DOUBLE_EQ(pr::yield_accel(12,4,4),-.5);
    EXPECT_DOUBLE_EQ(pr::yield_accel(8,4,4),-1);
    EXPECT_DOUBLE_EQ(pr::yield_accel(8,4,INFINITY),-1);
    EXPECT_DOUBLE_EQ(pr::yield_accel(6,0,4),.75);
    EXPECT_DOUBLE_EQ(pr::yield_accel(0,0,INFINITY),0);
}

/// @brief 6 m/s에서 2.5 m/s²로 제동하면 7.2 m가 필요하다. 다른 길을 막기까지 7 m면 통과하고 8 m면 양보한다.
TEST(SpeedDecision,ReconsiderUntilTheTruckCannotStop) {
    const Case c;
    pr::SweepOptions opts;opts.zones={{72,78,true}};
    const auto w=pr::ego_sweep(c.lane,junction_geometry::Vehicle{},0,&c.scene,0,150,.5,opts);
    pr::SpeedInputs in;in.speed=6;in.caps={{0,6}};
    const auto p=pr::predict(pr::actors_from({car(31,75,10,-pi/2,4)},nullptr,0),{},{});
    const auto cells=pr::st_conflicts(w,p);
    ASSERT_FALSE(cells.empty());
    in.s_now=w.leave_s-7;
    EXPECT_EQ(pr::decide(w,p,in,{}).plan,pr::Plan::Go);
    in.s_now=w.leave_s-8;
    EXPECT_NE(pr::decide(w,p,in,{}).plan,pr::Plan::Go);
    EXPECT_EQ(pr::decide(w,{},in,{}).plan,pr::Plan::Go);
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
    pr::SpeedInputs in;in.speed=3;in.s_now=w.leave_s-13;in.caps={{0.f,3.f}};in.what="turn x";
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
    pr::SpeedInputs in;in.speed=0;in.s_now=62;in.caps={{0.f,3.f}};in.what="turn x";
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

/// @brief 정차 차량은 실제로 경로와 겹칠 때만 진입 차단
TEST(SpeedDecision,AStandingVehicleBlocksOnlyWhereItTouchesThePath) {
    const Case c;
    const auto w=c.sweep();
    pr::SpeedSettings set;
    pr::SpeedInputs in;in.speed=3;in.s_now=w.leave_s-13;in.caps={{0.f,3.f}};in.what="turn x";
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
}

namespace {
// A car on the oncoming lane (y 3, heading -x): in this scene its grown box first meets the truck's space with the car at
// about x 109, so a car at arrive_x + v t has its cell begin about t on (each test checks t_in against the logged value).
constexpr double arrive_x=109;
TrafficObject cruising(uint64_t id,double x,double speed) {auto o=car(id,x,3,pi,speed);o.accel=0;return o;}
const pr::StConflict* cell_of(const pr::SpeedDecision& d,uint64_t id) {
    for(const auto& cell:d.conflicts) if(cell.front==id) return &cell;
    return nullptr;
}
} // namespace
/// @brief 예측 종료 시점에 움직이던 차량을 정지 장애물로 고정하지 않음
TEST(SpeedDecision,AMovingVehicleAtTheHorizonsEndDoesNotStay) {
    const Case c;
    const auto w=c.sweep();
    pr::SpeedSettings set;
    pr::SpeedInputs in;in.speed=0;in.s_now=w.wait_s-5;in.caps={{0.f,3.f}};in.what="turn x";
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
    pr::SpeedInputs in;in.speed=0;in.s_now=w.wait_s;in.caps={{0.f,3.f}};in.what="turn x";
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
    // 첫 길을 이미 막고 있다면 10 m 틈에서 정지하지 않는다. 54 m 틈에서는 다시 양보한다.
    EXPECT_EQ(crossing(58,40,0,30).plan,pr::Plan::Go);
    EXPECT_EQ(crossing(102,40,0,65).plan,pr::Plan::Wait);
    pr::SweepOptions options;options.trailer=true;
    const auto rig=pr::ego_sweep(c.lane,junction_geometry::Vehicle{},0,&c.scene,0,150,.5,options);
    const auto split=crossing(102,30,0,65);
    // 두 번째 길의 선을 미리 내더라도 첫 길을 막지 않고 두 번째 길 앞에서 설 수 있다.
    ASSERT_EQ(split.plan,pr::Plan::Wait)<<split.text;
    EXPECT_GT(split.wait_s-rig.rear_m,45);
    EXPECT_LT(split.wait_s+rig.front_m,99);
    const auto inside=crossing(102,40,3,50);
    EXPECT_TRUE(inside.inside);
    EXPECT_NE(inside.plan,pr::Plan::Go)<<inside.text;
    const auto gap=crossing(102,92,0,20);
    ASSERT_EQ(gap.plan,pr::Plan::Wait)<<gap.text;
    EXPECT_GE(gap.wait_s,92);
    EXPECT_LT(gap.wait_s,99);
}

/// @brief 같은 지도 구역의 먼 교차 차량이 먼저 빠지면 출발하고 이미 진입해 설 곳이 없으면 통과한다.
TEST(SpeedDecision,TimesTheCrossingRatherThanTheStartOfTheMapZone) {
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
    in.s_now=40;in.speed=3;
    const auto overlap=crossing(28);
    EXPECT_TRUE(overlap.inside);
    EXPECT_EQ(overlap.plan,pr::Plan::Go)<<overlap.text;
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

    EXPECT_FALSE(std::isfinite(early.wait_line_s));
    // 한 차가 먼저 빠진 뒤 다음 차가 들어오기 전까지 같은 여유가 남는다.
    const auto gap=pr::predict(pr::actors_from({car(30,48,0,-pi/2,10),car(31,48,100,-pi/2,10)},nullptr,0),{},{});
    const auto between=pr::decide(w,gap,in,{});
    EXPECT_EQ(between.plan,pr::Plan::Go)<<between.text;
    const auto overlap=crossing(65);
    EXPECT_NE(overlap.plan,pr::Plan::Go)<<overlap.text;
}
