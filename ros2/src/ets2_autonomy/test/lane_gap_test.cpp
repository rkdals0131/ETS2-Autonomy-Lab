/// 검증 수준: 단위 시험
// The lane change gap rule (control/lane_gap.hpp) shared by drive_speed and the planner. The
// two reference copies below are the rules as they were before they were merged (drive_speed's
// gap lambda and planning/world.hpp's gap_problem, 2026-11-22): the shared function must give
// drive_speed's answers exactly, and the planner's differences are pinned case by case.
#include "control/lane_gap.hpp"
#include "planning/world.hpp"
#include <gtest/gtest.h>
#include <random>
#include <utility>

namespace {
// A straight lane along x at lateral offset y, s = x + 300.
LanePath straight(double y) {
    std::vector<std::array<double,2>> xy;
    for(double x=-300;x<=600;x+=5) xy.push_back({x,y});
    return LanePath(xy,3.5);
}

// drive_speed's gap lambda and other_level lambda before the move, verbatim but for the captures
// (ego_z and the RoadGrade's grade) made parameters.
std::pair<std::string,uint64_t> node_gap_before(const std::vector<TrafficObject>& actors,const LanePath& target,double s,double front,double rear,double v,
                                                double ego_z,double grade) {
    const auto other_level=[&](const TrafficObject& a,double ahead) {
        if(!std::isfinite(a.z) || !std::isfinite(a.height)) return false;
        const double road=ego_z+std::tan(std::isfinite(grade)?grade:0.0)*ahead;
        return std::abs(a.z-a.height/2-road)>4;
    };
    for(const auto& a:actors) {
        const auto p=target.project(a.x,a.y,std::max(0.0,s-200),s+200);
        if(!(p.d<=(target.width+a.width)/2) || other_level(a,p.s-s)) continue;
        const auto& A=target.points[p.segment];const auto& B=target.points[p.segment+1];
        if(std::cos(a.yaw-std::atan2(B.y-A.y,B.x-A.x))<=0) continue;
        const auto ahead=p.s-a.length/2-(s+front),behind=(s-rear)-(p.s+a.length/2);
        if(ahead>=0) {if(ahead<5+.5*v+3*std::max(0.0,v-a.speed)) return {"vehicle ahead at "+std::to_string(int(ahead))+" m",a.id};}
        else if(behind>=0) {if(behind<5+3*std::max(0.0,a.speed-v)) return {"vehicle behind at "+std::to_string(int(behind))+" m",a.id};}
        else return {"vehicle beside",a.id};
    }
    return {"",0};
}

// planning/world.hpp's gap_problem before the move, verbatim.
std::string planner_gap_before(const planning::World& w,const LanePath& target,double front=6,double rear=15) {
    const auto me=target.project(w.x,w.y);
    for(const auto& a:w.objects) {
        const auto p=target.project(a.x,a.y,std::max(0.0,me.s-200),me.s+200);
        if(!(p.d<=(target.width+a.width)/2)) continue;
        const auto& A=target.points[p.segment];const auto& B=target.points[p.segment+1];
        if(std::cos(a.yaw-std::atan2(B.y-A.y,B.x-A.x))<=0) continue;
        if(std::isfinite(a.z) && std::isfinite(a.height) && std::abs(a.z-a.height/2-(w.z+std::tan(w.grade)*(p.s-me.s)))>4) continue;
        const double ahead=p.s-a.length/2-(me.s+front),behind=(me.s-rear)-(p.s+a.length/2),v=std::max(0.0,w.speed);
        if(ahead>=0) {if(ahead<5+.5*v+3*std::max(0.0,v-a.speed)) return "vehicle ahead";}
        else if(behind>=0) {if(behind<5+3*std::max(0.0,a.speed-v)) return "vehicle behind";}
        else return "vehicle beside";
    }
    return "";
}

// A Scania S 6x2 with the tag axle down: base_link on the drive axle, the rear point 0.5 m behind
// it, the steering axle 3.7 m ahead, front_overhang_m 1.5 (front bumper 5.2 m ahead of base_link).
constexpr double rear_x=-.5,truck_front=3.7+1.5;
// drive_speed's arguments for a truck at base_link x on the straight lane.
struct NodeQuery {double s,front,rear;};
NodeQuery node_query(double x,bool trailer) {return {x+rear_x+300,truck_front-rear_x,trailer?15.0:3.0};}
} // namespace

/// @brief 기존 실행기와 차로 변경 여유 공간 및 방해 차량 판정 대조
TEST(LaneGap,SameAnswersAsDriveSpeedsGapCheck) {
    // Random traffic around a truck on a curved two-lane road (target lane left of a gentle arc),
    // some vehicles oncoming, some on another level, some without heights.
    std::mt19937 random(7);
    std::uniform_real_distribution<double> u(0,1);
    std::vector<std::array<double,2>> xy;
    for(double t=0;t<=900;t+=3) xy.push_back({t,3.5+.0004*t*t/10});
    const LanePath target(xy,3.5);
    int answers[4]{};
    for(int scene=0;scene<4000;++scene) {
        std::vector<TrafficObject> actors;
        const int n=int(u(random)*6);
        for(int i=0;i<n;++i) {
            const double x=300+(u(random)-.5)*160,lane=u(random)<.6?target.at(x).y:target.at(x).y-3.5*(u(random)<.5?1:-1);
            TrafficObject a{uint64_t(i+1),x,lane+(u(random)-.5)*1.2,u(random)<.85?.02+(u(random)-.5)*.2:std::numbers::pi,u(random)*35,4+u(random)*14,1.8+u(random)*.8};
            if(u(random)<.7) {a.z=u(random)<.15?9:(u(random)-.5)*3;a.height=1.5+u(random)*2.5;}
            actors.push_back(a);
        }
        const double s=300+(u(random)-.5)*4,front=5+u(random),rear=u(random)<.5?15:3,v=std::max(0.0,(u(random)-.1)*30);
        const double ego_z=(u(random)-.5)*2,grade=u(random)<.2?NAN:(u(random)-.5)*.1;
        const auto before=node_gap_before(actors,target,s,front,rear,v,ego_z,grade);
        const auto now=lane_gap(actors,target,s,front,rear,v,ego_z,grade);
        ASSERT_EQ(lane_gap_text(now),before.first)<<scene;
        ASSERT_EQ(now.id,before.second)<<scene;
        ++answers[now.kind];
    }
    // Every answer occurs.
    for(const int count:answers) EXPECT_GT(count,100);
}

/// @brief 방해 차량의 위치와 다른 층의 차량 구별
TEST(LaneGap,TextsBlockerAndOtherLevel) {
    const auto left=straight(3.5);
    const auto [s,front,rear]=node_query(0,true);
    std::vector<TrafficObject> actors{{4,30,3.5,0,10,12,2.5}};
    // 30 - 6 - 5.2 = 18.8 m ahead of the bumper, closing at 10 m/s from 20: needs 5 + 10 + 30.
    auto g=lane_gap(actors,left,s,front,rear,20,0,0);
    EXPECT_EQ(lane_gap_text(g),"vehicle ahead at 18 m");EXPECT_EQ(g.id,4u);EXPECT_STREQ(g.what(),"vehicle ahead");
    actors[0].z=8;actors[0].height=3;                              // underside 6.5 m up: an overpass
    EXPECT_TRUE(lane_gap(actors,left,s,front,rear,20,0,0).free());
    EXPECT_TRUE(lane_gap(actors,left,s,front,rear,20,0,NAN).free());  // unknown grade: level
    EXPECT_FALSE(lane_gap(actors,left,s,front,rear,20,0,.1).free());  // uphill: the road is 3.1 m up 30.5 m on
    EXPECT_FALSE(lane_gap(actors,left,s,front,rear,20,6,0).free());   // the truck on the bridge too
    actors[0].z=actors[0].height=NAN;actors[0].yaw=std::numbers::pi; // oncoming: not in the lane
    EXPECT_TRUE(lane_gap(actors,left,s,front,rear,20,0,0).free());
    EXPECT_EQ(lane_gap_text({}),"");
}

// What changed for the planner: drive_speed's reference point and rear instead of base_link with
// front 6 m and rear 15 m. Each case is one where the two rules gave different answers.
/// @brief 계획기와 제어기가 같은 간격 기준으로 변경 가능 여부 판단
TEST(LaneGap,PlannerNowUsesTheExecutorsNumbers) {
    const auto left=straight(3.5);
    planning::World w;w.x=0;w.y=0;w.speed=20;
    const auto node=[&](bool trailer) {const auto q=node_query(0,trailer);return lane_gap(w.objects,left,q.s,q.front,q.rear,w.speed,w.z,w.grade);};
    // 1. No trailer: drive_speed's rear is 3 m behind the rear point, the planner's was 15 m.
    //    A car whose front is 9.75 m behind base_link, same speed.
    w.objects={{1,-12,3.5,0,20,4.5,1.8}};
    EXPECT_TRUE(node(false).free());
    EXPECT_EQ(planner_gap_before(w,left),"vehicle beside");
    w.gap_front_m=truck_front;w.gap_rear_m=3;
    EXPECT_EQ(planning::gap_problem(w,left),"");
    // 2. The front: the bumper 5.2 m ahead (drive_speed) against 6 m. A car 15.3 m ahead of
    //    the bumper at the same speed needs 5 + 10 m.
    w.objects={{2,20.5+2.25,3.5,0,20,4.5,1.8}};
    w.gap_front_m=6;w.gap_rear_m=15;
    EXPECT_TRUE(node(true).free());
    EXPECT_EQ(planner_gap_before(w,left),"vehicle ahead");
    w.gap_front_m=truck_front;
    EXPECT_EQ(planning::gap_problem(w,left),"");
    // 3. Left over: the planner measures from base_link, drive_speed from the rear point (0.5 m
    //    behind with the tag axle down), so the rear limit differs by that much. A car whose front
    //    is 20.3 m behind base_link at the same speed: 4.8 m behind drive_speed's limit (5 needed),
    //    5.3 m behind the planner's.
    w.objects={{3,-20.3-2.25,3.5,0,20,4.5,1.8}};
    w.gap_rear_m=15;
    EXPECT_EQ(lane_gap_text(node(true)),"vehicle behind at 4 m");
    EXPECT_EQ(planning::gap_problem(w,left),"");
    // Elsewhere the two agree; the planner's texts stay without distances.
    w.objects={{4,-30,3.5,0,30,4.5,1.8}};
    EXPECT_EQ(lane_gap_text(node(true)),"vehicle behind at 12 m");
    EXPECT_EQ(planning::gap_problem(w,left),"vehicle behind");
}

/// @brief 옆 차로의 연속된 차량 사이로 진입 가능한 첫 시점 계산
TEST(LaneGap,TimeUntilAGapComesAlongside) {
    // The truck at 9 m/s, its front bumper 5 m ahead and its rear 15 m behind, vehicles of 4 m at 13 m/s: one is in
    // the way from 15+2+(5+3*4)=34 m behind to 5+2+(5+.5*9)=16.5 m ahead.
    const LanePath lane({{0,0},{500,0}},4.5);
    const auto at=[](uint64_t id,double x,double v) {return TrafficObject{id,200+x,0,0,v,4,2};};
    const auto time=[&](const std::vector<TrafficObject>& a,double from=0) {return gap_time(a,lane,200,5,15,9,0,0,from);};
    EXPECT_EQ(time({}),0);
    EXPECT_NEAR(time({at(1,-10,13)}),6.625,1e-9);                    // (16.5+10)/4
    EXPECT_NEAR(time({at(1,-10,13),at(2,-62,13)}),6.625,1e-9);       // the second is in the way from 7 s
    EXPECT_NEAR(time({at(2,-60,13),at(1,-10,13)}),19.125,1e-9);      // from 6.5 s, before the first is past
    EXPECT_NEAR(time({at(1,-10,13),at(2,-62,13)},8),19.625,1e-9);
    EXPECT_TRUE(std::isinf(time({at(1,0,9)})));
}

/// 옆 차로 트레일러 감지와 진입 차단
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-gap)
TEST(LaneGap,TrailerBesideTheTruckBlocksAlone) {
    // A semi on the target lane (core 0.65.0: its trailer is an entry of its own). The tractor is
    // 30 m ahead of the truck's front bumper, far enough at equal speed (5 + 0.5 * 20 = 15 m);
    // its 13.6 m trailer is beside the truck. Before 0.65.0 the trailer was missing: "free".
    const auto target=straight(3.5);
    const double s=300,front=6,rear=15,v=20;
    const TrafficObject tractor{1,s+front+30+3-300,3.5,0,20,6,2.5};
    const TrafficObject trailer{2,0,3.5,0,20,13.6,2.5,NAN,NAN,1};
    EXPECT_TRUE(lane_gap({tractor},target,s,front,rear,v,0,0).free());
    const auto gap=lane_gap({tractor,trailer},target,s,front,rear,v,0,0);
    EXPECT_EQ(gap.kind,LaneGap::Beside);EXPECT_EQ(gap.id,2u);
    // The planner's world model sees the same box.
    planning::World w;w.x=0;w.y=0;w.speed=v;w.gap_front_m=front;w.gap_rear_m=rear;w.objects={tractor,trailer};
    EXPECT_EQ(planning::gap_problem(w,target),std::string("vehicle beside"));
    w.objects={tractor};
    EXPECT_EQ(planning::gap_problem(w,target),std::string(""));
}
