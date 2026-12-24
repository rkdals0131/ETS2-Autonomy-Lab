/// 검증 수준: 단위 시험
// The ACC lead from the traffic (control/lead_selection.hpp): hand-made scenes.
#include "control/lead_selection.hpp"
#include "control/lead_tracker.hpp"
#include "control/acc_mpc.hpp"
#include "control/acc_leads.hpp"
#include <gtest/gtest.h>
#include <limits>
#include <numbers>

namespace {
LanePath straight(double y,double width=3.5) {
    std::vector<std::array<double,2>> xy;
    for(double x=-100;x<=600;x+=5) xy.push_back({x,y});
    return LanePath(xy,width);
}
// The default PID following: front axle 3.7 m, 5 m standstill, 1.8 s, gain 0.3.
LeadFollowing pid(double speed) {return {false,0,speed,3.7,5,1.8,.3};}
LeadFollowing mpc(double speed,double front_offset) {return {true,front_offset,speed,3.7,5,1.8,.3};}
// The truck at base_link (x, y) heading yaw, on lane (tracked from its rear point 0.5 m behind).
LeadView on_lane(LanePath& lane,double x,double y,double yaw=0) {
    const auto p=lane.track(x-.5*std::cos(yaw),y-.5*std::sin(yaw));
    return {&lane,true,lane.offset(x,y,p.s),x,y,yaw,0,0};
}
} // namespace

/// 경로 7을 유지한 채 경로 6으로 넘어간 트럭 앞의 정차 승용차를 옆 차로 긴 차량이 가리지 않는다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-follow)
TEST(LeadSelection,StoppedCarInOccupiedLane) {
    auto lane=straight(-4.5,4.5);lane.path_id=7;
    const auto view=on_lane(lane,0,0);
    for(const auto [x,side,speed]:{std::array{28.7,21.3,8.77},std::array{12.77,9.,1.48},
                                   std::array{9.8,6.1,1.48},std::array{6.8,3.2,1.48}}) {
        const auto lead=select_lead({{6,x,-.2,0,0,4.27,1.78},{7,side,-4.6,0,3.2,12.1,2.7}},
                                    view,mpc(speed,4.658),{15.14});
        EXPECT_EQ(lead.id,6u);
        EXPECT_NEAR(lead.gap,x-4.658-4.27/2,.01);
    }
}

/// 5단 공회전으로 전진할 때 약한 외부 감속 요청이 정차차 앞의 제동을 풀지 않는다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-resume)
TEST(LeadSelection,BrakeForStoppedCarAtIdle) {
    AccMpc acc;AccMpc::Input in;
    in.enable=true;in.set_speed_mps=15.14;in.ego_speed_mps=5.3/3.6;in.gear=5;in.engine_rpm=550;
    in.lead_valid=true;in.lead_gap_m=9.8-4.658-4.27/2;
    in.accel_request_mps2=acc_leads::protect_vehicle(-.06,in.lead_gap_m,0,in.ego_speed_mps);
    EXPECT_LE(in.accel_request_mps2,-1.25);
    EXPECT_EQ(acc_leads::protect_vehicle(-4,3,0,1.48),-4);
    EXPECT_EQ(acc_leads::protect_vehicle(.5,10,0,1.48),.5);
    EXPECT_EQ(acc_leads::protect_vehicle(.5,3,3,1.48),.5);
    for(int i=0;i<5;++i) acc.update(in,i*.05);
    EXPECT_GT(acc.output().brake,0);
    EXPECT_EQ(acc.output().throttle,0);
}

/// 회전교차로에서 앞 모서리에 걸쳐 선 차의 범퍼 간격이 음수일 때 정속 주행으로 다가가지 않는다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-follow)
TEST(LeadSelection,StoppedCarOverlapsTheFrontBumper) {
    // The bumper gap and the truck's speed 1.5, 1.1 and 0.3 s before a contact in the simulator.
    for(const auto [gap,speed]:{std::array{-1.8,.33},std::array{-2.0,.51},std::array{-2.5,.86}}) {
        AccMpc acc;AccMpc::Input in;
        in.enable=true;in.set_speed_mps=8;in.ego_speed_mps=speed;in.gear=1;in.engine_rpm=900;
        in.lead_valid=true;in.lead_gap_m=gap;
        in.accel_request_mps2=acc_leads::overlap_brake(gap,0,speed);
        for(int i=0;i<5;++i) acc.update(in,i*.05);
        EXPECT_GT(acc.output().brake,0);
        EXPECT_EQ(acc.output().throttle,0);
    }
    EXPECT_TRUE(std::isnan(acc_leads::overlap_brake(2,0,1)));
    EXPECT_TRUE(std::isnan(acc_leads::overlap_brake(-2,3,1)));
}

/// 합류로에서 돌아 들어오는 차를 차로 폭 안에 들어오기 전에 앞차로 본다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-cut-in)
TEST(LeadSelection,VehicleTurningIntoTheLane) {
    auto lane=straight(0);
    auto view=on_lane(lane,0,0);
    constexpr double deg=std::numbers::pi/180;
    // 11.4 m/s, 9.4 m to the right and 30.8 deg across the lane, 2.2 s before a contact in the simulator.
    const auto lead=[&](double y,double angle,double rate) {
        const TrafficObject now{3,22,y,angle*deg,11.4,5,2};
        auto before=now;before.yaw=(angle-.25*rate)*deg;before.x-=2.45;before.y-=1.5;
        cut_in::History history;history.update(0,{before});history.update(.25,{now});
        view.history=&history;view.t=.25;
        return select_lead({now},view,mpc(15.8,5.7),{25});
    };
    // Turning 9.7 deg/s back towards the lane: 8.2 m to the left in 2 s.
    const auto joins=lead(-9.4,30.8,-9.7);
    EXPECT_EQ(joins.id,3u);EXPECT_NEAR(joins.speed,9.8,.05);EXPECT_NEAR(joins.gap,22.5-2.5-5.7,.1);
    EXPECT_FALSE(lead(-9.4,30.8,-20).id);   // turned along the lane after 1.5 s, 4.6 m further left
    EXPECT_FALSE(lead(-3.7,0,0).id);        // along the lane beside
    EXPECT_FALSE(lead(-3.7,-5,0).id);       // away from it
    lane.lane_rank=0;lane.lane_count=2;     // another lane between: it enters that one first
    EXPECT_FALSE(lead(-9.4,30.8,-9.7).id);
    EXPECT_FALSE(lead(-3.6,11,3.4).id);
    EXPECT_EQ(lead(-3.4,11,0).id,3u);       // 4.35 m further left from that lane's near half
}

/// 길이 꺾이는 곳에서 옆 차로를 그대로 따라 도는 차는 들어오는 차가 아니다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-cut-in)
TEST(LeadSelection,VehicleKeepingTheNextLaneThroughABend) {
    // The map's lane at an S bend in Erfurt and a vehicle on the next one, 4.2 to 4.7 m beside all along, every .2 s.
    const LanePath bend({{1077.81,-315.33},{1075.27,-316.8},{1072.72,-318.26},{1070.17,-319.71},{1067.62,-321.15},{1065.05,-322.58},
        {1062.48,-324.0},{1059.91,-325.41},{1058.63,-326.2},{1057.43,-327.11},{1056.28,-328.12},{1055.16,-329.19},{1054.06,-330.3},
        {1052.96,-331.4},{1051.84,-332.47},{1050.69,-333.48},{1049.48,-334.4},{1048.21,-335.18},{1046.89,-335.9},{1044.26,-337.33},
        {1041.62,-338.77},{1038.99,-340.2},{1037.67,-340.92}},4.5);
    const std::vector<std::array<double,4>> track{
        {1060.83,-319.76,-2.639,8.65},{1059.36,-320.62,-2.629,8.37},{1057.98,-321.52,-2.591,8.18},
        {1056.64,-322.47,-2.535,8.12},{1055.31,-323.46,-2.465,8.29},{1053.97,-324.51,-2.405,8.45},
        {1052.66,-325.66,-2.375,8.52},{1051.35,-326.85,-2.373,8.67},{1050.01,-328.03,-2.401,8.69},
        {1048.65,-329.13,-2.459,8.54},{1047.24,-330.18,-2.532,8.86},{1045.74,-331.22,-2.596,9.21},
        {1044.15,-332.23,-2.634,9.54},{1042.46,-333.19,-2.644,9.86},{1040.7,-334.15,-2.643,10.17}};
    cut_in::History history;
    for(size_t i=0;i<track.size();++i) {
        const TrafficObject a{108,track[i][0],track[i][1],track[i][2],track[i][3],6.52,2.1};
        history.update(.2*double(i),{a});
        EXPECT_FALSE(cut_in::entering(bend,bend.project(a.x,a.y),a,history,.2*double(i)))<<i;
    }
    // One that did change lanes on a straight road, 12.6 m/s: 4.41 m beside at .025 rad, .4 s later 4.27 m at .042 rad.
    const auto lane=straight(0,4.5);
    const TrafficObject before{314,0,-4.41,.025,12.55,5,2},now{314,5.03,-4.27,.042,12.61,5,2};
    cut_in::History changing;changing.update(0,{before});changing.update(.4,{now});
    EXPECT_TRUE(cut_in::entering(lane,lane.project(now.x,now.y),now,changing,.4));
}

/// 진입로에서 비스듬히 와서 새로 생기는 옆 차로에 서는 차는 들어오는 차가 아니다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-cut-in)
TEST(LeadSelection,VehicleFromASlipRoadIntoTheLaneAddedForIt) {
    // 2026-12-24 23:03:26: s, m beside the lane, heading against it (deg), every .33 s at 14.7 m/s. The motorway has
    // two lanes up to 2390 and three from there; the truck keeps the second.
    constexpr double deg=std::numbers::pi/180;
    const std::vector<std::array<double,3>> track{{2340,-12.8,9},{2344.8,-11.8,13},{2349.6,-10.2,17},{2354.3,-8.9,17},
        {2359,-7.6,15},{2363.7,-6.4,13},{2368.5,-5.5,11},{2373.3,-4.8,9},{2378.1,-4.3,5},{2383,-4.3,0}};
    const auto entered=[&](int count_after) {
        auto lane=straight(0,4.5);
        lane.start_s=2300;lane.lane_rank=1;lane.lane_count=2;lane.lane_counts={{2390.09,1,count_after}};
        cut_in::History history;int out=0;
        for(size_t i=0;i<track.size();++i) {
            const TrafficObject a{68208,track[i][0]-2300+lane.points.front().x,track[i][1],track[i][2]*deg,14.7,6.1,2.5};
            history.update(.33*double(i),{a});
            out+=cut_in::entering(lane,lane.project(a.x,a.y),a,history,.33*double(i));
        }
        return out;
    };
    EXPECT_EQ(entered(3),0);
    EXPECT_GT(entered(2),0);   // without a lane of its own it comes into the truck's
}

/// 차로를 바꾸는 트럭은 아직 옆에 있어도 들어갈 차로의 앞차를 따른다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-cut-in)
TEST(LeadSelection,LeadInTheLaneBeingEntered) {
    auto lane=straight(-4.5,4.5);
    auto view=on_lane(lane,0,0);
    const std::vector<TrafficObject> actors{{3,40,-4.5,0,15,5,2},{4,1,-4.5,0,15,5,2}};
    EXPECT_FALSE(select_lead(actors,view,mpc(24,5.7),{25}).id);
    view.entering=true;
    EXPECT_EQ(select_lead(actors,view,mpc(24,5.7),{25}).id,3u);
}

/// @brief 같은 차로에서 가장 가까운 앞차의 후미를 기준으로 거리 계산
TEST(LeadSelection,LeadInTheLaneAndTheNearestWins) {
    auto lane=straight(0);
    const auto view=on_lane(lane,0,0);
    const std::vector<TrafficObject> actors{{1,80,0,0,20,12,2.5},{2,40,.3,0,18,4.5,1.8},{3,-20,0,0,25,4.5,1.8}};
    // From the rear point (x -0.5): car 2's rear bumper 40 - 2.25 + 0.5 ahead. The one behind does not count.
    const auto out=select_lead(actors,view,mpc(20,5.7),{25});
    ASSERT_TRUE(out.id);EXPECT_EQ(*out.id,2u);
    EXPECT_DOUBLE_EQ(out.ahead,38.25);EXPECT_DOUBLE_EQ(out.gap,38.25-5.7);EXPECT_EQ(out.speed,18);
    EXPECT_EQ(out.speed_target,25);                                  // the MPC does not lower it
    // The PID: the gap from the reference point, its target lowered for each vehicle ahead
    // (car 2: 18 + 0.3 (38.25 - 3.7 - 5 - 36) = 16.065; car 1: 20 + 0.3 (74.5 - 44.7) = 28.94).
    const auto p=select_lead(actors,view,pid(20),{25});
    EXPECT_EQ(*p.id,2u);EXPECT_DOUBLE_EQ(p.gap,38.25);EXPECT_NEAR(p.speed_target,16.065,1e-9);
    // A lane end placed nearer (MPC) stays the lead; a farther one is replaced.
    EXPECT_EQ(*select_lead(actors,view,mpc(20,5.7),{25,std::numeric_limits<uint64_t>::max(),20,16,0}).id,std::numeric_limits<uint64_t>::max());
    EXPECT_EQ(*select_lead(actors,view,mpc(20,5.7),{25,std::numeric_limits<uint64_t>::max(),60,56,0}).id,2u);
}

/// 차로 경계에 걸친 차량과 반대 방향 차량 구분
/// [단위 시험](../../../../docs/requirements.md#req-ets-cut-in)
TEST(LeadSelection,CutInCountsOnceItsSideReachesTheLane) {
    auto lane=straight(0);
    const auto view=on_lane(lane,0,0);
    // A car 2 m wide in the next lane moving over: it counts once its centre is within
    // (3.5 + 2) / 2 = 2.75 m of the lane centre.
    std::vector<TrafficObject> cut{{7,30,2.8,-.1,15,4.5,2}};
    EXPECT_FALSE(select_lead(cut,view,mpc(20,5.7),{25}).id);
    cut[0].y=2.75;
    EXPECT_EQ(select_lead(cut,view,mpc(20,5.7),{25}).id,7u);
    cut[0].y=2.7;
    EXPECT_EQ(*select_lead(cut,view,mpc(20,5.7),{25}).id,7u);
    // Merging 1.5 m left of the centre: within 2.75 m of the truck counts too (4.2 m left of the centre).
    cut[0].y=4.2;
    auto merging=view;merging.lane_offset=1.5;
    EXPECT_EQ(*select_lead(cut,merging,mpc(20,5.7),{25}).id,7u);
    EXPECT_FALSE(select_lead(cut,view,mpc(20,5.7),{25}).id);
    // Oncoming in the lane: never.
    const std::vector<TrafficObject> oncoming{{8,30,0,std::numbers::pi,15,4.5,2}};
    EXPECT_FALSE(select_lead(oncoming,view,mpc(20,5.7),{25}).id);
}

/// @brief 높이가 다른 도로의 차량을 추종 대상에서 제외
TEST(LeadSelection,VehicleOnAnotherLevelIsNoLead) {
    auto lane=straight(0);
    auto view=on_lane(lane,0,0);
    std::vector<TrafficObject> bridge{{9,60,0,0,0,4.5,1.8,9,1.6}};   // underside 8.2 m up: an overpass
    EXPECT_FALSE(select_lead(bridge,view,mpc(20,5.7),{25}).id);
    bridge[0].z=.8;                                                  // on the road
    EXPECT_EQ(*select_lead(bridge,view,mpc(20,5.7),{25}).id,9u);
    bridge[0].z=9;view.grade=.1;                                     // uphill: the road is 6 m up 60 m on
    EXPECT_EQ(*select_lead(bridge,view,mpc(20,5.7),{25}).id,9u);
    bridge[0].z=bridge[0].height=NAN;view.grade=0;                   // without heights: on the road
    EXPECT_EQ(*select_lead(bridge,view,mpc(20,5.7),{25}).id,9u);
}

/// @brief 차로 정보가 없을 때 자차 진행 방향으로 앞차 탐색
TEST(LeadSelection,WithoutTheLaneAlongTheHeading) {
    // No lane (cruise mode before a lane is found): along the heading from base_link, 3.5 m wide.
    const LeadView view{nullptr,false,0,10,5,std::numbers::pi/2,0,NAN};
    const std::vector<TrafficObject> actors{{1,12.6,45,std::numbers::pi/2,10,4.5,1.8},{2,12.7,45,std::numbers::pi/2,10,4.5,1.8}};
    // 2.6 m to the side: within (3.5 + 1.8) / 2 = 2.65 m; 2.7 m: not.
    const auto out=select_lead(actors,view,mpc(15,5.2),{25});
    ASSERT_TRUE(out.id);EXPECT_EQ(*out.id,1u);EXPECT_DOUBLE_EQ(out.ahead,40-2.25);EXPECT_DOUBLE_EQ(out.gap,40-2.25-5.2);
    // Off a lane that exists (the driver changed lanes): along the heading with the lane's width.
    auto wide=straight(0,4.5);
    const LeadView off{&wide,false,0,10,5,std::numbers::pi/2,0,NAN};
    EXPECT_EQ(*select_lead({actors[1]},off,mpc(15,5.2),{25}).id,2u);
}

/// @brief 트레일러 진입에 따라 추종 기준을 트랙터에서 후미로 전환
TEST(LeadSelection,LeadMovesFromTractorToItsTrailerAsTheTrailerEntersTheLane) {
    // A semi merging into the truck's lane from the left (core 0.65.0: the trailer is an entry of
    // its own, towed_by its tractor). Tractor 6 m long centred 60 m ahead, already in the lane;
    // its 13.6 m trailer behind it, still 3.2 m to the left: outside (3.5 + 2.5) / 2 = 3.0 m.
    auto lane=straight(0);
    auto view=on_lane(lane,0,0);
    std::vector<TrafficObject> semi{{1,60,0,0,20,6,2.5},{2,50.2,3.2,0,20,13.6,2.5,NAN,NAN,1}};
    auto out=select_lead(semi,view,mpc(20,5.7),{25});
    ASSERT_TRUE(out.id);EXPECT_EQ(*out.id,1u);EXPECT_EQ(out.combination,1u);
    LeadTracker tracker;const LeadTracker::Settings s;
    LeadTracker::Lead lead;double t=0;
    // The semi slows at 1 m/s^2 while the trailer comes in.
    for(int i=0;i<=150;++i,t+=.02) lead=tracker.update(out.id,out.gap,20-t,t,s,out.combination);
    EXPECT_EQ(lead.id,1u);EXPECT_NEAR(lead.accel_mps2,-1,.1);
    semi[1].y=2.9;semi[0].speed=semi[1].speed=20-t;                  // the trailer's side reaches the lane
    out=select_lead(semi,view,mpc(20,5.7),{25});
    ASSERT_TRUE(out.id);EXPECT_EQ(*out.id,2u);EXPECT_EQ(out.combination,1u);
    EXPECT_NEAR(out.ahead,50.7-6.8,.05);                             // the trailer's rear (from the rear point, 0.5 m back): 13.6 m nearer than the tractor's
    lead=tracker.update(out.id,out.gap,semi[1].speed,t,s,out.combination);
    // The same vehicle: the estimate goes on instead of restarting at 0.
    EXPECT_EQ(lead.id,2u);EXPECT_NEAR(lead.accel_mps2,-1,.1);
    EXPECT_DOUBLE_EQ(lead.gap_m,out.gap);
    // Another vehicle still restarts.
    lead=tracker.update(9,30,15,t+.02,s,9);
    EXPECT_EQ(lead.accel_mps2,0);
}

/// @brief 세미트레일러를 따라갈 때 뒤쪽 차체를 추종 대상으로 지정
TEST(LeadSelection,FollowingASemiTheLeadIsItsTrailer) {
    auto lane=straight(0);
    auto view=on_lane(lane,0,0);
    const std::vector<TrafficObject> semi{{1,60,0,0,20,6,2.5},{2,50.2,0,0,20,13.6,2.5,NAN,NAN,1}};
    const auto out=select_lead(semi,view,pid(20),{25});
    ASSERT_TRUE(out.id);EXPECT_EQ(*out.id,2u);EXPECT_NEAR(out.ahead,50.7-6.8,.05);EXPECT_EQ(out.combination,1u);
    EXPECT_EQ(combination_of(semi,2),1u);EXPECT_EQ(combination_of(semi,1),1u);EXPECT_EQ(combination_of(semi,77),77u);
}
