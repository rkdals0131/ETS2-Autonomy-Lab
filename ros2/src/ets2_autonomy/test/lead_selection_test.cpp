// The ACC lead from the traffic (control/lead_selection.hpp). The reference copy below is
// drive_speed's lead loop before the move (gt_drive_node.cpp, 2026-11-22), with its captures as
// parameters; the function must give its answers exactly. Then hand-made scenes.
#include "control/lead_selection.hpp"
#include "control/lead_tracker.hpp"
#include <gtest/gtest.h>
#include <random>

namespace {
struct Before {double speed_target,lead_gap,lead_speed,lead_ahead;std::optional<uint64_t> lead_id;};
Before node_lead_before(const std::vector<TrafficObject>& actors,const LanePath* lane,bool lane_frame,double goal_offset,double ego_x,double ego_y,double ego_yaw,
                        double ego_z,double grade,bool mpc,double front_offset,double front_axle,double standstill_gap_m,double following_time_s,
                        double following_gain,double speed_mps,Before before) {
    auto& [speed_target,lead_gap,lead_speed,lead_ahead,lead_id]=before;
    const auto other_level=[&](const TrafficObject& a,double ahead) {
        if(!std::isfinite(a.z) || !std::isfinite(a.height)) return false;
        const double road=ego_z+std::tan(std::isfinite(grade)?grade:0.0)*ahead;
        return std::abs(a.z-a.height/2-road)>4;
    };
    for(const auto& actor:actors) {
        double ahead,lateral,heading;
        if(lane_frame) {
            const auto p=lane->project(actor.x,actor.y,lane->progress);
            const auto a=lane->points[p.segment],b=lane->points[p.segment+1];
            ahead=p.s-lane->progress;lateral=std::min(p.d,std::abs(p.offset-goal_offset));heading=std::atan2(b.y-a.y,b.x-a.x);
        } else {
            const auto dx=actor.x-ego_x,dy=actor.y-ego_y;
            ahead=dx*std::cos(ego_yaw)+dy*std::sin(ego_yaw);
            lateral=std::abs(-dx*std::sin(ego_yaw)+dy*std::cos(ego_yaw));heading=ego_yaw;
        }
        const auto lane_width=lane?lane->width:3.5;
        if(ahead<=0 || lateral>(lane_width+actor.width)/2 || std::cos(actor.yaw-heading)<=0 || other_level(actor,ahead)) continue;
        const auto gap=ahead-actor.length/2;
        if(!mpc) {
            const auto desired=front_axle+standstill_gap_m+std::max(0.0,speed_mps)*following_time_s;
            speed_target=std::min(speed_target,std::max(0.0,actor.speed+following_gain*(gap-desired)));
        }
        const auto bumper_gap=mpc?gap-front_offset:gap;
        if(bumper_gap<lead_gap) {lead_gap=bumper_gap;lead_id=actor.id;lead_speed=actor.speed;lead_ahead=gap;}
    }
    return before;
}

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

TEST(LeadSelection,SameAnswersAsDriveSpeedsLeadLoop) {
    std::mt19937 random(11);
    std::uniform_real_distribution<double> u(0,1);
    std::vector<std::array<double,2>> xy;
    for(double t=0;t<=900;t+=1.5) xy.push_back({t,.0005*t*t/10});
    int leads=0,lowered=0;
    for(int scene=0;scene<4000;++scene) {
        LanePath lane(xy,3.5);
        const double ex=200+u(random)*100,ey=lane.at(ex).y+(u(random)-.5)*3,eyaw=lane.heading(ex)+(u(random)-.5)*.3;
        lane.track(ex,ey);
        const bool has_lane=u(random)<.8,frame=has_lane && u(random)<.7;
        std::vector<TrafficObject> actors;
        const int n=int(u(random)*7);
        for(int i=0;i<n;++i) {
            const double x=ex+(u(random)-.3)*160;
            TrafficObject a{uint64_t(i+1),x,lane.at(x).y+(u(random)-.5)*9,u(random)<.85?lane.heading(x)+(u(random)-.5)*.3:std::numbers::pi,u(random)*35,4+u(random)*14,1.8+u(random)*.8};
            if(u(random)<.7) {a.z=u(random)<.15?9:(u(random)-.5)*3;a.height=1.5+u(random)*2.5;}
            actors.push_back(a);
        }
        const double ez=(u(random)-.5)*2,grade=u(random)<.2?NAN:(u(random)-.5)*.1,v=(u(random)-.1)*30,offset=(u(random)-.5)*2;
        const bool use_mpc=u(random)<.5;const double front_offset=4+u(random)*2;
        Before start{u(random)*30,INFINITY,0,INFINITY,std::nullopt};
        if(u(random)<.2) start={start.speed_target,u(random)*200,0,u(random)*200,std::numeric_limits<uint64_t>::max()}; // the lane end
        const auto before=node_lead_before(actors,has_lane?&lane:nullptr,frame,offset,ex,ey,eyaw,ez,grade,use_mpc,front_offset,3.7,5,1.8,.3,v,start);
        const auto now=select_lead(actors,{has_lane?&lane:nullptr,frame,offset,ex,ey,eyaw,ez,grade},
                                   {use_mpc,front_offset,v,3.7,5,1.8,.3},{start.speed_target,start.lead_id,start.lead_gap,start.lead_ahead,start.lead_speed});
        ASSERT_EQ(now.id,before.lead_id)<<scene;
        // Same operations in the same order: bitwise equal.
        ASSERT_EQ(now.speed_target,before.speed_target)<<scene;ASSERT_EQ(now.gap,before.lead_gap)<<scene;
        ASSERT_EQ(now.ahead,before.lead_ahead)<<scene;ASSERT_EQ(now.speed,before.lead_speed)<<scene;
        leads+=now.id && *now.id!=std::numeric_limits<uint64_t>::max();lowered+=now.speed_target<start.speed_target;
    }
    EXPECT_GT(leads,500);EXPECT_GT(lowered,300);
}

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

TEST(LeadSelection,CutInCountsOnceItsSideReachesTheLane) {
    auto lane=straight(0);
    const auto view=on_lane(lane,0,0);
    // A car 2 m wide in the next lane moving over: it counts once its centre is within
    // (3.5 + 2) / 2 = 2.75 m of the lane centre.
    std::vector<TrafficObject> cut{{7,30,2.8,-.1,15,4.5,2}};
    EXPECT_FALSE(select_lead(cut,view,mpc(20,5.7),{25}).id);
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

TEST(LeadSelection,FollowingASemiTheLeadIsItsTrailer) {
    auto lane=straight(0);
    auto view=on_lane(lane,0,0);
    const std::vector<TrafficObject> semi{{1,60,0,0,20,6,2.5},{2,50.2,0,0,20,13.6,2.5,NAN,NAN,1}};
    const auto out=select_lead(semi,view,pid(20),{25});
    ASSERT_TRUE(out.id);EXPECT_EQ(*out.id,2u);EXPECT_NEAR(out.ahead,50.7-6.8,.05);EXPECT_EQ(out.combination,1u);
    EXPECT_EQ(combination_of(semi,2),1u);EXPECT_EQ(combination_of(semi,1),1u);EXPECT_EQ(combination_of(semi,77),77u);
}
