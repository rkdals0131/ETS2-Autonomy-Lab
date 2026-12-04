// The C9 headers without ROS (docs/43 contract C9, prediction/*.hpp): the truck's occupancy on a path that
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
// A 3 m lane along +x (centre y 0) and the path followed: shifted shift m left from x 50 to 80 (10 m ramps).
std::vector<std::array<double,2>> shifted(double shift,double length=200) {
    std::vector<std::array<double,2>> out;
    for(double x=0;x<=length+1e-9;x+=.5) {
        double y=0;
        if(x>40 && x<50) y=shift*(1-std::cos(pi*(x-40)/10))/2;
        else if(x>=50 && x<=80) y=shift;
        else if(x>80 && x<90) y=shift*(1+std::cos(pi*(x-80)/10))/2;
        out.push_back({x,y});
    }
    return out;
}
// The road's centre line 1.5 m left of the lane: left of it is the oncoming lane.
pr::SceneSpace centre_line() {
    pr::SceneSpace s;
    s.centre.push_back({{-50,1.5},{250,1.5}});
    return s;
}
struct Case {
    LanePath own{shifted(0),3},path{shifted(1.5),3};
    pr::SceneSpace scene=centre_line();
    pr::EgoSweep sweep(double from=0,double to=150) const {
        pr::SweepOptions o;o.own=&own;
        return pr::ego_sweep(path,junction_path::Vehicle{},0,3,&scene,from,to,.5,o);
    }
};
TrafficObject car(uint64_t id,double x,double y,double yaw,double speed) {return {id,x,y,yaw,speed,4.5,1.9};}
} // namespace

TEST(EgoSweep,WhereThePathLeavesItsLane) {
    const Case c;
    // The lane as it is: the body stays in its band (a straight path; the trailer follows it).
    pr::SweepOptions o;
    const auto straight=pr::ego_sweep(c.own,junction_path::Vehicle{},0,3,&c.scene,0,150,.5,o);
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
    const auto unknown=pr::ego_sweep(c.path,junction_path::Vehicle{},0,3,nullptr,0,150,.5,[&]{pr::SweepOptions p;p.own=&c.own;return p;}());
    EXPECT_EQ(unknown.leave_space,pr::Space::Unknown);
    EXPECT_NEAR(unknown.leave_s,w.leave_s,.6);
}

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
}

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
