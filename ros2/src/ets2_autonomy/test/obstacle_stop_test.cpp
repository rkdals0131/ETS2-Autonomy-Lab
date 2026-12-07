// The obstacle stop (planning/obstacle_stop.hpp) over the LiDAR's blocked distance as recorded on
// the 2026-12-07 drive (bag 20261207-145353-a583db94, logs 20261207-144712): the obstacle the truck
// hit at a port entrance, the returns on the motorway that never were an obstacle, and the stop's
// place against drive_speed's stop line (control/stop_point.hpp).
#include "control/defaults.hpp"
#include "control/stop_point.hpp"
#include "planning/behavior.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <optional>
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

TEST(ObstacleStop,ATickWithoutTheObstacleRestartsTheConfirmation) {
    Tracker r;
    for(int k=0;k<=9;++k) EXPECT_FALSE(r.tick(k*.1,500,40).stop);   // 0.9 s
    EXPECT_FALSE(r.tick(10*.1,500,clear).stop);
    for(int k=11;k<=20;++k) EXPECT_FALSE(r.tick(k*.1,500,40).stop) << k;
    EXPECT_TRUE(r.tick(21*.1,500,40).stop);                           // 1.0 s since 1.1 s
}

// Without LiDAR (NaN) the stop holds for unknown_s, and a tick without LiDAR restarts the clear count.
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
TEST(ObstacleStop,BlockedBehindTheFrontBumperIsNoObstacleAhead) {
    Tracker r;
    for(int k=0;k<=30;++k) EXPECT_FALSE(r.tick(k*.1,500+.44*k,0,4.4).stop) << k;
}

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
// and the other stops; with obstacle_stop off, shown only.
TEST(ObstacleStop,StopPointAndTreeWords) {
    planning::Context c;
    BT::BehaviorTreeFactory factory;
    planning::register_nodes(factory,c);
    auto tree=factory.createTreeFromFile(ETS2_BEHAVIOR_TREE);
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
