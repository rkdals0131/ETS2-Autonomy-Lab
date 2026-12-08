// The MPPI scene (planning/mppi_scene.hpp) from a small hand-made state: every expected value below is worked
// out by hand from the inputs (the ego frame: x = (y - 50), y = -(x - 100) for the ego at (100, 50) heading north).
#include "planning/mppi_scene.hpp"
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

TEST(MppiScene,EgoRouteAndRules) {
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
}

TEST(MppiScene,ObjectsAndTheirPast) {
    Fixture f;
    // A car 3 m right of the route 20 m ahead (x 97 is right of a truck heading north), one 150 m away.
    std::vector<TrafficObject> traffic{{11,97,70,std::numbers::pi/2,5.006,4.5,1.8},{12,100,200,0,0,12,2.5}};
    const auto objects=S::traffic_objects(traffic);
    ASSERT_EQ(objects.size(),2u);
    EXPECT_EQ(objects[0].kind,0);EXPECT_EQ(objects[1].kind,1);EXPECT_EQ(objects[0].a,0);
    S::Past past;
    past.push_back({11.47,{{11,97,67.5,std::numbers::pi/2,5}}});
    past.push_back({11.2,{{11,97,66,std::numbers::pi/2,5}}});   // not within 0.06 s of 11.5 or 11.0
    const auto scene=f.build({},objects,past);
    ASSERT_EQ(scene.at("objects").size(),1u);
    const auto& o=scene.at("objects")[0];
    EXPECT_NEAR(o[0].get<double>(),20,1e-9);EXPECT_NEAR(o[1].get<double>(),3,1e-9);EXPECT_NEAR(o[2].get<double>(),0,1e-9);
    EXPECT_NEAR(o[3].get<double>(),5.01,1e-9);EXPECT_EQ(o[7],0);EXPECT_EQ(o[8],11);
    const auto& seen=scene.at("objects_past").at("11");
    ASSERT_EQ(seen.size(),1u);
    EXPECT_NEAR(seen[0][0].get<double>(),-.5,1e-9);EXPECT_NEAR(seen[0][1].get<double>(),17.5,1e-9);EXPECT_NEAR(seen[0][2].get<double>(),3,1e-9);
}

TEST(MppiScene,LaneFilePiecesSplitAtJunctions) {
    Fixture f;
    // The lane 0-200 m with a junction span 90-110: road to 90, junction 90-112 (the first sample past it), road on.
    const auto pieces=S::lane_file_pieces(*f.c.w.lane,f.c.w.junctions,"f",0,true);
    ASSERT_EQ(pieces.size(),3u);
    EXPECT_FALSE(pieces[0].junction);EXPECT_TRUE(pieces[1].junction);EXPECT_FALSE(pieces[2].junction);
    EXPECT_EQ(pieces[0].pts.size(),46u);EXPECT_NEAR(pieces[0].pts.back()[1],90,1e-9);
    EXPECT_NEAR(pieces[1].pts.front()[1],90,1e-9);EXPECT_NEAR(pieces[1].pts.back()[1],112,1e-9);EXPECT_EQ(pieces[1].pts.size(),12u);
    EXPECT_NEAR(pieces[2].pts.front()[1],112,1e-9);EXPECT_NEAR(pieces[2].pts.back()[1],200,1e-9);
    EXPECT_EQ(pieces[1].id,"f:0:1");EXPECT_EQ(*pieces[2].rel,0);EXPECT_TRUE(pieces[2].on_route);
    // In the scene: points within 80 m of the ego only (y -30..130), the junction piece kind "junction".
    const auto scene=f.build(pieces,{});
    ASSERT_EQ(scene.at("lanes").size(),3u);
    EXPECT_EQ(scene.at("lanes")[1].at("kind"),"junction");
    EXPECT_EQ(scene.at("lanes")[2].at("pts").size(),10u);   // y 112..130
    EXPECT_NEAR(scene.at("lanes")[0].at("width_m").get<double>(),3.5,1e-9);
}

TEST(MppiScene,SceneFileJunctionCurves) {
    const auto scene=nlohmann::json::parse(R"({"lines":[{"kind":"edge","points":[[0,0,0],[1,0,0]]},
        {"kind":"junction","s0":0,"points":[[0,0,0],[2,0,0],[4,1,0]],"prefab":"4ba1","curve":3},{"kind":"junction","points":[[0,0,0]]}]})");
    const auto lanes=S::scene_file_lanes(scene,3.2);
    ASSERT_EQ(lanes.size(),1u);
    EXPECT_EQ(lanes[0].id,"j:4ba1:3");EXPECT_TRUE(lanes[0].junction);EXPECT_FALSE(lanes[0].rel);EXPECT_EQ(lanes[0].pts.size(),3u);
    EXPECT_DOUBLE_EQ(lanes[0].width_m,3.2);
}

// The lever command (planning::lever_command, shared by the planner's mppi drive and sim_city's trajectory policy):
// MPPI's lever in place of the tree's lane change; the tree's junction turn signal while MPPI keeps its lane.
TEST(MppiLever,SourceInDriveAgainstShadowAndOff) {
    using B=planning::LeverBy;
    const auto is=[](planning::LeverCommand c,int command,B by) {return c.command==command && c.by==by;};
    // Shadow and off (no planner lever): the tree's command, whoever's it is.
    EXPECT_TRUE(is(planning::lever_command(-1,std::nullopt),-1,B::Tree));
    EXPECT_TRUE(is(planning::lever_command(2,std::nullopt),2,B::Junction));
    EXPECT_TRUE(is(planning::lever_command(0,std::nullopt),0,B::None));
    // Drive: MPPI's side, also over the tree's other side or a junction's turn signal.
    EXPECT_TRUE(is(planning::lever_command(0,-1),-1,B::Mppi));
    EXPECT_TRUE(is(planning::lever_command(1,-1),-1,B::Mppi));
    EXPECT_TRUE(is(planning::lever_command(-2,1),1,B::Mppi));
    // MPPI keeps its lane: the tree's lane change is dropped, its junction turn signal stays.
    EXPECT_TRUE(is(planning::lever_command(-1,0),0,B::None));
    EXPECT_TRUE(is(planning::lever_command(-2,0),-2,B::Junction));
    // The Context: the tree idle with turn_blinkers off commands 0; MPPI's lever is what goes out.
    planning::Context c;
    EXPECT_TRUE(is(planning::published_lever(c),0,B::None));
    c.planner_lever=1;
    EXPECT_TRUE(is(planning::published_lever(c),1,B::Mppi));
    c.turn_blinkers=true;c.junction_side=-1;c.planner_lever=0;
    EXPECT_TRUE(is(planning::published_lever(c),-2,B::Junction));
    c.planner_lever.reset();
    EXPECT_TRUE(is(planning::published_lever(c),-2,B::Junction));
}
