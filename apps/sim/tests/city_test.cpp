/// 검증 수준: 통합 시험
// The city simulator's checks (P3-3a), one ctest case each (city_test <case>), on a synthetic
// crossing in the C1 format (no game, no provider: the ego's lane file is written here and served
// by StaticLaneSource). The crossing: a west-east road through prefab "abc" (curve 0) and a
// south-north road through it (curve 1), crossing at the origin; roads 290 m long each side.
#include "planning/junction_intent.hpp"
#include "city/near_sensor.hpp"
#include "city/city_sim.hpp"
#include "city/drive_adapter.hpp"
#include "city/planner_adapter.hpp"
#include "planner/adapter.hpp"
#include "drive_speed/drive_adapter.hpp"
#include <bit>
#include "control/policy_drive.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <numbers>
#include <set>
#include <string>
#include <vector>

namespace {
int failures=0;
#define CHECK(cond) do {if(!(cond)) {std::printf("FAILED %s:%d: %s\n",__FILE__,__LINE__,#cond);++failures;}} while(0)
#define CHECK_NEAR(a,b,tol) do {const double va_=(a),vb_=(b);if(!(std::abs(va_-vb_)<=(tol))) {std::printf("FAILED %s:%d: %s = %.4f, %s = %.4f (tolerance %.4f)\n",__FILE__,__LINE__,#a,va_,#b,vb_,double(tol));++failures;}} while(0)

using nlohmann::json;
constexpr const char* prefab="abc";

json line(double x0,double y0,double x1,double y1,double step=2) {
    json pts=json::array();
    const double L=std::hypot(x1-x0,y1-y0);const int n=std::max(1,int(std::ceil(L/step)));
    for(int i=0;i<=n;++i) pts.push_back({x0+(x1-x0)*i/n,y0+(y1-y0)*i/n,0.0});
    return pts;
}
json lane(const std::string& id,const std::string& kind,const std::string& item,int rank,bool route,json pts,std::vector<std::string> next,std::vector<std::string> prev) {
    return json{{"id",id},{"kind",kind},{"item",item},{"rank",rank},{"lanes_in_group",1},{"on_route",route},{"route_item",route},{"width_m",4.5},
                {"class","local"},{"speed_mps",13.9},{"small_vehicles_only",false},{"points",pts},{"next",next},{"prev",prev},{"left",nullptr},{"right",nullptr},
                {"semaphores",json::array()}};
}
// we_route: the west-east road is the strip's own (priority 12 by the guess), else the south-north one is.
// signals: a semaphore on each curve (west-east number 0 Major, south-north number 1 Minor).
std::string crossing(bool we_route=true,bool signals=false) {
    json lanes=json::array();
    lanes.push_back(lane("r:a:f:0","road","a1",0,we_route,line(-300,0,-10,0),{"j:abc:0"},{}));
    auto we=lane("j:abc:0","junction",prefab,0,we_route,line(-10,0,10,0,1),{"r:b:f:0"},{"r:a:f:0"});
    lanes.push_back(lane("r:b:f:0","road","b1",0,we_route,line(10,0,300,0),{},{"j:abc:0"}));
    lanes.push_back(lane("r:c:f:0","road","c1",0,!we_route,line(0,-300,0,-10),{"j:abc:1"},{}));
    auto sn=lane("j:abc:1","junction",prefab,1,!we_route,line(0,-10,0,10,1),{"r:d:f:0"},{"r:c:f:0"});
    lanes.push_back(lane("r:d:f:0","road","d1",0,!we_route,line(0,10,0,300),{},{"j:abc:1"}));
    if(signals) {
        we["semaphores"]=json::array({{{"s",0},{"type","traffic_light"},{"prefab",prefab},{"semaphore",0},{"semaphore_type","TrafficLightMajor"}}});
        sn["semaphores"]=json::array({{{"s",0},{"type","traffic_light"},{"prefab",prefab},{"semaphore",1},{"semaphore_type","TrafficLightMinor"}}});
    }
    lanes.push_back(we);lanes.push_back(sn);
    return json{{"format","ets2-lane-graph"},{"version",1},{"frame_id","world"},
                {"route",{{"source","none"},{"start",{-300,0}},{"goal",{300,0}}}},{"lanes",lanes},
                {"entries",{"r:a:f:0","r:c:f:0"}},{"exits",{"r:b:f:0","r:d:f:0"}}}.dump();
}
std::filesystem::path folder(const std::string& name) {
    const auto dir=std::filesystem::temp_directory_path()/("ets2_city_test_"+name);
    std::filesystem::remove_all(dir);std::filesystem::create_directories(dir);
    return dir;
}
void write(const std::filesystem::path& file,const std::string& text) {std::ofstream(file,std::ios::binary)<<text;}
// The ego's lane file along the west-east road (provider format), its events given.
std::string we_lane_file(const json& events) {
    json pts=json::array();
    for(double x=-300;x<=300+1e-9;x+=1.5) pts.push_back({x,0.0});
    return json{{"frame_id","world"},{"lane_width_m",4.5},{"points",pts},{"end_reason","road_end"},{"revision",1},{"path_id",1},{"start_s",0},
                {"events",events},{"lane_rank",0},{"lane_count",1},{"speed_limit_mps",50/3.6}}.dump();
}
city::Vehicle car(uint64_t id,int lane,double s,double v) {
    city::Vehicle c;c.id=id;c.plan={lane};c.s=s;c.v=v;c.length=4.5;c.width=1.9;c.v0=13.9;c.idm={13.9,1.4,2,1.5,2};
    return c;
}

// The crossing's lanes are 4.5 m wide. At (5, 3): the west-east curve 3 m away (3 - 2.25), the south-north
// curve 5 m, road b's start (10, 0) hypot(5, 3) = 5.83 m; the other roads are past 8 m. At (5, 9): the
// south-north curve 5 m (at (0, 9)), road d's start (0, 10) 5.10 m, the west-east curve 9 m.
void CityGraphNearestEdge() {
    const auto g=city::Graph::from_json(crossing());
    CHECK_NEAR(g.nearest_edge(5,3,8),.75,1e-12);
    CHECK_NEAR(g.nearest_edge(5,9,8),2.75,1e-12);
    CHECK(std::isnan(g.nearest_edge(100,100,8)));
    // The same value as the least d - width/2 over near()'s hits, bit for bit, on a grid around the junction.
    int compared=0;
    for(double x=-40;x<=40;x+=.37) for(double y=-40;y<=40;y+=.41) {
        double best=std::numeric_limits<double>::quiet_NaN();
        for(const auto& h:g.near(x,y,8)) {const double out=h.d-g.lanes[size_t(h.lane)].width/2;if(!(best<=out)) best=out;}
        const double fast=g.nearest_edge(x,y,8);
        CHECK((std::isnan(best) && std::isnan(fast)) || best==fast);
        compared+=std::isfinite(best);
    }
    CHECK(compared>1000);
}

void CityGraphLinks() {
    const auto g=city::Graph::from_json(crossing(true,true));
    CHECK(g.lanes.size()==6);
    for(size_t i=0;i<g.lanes.size();++i) {
        for(const int n:g.lanes[i].next) CHECK(std::find(g.lanes[size_t(n)].prev.begin(),g.lanes[size_t(n)].prev.end(),int(i))!=g.lanes[size_t(n)].prev.end());
        for(const int p:g.lanes[i].prev) CHECK(std::find(g.lanes[size_t(p)].next.begin(),g.lanes[size_t(p)].next.end(),int(i))!=g.lanes[size_t(p)].next.end());
    }
    CHECK(g.entries.size()==2 && g.exits.size()==2);
    const int a=g.find("r:a:f:0"),we=g.find("j:abc:0");
    CHECK_NEAR(g.lanes[size_t(a)].length,290,1e-6);
    const auto p=g.at(a,100);CHECK_NEAR(p.x,-200,1e-6);CHECK_NEAR(p.y,0,1e-6);
    const auto hits=g.near(-200,1,3);
    CHECK(!hits.empty() && hits[0].lane==a && std::abs(hits[0].d-1)<1e-6);
    CHECK(g.signals.size()==2);
    CHECK(g.lanes[size_t(we)].signal>=0 && g.signals[size_t(g.lanes[size_t(we)].signal)].number==0);
    // Priorities guessed from the strip: the west-east crossing is the strip's (12), the other a branch (6).
    CHECK(g.lanes[size_t(we)].effective_priority==12);
    CHECK(g.lanes[size_t(g.find("j:abc:1"))].effective_priority==6);
    CHECK(!g.lanes[size_t(we)].player_blocked());
    // C1 player_blocked (2026-12-01): read when present.
    auto doc=json::parse(crossing());
    for(auto& l:doc["lanes"]) if(l["id"]=="j:abc:1") l["player_blocked"]={{"s",4.5},{"scheme","scheme29"},{"wall","5f00"}};
    const auto b=city::Graph::from_json(doc.dump());
    const auto& blocked=b.lanes[size_t(b.find("j:abc:1"))];
    CHECK(blocked.player_blocked() && std::abs(blocked.player_blocked_s-4.5)<1e-9 && blocked.player_blocked_scheme=="scheme29");
    CHECK(!b.lanes[size_t(b.find("j:abc:0"))].player_blocked());
}

void CityGeometricConflicts() {
    const auto g=city::Graph::from_json(crossing());
    CHECK(g.conflicts.size()==1);
    if(g.conflicts.empty()) return;
    const auto& c=g.conflicts[0];
    CHECK(c.kind==city::Conflict::Cross);
    CHECK_NEAR(c.sa,10,.01);CHECK_NEAR(c.sb,10,.01);
    CHECK(g.conflicts_of[size_t(g.find("j:abc:0"))].size()==1);
}

void CitySignalPlan() {
    const auto g=city::Graph::from_json(crossing(true,true));
    city::Signals s;s.reset(g,7);
    const int major=g.signal_index(city::parse_uid(prefab),0),minor=g.signal_index(city::parse_uid(prefab),1);
    CHECK(major>=0 && minor>=0);
    // Over a cycle: the order green, amber, red (each phase's length as planned), never both green.
    int both_green=0;double green[2]{},amber[2]{},red[2]{};
    for(double t=0;t<52;t+=.05) {
        const auto a=s.at(major,t),b=s.at(minor,t);
        both_green+=a.state==city::Signals::Green && b.state==city::Signals::Green;
        for(int k=0;k<2;++k) {
            const auto st=k?b.state:a.state;
            if(st==city::Signals::Green) green[k]+=.05;else if(st==city::Signals::AmberToRed) amber[k]+=.05;else if(st==city::Signals::Red) red[k]+=.05;
        }
    }
    CHECK(both_green==0);
    CHECK_NEAR(green[0],24,.2);CHECK_NEAR(amber[0],3,.2);CHECK_NEAR(red[0],24,.2);
    CHECK_NEAR(green[1],16,.2);CHECK_NEAR(amber[1],3,.2);CHECK_NEAR(red[1],32,.2);
    // The remaining time counts down to the next change.
    const auto now=s.at(major,10);
    const auto later=s.at(major,10+now.remaining-.01),after=s.at(major,10+now.remaining+.01);
    CHECK(later.state==now.state && after.state!=now.state);
    const auto entries=s.entries(10,0,0,100);
    CHECK(entries.size()==2);
    s.force(minor,city::Signals::Red);
    CHECK(s.at(minor,3).state==city::Signals::Red);
}

void CityAiStopsAtRed() {
    const auto g=city::Graph::from_json(crossing(true,true));
    city::Signals s;s.reset(g,1);
    const int major=g.signal_index(city::parse_uid(prefab),0);
    s.force(major,city::Signals::Red);
    city::TrafficParams p;p.spawn=false;
    city::CityTraffic t;t.reset(&g,&s,p,1);
    t.vehicles.push_back(car(1,g.find("r:a:f:0"),200,13));
    double time=0;
    for(int i=0;i<30*50;++i) {t.step(.02,time,{});time+=.02;}
    CHECK(!t.vehicles.empty());
    if(t.vehicles.empty()) return;
    const auto& v=t.vehicles[0];
    CHECK(v.plan[0]==g.find("r:a:f:0"));
    CHECK(v.v<.1);
    CHECK(v.s<290 && v.s>284);          // front bumper at the stop line less its margin
    CHECK(v.waiting && v.why=="red");
    s.force(major,city::Signals::Green);
    for(int i=0;i<15*50;++i) {t.step(.02,time,{});time+=.02;}
    CHECK(!t.vehicles.empty() && t.vehicles[0].plan[0]==g.find("r:b:f:0"));
    CHECK(t.ai_contacts==0);
}

void CityAiYieldsToPriority() {
    const auto g=city::Graph::from_json(crossing(true,false));
    city::Signals s;s.reset(g,1);
    city::TrafficParams p;p.spawn=false;
    city::CityTraffic t;t.reset(&g,&s,p,1);
    // The west-east car (priority 12) and the south-north car (6) reach the crossing together.
    t.vehicles.push_back(car(1,g.find("r:a:f:0"),245,12));
    t.vehicles.push_back(car(2,g.find("r:c:f:0"),248,12));
    double time=0,min_v[2]{1e9,1e9};bool waited=false,through=false;
    double a_clear=-1,b_enter=-1;   // the west-east car's rear past the zone (x > 3), the other's front into it (y > -3)
    for(int i=0;i<40*50;++i) {
        t.step(.02,time,{});time+=.02;
        for(const auto& v:t.vehicles) {
            min_v[v.id-1]=std::min(min_v[v.id-1],v.v);
            if(v.id==2 && v.waiting && v.why=="yield 1") waited=true;
            const auto b=t.box(v);
            if(v.id==1 && a_clear<0 && b.x-v.length/2>3) a_clear=time;
            if(v.id==2 && b_enter<0 && b.y+v.length/2>-3) b_enter=time;
            if(v.id==2 && v.plan[0]==g.find("r:d:f:0")) through=true;
        }
    }
    CHECK(t.ai_contacts==0);
    CHECK(waited);
    CHECK(min_v[0]>8);          // the priority car never slows for the other
    CHECK(min_v[1]<9);          // the other slows to let it pass
    CHECK(a_clear>0 && b_enter>0 && b_enter>a_clear);
    CHECK(through);
    std::printf("min speeds %.2f %.2f m/s, first clear at %.2f s, second enters at %.2f s\n",min_v[0],min_v[1],a_clear,b_enter);
}

// S47: the AI looks at the ego's boxes whatever lane the ego is on (here none), and at the area the ego
// sweeps in the next seconds before it enters a junction. A trailer across the south-north curve stops a car
// approaching it and one already in the prefab short of it; a predicted sweep just past the stop line holds a
// waiting car there until it is gone.
void CityAiKeepsOutOfTheEgoSweep() {
    const auto g=city::Graph::from_json(crossing(true,false));
    city::Signals s;s.reset(g,1);
    city::TrafficParams p;p.spawn=false;
    city::Mover ego;ego.ego=true;ego.v=0;ego.length=18;ego.width=2.55;
    {
        // The trailer over x -6.8..6.8, y 1.7..4.3, the tractor east of it.
        city::CityTraffic t;t.reset(&g,&s,p,1);
        t.vehicles.push_back(car(1,g.find("r:c:f:0"),240,10));
        t.vehicles.push_back(car(2,g.find("j:abc:1"),2,6));
        ego.boxes={{0,3,0,13.6,2.55},{9.9,3,0,6.2,2.5}};
        double time=0,max_front[2]{-1e9,-1e9};bool held=false;
        for(int i=0;i<20*50;++i) {
            t.step(.02,time,{ego});time+=.02;
            for(const auto& v:t.vehicles) {
                const auto b=t.box(v);
                max_front[v.id-1]=std::max(max_front[v.id-1],b.y+v.length/2);
                held|=v.id==1 && v.why=="ego";
            }
        }
        CHECK(t.vehicles.size()==2);
        CHECK(max_front[0]<-9);         // held at its stop line (y -10)
        CHECK(max_front[1]<1.7);        // in the prefab: stopped short of the trailer
        CHECK(held);
        for(const auto& v:t.vehicles) CHECK(v.v<.1);
        std::printf("fronts %.2f %.2f m\n",max_front[0],max_front[1]);
    }
    {
        // Waiting at its stop line; the truck still far west (off the lanes), moving (S54: a standing truck's sweep is
        // not looked at, as the game does not time a standing player), its sweep over y -8.8..-6.2.
        city::CityTraffic t;t.reset(&g,&s,p,1);
        t.vehicles.push_back(car(1,g.find("r:c:f:0"),284,0));
        ego.boxes={{-60,0,0,6.2,2.5},{-70,0,0,13.6,2.55}};ego.v=8;
        ego.swept.clear();
        for(const double tau:{.5,1.0,1.5,2.0,2.5,3.0}) ego.swept.push_back({0,-7.5,0,13.6,2.55,tau});
        double time=0,max_front=-1e9;
        for(int i=0;i<8*50;++i) {
            t.step(.02,time,{ego});time+=.02;
            if(!t.vehicles.empty()) max_front=std::max(max_front,t.box(t.vehicles[0]).y+t.vehicles[0].length/2);
        }
        CHECK(max_front<-9);
        CHECK(!t.vehicles.empty() && t.vehicles[0].why=="ego");
        ego.swept.clear();
        bool through=false;
        for(int i=0;i<15*50 && !t.vehicles.empty();++i) {t.step(.02,time,{ego});time+=.02;through|=t.vehicles[0].plan[0]==g.find("r:d:f:0");}
        CHECK(through);
        CHECK(t.ai_contacts==0);
    }
}

// S54: the truck on the west-east road (of priority) standing (or moving at v) with its front at x front_x, heading east:
// boxes (tractor, trailer), the same predicted for 3 s (standing still) and along its path ahead (Mover::path) up
// to ahead_m. A south-north car gives way to it ("yield 0") when it comes.
city::Mover standing_truck(const city::Graph& g,double front_x,double v=0,double ahead_m=20) {
    city::Mover m;m.id=0;m.ego=true;m.v=v;m.length=18.3;m.width=2.55;m.waiting=v<.5;
    m.plan={g.find("j:abc:0"),g.find("r:b:f:0")};m.s=front_x+10;m.back={g.find("r:a:f:0")};
    if(front_x<-10) {m.plan.insert(m.plan.begin(),g.find("r:a:f:0"));m.s=front_x+300;m.back.clear();}
    if(front_x>10) {m.plan={g.find("r:b:f:0")};m.s=front_x-10;m.back={g.find("j:abc:0"),g.find("r:a:f:0")};}
    const auto at=[](double x) {return std::array<std::array<double,5>,2>{{{x-3.1,0,0,6.2,2.5},{x-12.2,0,0,13.6,2.55}}};};
    for(const auto& b:at(front_x)) m.boxes.push_back(b);
    for(const double tau:{.5,1.0,1.5,2.0,2.5,3.0}) for(const auto& b:at(front_x+v*tau)) m.swept.push_back({b[0],b[1],b[2],b[3],b[4],tau});
    for(double d=0;d<=ahead_m+1e-9;d+=2) for(const auto& b:at(front_x+d)) m.path.push_back(b);
    return m;
}

// The truck's distance to the crossing's zone start (the conflict's zone on the west-east lane, S56's "slot start")
// from its front at x: the zone starts at zone_start_x(g).
double zone_start_x(const city::Graph& g) {
    const int we=g.find("j:abc:0"),sn=g.find("j:abc:1");
    for(const auto& c:g.conflicts) if((c.a==we && c.b==sn) || (c.a==sn && c.b==we)) return -10+(c.a==we?c.sa:c.sb)-c.radius/2;
    return NAN;
}

// S54 (README "AI 규칙" 9, S56's reading of the game ✔): the car times the truck as the game times the player.
// (1) A truck creeping (0.4 m/s, not braking) toward the crossing comes (it accelerates at 0.7 m/s^2 in the car's
// timing): the car gives way ("yield 0"); once it stands more than 5 m short of the zone it no longer comes and the
// car goes ("released"). The S47 timing ignored the creeping truck (a waiting ego more than 3 m short).
// (2) A truck standing 4 m short still comes (within 5 m): the car waits (S47: it went).
// (3) The truck moving off (3 m/s) the moment the car is released: the car holds again short of the crossing until
// the truck's rear is past it, then goes.
void CityAiTimesTheTruckAsTheGame() {
    const auto g=city::Graph::from_json(crossing(true,false));
    city::Signals s;s.reset(g,1);
    const double zx=zone_start_x(g);
    CHECK(std::isfinite(zx) && zx>-6 && zx<0);
    // (1) Creeping for 8 s from 11 m short, then standing 7.8 m short.
    for(const bool game:{true,false}) {
        city::TrafficParams p;p.spawn=false;p.ego_game_timing=game;
        city::CityTraffic t;t.reset(&g,&s,p,1);
        t.vehicles.push_back(car(1,g.find("r:c:f:0"),240,10));
        double time=0,released=-1,in=-1;bool yielded=false;
        for(int i=0;i<20*50;++i) {
            const bool creeping=time<8;
            t.step(.02,time,{standing_truck(g,zx-11+.4*std::min(time,8.0),creeping?.4:0)});time+=.02;
            if(t.vehicles.empty()) break;
            const auto& v=t.vehicles[0];
            yielded|=v.why=="yield 0";
            if(released<0 && v.why=="released") released=time;
            if(in<0 && v.plan[0]!=g.find("r:c:f:0")) in=time;
        }
        CHECK(t.ai_contacts==0);
        CHECK(in>0);
        if(game) {
            CHECK(yielded);
            CHECK(released>8 && released<8.35);
            CHECK(in>released);
            CHECK(t.ego_releases==1);
        } else {
            CHECK(!yielded && released<0 && in<8 && t.ego_releases==0);
        }
        std::printf("creeping truck, %s timing: yielded %d, released at %.2f s, in the prefab at %.2f s\n",game?"game":"S47",int(yielded),released,in);
    }
    // (2) Standing 4 m short from the start.
    for(const bool game:{true,false}) {
        city::TrafficParams p;p.spawn=false;p.ego_game_timing=game;
        city::CityTraffic t;t.reset(&g,&s,p,1);
        t.vehicles.push_back(car(1,g.find("r:c:f:0"),240,10));
        const auto truck=standing_truck(g,zx-4);
        double time=0,in=-1;bool yielded=false;
        for(int i=0;i<20*50;++i) {
            t.step(.02,time,{truck});time+=.02;
            if(t.vehicles.empty()) break;
            yielded|=t.vehicles[0].why=="yield 0";
            if(in<0 && t.vehicles[0].plan[0]!=g.find("r:c:f:0")) in=time;
        }
        CHECK(t.ai_contacts==0);
        if(game) CHECK(yielded && in<0 && t.ego_releases==0 && t.vehicles[0].why=="yield 0");
        else CHECK(!yielded && in>0);
        std::printf("truck standing 4 m short, %s timing: yielded %d, in the prefab at %.2f s\n",game?"game":"S47",int(yielded),in);
    }
    // (3) Released, then the truck moves off.
    {
        city::TrafficParams p;p.spawn=false;
        city::CityTraffic t;t.reset(&g,&s,p,1);
        t.vehicles.push_back(car(1,g.find("r:c:f:0"),240,10));
        double time=0,front_x=zx-11,released=-1,max_front_while_crossing=-1e9,in=-1;bool held_again=false;
        for(int i=0;i<30*50;++i) {
            const bool moving=released>=0,creeping=time<8;
            if(moving) front_x+=3*.02;
            else if(creeping) front_x+=.4*.02;
            t.step(.02,time,{standing_truck(g,front_x,moving?3:creeping?.4:0)});time+=.02;
            if(t.vehicles.empty()) break;
            const auto& v=t.vehicles[0];
            if(released<0 && v.why=="released") released=time;
            if(released>=0 && (v.why=="ego" || v.why=="yield 0")) held_again=true;
            const auto b=t.box(v);
            // The truck's boxes over the car's lane (x within 1.3 m of 0): from front_x-19 to front_x.
            if(front_x>-1.3 && front_x-19<1.3) max_front_while_crossing=std::max(max_front_while_crossing,b.y+v.length/2);
            if(in<0 && v.plan[0]!=g.find("r:c:f:0")) in=time;
        }
        CHECK(released>0);
        CHECK(held_again);
        CHECK(max_front_while_crossing<-1.3);
        CHECK(in>0);
        CHECK(t.ai_contacts==0);
        std::printf("released at %.2f s, held again; front while the truck crossed %.2f m; in the prefab at %.2f s\n",released,max_front_while_crossing,in);
    }
}

// S54 (README "AI 규칙" 10): a car giving way to the truck stops short of the space the truck's path takes on the
// way to its stop line (here a box across the south road 4.7-7.3 m before the stop line at y -10, as a trailer's
// sweep), not at the line inside it; with stop_short off it stops at the line; once that path no longer covers
// its way it moves up to the line.
void CityAiStopsShortOfTheTruckPath() {
    const auto g=city::Graph::from_json(crossing(true,false));
    city::Signals s;s.reset(g,1);
    for(const bool off:{false,true}) {
        city::TrafficParams p;p.spawn=false;
        if(off) p.stop_short=false;
        city::CityTraffic t;t.reset(&g,&s,p,1);
        t.vehicles.push_back(car(1,g.find("r:c:f:0"),240,10));
        auto truck=standing_truck(g,-2);
        truck.path.push_back({0,-16,0,13.6,2.55});
        double time=0,max_front=-1e9,front_short=NAN;bool yielded=false,short_seen=false;
        for(int i=0;i<15*50;++i) {
            t.step(.02,time,{truck});time+=.02;
            if(t.vehicles.empty()) break;
            const auto& v=t.vehicles[0];
            yielded|=v.why=="yield 0";short_seen|=v.short_of_ego;
            max_front=std::max(max_front,t.box(v).y+v.length/2);
        }
        CHECK(yielded);
        CHECK(!t.vehicles.empty() && t.vehicles[0].v<.1);
        if(off) {
            CHECK(max_front>-14.7 && max_front<-10);
            CHECK(!short_seen && t.short_stops==0);
        } else {
            CHECK(max_front<-17.3 && max_front>-30);
            CHECK(short_seen && t.short_stops==1);
            front_short=max_front;
            // The truck's path changes: the space before the line is free again.
            truck.path.pop_back();
            for(int i=0;i<8*50;++i) {t.step(.02,time,{truck});time+=.02;if(!t.vehicles.empty()) max_front=std::max(max_front,t.box(t.vehicles[0]).y+t.vehicles[0].length/2);}
            CHECK(max_front>-14.7 && max_front<-10);
        }
        CHECK(t.ai_contacts==0);
        std::printf("stop short %s: front %.2f m (short of the path: %.2f m)\n",off?"off":"on",max_front,front_short);
    }
}

// S47: a queue's head is not held by the vehicle queued behind it. One approach, a right turn that first
// swings across the straight curve (a geometric conflict, the straight one of higher priority): the head
// turns, the car behind it goes straight. Before S47 the head gave way to the car behind it until it was
// forced through after wait_force_s (drive2, drive4-road2).
void CityAiQueueHeadGoes() {
    json lanes=json::array();
    json turn=json::array();
    for(const auto& seg:std::vector<std::array<double,4>>{{-10,0,-5,1},{-5,1,0,-1},{0,-1,3,-5},{3,-5,4,-10}}) {
        auto pts=line(seg[0],seg[1],seg[2],seg[3],1);
        for(size_t i=turn.empty()?0:1;i<pts.size();++i) turn.push_back(pts[i]);
    }
    lanes.push_back(lane("r:a:f:0","road","a1",0,true,line(-300,0,-10,0),{"j:d0:0","j:d0:2"},{}));
    lanes.push_back(lane("j:d0:0","junction","d0",0,true,line(-10,0,10,0,1),{"r:b:f:0"},{"r:a:f:0"}));
    lanes.push_back(lane("j:d0:2","junction","d0",2,true,turn,{"r:e:f:0"},{"r:a:f:0"}));
    lanes.push_back(lane("r:b:f:0","road","b1",0,true,line(10,0,300,0),{},{"j:d0:0"}));
    lanes.push_back(lane("r:e:f:0","road","e1",0,true,line(4,-10,4,-300),{},{"j:d0:2"}));
    const auto g=city::Graph::from_json(json{{"format","ets2-lane-graph"},{"version",1},{"frame_id","world"},
        {"route",{{"source","none"},{"start",{-300,0}},{"goal",{300,0}}}},{"lanes",lanes},
        {"entries",{"r:a:f:0"}},{"exits",{"r:b:f:0","r:e:f:0"}}}.dump());
    const int a=g.find("r:a:f:0"),straight=g.find("j:d0:0"),right=g.find("j:d0:2");
    CHECK(g.conflicts.size()==1);
    CHECK(g.lanes[size_t(straight)].effective_priority>g.lanes[size_t(right)].effective_priority);
    city::Signals s;s.reset(g,1);
    city::TrafficParams p;p.spawn=false;
    city::CityTraffic t;t.reset(&g,&s,p,1);
    auto head=car(1,a,288,0);head.plan={a,right,g.find("r:e:f:0")};
    auto behind=car(2,a,281.5,0);behind.plan={a,straight,g.find("r:b:f:0")};
    t.vehicles.push_back(head);t.vehicles.push_back(behind);
    double time=0,head_in=-1,behind_in=-1;bool gave_way_back=false;
    for(int i=0;i<30*50;++i) {
        t.step(.02,time,{});time+=.02;
        for(const auto& v:t.vehicles) {
            if(v.id==1 && head_in<0 && v.plan[0]!=a) head_in=time;
            if(v.id==2 && behind_in<0 && v.plan[0]!=a) behind_in=time;
            gave_way_back|=v.id==1 && v.why=="yield 2";
        }
    }
    CHECK(!gave_way_back);
    CHECK(head_in>0 && head_in<5);
    CHECK(behind_in>head_in);
    CHECK(t.forced_goes==0);
    CHECK(t.ai_contacts==0);
    std::printf("head in the prefab at %.2f s, the car behind at %.2f s\n",head_in,behind_in);
}

city::Graph merging(json side) {
    json lanes=json::array();
    lanes.push_back(lane("j:d1:0","junction","d1",0,true,line(-60,0,10,0,1),{"r:b:f:0"},{}));
    lanes.push_back(lane("j:d1:1","junction","d1",1,false,side,{"r:b:f:0"},{}));
    lanes.push_back(lane("r:b:f:0","road","b1",0,true,line(10,0,300,0),{},{"j:d1:0","j:d1:1"}));
    return city::Graph::from_json(json{{"format","ets2-lane-graph"},{"version",1},{"frame_id","world"},
        {"route",{{"source","none"},{"start",{-60,0}},{"goal",{300,0}}}},{"lanes",lanes},
        {"entries",{"j:d1:0","j:d1:1"}},{"exits",{"r:b:f:0"}}}.dump());
}

// S47: a slow car about to merge into the truck's lane (inside one prefab) falls in behind the truck when the
// truck gets to the merge within 3 s. The truck at 20 m/s on the straight curve, its front 3 s before the
// curves get closer than the widths (x -1.6); the car's front 6 m before that at 6 m/s. Before S47 the car
// took the predicted boxes for a leader at the truck's speed and merged in front of it (drive4-road2).
void CityAiMergesBehindTheEgo() {
    json side=line(-60,-4,-10,-4,1);
    for(const auto& p:line(-10,-4,10,0,1)) if(p[0].get<double>()>-10) side.push_back(p);
    const auto g=merging(side);
    city::Signals s;s.reset(g,1);
    city::TrafficParams p;p.spawn=false;
    city::CityTraffic t;t.reset(&g,&s,p,1);
    auto c=car(1,g.find("j:d1:1"),52,6);c.plan={g.find("j:d1:1"),g.find("r:b:f:0")};
    t.vehicles.push_back(c);
    city::Mover ego;ego.ego=true;ego.v=20;ego.length=18.8;ego.width=2.55;
    const auto boxes_at=[](double front) {return std::array<std::array<double,5>,2>{{{front-3.1,0,0,6.2,2.5},{front-12,0,0,13.6,2.55}}};};
    double time=0,front=-61,car_at_merge=-1,ego_rear_at_merge=-1,max_lead=-1e9;
    for(int i=0;i<12*50 && !t.vehicles.empty();++i) {
        const auto now=boxes_at(front);
        ego.boxes={now[0],now[1]};ego.swept.clear();
        for(const double tau:{.5,1.0,1.5,2.0,2.5,3.0})
            for(const auto& b:boxes_at(front+20*tau)) ego.swept.push_back({b[0],b[1],b[2],b[3],b[4],tau});
        t.step(.02,time,{ego});time+=.02;front+=20*.02;
        const auto& v=t.vehicles[0];
        const double car_front=t.box(v).x+v.length/2;
        if(car_at_merge<0 && car_front>10) car_at_merge=time;
        if(ego_rear_at_merge<0 && front-18.8>10) ego_rear_at_merge=time;
        if(car_front>0 && car_front<10) max_lead=std::max(max_lead,car_front-(front-18.8));
    }
    CHECK(car_at_merge>0 && ego_rear_at_merge>0 && car_at_merge>ego_rear_at_merge);
    CHECK(max_lead<0);      // never beside the trailer where the curves are closer than the widths
    std::printf("the truck's rear past the merge at %.2f s, the car's front at %.2f s\n",ego_rear_at_merge,car_at_merge);
}

// 합류 곡선에 선 12 m 차의 앞부분만 본선에 걸쳐 있다. 앞범퍼의 중심은 본선에서 1.55 m, 차체의 중심은 2.26 m 떨어져 있다.
// 본선의 차는 그 앞에서 멈추고, 길이 열리면 부딪치지 않고 뒤따라 나간다.
void CityAiFollowsThroughJunction() {
    const auto g=merging(line(-40,-6,10,0,1));
    city::Signals lights;lights.reset(g,1);
    city::TrafficParams p;p.spawn=false;
    city::CityTraffic t;t.reset(&g,&lights,p,1);
    auto first=car(1,g.find("j:d1:1"),37.36,0),second=car(2,g.find("j:d1:0"),10,12);
    first.plan.push_back(g.find("r:b:f:0"));second.plan.push_back(g.find("r:b:f:0"));
    first.length=12;first.standing=true;
    t.vehicles={first,second};
    const auto inside=[&](size_t i) {return g.lanes[size_t(t.vehicles[i].plan[0])].junction;};
    for(int i=0;i<10*50;++i) t.step(.02,i*.02,{});
    CHECK(t.ai_contacts==0);
    CHECK(t.vehicles.size()==2 && inside(0) && inside(1) && t.vehicles[1].v<.1);
    t.vehicles[0].standing=false;
    for(int i=10*50;i<25*50;++i) t.step(.02,i*.02,{});
    CHECK(t.ai_contacts==0);
    CHECK(t.vehicles.size()==2 && !inside(0) && !inside(1));
}

json recorded_track(uint64_t id,uint64_t group,double length,const std::vector<std::array<double,3>>& points) {
    auto samples=json::array();
    for(const auto& [t,x,v]:points) samples.push_back({t,x,0.,0.,0.,v,0.,0});
    return {{"id",id},{"group",group},{"towed_by",group==id?0:group},{"parked",false},{"size",{length,2.,3.}},{"samples",samples}};
}

void CityRecordedTraffic() {
    const auto dir=folder("recorded");
    const auto file=(dir/"traffic.json").string();
    std::vector<std::array<double,3>> lead,trailer,queue,near;
    for(int i=0;i<=600;++i) {
        const double t=i*.1;
        lead.push_back({t,-100+10*t,10});trailer.push_back({t,-110+10*t,10});
        // 10 m/s로 와서 15초에 멈추고 40초에 다시 출발한다.
        queue.push_back({t,t<=15?-150+10*t:t<=40?0:10*(t-40),t<15 || t>40?10.:0.});
        if(t>=30) near.push_back({t,0,1});
    }
    const auto write_tracks=[&](json tracks) {write(file,json{{"duration_s",60},{"tracks",std::move(tracks)}}.dump());};
    const auto find=[](const city::RecordedTraffic& r,uint64_t id) {
        for(const auto& o:r.objects()) if(o.id==id) return o;
        return TrafficObject{};
    };
    const city::RecordedTraffic::Truck away{{{0,500,0,7,2.5}},0,0};

    write_tracks(json::array({recorded_track(1,1,6,lead),recorded_track(2,1,12,trailer)}));
    city::RecordedTraffic free(file);free.start(away);
    for(int i=0;i<30*50;++i) free.step(i*.02,.02,away);
    CHECK_NEAR(find(free,1).x,200,1e-6);
    CHECK(free.delayed.empty());

    // 원점에 선 트럭 앞에서 멈추고, 10초 뒤 트럭이 비키면 같은 길을 이어 간다.
    const city::RecordedTraffic::Truck standing{{{0,0,0,7,2.5}},0,0};
    city::RecordedTraffic held(file);held.start(standing);
    double front=-INFINITY;
    for(int i=0;i<20*50;++i) {held.step(i*.02,.02,standing);front=std::max(front,find(held,1).x+3);}
    CHECK(front<-3.5 && front>-3.5-3);
    CHECK_NEAR(find(held,1).speed,0,.05);
    CHECK_NEAR(find(held,1).x-find(held,2).x,10,1e-6);
    for(int i=20*50;i<59*50;++i) held.step(i*.02,.02,away);
    CHECK(find(held,1).x>200 && find(held,1).speed==10);
    CHECK_NEAR(find(held,1).x,-100+10*(59-held.max_delay_s),.01);
    CHECK(held.delayed.size()==1);

    // 20 m/s 트럭의 옆에서 왼쪽 깜빡이를 켜고 3초 동안 옮겨 오는 차는 트럭 뒤로 들어간다. 옆에 아무도 없으면 기록대로 간다.
    auto change=recorded_track(5,5,5,{});
    for(int i=0;i<=300;++i) {
        const double t=i*.1;
        change["samples"].push_back({t,20*t,-4.5+4.5*std::clamp((t-10)/3,0.,1.),0.,0.,20.,0.,t>=9.5 && t<13?1:0});
    }
    write_tracks(json::array({change}));
    const auto rig=[](double t) {return city::RecordedTraffic::Truck{{{20*t+8,0,0,6,2.5},{20*t-2,0,0,14,2.5}},20,0};};
    city::RecordedTraffic alone(file),beside(file);alone.start(away);beside.start(rig(0));
    bool touched=false;
    for(int i=0;i<29*50;++i) {
        alone.step(i*.02,.02,away);beside.step(i*.02,.02,rig(i*.02));
        const auto o=find(beside,5);
        for(const auto& b:rig((i+1)*.02).boxes) touched|=city::overlap({o.x,o.y,o.yaw,o.length,o.width},b);
    }
    CHECK_NEAR(find(alone,5).x,580,1e-6);
    CHECK(alone.delayed.empty() && !touched && beside.dropped==0);
    CHECK_NEAR(find(beside,5).y,0,1e-6);
    CHECK(find(beside,5).x+2.5<580-9);

    // 트럭 때문에 함께 늦어진 두 차의 길이 하나로 모여도 앞차부터 차례로 빠져나간다.
    auto main_road=recorded_track(6,6,5,{}),joining=recorded_track(7,7,5,{});
    for(int i=0;i<=600;++i) {
        const double t=i*.1,x=-100+10*t;
        main_road["samples"].push_back({t,x,0.,0.,0.,10.,0.,0});
        joining["samples"].push_back({t,x-6,3.5*std::clamp((20-(x-6))/20,0.,1.),0.,0.,10.,0.,0});
    }
    write_tracks(json::array({main_road,joining}));
    const city::RecordedTraffic::Truck wide{{{0,0,0,7,12}},0,0};
    city::RecordedTraffic merged(file);merged.start(away);
    for(int i=0;i<55*50;++i) merged.step(i*.02,.02,i<20*50?wide:away);
    CHECK(merged.delayed.size()==2);
    CHECK(find(merged,6).speed==10 && find(merged,7).speed==10);

    // 정차가 있는 차는 늦게 도착해도 기록된 출발 시각에 떠난다.
    write_tracks(json::array({recorded_track(3,3,6,queue)}));
    city::RecordedTraffic recovered(file);recovered.start(away);
    const city::RecordedTraffic::Truck across{{{-60,0,0,7,2.5}},0,0};
    for(int i=0;i<50*50;++i) {recovered.step(i*.02,.02,i<14*50?across:away);if(i==14*50) CHECK(find(recovered,3).x<-60);}
    CHECK(recovered.max_delay_s>3);
    CHECK_NEAR(find(recovered,3).x,100,1e-6);

    // 트럭이 선 자리에서 나타나는 차는 겹쳐 놓지 않는다.
    write_tracks(json::array({recorded_track(4,4,6,near)}));
    city::RecordedTraffic covered(file);covered.start(standing);
    for(int i=0;i<40*50;++i) covered.step(i*.02,.02,standing);
    CHECK(covered.objects().empty() && covered.dropped==1);

    // 제한 속도는 기록된 트럭이 새 값을 받은 자리를 지날 때 바뀐다. 멀리 떨어진 나란한 길에서는 바뀌지 않는다.
    write(file,json{{"duration_s",60},{"tracks",json::array()},{"speed_limits",{{0,0,0,8.333},{100,0,0,22.222},{200,0,0,nullptr}}}}.dump());
    const auto limit_at=[&](std::vector<std::array<double,2>> path) {
        city::RecordedTraffic r(file);r.start({{{path[0][0],path[0][1],0,7,2.5}},8,0});
        for(const auto& p:path) r.step(0,.02,{{{p[0],p[1],0,7,2.5}},8,0});
        return *r.speed_limit_mps();
    };
    CHECK_NEAR(limit_at({{0,0},{99,3}}),8.333,1e-9);
    CHECK_NEAR(limit_at({{0,0},{99,3},{101,3}}),22.222,1e-9);
    CHECK_NEAR(limit_at({{0,0},{101,60}}),8.333,1e-9);
    CHECK(std::isnan(limit_at({{0,0},{101,0},{201,0}})));
    CHECK(!held.speed_limit_mps());

    // 같은 신호의 기록 두 번: 녹색 6.299초 남음, 19.849초 뒤 적색 21.499초 남음.
    const auto g=city::Graph::from_json(crossing(true,true));
    const auto plans=(dir/"signals.json").string();
    write(plans,json{{"plans",{{{"prefab",prefab},{"semaphore",0},{"green_s",24.},{"amber_s",3.},{"red_s",32.},{"red_amber_s",1.},
                                {"cycle_s",60.},{"offset_s",0.},{"origin_s",24-6.299}}}}}.dump());
    city::Signals lights;lights.reset(g,7,plans);
    const int k=g.signal_index(city::parse_uid(prefab),0);
    CHECK(lights.at(k,0).state==city::Signals::Green);
    CHECK(lights.at(k,19.849).state==city::Signals::Red);
    CHECK_NEAR(lights.at(k,19.849).remaining,21.499,.1);
}

// S47: no AI vehicle on a road whose traffic lane type is no_vehicles (the game runs no AI traffic there):
// the south-north road of the crossing marked so gets none, the west-east one its usual traffic.
void CityAiKeepsOffNoVehicleRoads() {
    auto j=json::parse(crossing(true,false));
    for(auto& l:j["lanes"]) if(l["id"]=="r:c:f:0" || l["id"]=="r:d:f:0") l["class"]="no_vehicles";
    const auto g=city::Graph::from_json(j.dump());
    city::Signals s;s.reset(g,1);
    city::TrafficParams p;p.spawn_per_hour_route=p.spawn_per_hour_branch=1800;
    city::CityTraffic t;t.reset(&g,&s,p,1);
    t.populate({});
    const int c=g.find("r:c:f:0"),sn=g.find("j:abc:1"),d=g.find("r:d:f:0");
    bool on_marked=false;
    double time=0;
    for(int i=0;i<120*50;++i) {
        t.step(.02,time,{});time+=.02;
        for(const auto& v:t.vehicles) on_marked|=v.plan[0]==c || v.plan[0]==sn || v.plan[0]==d;
    }
    CHECK(!on_marked);
    CHECK(t.spawned>10);
    std::printf("%lld vehicles, none on the no_vehicles road\n",t.spawned);
}

// With the graph's physical entries closed a stationary driver should still
// see approaching traffic entering the active area. Leaving the area releases
// that traffic, but must not remove a manually staged obstacle.
void CityTrafficWindow() {
    const auto graph=city::Graph::from_json(crossing(true,false));
    city::Signals lights;lights.reset(graph,1);
    city::TrafficParams p;p.entry_radius_m=180;p.exit_radius_m=220;
    p.spawn_per_hour_route=p.spawn_per_hour_branch=0;
    city::CityTraffic traffic;traffic.reset(&graph,&lights,p,1);
    city::Mover truck;truck.ego=true;truck.boxes.push_back({0,0,0,6,2.5});
    CHECK(traffic.inject(city::parse_injection("pos=260,0,0;at=0;stand=1"),900001,{truck}));
    std::set<uint64_t> seen;
    for(int i=0;i<30*50;++i) {
        traffic.step(.02,.02*i,{truck});
        for(const auto& v:traffic.vehicles) if(!v.injected && seen.insert(v.id).second) {
            const auto pos=graph.at(v.plan.front(),v.s);
            CHECK(std::hypot(pos.x,pos.y)>=p.spawn_clear_m);
            CHECK(std::hypot(pos.x,pos.y)<=p.entry_radius_m);
        }
    }
    CHECK(!seen.empty());
    truck.boxes.front()[0]=1000;
    traffic.step(.02,30,{truck});
    CHECK(traffic.spawned==traffic.despawned);
    CHECK(traffic.vehicles.size()==1 && traffic.vehicles.front().id==900001);
}

// S51 (43-1s): an injected vehicle drives the no_vehicles road the traffic keeps off (the lane given, back_m
// before its end, with an observed speed above the desired speed); a standing one stays where it is put; a bad specification is refused.
void CityInjectedVehicle() {
    auto j=json::parse(crossing(true,false));
    for(auto& l:j["lanes"]) if(l["id"]=="r:c:f:0" || l["id"]=="r:d:f:0") l["class"]="no_vehicles";
    const auto g=city::Graph::from_json(j.dump());
    city::Signals s;s.reset(g,1);
    city::TrafficParams p;p.spawn=false;
    city::CityTraffic t;t.reset(&g,&s,p,1);
    const auto moving=city::parse_injection("lane=r:c:f:0;back=60;at=0;speed=36;initial=54;name=north");
    const auto standing=city::parse_injection("pos=-150,0,0;at=0;stand=1;kind=van");
    CHECK(t.inject(moving,900001,{}));
    CHECK(t.inject(standing,900002,{}));
    CHECK(!t.inject(city::parse_injection("lane=r:x:f:0;at=0"),900003,{}));
    bool threw=false;try {city::parse_injection("lane=r:c:f:0;speed=fast;at=0");} catch(const std::exception&) {threw=true;}
    CHECK(threw);
    CHECK(t.injected==2 && t.vehicles.size()==2);
    const int c=g.find("r:c:f:0"),d=g.find("r:d:f:0"),a=g.find("r:a:f:0");
    CHECK(t.vehicles[0].plan[0]==c);
    CHECK_NEAR(t.vehicles[0].v,15.,1e-6);
    CHECK_NEAR(t.vehicles[0].v0,10.,1e-6);
    CHECK_NEAR(t.vehicles[0].s,g.lanes[size_t(c)].length-60,1e-6);
    CHECK(t.vehicles[1].plan[0]==a && t.vehicles[1].standing);
    const double parked=t.vehicles[1].s;
    bool reached=false;double time=0;
    for(int i=0;i<20*50;++i) {
        t.step(.02,time,{});time+=.02;
        for(const auto& v:t.vehicles) if(v.id==900001 && v.plan[0]==d) reached=true;
    }
    CHECK(reached);
    const auto it=std::find_if(t.vehicles.begin(),t.vehicles.end(),[](const city::Vehicle& v){return v.id==900002;});
    CHECK(it!=t.vehicles.end() && it->v==0 && it->s==parked);
    std::printf("injected %lld (gone %lld): the car reached the no_vehicles exit road, the van stands at s %.1f\n",t.injected,t.injected_gone,parked);
}

city::CityConfig ego_config(const std::filesystem::path& dir,const std::string& graph,const json& events) {
    write(dir/"graph.json",graph);
    write(dir/"lane.json",we_lane_file(events));
    if(std::any_of(events.begin(),events.end(),[](const auto& e){return e.value("type","")=="conflict";})) {
        json curves=json::array();
        const auto data=json::parse(graph);
        for(const auto& lane:data.at("lanes")) if(lane.at("kind")=="junction")
            curves.push_back({{"kind","junction"},{"prefab",lane.at("item")},{"curve",lane.at("rank")},{"points",lane.at("points")}});
        write(dir/"lane.scene.json",json{{"lines",curves}}.dump());
    }
    city::CityConfig cfg;
    cfg.graph_file=(dir/"graph.json").string();cfg.static_lane_file=(dir/"lane.json").string();
    cfg.start_x=-200;cfg.start_y=0;cfg.start_heading_deg=0;cfg.start_speed_kmh=30;cfg.set_speed_kmh=50;
    cfg.traffic=false;cfg.route_goal=false;cfg.samples=false;cfg.episode_s=120;
    return cfg;
}

// 도로를 가로지르는 y -6~6의 판. 추출기가 쓰는 파일 형식 그대로 저장한다.
struct Plate {std::string name;double x,low,high;bool solid=true,dynamic=false;std::string layer="opaque";};
std::string write_plates(const std::filesystem::path& file,const std::vector<Plate>& plates) {
    const double ox=-100,oy=20,oz=3;
    json objects=json::array();std::vector<float> v;
    for(const auto& p:plates) {
        const int first=int(v.size()/9);
        const double corners[4][2]{{-6,p.low},{6,p.low},{6,p.high},{-6,p.high}};
        for(const int k:{0,1,2,0,2,3}) for(const double c:{p.x-ox,corners[k][0]-oy,corners[k][1]-oz}) v.push_back(float(c));
        objects.push_back({{"source","model"},{"uid",p.name},{"name",p.name},{"layer",p.layer},{"solid",p.solid},{"dynamic",p.dynamic},{"first",first},{"count",2}});
    }
    const std::string header=json{{"origin",{ox,oy,oz}},{"triangles",v.size()/9},{"objects",objects}}.dump();
    std::ofstream out(file,std::ios::binary);
    const std::int32_t length=std::int32_t(header.size());
    out<<"ETS2OBJ1";out.write(reinterpret_cast<const char*>(&length),sizeof length);out<<header;
    out.write(reinterpret_cast<const char*>(v.data()),std::streamsize(v.size()*sizeof(float)));
    return file.string();
}

// 길을 막은 벽 앞에서는 가상 라이다로 보고 서고, 라이다가 없으면 벽에 닿는 자리에서 주행이 끝난다.
// 지붕(4.6 m)과 턱(0.15 m)은 지나가고, 밀리는 고깔은 기록만 남긴다.
void CityStaticWorld() {
    const auto dir=folder("static_world");
    const Plate roof{"roof",-150,4.6,6},curb{"curb",-120,0,.15},wall{"wall",-80,0,2.5};
    const auto world=city::StaticWorld::load(write_plates(dir/"rays.bin",{{"fence",-100,0,2,false,false,"porous"},{"proxy",-105,0,2,true,false,"proxy"},wall}));
    const auto from=world->local(-110,1,1);
    const auto fence=world->cast(from,{1,0,0},50),behind=world->cast(from,{1,0,0},50,true);
    CHECK(fence && behind && !world->cast(from,{-1,0,0},50) && !world->cast(from,{1,0,0},9));
    if(fence) CHECK_NEAR(fence->distance,10,1e-4);
    if(behind) CHECK_NEAR(behind->distance,30,1e-4);
    // 위로 10% 오르는 6 m 상자의 앞 끝은 0.3 m 높다: 2.5 m 벽은 바닥에서 2.2 m까지만 겹친다.
    CHECK(world->touches({-83.01,0,0,6,2.5},0,0,.5,4)<0 && world->touches({-82.9,0,0,6,2.5},0,0,2.4,4)>=0);
    CHECK(world->touches({-82.9,0,0,6,2.5},0,.1,2.4,4)<0);

    // 녹화한 톨게이트의 닫힌 팔(길이 2.7 m)에는 31.4 m 앞에서 스캔마다 1 m에 약 18점이 찍히고, 8.4 m 앞에서는 라이다 아래로 숨는다.
    for(const auto& [ahead,seen]:{std::pair{31.4,true},{8.4,false}}) {
        const auto road=city::StaticWorld::load(write_plates(dir/"arm.bin",{roof}));
        const auto rig=control::rig_model_for_tag_axle(true);
        const double x=-100-ahead;
        std::vector<std::array<double,2>> path;
        for(int k=0;k<=120;++k) path.push_back({x+k,0.});
        city::NearSensor sensor;
        sensor.update(0,*road,{x,0,0,0,0,NAN,rig},{},{{{-100,.9,0,.1,2.7},.92,1.16}},path);
        const auto on=std::ranges::count_if(sensor.points(),[](const auto& p) {return std::abs(p.x+100)<.1 && p.z>.9 && p.z<1.2;});
        CHECK_NEAR(double(on),seen?18*2.7:0,seen?10:0);
        if(seen) CHECK_NEAR(sensor.blocked_m(),ahead,.3);
    }

    auto cfg=ego_config(dir,crossing(),json::array());
    // 3.07 m 높이의 앞 라이다는 13°까지만 내려다봐, 6 m 앞의 1.2 m 벽은 보이지 않는다.
    for(const auto& [file,height]:{std::pair{"low.bin",1.2},{"road.bin",2.5}}) {
        cfg.static_world=write_plates(dir/file,{roof,curb,{"wall",-80,0,height}});
        city::CitySim sim(cfg);
        sim.reset();
        while(sim.time()<90 && sim.step()) {}
        const double front=sim.ego().x+4.658;
        std::printf("stopped with the front bumper %.2f m before the %.1f m wall\n",-80-front,height);
        CHECK(sim.metrics().collisions==0 && sim.ego().v<.05);
        CHECK(front<-80 && front>-95);
    }
    {
        // 갈라 본 미래는 앞범퍼가 벽을 넘는 4.02초에 부딪히고, 원래 주행의 격자와 상태는 그대로다.
        auto near=cfg;
        near.static_world=write_plates(dir/"near.bin",{{"wall",-160,0,2.5}});
        city::CitySim sim(near),control(near);
        for(auto* p:{&sim,&control}) {p->reset();for(int i=0;i<25;++i) p->step();}
        const double travel=-160-(sim.ego().x+4.658)-.001;
        const auto fork=sim.run_branches(json::array({json{{4.,travel,0.,0.,travel/4},{8.,2*travel,0.,0.,travel/4}}}));
        CHECK(fork.at("candidates").at(0).at("collision")==true);
        CHECK_NEAR(fork.at("candidates").at(0).at("first_col_s").get<double>(),4.02,1e-8);
        for(int i=0;i<200;++i) {
            CHECK(sim.step()==control.step());
            CHECK(sim.ego().x==control.ego().x && sim.ego().v==control.ego().v && sim.decision()==control.decision());
        }
    }
    cfg.near_grid=false;
    cfg.static_world=write_plates(dir/"cone.bin",{roof,curb,{"cone",-100,0,.7,true,true},wall});
    city::CitySim sim(cfg);
    sim.reset();
    while(sim.step()) {}
    const auto& m=sim.metrics();
    CHECK(m.end_reason=="collision" && m.collision.value("name","")=="wall" && m.collision.value("part","")=="tractor");
    CHECK_NEAR(sim.ego().x+4.658,-80,.3);
    CHECK(m.knocked.size()==1 && m.knocked.contains("cone"));
}

// 4.5 m 어긋난 두 진입 차로가 같은 요금소 곡선으로 합류한다. 두 번째 곡선에서도
// 지도 공급기가 연결한 중심선을 따라야 하고, 실제 도로 바깥을 차로로 인정해선 안 된다.
void CityGraphOffset() {
    auto data=json::parse(crossing());
    auto& lanes=data["lanes"];
    lanes=json::array({
        lane("a","road","a",0,true,line(-300,4.5,0,4.5),{"j0"},{}),
        lane("b","road","a",1,true,line(-300,0,0,0),{"j0"},{}),
        lane("j0","junction",prefab,0,true,line(0,0,10,0),{"j1"},{"a","b"}),
        lane("j1","junction",prefab,1,true,line(10,0,130,0),{},{"j0"})});
    lanes[0]["next_offset_m"]={4.5};
    data["entries"]={"a","b"};data["exits"]={"j1"};
    auto cfg=ego_config(folder("offset"),data.dump(),json::array());
    cfg.start_y=4.5;cfg.start_speed_kmh=0;cfg.direct_control=true;
    city::CitySim sim(cfg);
    sim.reset();
    const auto& g=sim.graph();
    // 첫 곡선 길이는 10 m, 연결 길이는 112.5 m다. 전체 길이의 1/4에서 잔여 간격은 3.797 m.
    sim.place(28.125-4.658,3.797,0);
    sim.step();
    CHECK(sim.ego_lane()==g.find("j1"));
    CHECK_NEAR(g.nearest_edge(28.125,3.797,8),-2.25,.01);
    CHECK_NEAR(g.nearest_edge(28.125,0,8),-2.25,.01);
    sim.place(121-4.658,4.5,0);
    sim.step();
    CHECK(sim.ego_lane()<0);
    CHECK_NEAR(g.nearest_edge(121,4.5,8),2.25,.01);

    // 에르푸르트에서 앞범퍼만 새 중심선으로 튀어 평행한 차가 옆을 덮쳤다.
    // 이음을 걸친 앞뒤와 다음 곡선에도 실제로 들어온 차로의 선을 적용한다.
    city::TrafficParams p;p.spawn=false;
    city::CityTraffic traffic;traffic.reset(&g,&sim.signals(),p,1);
    auto v=car(1,g.find("j0"),.1,10);
    v.plan.push_back(g.find("j1"));v.back={g.find("a")};
    const auto across=traffic.box(v);
    CHECK_NEAR(across.y,4.5,.01);
    CHECK(std::abs(across.yaw)<.01);
    v.plan={g.find("j1")};v.back={g.find("j0"),g.find("a")};
    CHECK(traffic.box(v).y>4.3);
    v.back.back()=g.find("b");
    CHECK_NEAR(traffic.box(v).y,0,.01);
    // 좌표로 주입해도 앞범퍼를 매칭한 진입로에서 시작한다.
    city::Injection at;at.x=28.125;at.y=3.797;at.standing=true;
    CHECK(traffic.inject(at,1,{}));
    if(!traffic.vehicles.empty()) CHECK(traffic.box(traffic.vehicles.front()).y>3.7);

    // 다음 곡선을 미리 보는 간격 검사도 실제 진입 경로에 선 차만 피한다.
    for(double y:{0.,4.5}) {
        traffic.reset(&g,&sim.signals(),p,1);
        auto approaching=car(2,g.find("a"),295,10);
        approaching.plan={g.find("a"),g.find("j0"),g.find("j1")};
        traffic.vehicles.push_back(approaching);
        city::Mover stopped;stopped.ego=true;stopped.boxes={{12,y,0,4.5,1.9}};
        traffic.step(.02,0,{stopped});
        CHECK(y==0?traffic.vehicles.front().a>0:traffic.vehicles.front().a<0);
    }

    // 같은 곡선 번호를 공유해도 옆 부스 앞의 정차로 내 부스가 열리면 안 된다.
    // 차로 파일이 없는 부스까지 포함한 월드 좌표로 양쪽 차단기를 확인한다.
    for(int i=0;i<2;++i)
        data["toll_booths"].push_back({{"prefab",prefab},{"semaphore",i},{"semaphore_type","BarrierAutomatic"},
                                       {"usable",true},{"x",10.},{"y",4.5*i},{"yaw",0.}});
    auto toll=ego_config(folder("offset-booths"),data.dump(),json::array());
    toll.closed_tolls=true;toll.direct_control=true;
    for(int side=0;side<2;++side) {
        city::CitySim plaza(toll);plaza.reset();
        auto first=car(1,plaza.graph().find("j0"),7,0);
        first.plan.push_back(plaza.graph().find("j1"));
        first.back={plaza.graph().find(side?"a":"b")};
        plaza.traffic().vehicles.push_back(first);
        while(plaza.time()<1.1 && plaza.step()) {}
        for(int arm=0;arm<2;++arm) {
            int k=plaza.graph().signal_index(city::parse_uid(prefab),arm);
            CHECK(plaza.signals().at(k,plaza.time()).state==
                  (arm==side?city::Signals::BarrierOpen:city::Signals::BarrierClosed));
        }
    }
}

// A continuous run used to stop updating its road after 1,418.5 s. Hold at
// red so this test can run the same clock without a long map or a provider.
void CityLongDriveUpdates() {
    const auto dir=folder("long_drive");
    const json events=json::array({{{"type","traffic_light"},{"s",290.0},{"prefab",prefab},{"semaphore",0},{"semaphore_type","TrafficLightMajor"}}});
    auto cfg=ego_config(dir,crossing(true,true),events);
    cfg.episode_s=1500;
    city::CitySim sim(cfg);
    sim.reset();
    sim.signals().force(sim.graph().signal_index(city::parse_uid(prefab),0),city::Signals::Red);
    while(sim.step()) {}
    const auto& m=sim.metrics();
    CHECK(m.end_reason=="timeout");
    // The update at reset is not counted. Step n samples at the beginning of that frame.
    CHECK(m.provider_calls==(m.control_steps-1)/25);
}

// Keep the bumper at the same station across multiple planner updates.
void CityRedLineCountsOnce() {
    const auto dir=folder("red_contact");
    const json events=json::array({{{"type","traffic_light"},{"s",290.0},{"prefab",prefab},{"semaphore",0},{"semaphore_type","TrafficLightMajor"}}});
    auto cfg=ego_config(dir,crossing(true,true),events);
    cfg.start_x=-14.668;
    cfg.start_speed_kmh=0;
    city::CitySim sim(cfg);
    sim.reset();
    sim.signals().force(sim.graph().signal_index(city::parse_uid(prefab),0),city::Signals::Red);
    // The lane starts at x=-300 m. Its stop line is at x=-10 m and the bumper is 4.658 m forward.
    auto hold=[&](double x) {
        for(int frame=0;frame<25;++frame) {
            sim.place(x,0,0);
            CHECK(sim.step());
        }
        return sim.metrics().red_violations;
    };
    CHECK(hold(-14.668)==0);
    CHECK(hold(-14.658)==1);
    CHECK(hold(-14.658)==1);
    CHECK(hold(-14.648)==1);
}

void CityEgoStopsAtRedLight() {
    const auto dir=folder("red");
    const json events=json::array({{{"type","traffic_light"},{"s",290.0},{"prefab",prefab},{"semaphore",0},{"semaphore_type","TrafficLightMajor"}}});
    auto cfg=ego_config(dir,crossing(true,true),events);
    cfg.out_dir=(dir/"out").string();
    city::CitySim sim(cfg);
    sim.reset();
    const int major=sim.graph().signal_index(city::parse_uid(prefab),0);
    sim.signals().force(major,city::Signals::Red);
    bool reason_light=false;
    for(int i=0;i<40*50 && sim.step();++i) reason_light|=sim.stop_reason()==1;
    CHECK(reason_light);
    const auto e=sim.ego();
    CHECK(e.v<.05);
    const double front=e.x+4.658;
    CHECK(front<-10 && front>-15);       // stop_margin_m 2 before the line at x = -10
    sim.signals().force(major,city::Signals::Green);
    for(int i=0;i<25*50 && sim.step();++i) {}
    CHECK(sim.ego().x>20);
    sim.finish();
    const auto& m=sim.metrics();
    CHECK(m.collisions==0 && m.red_violations==0);
    bool light_stop=false;
    for(const auto& s:m.stops) light_stop|=s.cause=="traffic light";
    CHECK(light_stop);
    CHECK(std::filesystem::exists(dir/"out"/"metrics.json"));
}

void CityOpenRoadQuality() {
    city::CityMetrics::Quality q;
    q.sample(.1,0,10,false,true);
    q.sample(.1,5,10,true,true);
    q.sample(.1,0,10,true,true);
    q.sample(.1,1,10,true,true);
    q.sample(.1,10,10,true,false);
    CHECK(q.hesitations==1 && std::abs(q.open_s-.4)<1e-6 && std::abs(q.slow_s-.2)<1e-6);
    CHECK(std::abs(q.open_m/q.target_m-.4)<1e-6);
}

void CityTollPassage() {
    enum Case {Automatic,Manual,Restricted,Queue,RunClosed,Delayed};
    for(const auto mode:{Automatic,Manual,Restricted,Queue,RunClosed,Delayed}) {
        const bool manual=mode!=Automatic,usable=mode!=Restricted && mode!=RunClosed;
        const auto type=manual?"BarrierManualTimed":"BarrierAutomatic";
        json gate={{"type","toll_gate"},{"s",0.},{"prefab",prefab},{"semaphore",0},{"semaphore_type",type}};
        auto graph=json::parse(crossing(true,true));
        for(auto& lane:graph["lanes"]) if(lane["id"]=="j:abc:0") lane["semaphores"]=json::array({gate});
        gate["s"]=290.;
        gate["booths"]=json::array({{{"semaphore",0},{"semaphore_type",type},{"trucks",usable},{"usable",usable}}});
        graph["toll_booths"]=json::array({{{"prefab",prefab},{"semaphore",0},{"usable",usable}}});
        auto cfg=ego_config(folder(std::string(type)+std::to_string(mode)),graph.dump(),json::array({gate}));
        cfg.closed_tolls=true;
        // 12/21 22:33:12.542 Enter to 22:33:19.440 opening. A stationary
        // truck must wait for the same arm without paying a second time.
        if(mode==Delayed) cfg.manual_toll_delay_s=7;
        // The independent world-space detector must catch a truck ignoring
        // a prohibited closed manual arm even when the planner does not stop.
        if(mode==RunClosed) cfg.barriers=false;
        if(mode==Queue) cfg.injections.push_back(city::parse_injection("lane=j:abc:0;back=26;near=-10,0,45;initial=0;speed=30"));
        city::CitySim sim(cfg);
        sim.reset();
        const int k=sim.graph().signal_index(city::parse_uid(prefab),0);
        CHECK(k>=0);
        CHECK(sim.signals().at(k,0).state==city::Signals::BarrierClosed);
        if(mode==RunClosed) {
            for(int i=0;i<60*50 && sim.step() && sim.ego().x<20;++i) {}
            const auto& b=sim.metrics().toll;
            CHECK(b.wrong_booth && b.booth_contact && b.unpaid_pass && b.passed_s>0);
            sim.finish();
            continue;
        }
        bool stopped=false;
        for(int i=0;i<60*50 && sim.step();++i) {
            const auto e=sim.ego();
            const double front=e.x+4.658;
            stopped|=sim.stop_reason()==2 && e.v<.3 && front<-10 && front>-20;
            if(sim.metrics().toll.openings==0) {
                CHECK(front<-10);
                if(front>=-10) break;
            } else if(!stopped || e.x>20) break;
        }
        CHECK(stopped);
        CHECK(sim.activate_presses()==uint32_t(manual && usable));
        const auto& b=sim.metrics().toll;
        if(usable) {
            CHECK(b.open_s-b.request_s>=(manual?cfg.manual_toll_delay_s:1.)-.01);
            CHECK(b.passed_s>b.open_s && !b.unpaid_pass && !b.booth_contact);
            CHECK(b.reclosures==(mode==Queue?2:1));
            CHECK(b.ai_openings==(mode==Queue?1:0));
        } else CHECK(b.toll_deadlock && b.passed_s<0);
        CHECK(usable?sim.ego().x>20:sim.ego().v<.05 && sim.signals().at(k,0).state==city::Signals::BarrierClosed);
        sim.finish();
        CHECK(sim.metrics().collisions==0);
    }
}

void CityEgoArrives() {
    const auto dir=folder("arrive");
    auto cfg=ego_config(dir,crossing(true,false),json::array());
    cfg.route_goal=true;cfg.goal_x=100;cfg.goal_y=0;cfg.out_dir=(dir/"out").string();cfg.samples=true;
    city::CitySim sim(cfg);
    sim.reset();
    bool destination=false;
    for(int i=0;i<120*50 && sim.step();++i) destination|=sim.stop_reason()==3;
    const double t_end=sim.time();
    sim.finish();
    CHECK(destination);
    CHECK(sim.metrics().end_reason=="arrived");
    CHECK(std::abs(sim.ego().x+4.658-100)<8);
    // The truck stands at the destination after the episode: the samples of the last 8 s are kept,
    // their futures end standing.
    std::ifstream in(dir/"out"/"samples.jsonl");
    std::string text;
    int tail=0;
    for(;std::getline(in,text);) {
        const auto s=json::parse(text);
        if(s["t"].get<double>()<=t_end-8) continue;
        ++tail;
        const auto& f=s["future"];
        CHECK(f.size()==80);
        CHECK(f.back()[4].get<double>()==0);
        CHECK_NEAR(f.back()[1].get<double>(),f[f.size()-2][1].get<double>(),.02);
    }
    CHECK(tail>=15);

    // The end of the starting lane chain can disagree with the supplied route.
    // Stop 60 m before that route's endpoint even on a single long segment.
    write(dir/"gps.json",R"({"polyline":[[-200,0],[160,0]]})");
    cfg.route_file=(dir/"gps.json").string();
    cfg.goal_x=cfg.goal_y=NAN;cfg.goal_back_m=60;
    cfg.out_dir=(dir/"gps").string();cfg.samples=false;
    city::CitySim routed(cfg);
    routed.reset();
    routed.run();
    CHECK(routed.metrics().end_reason=="arrived");
    CHECK(std::abs(routed.ego().x+4.658-100)<8);
}

void CityEgoYieldsToCrossTraffic() {
    const auto dir=folder("yield");
    // The south-north road is the strip's (12); the ego's west-east curve gives way (6).
    json approach=json::array();
    for(double y=-80;y<=1e-9;y+=3) approach.push_back({0.0,y});
    approach.push_back({0.0,0.0});
    const json events=json::array({
        {{"type","junction"},{"s",290.0},{"s_end",310.0},{"prefab",prefab},{"turn_deg",0},{"priority",6},{"stop_line_s",nullptr},{"blinkers",json::array()}},
        {{"type","conflict"},{"s",300.0},{"prefab",prefab},{"kind","cross"},{"radius_m",6.0},{"own_priority",6},
         {"others",json::array({{{"priority",12},{"curve",1},{"signal",nullptr},{"approach",approach},{"approach_m",80},{"in_prefab_m",10}}})}}});
    auto cfg=ego_config(dir,crossing(false,false),events);
    cfg.turn_conflicts=true;
    cfg.start_x=-250;cfg.out_dir=(dir/"out").string();
    city::CitySim sim(cfg);
    sim.reset();
    // A car on the south-north road timed to meet the ego at the crossing.
    auto& t=sim.traffic();
    t.vehicles.push_back(car(1,sim.graph().find("r:c:f:0"),35,13.5));
    bool yielded=false;double min_v=1e9;
    for(int i=0;i<60*50 && sim.step();++i) {
        // Slowing without a stop also gives way. The car's rear must clear the truck's path first.
        if(sim.ego().x+4.658<0)
            for(const auto& v:t.vehicles) if(v.id==1 && t.box(v).y-v.length/2>2.55/2) yielded=true;
        if(sim.ego().x<-5 && sim.ego().x>-60) min_v=std::min(min_v,sim.ego().v);
    }
    sim.finish();
    CHECK(yielded);
    CHECK(sim.metrics().collisions==0);
    CHECK(sim.ego().x>20);
    // The car went first: it was never held for the ego.
    CHECK(t.forced_goes==0);
    std::printf("ego min speed before the crossing %.2f m/s\n",min_v);
}

// The AI's exit intent (P1-17): the crossing with a dump and a right turn off the south-north road before
// the crossing (curve 3 from the south node to an east road at y = -5, r:f). Nodes: 0 west, 1 east, 2
// south, 3 north, 4 the turn's exit. Records: the crossing of curves 0 and 1 at the origin (radius 6), the
// split of curves 1 and 3 at the south node (radius 5). The south-north flow (12) is above the ego's (6).
std::string turn_crossing() {
    auto doc=json::parse(crossing(false,false));
    json pts=json::array();
    for(int k=0;k<=12;++k) {const double a=std::numbers::pi*k/24;pts.push_back({5-5*std::cos(a),-10+5*std::sin(a),0.0});}   // a quarter circle, radius 5
    for(auto& l:doc["lanes"]) if(l["id"]=="r:c:f:0") l["next"].push_back("j:abc:3");
    doc["lanes"].push_back(lane("j:abc:3","junction",prefab,3,false,pts,{"r:f:f:0"},{"r:c:f:0"}));
    doc["lanes"].push_back(lane("r:f:f:0","road","f1",0,false,line(5,-5,300,-5),{},{"j:abc:3"}));
    doc["exits"].push_back("r:f:f:0");
    return doc.dump();
}
std::string turn_dump() {
    json nodes=json::array();
    for(int k=0;k<5;++k) nodes.push_back({{"node",k},{"map_index",k}});
    const json curves=json::array({{{"curve",0},{"priority_modifier",6},{"from_node",0},{"to_node",1}},{{"curve",1},{"priority_modifier",12},{"from_node",2},{"to_node",3}},
                                   {{"curve",3},{"priority_modifier",12},{"from_node",2},{"to_node",4}}});
    const json records=json::array({{{"curve",0},{"radius",6.0},{"flags","0x00000020"},{"at_if_parameter",{0.0,0.0}}},{{"curve",1},{"radius",6.0},{"flags","0x00000000"},{"at_if_parameter",{0.0,0.0}}},
                                    {{"curve",1},{"radius",5.0},{"flags","0x00010020"},{"at_if_parameter",{0.0,-10.0}}},{{"curve",3},{"radius",5.0},{"flags","0x00000000"},{"at_if_parameter",{0.0,-10.0}}}});
    return json{{"prefabs",json::array({{{"uid",prefab},{"nodes",nodes},{"curves",curves},{"intersections",records}}})}}.dump();
}
json turn_events() {
    json approach=json::array();
    for(double y=-80;y<=1e-9;y+=3) approach.push_back({0.0,y});
    approach.push_back({0.0,0.0});
    return json::array({
        {{"type","junction"},{"s",290.0},{"s_end",310.0},{"prefab",prefab},{"turn_deg",0},{"priority",6},{"stop_line_s",nullptr},{"blinkers",json::array()}},
        {{"type","conflict"},{"s",300.0},{"prefab",prefab},{"kind","cross"},{"radius_m",6.0},{"own_priority",6},
         {"others",json::array({{{"priority",12},{"curve",1},{"signal",nullptr},{"approach",approach},{"approach_m",80},{"in_prefab_m",10}}})}}});
}

void CityAiIntent() {
    const auto dir=folder("intent");
    write(dir/"dump.json",turn_dump());
    auto cfg=ego_config(dir,turn_crossing(),turn_events());
    cfg.junction_dump=(dir/"dump.json").string();cfg.out_dir=(dir/"out").string();
    city::CitySim sim(cfg);
    sim.reset();
    const auto& g=sim.graph();
    const int c=g.find("r:c:f:0"),through=g.find("j:abc:1"),turn=g.find("j:abc:3");
    CHECK(g.lanes[size_t(turn)].node_in==2 && g.lanes[size_t(turn)].node_out==4 && g.lanes[size_t(turn)].records.size()==1);
    CHECK(g.lanes[size_t(through)].records.size()==2);
    // On the road before the prefab, through it: the split and the crossing on curve 1, it passes.
    auto v=car(1,c,200,10);v.plan={c,through,g.find("r:d:f:0")};
    auto a=sim.ai_intent(v);
    CHECK(a.segments.size()==3 && a.segments[0].kind==planning::AiIntent::road_lane && a.segments[1].kind==planning::AiIntent::prefab_part);
    CHECK(a.segments[1].item_uid==city::parse_uid(prefab) && a.segments[1].node_in==2 && a.segments[1].node_out==3);
    CHECK(a.slots.size()==2 && a.slots[0].segment==1 && a.slots[0].curve==1);
    planning::IntentQuery q;q.prefab=city::parse_uid(prefab);q.curves={1};q.length_m=4.5;
    CHECK(planning::exit_intent(&a,q).exit==planning::ExitIntent::Passes);
    // Turning off: only the split on curve 3, out at node 4: it leaves before the crossing.
    v.plan={c,turn,g.find("r:f:f:0")};
    a=sim.ai_intent(v);
    CHECK(a.slots.size()==1 && a.slots[0].curve==3 && a.segments[1].node_out==4);
    CHECK(planning::exit_intent(&a,q).exit==planning::ExitIntent::Leaves);
    // In the prefab on curve 1 with its front 7 m in (past the crossing slot's start, 10 - 6): its slots
    // there are gone (the earliest the game may drop them), segment 0 starts at the part's start.
    v=car(1,through,7,5);v.back={c};v.plan={through,g.find("r:d:f:0")};
    a=sim.ai_intent(v);
    CHECK(a.segments.size()==2 && a.segments[0].kind==planning::AiIntent::prefab_part && a.slots.empty());
    // Without the uid (intent_uid false) the parts carry 0.
    cfg.intent_uid=false;
    city::CitySim plain(cfg);plain.reset();
    v=car(1,c,200,10);v.plan={c,turn,g.find("r:f:f:0")};
    CHECK(plain.ai_intent(v).segments[1].item_uid==0 && plain.ai_intent(v).segments[0].item_uid==0);
}

// Graph::load's complete_prefabs: the strip without the turn (crossing()), the dump with it (curve 3, its
// points) and curve 1 leading to it: the turn becomes a junction lane linked after curve 1, an exit.
void CityCompletePrefabs() {
    auto dump=json::parse(turn_dump());
    auto& curves=dump["prefabs"][0]["curves"];
    json pts=json::array();
    for(int k=0;k<=12;++k) {const double a=std::numbers::pi*k/24;pts.push_back({5-5*std::cos(a),-10+5*std::sin(a)});}
    for(auto& c:curves) {
        if(c["curve"]==1) c["next"]=json::array({3});
        if(c["curve"]==3) c["points"]=pts;
    }
    const auto plain=city::Graph::from_json(crossing(false,false),dump.dump());
    CHECK(plain.find("j:abc:3")<0 && plain.completed_curves==0);
    const auto g=city::Graph::from_json(crossing(false,false),dump.dump(),true);
    const int turn=g.find("j:abc:3"),through=g.find("j:abc:1");
    CHECK(turn>=0 && g.completed_curves==1);
    if(turn<0) return;
    const auto& l=g.lanes[size_t(turn)];
    CHECK(l.junction && l.item==city::parse_uid(prefab) && l.rank==3 && l.node_in==2 && l.node_out==4);
    CHECK_NEAR(l.length,5*std::numbers::pi/2,.05);
    CHECK(l.records.size()==1 && l.priority==12);
    CHECK(std::find(g.lanes[size_t(through)].next.begin(),g.lanes[size_t(through)].next.end(),turn)!=g.lanes[size_t(through)].next.end());
    CHECK(l.prev.size()==1 && l.prev[0]==through && l.next.empty());
    CHECK(std::find(g.exits.begin(),g.exits.end(),turn)!=g.exits.end());
}

// 진입 전에 빠지는 차 때문에 정지하지 않고 교차로를 통과한다.
void CityEgoGoesWhenTheCarTurnsOff() {
    const auto dir=folder("turn_on");
    write(dir/"dump.json",turn_dump());
    auto cfg=ego_config(dir,turn_crossing(),turn_events());
    cfg.junction_dump=(dir/"dump.json").string();cfg.out_dir=(dir/"out").string();cfg.start_x=-250;
    cfg.turn_conflicts=true;
    city::CitySim sim(cfg);
    sim.reset();
    auto& t=sim.traffic();
    const auto& g=sim.graph();
    auto v=car(1,g.find("r:c:f:0"),35,13.5);v.plan={g.find("r:c:f:0"),g.find("j:abc:3"),g.find("r:f:f:0")};
    t.vehicles.push_back(v);
    for(int i=0;i<60*50 && sim.step();++i) {
        CHECK(sim.stop_reason()!=4);
    }
    sim.finish();
    CHECK(sim.metrics().collisions==0);
    CHECK(sim.ego().x>20);
}

// ---- S36: the ego on drive_speed's lateral chain and the measured plant; samples v2 (contract C7).

// A provider lane file through these points (every 1.5 m along them), its width and events.
std::string lane_file(const std::vector<std::array<double,2>>& corners,double width,const json& events,long long path_id=1) {
    json pts=json::array();
    for(size_t i=0;i+1<corners.size();++i) {
        const auto& a=corners[i];const auto& b=corners[i+1];
        const double L=std::hypot(b[0]-a[0],b[1]-a[1]);const int n=std::max(1,int(std::ceil(L/1.5)));
        for(int k=0;k<n;++k) pts.push_back({a[0]+(b[0]-a[0])*k/n,a[1]+(b[1]-a[1])*k/n});
    }
    pts.push_back({corners.back()[0],corners.back()[1]});
    return json{{"frame_id","world"},{"lane_width_m",width},{"points",pts},{"end_reason","road_end"},{"revision",1},{"path_id",path_id},{"start_s",0},
                {"events",events},{"lane_rank",0},{"lane_count",1},{"speed_limit_mps",50/3.6}}.dump();
}

// The plant alone: the steering's first order (a u / c at speed, a u per second at standstill up to the
// limit 1.0), the yaw rate of the effective wheelbase and the trailer's steady hitch angle on a circle.
void CityPlantTurns() {
    city::TruckPlant p;
    const double v=40/3.6;
    for(int i=0;i<20*50;++i) p.step(.5,v,.02);
    const auto [a,c]=city::TruckPlant::steering(v);
    CHECK_NEAR(a,.488,1e-9);CHECK_NEAR(c,1.622,1e-9);
    CHECK_NEAR(p.applied,a*.5/c,1e-4);
    const double delta=.707*p.applied;
    CHECK_NEAR(p.yaw_rate,v*std::tan(delta)/(3.126+.276*delta*delta),1e-9);
    // Steady on the circle: the trailer turns as fast as the tractor (v sin b - c w cos b = L2 w).
    CHECK_NEAR(v*std::sin(p.hitch)-.513*p.yaw_rate*std::cos(p.hitch),7.937*p.yaw_rate,1e-3);
    CHECK(p.hitch>.05);
    // Standstill: c = 0, the applied steering rises at a u (0.74 /s) and stops at 1.0; the truck stays.
    city::TruckPlant s;
    for(int i=0;i<50;++i) s.step(1,0,.02);
    CHECK_NEAR(s.applied,.74,1e-6);
    for(int i=0;i<100;++i) s.step(1,0,.02);
    CHECK_NEAR(s.applied,1.0,1e-12);CHECK(s.x==0 && s.y==0);
    // Straight on: a hitch angle dies out behind the truck.
    city::TruckPlant h;h.hitch=.2;
    for(int i=0;i<30*50;++i) h.step(0,v,.02);
    CHECK(std::abs(h.hitch)<.01);
    std::printf("applied %.4f at 40 km/h, hitch %.4f rad on the circle\n",p.applied,p.hitch);
}

// On a straight lane: the truck put 0.6 m left of it comes back to the centre on LCC's merge (no snap);
// put 2.4 m off (beyond half the lane), LCC does not take the lane and the episode ends (lane_departure).
void CityEgoTracksTheLane() {
    {
        const auto dir=folder("track");
        auto cfg=ego_config(dir,crossing(true,false),json::array());
        city::CitySim sim(cfg);
        sim.reset();
        sim.place(-200,.6,.02);
        double first=NAN,max_applied=0;bool steering=true;
        for(int i=0;i<20*50 && sim.step();++i) {
            const auto l=sim.lateral_now();
            if(i==0) first=l.offset;
            steering&=l.steering;max_applied=std::max(max_applied,std::abs(l.applied));
        }
        const auto l=sim.lateral_now();
        CHECK_NEAR(first,.6,.05);
        CHECK(steering);
        CHECK(std::abs(l.offset)<.05);
        CHECK(std::abs(sim.ego().y)<.05 && std::abs(sim.ego().yaw)<.01);
        CHECK(max_applied>.005 && max_applied<1);
        sim.finish();
        CHECK(sim.metrics().end_reason.empty() && sim.metrics().collisions==0);
        CHECK(sim.metrics().lateral.mpc_status[1]>0);     // the LCC MPC steered
        std::printf("offset %.3f -> %.4f m, applied at most %.3f\n",first,l.offset,max_applied);
    }
    {
        const auto dir=folder("depart");
        auto cfg=ego_config(dir,crossing(true,false),json::array());
        city::CitySim sim(cfg);
        sim.reset();
        sim.place(-200,2.4,0);
        int frames=0;
        while(sim.step() && frames<10*50) ++frames;
        CHECK(sim.metrics().end_reason=="lane_departure");
        CHECK(sim.time()>1 && sim.time()<1.5);
        CHECK(!sim.lateral_now().steering);
    }
    {
        // The snap model: the drive axle on the lane at once (before S36).
        const auto dir=folder("snap");
        auto cfg=ego_config(dir,crossing(true,false),json::array());
        cfg.lateral="snap";
        city::CitySim sim(cfg);
        sim.reset();
        for(int i=0;i<5*50 && sim.step();++i) {}
        CHECK(std::abs(sim.ego().y)<1e-6);
    }
}

// A 90 degree left turn of radius 15 m through prefab "abc": the truck follows it at the junction cap's
// speed, the trailer cuts the inside of the turn (out of the lane in the junction), and the truck comes
// out on the north road on its centre.
std::string left_turn_graph() {
    json arc=json::array();
    for(int k=0;k<=24;++k) {const double t=std::numbers::pi/2*k/24;arc.push_back({-15+15*std::sin(t),15-15*std::cos(t),0.0});}
    json lanes=json::array();
    lanes.push_back(lane("r:a:f:0","road","a1",0,true,line(-300,0,-15,0),{"j:abc:0"},{}));
    lanes.push_back(lane("j:abc:0","junction",prefab,0,true,arc,{"r:b:f:0"},{"r:a:f:0"}));
    lanes.push_back(lane("r:b:f:0","road","b1",0,true,line(0,15,0,300),{},{"j:abc:0"}));
    return json{{"format","ets2-lane-graph"},{"version",1},{"frame_id","world"},
                {"route",{{"source","none"},{"start",{-300,0}},{"goal",{0,300}}}},{"lanes",lanes},
                {"entries",{"r:a:f:0"}},{"exits",{"r:b:f:0"}}}.dump();
}
std::vector<std::array<double,2>> left_turn_path() {
    std::vector<std::array<double,2>> pts{{-300,0}};
    for(int k=0;k<=48;++k) {const double t=std::numbers::pi/2*k/48;pts.push_back({-15+15*std::sin(t),15-15*std::cos(t)});}
    pts.push_back({0,300});
    return pts;
}
city::CityMetrics::Lateral turn_run(const std::string& lateral,double& end_x,double& end_yaw,double& max_hitch,std::string& end) {
    const auto dir=folder("turn_"+lateral);
    write(dir/"graph.json",left_turn_graph());
    const double arc=15*std::numbers::pi/2;
    const json events=json::array({{{"type","junction"},{"s",285.0},{"s_end",285+arc},{"prefab",prefab},{"turn_deg",90},{"priority",12},{"stop_line_s",nullptr},{"blinkers",json::array()}}});
    write(dir/"lane.json",lane_file(left_turn_path(),4.5,events));
    city::CityConfig cfg;
    cfg.graph_file=(dir/"graph.json").string();cfg.static_lane_file=(dir/"lane.json").string();
    cfg.start_x=-120;cfg.start_y=0;cfg.start_heading_deg=0;cfg.start_speed_kmh=30;cfg.set_speed_kmh=50;
    cfg.traffic=false;cfg.route_goal=false;cfg.samples=false;cfg.episode_s=60;cfg.lateral=lateral;
    city::CitySim sim(cfg);
    sim.reset();
    max_hitch=0;
    for(int i=0;i<60*50 && sim.step();++i) {
        max_hitch=std::max(max_hitch,std::abs(sim.ego().hitch));
        if(sim.ego().y>80) break;
    }
    sim.finish();
    end_x=sim.ego().x;end_yaw=sim.ego().yaw;end=sim.metrics().end_reason;
    return sim.metrics().lateral;
}
void CityEgoTurnsAtTheJunction() {
    double x=0,yaw=0,hitch=0;std::string end;
    const auto l=turn_run("drive",x,yaw,hitch,end);
    CHECK(end.empty());
    CHECK(l.lcc_search_s==0);
    CHECK(std::abs(x)<.3 && std::abs(yaw-std::numbers::pi/2)<.05);
    double worst=0;for(const float e:l.error_m) worst=std::max(worst,double(e));
    CHECK(worst>.02 && worst<.8);                 // it does not sit on the lane, nor leave it
    CHECK(l.tractor_out_max_m<.5);
    CHECK(l.trailer_lane_junction_max_m>.3);      // the trailer cuts the inside of the turn
    CHECK(hitch>.3);
    double sx=0,syaw=0,shitch=0;std::string send;
    const auto s=turn_run("snap",sx,syaw,shitch,send);
    double snap_worst=0;for(const float e:s.error_m) snap_worst=std::max(snap_worst,double(e));
    CHECK(snap_worst<.02 && worst>snap_worst);
    std::printf("drive: tracking error max %.3f m, tractor out %.2f m, trailer out %.2f m in the junction, %.2f m on roads, hitch %.2f rad; snap: error %.4f m, trailer out %.2f m\n",
                worst,l.tractor_out_max_m,l.trailer_lane_junction_max_m,l.trailer_lane_road_max_m,hitch,snap_worst,s.trailer_lane_junction_max_m);
}

// A route exit to the left (the provider's route_lane_mismatch event): the planner signals left, drive_speed's
// turn signal lane change waits the assistance's 3 s, takes the left lane file and merges onto it.
void CityEgoChangesLane() {
    const auto dir=folder("change");
    auto doc=json::parse(crossing(true,false));
    auto& lanes=doc["lanes"];
    auto left=lane("r:a:f:1","road","a1",0,true,line(-300,3.75,-10,3.75),{},{});
    for(auto& l:lanes) if(l["id"]=="r:a:f:0") {l["left"]="r:a:f:1";l["rank"]=1;}
    left["right"]="r:a:f:0";
    lanes.push_back(left);
    write(dir/"graph.json",doc.dump());
    const json events=json::array({{{"type","route_lane_mismatch"},{"s",250.0},{"lanes_ok",{0}},{"lane",1}}});
    write(dir/"lane.json",lane_file({{-300,0},{300,0}},3.75,events));
    write(dir/"lane.left.json",lane_file({{-300,3.75},{300,3.75}},3.75,json::array(),2));
    city::CityConfig cfg;
    cfg.graph_file=(dir/"graph.json").string();cfg.static_lane_file=(dir/"lane.json").string();
    cfg.start_x=-250;cfg.start_y=0;cfg.start_heading_deg=0;cfg.start_speed_kmh=40;cfg.set_speed_kmh=50;
    cfg.traffic=false;cfg.route_goal=false;cfg.samples=false;cfg.episode_s=40;cfg.out_dir=(dir/"out").string();
    city::CitySim sim(cfg);
    sim.reset();
    double started=-1,lever_on=-1,max_y=-1;int side=0;
    for(int i=0;i<25*50 && sim.step();++i) {
        const auto l=sim.lateral_now();
        if(lever_on<0 && l.lever==-1) lever_on=sim.time();
        if(started<0 && l.changing) {started=sim.time();side=l.changing;}
        max_y=std::max(max_y,sim.ego().y);
    }
    sim.finish();
    const auto& m=sim.metrics();
    CHECK(lever_on>0 && started>0 && side==-1);
    CHECK(started-lever_on>=3-.05);                // the assistance's own signal on for 3 s first
    CHECK(m.lateral.changes_started==1 && m.lateral.changes_done==1 && m.lateral.changes_interrupted==0);
    CHECK(sim.lateral_now().lane_side==-1 && !sim.lateral_now().changing);
    CHECK(std::abs(sim.ego().y-3.75)<.1 && max_y<3.75+.3);
    CHECK(m.collisions==0 && m.end_reason!="lane_departure");
    std::printf("lever on at %.2f s, lane change from %.2f s, y %.3f m at the end\n",lever_on,started,sim.ego().y);
}

// Contract C7 v2: every field on every line, the future every 0.1 s to 8 s with the hitch, the ego frame
// (a car ahead in the lane is ahead: x > 0, y about 0; its past behind it), samples.meta.json.
void CitySamplesV2() {
    const auto dir=folder("samples");
    const json events=json::array({{{"type","junction"},{"s",290.0},{"s_end",310.0},{"prefab",prefab},{"turn_deg",0},{"priority",12},{"stop_line_s",nullptr},{"blinkers",json::array()}}});
    auto cfg=ego_config(dir,crossing(true,false),events);
    cfg.samples=true;cfg.route_goal=true;cfg.goal_x=250;cfg.goal_y=0;cfg.out_dir=(dir/"out").string();cfg.episode_s=30;
    city::CitySim sim(cfg);
    sim.reset();
    sim.traffic().vehicles.push_back(car(7,sim.graph().find("r:a:f:0"),160,9));
    sim.run();
    std::ifstream in(dir/"out"/"samples.jsonl");
    std::string text;int lines=0,with_car=0,with_junction=0,with_past=0;
    double last_t=-1;
    for(;std::getline(in,text);++lines) {
        const auto s=json::parse(text);
        CHECK(s.value("v",0)==2);
        for(const char* k:{"t","ego","route","lanes","objects","objects_past","stop","lights","junctions","goal","decision","teacher","future"}) CHECK(s.contains(k));
        const auto& e=s["ego"];
        for(const char* k:{"v","a","yaw_rate","hitch","steer","set_speed","speed_limit","lever","lane_change","trailer"}) CHECK(e.contains(k));
        CHECK(e["lane_change"].contains("state") && e["lane_change"].contains("side"));
        CHECK(e["trailer"].is_object() && std::abs(e["trailer"]["c_m"].get<double>()-.513)<1e-9 && std::abs(e["trailer"]["l2_m"].get<double>()-7.937)<1e-9);
        if(last_t>=0) CHECK_NEAR(s["t"].get<double>()-last_t,.5,1e-6);
        last_t=s["t"].get<double>();
        const auto& f=s["future"];
        CHECK(f.size()==80);
        for(size_t k=0;k<f.size();++k) {CHECK(f[k].size()==6);CHECK_NEAR(f[k][0].get<double>(),.1*double(k+1),1e-6);}
        // The ego frame: the truck moves forward along x.
        const double v=e["v"].get<double>();
        CHECK(f[0][1].get<double>()>0 && std::abs(f[0][2].get<double>())<.05);
        CHECK_NEAR(f[0][1].get<double>(),v*.1,.05);
        for(const auto& o:s["objects"]) {
            CHECK(o.size()==9);
            if(o[8]!=7) continue;
            ++with_car;
            CHECK(o[0].get<double>()>0 && std::abs(o[1].get<double>())<.2 && o[7]==0);
            const auto key=std::string("7");
            if(s["objects_past"].contains(key)) {
                ++with_past;
                const auto& p=s["objects_past"][key];
                CHECK(p.size()<=2);
                for(const auto& q:p) {CHECK(q.size()==5);CHECK(q[0].get<double>()<0);CHECK(q[1].get<double>()<o[0].get<double>());}
            }
        }
        for(const auto& j:s["junctions"]) {
            ++with_junction;
            CHECK(j["d_m"].get<double>()<=150 && j["turn"]=="straight");
        }
        bool current=false;
        for(const auto& l:s["lanes"]) {current|=l["rel"]==0;CHECK(l.contains("id") && l.contains("pts") && l["speed_limit"]==-1.0);}
        CHECK(current);
        CHECK(s["goal"].is_object() && s["goal"]["d_m"].get<double>()>0);
        CHECK(s["teacher"].contains("want_side") && s["teacher"].contains("yield_wait"));
    }
    CHECK(lines>=40);
    CHECK(with_car>0 && with_past>0 && with_junction>0);
    const auto meta=json::parse(std::ifstream(dir/"out"/"samples.meta.json"));
    CHECK(meta["format"]=="ets2-scene-samples" && meta["version"]==2 && meta["map"]=="graph");
    CHECK_NEAR(meta["sample_every_s"].get<double>(),.5,1e-12);CHECK_NEAR(meta["future_step_s"].get<double>(),.1,1e-12);CHECK_NEAR(meta["future_s"].get<double>(),8,1e-12);
    CHECK_NEAR(meta["past_step_s"].get<double>(),.5,1e-12);CHECK_NEAR(meta["past_s"].get<double>(),1,1e-12);
    CHECK(meta["teacher"]["behavior_xml_sha256"].get<std::string>().size()==64 && meta["teacher"].contains("options"));
    CHECK(meta.contains("commit") && meta["lateral"].get<std::string>().rfind("drive",0)==0);
    CHECK(city::sha256_hex("abc")=="ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    CHECK(city::sha256_hex("")=="e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    std::printf("%d samples, %d with the car, %d with its past, %d with the junction\n",lines,with_car,with_past,with_junction);
}
} // namespace

// ---- S51 (43-1s): drive_speed's turn conflicts (contract C9, docs/43) in a 3 m lane's right turn.
// A T junction "abc": the truck's 3 m lane eastbound along y = 0 turns right (curve 0, radius r about (-r, -r))
// onto the southbound lane x = 0 of a two-way 3 m road; its northbound lane x = 3 runs straight through the T
// (curve 1). No scene file: everything outside the own lane is someone else's (EgoSweep's Unknown). The
// truck's front swings into the northbound lane in the turn.
std::string right_turn_graph(double r) {
    json arc=json::array();
    for(int k=0;k<=24;++k) {const double a=std::numbers::pi/2*k/24;arc.push_back({-r+r*std::sin(a),-r+r*std::cos(a),0.0});}
    json lanes=json::array();
    lanes.push_back(lane("r:a:f:0","road","a1",0,true,line(-300,0,-r,0),{"j:abc:0"},{}));
    lanes.push_back(lane("j:abc:0","junction",prefab,0,true,arc,{"r:b:f:0"},{"r:a:f:0"}));
    lanes.push_back(lane("r:b:f:0","road","b1",0,true,line(0,-r,0,-300),{},{"j:abc:0"}));
    lanes.push_back(lane("r:c:f:0","road","c1",0,false,line(3,-300,3,-r),{"j:abc:1"},{}));
    lanes.push_back(lane("j:abc:1","junction",prefab,1,false,line(3,-r,3,r,1),{"r:d:f:0"},{"r:c:f:0"}));
    lanes.push_back(lane("r:d:f:0","road","d1",0,false,line(3,r,3,300),{},{"j:abc:1"}));
    for(auto& l:lanes) l["width_m"]=3.0;
    return json{{"format","ets2-lane-graph"},{"version",1},{"frame_id","world"},
                {"route",{{"source","none"},{"start",{-300,0}},{"goal",{0,-300}}}},{"lanes",lanes},
                {"entries",{"r:a:f:0","r:c:f:0"}},{"exits",{"r:b:f:0","r:d:f:0"}}}.dump();
}
struct TurnRun {
    std::string end;int collisions=0;double turn_conflict_s=0,other_stops_s=0,entered_t=NAN,car_past_t=NAN,exit_t=NAN;
    std::set<std::string> plans;double planned_out=NAN,out=NAN,min_distance=INFINITY;
    double space_t=NAN;            // the body first in someone else's space (the turn record's t_in)
    double gap_s=NAN;
    double slowest=INFINITY;       // the truck's lowest speed while 900001 is in and not past
};
// The truck from x = -150 at 30 km/h through the right turn (radius r), with these injections, for up to 90 s.
// entered_t: its front past x = -r - 2 (the turn's start); car_past_t: the injected 900001's rear north of
// y = 0 (past the space); exit_t: the drive axle south of y = -40.
TurnRun right_turn_run(const std::string& name,double r,const std::vector<std::string>& injections,bool conflicts=true) {
    const auto dir=folder("c9_"+name);
    write(dir/"graph.json",right_turn_graph(r));
    std::vector<std::array<double,2>> pts{{-300,0}};
    for(int k=0;k<=48;++k) {const double a=std::numbers::pi/2*k/48;pts.push_back({-r+r*std::sin(a),-r+r*std::cos(a)});}
    pts.push_back({0,-300});
    const double arc=r*std::numbers::pi/2;
    const json events=json::array({{{"type","junction"},{"s",300-r},{"s_end",300-r+arc},{"prefab",prefab},{"turn_deg",-90},{"priority",12},{"stop_line_s",nullptr},{"blinkers",json::array()}}});
    write(dir/"lane.json",lane_file(pts,3.0,events));
    city::CityConfig cfg;
    cfg.graph_file=(dir/"graph.json").string();cfg.static_lane_file=(dir/"lane.json").string();
    cfg.start_x=-150;cfg.start_y=0;cfg.start_heading_deg=0;cfg.start_speed_kmh=30;cfg.set_speed_kmh=50;
    cfg.traffic=false;cfg.route_goal=false;cfg.samples=false;cfg.episode_s=90;cfg.max_standing_s=40;
    cfg.turn_conflicts=conflicts;
    for(const auto& s:injections) cfg.injections.push_back(city::parse_injection(s));
    cfg.out_dir=dir.string();cfg.work_dir=(dir/"work").string();
    city::CitySim sim(cfg);
    sim.reset();
    TurnRun out;
    while(sim.step()) {
        const auto e=sim.ego();
        if(!std::isfinite(out.entered_t) && e.x+4.658*std::cos(e.yaw)>-r-2) out.entered_t=sim.time();
        if(!std::isfinite(out.exit_t) && e.y<-40) {out.exit_t=sim.time();break;}
        for(const auto& v:sim.traffic().vehicles) if(v.id==900001 && !std::isfinite(out.car_past_t)) {
            if(sim.traffic().box(v).y-v.length/2>0) out.car_past_t=sim.time();
            else out.slowest=std::min(out.slowest,e.v);
        }
    }
    sim.finish();
    const auto& m=sim.metrics();
    out.end=m.end_reason;out.collisions=m.collisions;
    for(const auto& s:m.stops) (s.cause=="turn conflict"?out.turn_conflict_s:out.other_stops_s)+=s.duration;
    for(const auto& u:m.turns) if(u.prefab==prefab) {
        out.planned_out=u.planned_out_m;out.out=u.out_m;out.min_distance=u.min_distance_m;out.space_t=u.t_in;out.gap_s=u.time_gap_grown_s;
        if(u.c9.is_object() && u.c9.contains("plans")) for(const auto& p:u.c9["plans"]) out.plans.insert(p[1].get<std::string>());
    }
    std::string plans;for(const auto& p:out.plans) plans+=p+" ";
    std::printf("%s: end '%s', %d collisions, turn conflict stops %.1f s, other stops %.1f s, entered %.1f s, in someone else's space %.1f s, "
                "car past %.1f s (the truck at %.2f m/s or less before), out of the lane at %.1f s; plans: %s; out %.2f m (planned %.2f m), closest AI box %.2f m\n",
                name.c_str(),out.end.c_str(),out.collisions,out.turn_conflict_s,out.other_stops_s,out.entered_t,out.space_t,out.car_past_t,out.slowest,out.exit_t,
                plans.c_str(),out.out,out.planned_out,out.min_distance);
    return out;
}
#if __has_include("prediction/st_plan.hpp")
/// @brief 맞은편 버스가 먼저 통과하며, 트럭의 실제 통과 궤적과 여유를 포함한 버스 차체 사이에 1초 이상 남는다.
void CityTurnWaitsForOncoming() {
    const auto r=right_turn_run("oncoming",8,{"lane=r:c:f:0;back=32;near=-8,0,40;speed=15;kind=bus;name=oncoming"});
    CHECK(r.collisions==0 && r.end.empty());
    CHECK(r.plans.count("wait"));
    CHECK(std::isfinite(r.gap_s) && r.gap_s>=1.0);
    CHECK(std::isfinite(r.car_past_t) && std::isfinite(r.space_t) && r.space_t>r.car_past_t);
    CHECK(std::isfinite(r.exit_t) && r.exit_t>r.car_past_t);
    CHECK(r.min_distance>.3);
}
// A car standing far down the northbound lane (150 m): the truck turns without a turn conflict stop.
void CityTurnGoesPastFarStandingCar() {
    const auto r=right_turn_run("far",8,{"lane=r:c:f:0;back=150;at=0;stand=1;name=far"});
    CHECK(r.collisions==0 && r.end.empty());
    CHECK(r.turn_conflict_s==0 && r.other_stops_s==0);
    CHECK(std::isfinite(r.exit_t));
}
// A van standing on the northbound lane where the truck's front swings: Blocked, the truck stands before it
// leaves its lane, no collision.
void CityTurnBlockedByStandingVan() {
    const auto r=right_turn_run("blocked",8,{"pos=3,-3,90;at=0;stand=1;kind=van;name=van"});
    CHECK(r.collisions==0);
    CHECK(r.plans.count("blocked"));
    CHECK(r.turn_conflict_s>5);
    CHECK(!std::isfinite(r.exit_t));
    CHECK(r.end=="standing" || r.end=="timeout");
}
#else
void CityTurnWaitsForOncoming() {std::printf("skipped: this build has no prediction headers (C9, docs/43)\n");}
void CityTurnGoesPastFarStandingCar() {CityTurnWaitsForOncoming();}
void CityTurnBlockedByStandingVan() {CityTurnWaitsForOncoming();}
#endif

// The driving style (control/driving_style.hpp) in closed loop, relaxed against brisk on the measured plant
// (lateral "drive"), 20.3 t: an open curve, the junction turn of radius 15 m and a launch.
struct StyleRun {double time=NAN,max_lat=0,error=0,tractor_out=0,saturated=0,max_accel=0;std::string end;};
StyleRun style_metrics(city::CitySim& sim,double time,double max_accel) {
    sim.finish();
    StyleRun r;r.time=time;r.end=sim.metrics().end_reason;r.max_accel=max_accel;
    const auto& l=sim.metrics().lateral;
    r.max_lat=l.max_lateral_accel_mps2;r.tractor_out=l.tractor_out_max_m;r.saturated=l.saturated_s;
    for(const float e:l.error_m) r.error=std::max(r.error,double(e));
    return r;
}
// 400 m straight east, a quarter circle of radius 80 m to the left, 400 m north; the limit and the set
// speed 80 km/h, the truck at 80 km/h 380 m before the curve; the time until the reference point is
// 300 m north of the curve.
StyleRun curve_run(const std::string& style) {
    const auto dir=folder("curve_"+style);
    std::vector<std::array<double,2>> path{{-400,0}};
    for(int k=1;k<=60;++k) {const double t=std::numbers::pi/2*k/60;path.push_back({80*std::sin(t),80-80*std::cos(t)});}
    path.push_back({80,480});
    json pts=json::array();for(const auto& p:path) pts.push_back({p[0],p[1],0.0});
    auto road=lane("r:a:f:0","road","a1",0,true,pts,{},{});road["speed_mps"]=80/3.6;
    write(dir/"graph.json",json{{"format","ets2-lane-graph"},{"version",1},{"frame_id","world"},
                                {"route",{{"source","none"},{"start",{-400,0}},{"goal",{80,480}}}},{"lanes",json::array({road})},
                                {"entries",{"r:a:f:0"}},{"exits",{"r:a:f:0"}}}.dump());
    auto file=json::parse(lane_file(path,4.5,json::array()));file["speed_limit_mps"]=80/3.6;
    write(dir/"lane.json",file.dump());
    city::CityConfig cfg;
    cfg.graph_file=(dir/"graph.json").string();cfg.static_lane_file=(dir/"lane.json").string();
    cfg.start_x=-380;cfg.start_y=0;cfg.start_heading_deg=0;cfg.start_speed_kmh=80;cfg.set_speed_kmh=80;
    cfg.traffic=false;cfg.route_goal=false;cfg.samples=false;cfg.episode_s=90;cfg.driving_style=style;
    city::CitySim sim(cfg);
    sim.reset();
    double done=NAN,max_accel=0;
    for(int i=0;i<90*50 && sim.step();++i) {
        max_accel=std::max(max_accel,sim.ego().a);
        if(sim.ego().y>380) {done=sim.time();break;}
    }
    return style_metrics(sim,done,max_accel);
}
void CityStyleCurve() {
    const auto relaxed=curve_run("relaxed"),brisk=curve_run("brisk");
    for(const auto* r:{&relaxed,&brisk}) {
        CHECK(r->end.empty() && std::isfinite(r->time));
        CHECK(r->tractor_out<.3 && r->error<.5);
    }
    // The curve rule's speed sqrt(a R) with a trailer (2.5, 3.0 m/s^2): the tractor's peak over its a (the
    // steering's entry into the curve) no larger with the brisk a than with the relaxed one.
    CHECK(brisk.max_lat>relaxed.max_lat);
    CHECK(brisk.max_lat/3.0<relaxed.max_lat/2.5+.05);
    // The time lost against 80 km/h by hand, (dv)^2 / (2 a v) for the slowing and the arc at sqrt(a R):
    // relaxed 3.3 + 3.2 s, brisk 1.8 + 2.4 s, and less at 1.2 m/s^2 out of the curve: at least a quarter less.
    const double free_s=(380+80*std::numbers::pi/2+300)/(80/3.6);
    CHECK(brisk.time-free_s<.75*(relaxed.time-free_s));
    std::printf("curve R 80 m: relaxed %.1f s (lat max %.2f m/s^2, error %.3f m, tractor out %.2f m), brisk %.1f s (lat %.2f, error %.3f, out %.2f); at 80 km/h %.1f s\n",
                relaxed.time,relaxed.max_lat,relaxed.error,relaxed.tractor_out,brisk.time,brisk.max_lat,brisk.error,brisk.tractor_out,free_s);
}
// The 90 degree left turn of radius 15 m through a junction (left_turn_graph): the time from 120 m before
// it until the reference point is 80 m north of it.
StyleRun junction_run(const std::string& style) {
    const auto dir=folder("style_turn_"+style);
    write(dir/"graph.json",left_turn_graph());
    const double arc=15*std::numbers::pi/2;
    const json events=json::array({{{"type","junction"},{"s",285.0},{"s_end",285+arc},{"prefab",prefab},{"turn_deg",90},{"priority",12},{"stop_line_s",nullptr},{"blinkers",json::array()}}});
    write(dir/"lane.json",lane_file(left_turn_path(),4.5,events));
    city::CityConfig cfg;
    cfg.graph_file=(dir/"graph.json").string();cfg.static_lane_file=(dir/"lane.json").string();
    cfg.start_x=-120;cfg.start_y=0;cfg.start_heading_deg=0;cfg.start_speed_kmh=30;cfg.set_speed_kmh=50;
    cfg.traffic=false;cfg.route_goal=false;cfg.samples=false;cfg.episode_s=60;cfg.driving_style=style;
    city::CitySim sim(cfg);
    sim.reset();
    double done=NAN,max_accel=0;
    for(int i=0;i<60*50 && sim.step();++i) {
        max_accel=std::max(max_accel,sim.ego().a);
        if(sim.ego().y>80) {done=sim.time();break;}
    }
    return style_metrics(sim,done,max_accel);
}
void CityStyleJunctionTurn() {
    const auto relaxed=junction_run("relaxed"),brisk=junction_run("brisk");
    for(const auto* r:{&relaxed,&brisk}) {
        CHECK(r->end.empty() && std::isfinite(r->time));
        CHECK(r->error<.8 && r->tractor_out<.5);      // CityEgoTurnsAtTheJunction's bounds
    }
    // The cap sqrt(a(15 m) R), 2.5 and 3.0 m/s^2: the peak over its a no larger with the brisk a.
    CHECK(brisk.max_lat/3.0<relaxed.max_lat/2.5+.05);
    CHECK(brisk.time<relaxed.time);
    std::printf("turn R 15 m: relaxed %.1f s (lat max %.2f m/s^2, error %.3f m, tractor out %.2f m, saturated %.1f s), "
                "brisk %.1f s (lat %.2f, error %.3f, out %.2f, saturated %.1f s)\n",
                relaxed.time,relaxed.max_lat,relaxed.error,relaxed.tractor_out,relaxed.saturated,brisk.time,brisk.max_lat,brisk.error,brisk.tractor_out,brisk.saturated);
}
// 운전 성향은 ACC 목표 가속도의 상한을 정한다. 실제 가속은 변속과 토크 응답의 영향을 받으므로 따로 비교한다.
StyleRun launch_run(const std::string& style) {
    const auto dir=folder("launch_"+style);
    auto cfg=ego_config(dir,crossing(true,false),json::array());
    cfg.start_x=-280;cfg.start_speed_kmh=10;cfg.driving_style=style;
    city::CitySim sim(cfg);
    sim.reset();
    double done=NAN,max_accel=0;
    for(int i=0;i<40*50 && sim.step();++i) {
        max_accel=std::max(max_accel,sim.ego().a);
        if(sim.ego().v>=40/3.6) {done=sim.time();break;}
    }
    CHECK_NEAR(sim.metrics().max_acc_request,style=="relaxed"?.8:1.2,.05);
    return style_metrics(sim,done,max_accel);
}
void CityStyleLaunch() {
    const auto relaxed=launch_run("relaxed"),brisk=launch_run("brisk");
    CHECK(std::isfinite(relaxed.time) && std::isfinite(brisk.time));
    CHECK(relaxed.time>brisk.time && relaxed.max_accel<brisk.max_accel);
    CHECK(brisk.max_accel>1.0);
    const double dv=(40-10)/3.6;
    std::printf("10 to 40 km/h: relaxed %.2f s (mean %.2f, max %.2f m/s^2), brisk %.2f s (mean %.2f, max %.2f m/s^2); ratio of the means %.3f\n",
                relaxed.time,dv/relaxed.time,relaxed.max_accel,brisk.time,dv/brisk.time,brisk.max_accel,relaxed.time/brisk.time);
}

// 곡선 둘과 직진 경로의 실제 교통 객체를 계획 입력으로 쓴다.
std::vector<TrafficObject> turning_traffic() {
    auto doc=json::parse(turn_crossing());
    auto left=doc["lanes"][6];
    left["id"]="j:abc:4";left["rank"]=4;
    for(auto& p:left["points"]) p[0]=-p[0].get<double>();
    left["next"]=json::array();
    doc["lanes"][3]["next"].push_back("j:abc:4");
    doc["lanes"].push_back(left);
    const auto graph=city::Graph::from_json(doc.dump());
    city::Signals signals;
    signals.reset(graph,1,"");
    city::CityTraffic ai;
    ai.reset(&graph,&signals,{},1);
    int number=0;
    for(const auto* id:{"j:abc:4","j:abc:3","j:abc:1"}) {
        ++number;
        auto vehicle=car(number,graph.find("r:c:f:0"),290-5*number,5);
        vehicle.plan.push_back(graph.find(id));
        ai.vehicles.push_back(vehicle);
    }
    std::vector<TrafficObject> objects;
    ai.objects(0,0,100,objects);
    return objects;
}

struct PlanTrace {
    int command;
    StopPointState::Stop stop;
    double cap;
    std::vector<uint8_t> scene;
    bool operator==(const PlanTrace& other) const {
        const auto bits=[](double x) {return std::bit_cast<uint64_t>(x);};
        return command==other.command && bits(cap)==bits(other.cap) && scene==other.scene &&
               stop.path_id==other.stop.path_id && bits(stop.s)==bits(other.stop.s) && stop.reason==other.stop.reason &&
               stop.prefab_uid==other.stop.prefab_uid && stop.number==other.stop.number &&
               stop.other_path_id==other.stop.other_path_id && stop.other_s==other.stop.other_s;
    }
};

struct PlanScenario {
    planning::PlannerCore planner;
    planning::PlanningInput in;
    control::DriveCore drive;
    int side;
    explicit PlanScenario(int direction,bool answered=true):side(direction) {
        auto& c=planner.context;
        c.signals=true;c.commands_signal=true;
        planner.tree=planner.factory.createTreeFromFile(std::string(ETS2_REPO)+"/ros2/src/ets2_autonomy/config/behavior.xml");
        auto lanes=std::make_shared<planning::LaneFiles>();
        auto& lane=lanes->at(1);
        lane.data=json::parse(we_lane_file(json::array({{{"type","traffic_light"},{"s",290.},{"prefab",prefab},
                                                        {"semaphore",0},{"semaphore_type","TrafficLightMajor"}}})));
        lane.lane=LanePath::of_data(lane.data);
        in.local_lanes.files=lanes;
        in.nav_route=planning::RouteGoal{{200.,0.},{{-300.,0.},{200.,0.}}};
        in.policy_drives=in.request_scene=true;
        in.objects=turning_traffic();
        in.semaphores.push_back({city::parse_uid(prefab),0,0,2,30,30,3,30,1,64,0});
        auto& e=in.ego;
        e.armed=e.acc=true;e.lcc=Lcc::Active;
        e.tag_down=e.trailer=side<0;
        e.axles=KinematicAxles{3.158,e.tag_down?-.5:0};
        e.speed=7;e.front_m=4.658;e.rear_m=2.295;e.grade=.01;e.set_speed=14;e.steering_applied=side*.03;
        if(answered) planner.receive_policy({{"kind","answer"},{"branch","neural-limited"},{"lever",side},{"stamp_ns",0}});
    }
    PlanTrace step(int k,bool game) {
        in.t=k*.1;in.stamp_ns=int64_t(k)*100000000;
        in.ego.x=-60+in.ego.speed*in.t;
        in.ego.lcc=k==3?Lcc::Yield:Lcc::Active;
        in.semaphores[0].state=k<8?2:8;
        int command=0;
        struct Signal {int8_t data=0;} signal;
        struct Cap {double data=NAN;} cap;
        StopPointState::Stop point;
        auto out=game?planning::publish_plan(planner,in,point,signal,cap):city::plan_drive(planner,in,drive,command);
        if(game) command=signal.data;
        else {point=drive.stop_points.stop();cap.data=drive.planner_cap.value;}
        CHECK(out.wait.empty() && out.stop);
        const auto& scene=out.scene;
        CHECK(scene["blinker_state"].at("1")==1 && scene["blinker_state"].at("2")==2 && scene["blinker_state"].at("3")==0);
        CHECK(scene["goal"].is_object() && !scene["route"].empty() && scene["objects"].size()==3);
        CHECK_NEAR(scene["front_s"].get<double>()-scene["axle_s"].get<double>(),4.658-in.ego.axles->rear_x,1e-10);
        if(k==1) CHECK(command==side && point.reason==stop_reason::traffic_light);
        if(k==3 || k==12) CHECK(!planner.context.planner_lever);
        if(k==6) CHECK(!scene["objects_past"].empty());
        if(k==12) CHECK(!std::isfinite(point.s));
        return {command,point,cap.data,json::to_cbor(scene)};
    }
};

// 같은 관측에서 신호와 정지점, 전체 장면이 일치하고 교차 실행으로 정책 레버·객체 이력이 섞이지 않아야 한다.
void CityPlannerParity() {
    constexpr int frames=15;
    std::vector<PlanTrace> left,right;
    {PlanScenario a(-1);for(int k=0;k<frames;++k) left.push_back(a.step(k,true));}
    {PlanScenario b(1);for(int k=0;k<frames;++k) right.push_back(b.step(k,true));}
    PlanScenario a(-1),b(1);
    for(int k=0;k<frames;++k) {
        CHECK(a.step(k,false)==left[k]);
        CHECK(b.step(k,false)==right[k]);
    }
    // 주행 노드가 보낸 같은 차로의 대기선만 정책 입력에 반영하고 해제 시 이전 대기를 지운다.
    PlanScenario waiting(1);
    auto& in=waiting.in;
    in.ego.x=-60;in.ego.speed=0;in.semaphores[0].state=8;
    const auto path=in.local_lanes.files->at(1).lane->path_id;
    in.junction_wait={path,250,city::parse_uid(prefab)};
    const auto stopped=waiting.planner.tick(in);
    // 양보 위치는 신경망에 남아도 ACC의 가상 앞차로 돌아가지 않는다.
    CHECK(stopped.stop && stopped.stop->reason!=stop_reason::yield);
    CHECK(stopped.scene["teacher"]["yield_wait"]==true);
    CHECK(stopped.scene["yield_courtesy"]["decel_mps2"]==1.);
    in.t=15;
    CHECK(waiting.planner.tick(in).scene["yield_courtesy"]["decel_mps2"]==2.);
    ++in.junction_wait.path_id;in.t+=.1;
    const auto released=waiting.planner.tick(in);
    CHECK(released.stop && !std::isfinite(released.stop->s));
    CHECK(released.scene["teacher"]["yield_wait"]==false);
    CHECK(released.scene["yield_courtesy"]["decel_mps2"]==1.);
}

// 입체 교차점에서 먼저 만나는 길과 2 km 뒤의 목적지 길을 구분한다.
// 정지 판단과 정책 모두 같은 구간을 보며 새 경로를 받으면 다시 위치를 찾는다.
void CityRouteProgress() {
    PlanScenario s(1);
    auto& in=s.in;
    auto& c=s.planner.context;
    c.destination_stops=true;
    in.nav_route=planning::RouteGoal{{0,-5},{{-300,5},{740,5},{740,260},{0,260},{0,-5}}};
    for(double x:{-15.,0.,12.}) {
        in.ego.x=x;in.t+=.1;
        const auto result=s.planner.tick(in);
        CHECK_NEAR(result.scene.at("goal").at("d_m").get<double>(),2000-x,.1);
        CHECK_NEAR(c.destination_stop.remaining_m,2000-x,.1);
        CHECK(!c.destination_stop.stop);
    }
    in.nav_route=planning::RouteGoal{{120,0},{{0,0},{120,0}}};
    const auto result=s.planner.tick(in);
    CHECK_NEAR(result.scene.at("goal").at("d_m").get<double>(),108.,.1);
    CHECK(c.destination_stop.stop && !c.destination_stop.arrived);
    CHECK_NEAR(c.destination_stop.s,420.,.01);
}

// 144 m 옆의 목적지로 갈 수 없는 직진 차로에는 정지선을 만들지 않는다.
// 정책이 받는 경로 표시도 출구까지 이어지는 차로에만 남아야 한다.
void CityRouteExit() {
    PlanScenario s(1);
    auto& in=s.in;
    auto& c=s.planner.context;
    c.destination_stops=true;
    auto files=std::make_shared<planning::LaneFiles>();
    auto& own=files->at(1);
    own.data=json::parse(we_lane_file(json::array({{{"type","route_lane_mismatch"},{"s",350.},{"lane",0},{"lanes_ok",{1}}}})));
    own.lane=LanePath::of_data(own.data);
    auto& right=files->at(2);
    right.data=json::parse(lane_file({{-300,-4},{50,-4},{140,-144}},4,json::array(),2));
    right.lane=LanePath::of_data(right.data);
    in.local_lanes.files=files;
    in.nav_route=planning::RouteGoal{{140,-144},{{-300,0},{50,0},{140,-144}}};
    // 카셀 출발 직후 첫 관측에 대한 응답 전에 규칙의 출구 신호를 눌렀다가
    // 취소하지 않는다. 다음 주기에도 미응답이면 규칙이 신호를 맡는다.
    for(bool responds:{true,false}) {
        PlanScenario start(1,false);
        auto& first=start.in;
        first.local_lanes.files=files;
        first.ego.x=-250; // 분기가 300 m 앞이라 첫 관측 범위 밖이다.
        const auto initial=start.planner.tick(first);
        CHECK(initial.tree_command==1 && !initial.scene.is_null());
        CHECK(initial.lever.command==0);
        if(responds) start.planner.receive_policy({{"kind","answer"},{"lever",0},{"stamp_ns",0}});
        first.t=.1;first.stamp_ns=100000000;
        const auto next=start.planner.tick(first);
        CHECK(next.tree_command==1 && next.lever.command==(responds?0:1));
    }
    // 에르푸르트처럼 이미 관측 범위에 들어온 필수 출구는 바로 점등한다.
    PlanScenario near_exit(1,false);
    near_exit.in.local_lanes.files=files;
    CHECK(near_exit.planner.tick(near_exit.in).lever.command==1);
    for(double x:{0.,135.}) {
        in.ego.x=x;in.ego.speed=0;in.t+=.1;
        const auto result=s.planner.tick(in);
        CHECK(!c.destination_stop.stop && !c.destination_stop.arrived);
        const auto& lanes=result.scene.at("lanes");
        CHECK(lanes.size()==2);
        CHECK(lanes[0].at("rel")==0 && !lanes[0].at("on_route").get<bool>());
        CHECK(lanes[1].at("rel")==1 && lanes[1].at("on_route").get<bool>());
    }
    // 출구를 놓쳐 경로 밖에 서 있을 때 GPS 끝점을 0 m 앞이라고 알리지 않는다.
    in.ego.x=260;in.t+=.1;
    CHECK(s.planner.tick(in).scene.at("goal").is_null());

    // 바로 앞 분기에서는 오른쪽 차로만 연결된다. 그 다음 갈림길의 차로 변경을
    // 먼저 적용해 지금 갈 수 있는 쪽을 지우면 안 된다.
    auto updated=std::make_shared<planning::LaneFiles>(*files);
    auto& left=updated->at(1);
    left.data["events"][0]["prefab"]=prefab;
    left.lane=LanePath::of_data(left.data);
    auto& adjacent=updated->at(2);
    const auto events=json::array({{{"type","junction"},{"prefab",prefab},{"s",350.},{"s_end",380.}},
                                   {{"type","lanes"},{"s",380.},{"rank",0},{"count",2}},
                                   {{"type","route_lane_mismatch"},{"s",450.},{"prefab","abcd"},{"lane",0},{"lanes_ok",{1}}}});
    adjacent.data=json::parse(lane_file({{-300,-4},{300,-4}},4,events,2));
    adjacent.data["lane_rank"]=1;adjacent.data["lane_count"]=2;
    adjacent.lane=LanePath::of_data(adjacent.data);
    in.local_lanes.files=updated;
    in.ego.x=0;in.t+=.1;
    const auto approach=s.planner.tick(in);
    const auto& road=approach.scene.at("lanes");
    CHECK(road.at(1).at("on_route").get<bool>() && road.at(2).at("on_route").get<bool>());
    CHECK(!road.at(3).at("on_route").get<bool>());
}

// 게임 메시지와 SIL 플랜트로 나간 명령을 비교한다. 각 차량은 별도의 차로와 응답 이력을 유지한다.
struct TwoLanes : control::DriveMap {
    std::unique_ptr<LanePath> load(int side) override {
        if(side>0) return {};
        const double y=-side*3.75;
        auto path=std::make_unique<LanePath>(std::vector<std::array<double,2>>{{-50,y},{500,y}},3.75);
        path->path_id=7+side;
        return path;
    }
};

// 12월 26일 고속도로 재개와 하선 직후의 자세. 차로 파일이 있어도 첫 주기에
// 조향하지 못하면 제어를 인수하지 않는다. 같은 속도로 정렬된 차는 정상 인수한다.
void CityMovingEngagement() {
    neural::State policy;
    std::vector<TrafficObject> actors;
    const auto engage=[&](double speed,double offset,double heading) {
        control::DriveCore core;
        core.lane=std::make_unique<LanePath>(std::vector<std::array<double,2>>{{-50,0},{500,0}},4.5);
        control::DriveInput in(policy,actors);
        in.pilot_mode=true;in.speed=speed;in.ego_y=offset;in.ego_yaw=heading;
        in.gear_known=true;in.gear=5;in.engine_rpm=1100;in.parking_brake=false;
        struct RelayMessage : control::DriveCommand {uint8_t axes=0;} msg;
        return drive_speed::drive_tick(core,in,msg);
    };
    const auto aligned=engage(23.66,0,0);
    CHECK(aligned.release.empty() && aligned.steering);
    CHECK(engage(23.66,1.806,.073).release=="autopilot_start_failed");
    CHECK(engage(6.17,-.181,-.354).release=="autopilot_start_failed");
}

// 에르푸르트의 신호 대기. ACC가 이미 HOLD에 들어간 0.13 m/s에서 미세 감속 요청으로
// 제동이 풀리거나 정지 후 정책의 양의 요청만으로 출발하면 안 된다. 신호 해제 뒤에는 출발한다.
void CityDirectSignalHold() {
    TwoLanes map;
    control::DriveCore core;
    core.lane=map.load(0);
    neural::State policy;
    std::vector<TrafficObject> actors;
    bool launched=false;
    for(int k=0;k<160;++k) {
        const bool red=k<100;
        control::DriveInput in(policy,actors);
        in.t=in.signal_t=k*.02;
        in.now=control::DriveInput::Clock::time_point(std::chrono::milliseconds(k*20));
        in.map=&map;in.direct=in.pilot_mode=true;in.speed_limit=14;in.parking_brake=false;
        in.speed=k<20?.31:k<40?.13:0.;
        in.ego_x=std::min(k,40)*.004;in.ego_z=-.012*in.ego_x;
        in.trailer=true;in.mass_prior_kg=20300;in.gear_known=true;in.gear=5;in.engine_rpm=550;
        in.lever=in.wanted_signal=0;
        if(k%5==0) {
            StopPointState::Stop stop;
            if(red) {stop.path_id=7;stop.reason=stop_reason::traffic_light;stop.s=50+4.658+2.6;}
            core.stop_points.receive(stop,in.t);
            const double a=k<40?-.055:.75;
            json reply={{"branch","neural-only"},{"choice",8},{"lever",0},{"traj",{{0,0,0,0,.13},{8,2,0,0,0}}},
                        {"controls",{{"dt",.1},{"steer",{0.,0.}},{"accel",{a}}}}};
            neural::receive_policy(policy,reply,{in.ego_x,0.,0.},int64_t(k)*20000000);
        }
        city::PlantCommand cmd;
        const auto out=city::drive_tick(core,in,cmd);
        CHECK(out.release.empty());
        if(k==32 || k==80) {
            CHECK(out.why==neural::Why::Drives && out.acc.mode==AccMpc::Hold);
            CHECK(out.lead.id==stop_point_lead_id && !out.resume);
            CHECK(cmd.pedals.brake>=.2 && cmd.pedals.throttle==0);
        }
        if(!red && out.why==neural::Why::Drives && cmd.pedals.throttle>0 && cmd.pedals.brake==0) launched=true;
    }
    CHECK(launched);
}

struct DriveTrace {
    neural::Why why;
    uint8_t mode;
    long long path;
    uint64_t steering,throttle,brake,request;
    int retarder;
    bool engine_brake;
    bool operator==(const DriveTrace&) const=default;
};

struct DriveScenario {
    TwoLanes map;
    control::DriveCore core;
    neural::State policy;
    std::vector<TrafficObject> objects;
    bool changing;
    explicit DriveScenario(bool turn):changing(turn) {core.lane=map.load(0);}
    DriveTrace step(int k,bool game) {
        control::DriveInput in(policy,objects);
        in.t=in.signal_t=k*.02;
        in.now=control::DriveInput::Clock::time_point(std::chrono::milliseconds(k*20));
        in.pilot_mode=in.direct=true;in.map=&map;in.engine_rpm=1050;in.gear=7;in.gear_known=true;
        in.mass_prior_kg=changing?20300:11967;in.trailer=changing;in.parking_brake=false;in.speed_limit=16;
        in.ego_x=.2*k;in.speed=10;
        in.steering_applied=changing?.01:-.02;
        const bool request=changing && k>=5 && k<40;
        in.wanted_signal=request?-1:0;
        in.lever=changing && k>=6 && k<41?-1:0;
        double accel=.73;
        objects.clear();
        if(changing) {
            in.ego_y=std::clamp((k-12)*.18,0.,3.75);
            if(k>=55 && k<80) core.stop_points.receive({uint64_t(core.lane->path_id),core.lane->progress+40,::stop_reason::obstacle},in.t);
            if(k==80) core.stop_points.receive({},in.t);
            if(k>=110 && k<135) accel=-4;
            if(k>=145 && k<185) {in.map=nullptr;core.lane.reset();}
            if(k==185) core.lane=map.load(-1);
        } else {
            in.ego_y=k>=20 && k<45?3.75:0;
            if(k>=20 && k<45) {
                in.speed=1.48;
                objects.push_back({19,in.ego_x+12,3.75,0,0,4,1.8,0});
            }
            if(k>=100 && k<130) objects.push_back({41,in.ego_x+9,0,0,0,4,1.8,0});
            if(k>=130 && k<162) in.speed=0;
        }
        if(k%5==0 && !(changing && k>=85 && k<110)) {
            const double steer=changing?.04:-.03;
            json reply={{"branch","neural-limited"},{"choice",accel==-4?-1:3},{"lever",*in.wanted_signal},
                        {"traj",{{0,0,0,0,10},{8,80,0,0,10}}},
                        {"controls",{{"dt",.1},{"steer",{steer,steer+.01}},{"accel",{accel}}}}};
            neural::receive_policy(policy,reply,{in.ego_x,in.ego_y,0},int64_t(k)*20000000);
        }
        struct RelayMessage : control::DriveCommand {uint8_t axes=0;} message;
        city::PlantCommand plant;
        const auto out=game?drive_speed::drive_tick(core,in,message):city::drive_tick(core,in,plant);
        CHECK(out.release.empty());
        if(k==2) CHECK(out.why==neural::Why::Drives && out.debug.path_id==7);
        if(changing) {
            if(k==10) CHECK(core.lane_change.request==-1 && out.debug.path_id==7);
            if(k==28) CHECK(out.debug.path_id==6);
            if(k==60) CHECK(out.why==neural::Why::ObstacleStop && !(out.request>0));
            if(k==101) CHECK(out.why==neural::Why::Stale);
            if(k==125) CHECK(out.request==-4 && out.command.brake>0);
            if(k==160) CHECK(out.lcc==Lcc::Search && out.debug.path_id==0 && out.why==neural::Why::Drives);
        } else {
            if(k==30) CHECK(out.debug.path_id==7 && out.debug.vehicle_id==19 && out.request<=-1.25);
            if(k==115) CHECK(out.why==neural::Why::AccEmergency && out.acc.mode==AccMpc::Emergency && out.command.brake>0);
            if(k==210) CHECK(out.why==neural::Why::Drives && out.acc.mode!=AccMpc::Emergency);
        }
        const auto bits=[](double x) {return std::bit_cast<uint64_t>(x);};
        return {out.why,out.acc.mode,out.debug.path_id,bits(game?message.steering:plant.steering),
                bits(game?message.throttle:plant.pedals.throttle),bits(game?message.brake:plant.pedals.brake),
                bits(out.request),game?message.retarder_step:plant.pedals.retarder,
                game?message.engine_brake:plant.pedals.engine_brake};
    }
};

// 동일 입력의 두 어댑터와, 차량마다 단독으로 실행한 결과를 교차 실행 결과와 비트 단위로 대조한다.
void CityDriveParity() {
    constexpr int frames=225;
    std::vector<DriveTrace> turn,stop;
    {DriveScenario a(true);for(int k=0;k<frames;++k) turn.push_back(a.step(k,true));}
    {DriveScenario b(false);for(int k=0;k<frames;++k) stop.push_back(b.step(k,true));}
    DriveScenario a(true),b(false);
    for(int k=0;k<frames;++k) {
        CHECK(a.step(k,false)==turn[k]);
        CHECK(b.step(k,false)==stop[k]);
    }
    std::printf("두 어댑터와 차량별 교차 실행 대조 %d프레임\n",2*frames);
}

void CityDirectControl() {
    DirectControl d;
    CHECK(!d.ready());
    d.set(5,.1,{0,.1,.3},{1,-2});
    CHECK(d.ready());
    // 5.05: halfway to 0.1 at 0.1 / 0.1 s = 1 /s, first request.
    auto n=d.at(5.05);
    CHECK_NEAR(n.steer,.05,1e-9);CHECK_NEAR(n.rate,1,1e-9);CHECK_NEAR(n.accel,1,1e-12);
    // 5.15: 0.1 + 0.5 x 0.2 = 0.2 at 2 /s, second request.
    n=d.at(5.15);
    CHECK_NEAR(n.steer,.2,1e-9);CHECK_NEAR(n.rate,2,1e-9);CHECK_NEAR(n.accel,-2,1e-12);
    // Past the last point: 0.3, rate 0, the last request; before the first: the first point.
    n=d.at(6);
    CHECK_NEAR(n.steer,.3,1e-12);CHECK_NEAR(n.rate,0,1e-12);CHECK_NEAR(n.accel,-2,1e-12);
    CHECK_NEAR(d.at(4).steer,0,1e-12);
    // A non-finite value or one steering point: the previous controls stay.
    d.set(7,.1,{0,std::nan("")},{1});
    d.set(7,.1,{.5},{1});
    CHECK_NEAR(d.at(5.15).steer,.2,1e-9);
    d.clear();
    CHECK(!d.ready());
}

city::CityConfig trajectory_road(const std::filesystem::path& dir,const json& events) {
    auto doc=json::parse(crossing(true,false));
    auto& lanes=doc["lanes"];
    // 왼쪽 차로 파일이 끝나는 x=300까지 그래프에도 같은 도로가 있어야 한다.
    auto left=lane("r:a:f:1","road","a1",0,true,line(-300,3.75,300,3.75),{},{});
    for(auto& l:lanes) if(l["id"]=="r:a:f:0") {l["left"]="r:a:f:1";l["rank"]=1;}
    left["right"]="r:a:f:0";
    lanes.push_back(left);
    write(dir/"graph.json",doc.dump());
    write(dir/"lane.json",lane_file({{-300,0},{300,0}},3.75,events));
    write(dir/"lane.left.json",lane_file({{-300,3.75},{300,3.75}},3.75,json::array(),2));
    city::CityConfig cfg;
    cfg.graph_file=(dir/"graph.json").string();cfg.static_lane_file=(dir/"lane.json").string();
    cfg.start_x=-250;cfg.start_y=0;cfg.start_heading_deg=0;cfg.start_speed_kmh=40;cfg.set_speed_kmh=50;
    cfg.traffic=false;cfg.route_goal=false;cfg.samples=false;cfg.episode_s=25;cfg.out_dir=(dir/"teacher").string();
    return cfg;
}

// 제어 차로에서 한 차로만큼 벗어난 트럭도 이웃 차로 위에 있으면 교통 차량이 볼 수 있어야 한다.
// 차로 파일과 경로 선택은 유지하며 도로 전체를 벗어났을 때만 위치를 잃는다.
void CityStripMatch() {
    const auto dir=folder("strip");
    auto cfg=trajectory_road(dir,json::array());
    cfg.direct_control=true;
    city::CitySim sim(cfg);
    sim.reset();
    CHECK(sim.step());
    const auto initial=sim.ego_lane();
    CHECK(initial>=0);
    const auto next=sim.graph().lanes.at(initial).left;
    CHECK(next>=0);
    sim.place(-240,3.8,0);
    CHECK(sim.step());
    CHECK(sim.ego_lane()==next);
    CHECK(sim.lateral_now().path_id==1);
    sim.place(-230,8,0);
    sim.step();
    CHECK(sim.ego_lane()==-1);
}

// 실측 기준은 docs/vehicle/31_plant_parameters.md의 공차 타력, 리타더, 서비스 제동이다.
// 고정 속도에서 응답이 안정된 뒤의 값과 감속 중 구간 평균을 구분한다.
void CityPowertrain() {
    // 녹화 12/17과 12/21에서 제동 직후 중립으로 빠져도 선택한 출발 단은 유지된다.
    // 3단 재출발을 전부 4단으로 바꾸면 짧은 두 번째 페달에서 구동력이 부족하다.
    for(int selected:{3,4,5}) {
        sim::Powertrain p;
        double v=0,a=0;
        p.reset(v,selected,selected==5?11967.:25756.,selected!=5,false,0,.02);
        // 제동 때 토크는 바로 끊겨도 기어가 중립이 되기까지 0.1초 이상 걸린다.
        // 재출발 때에도 선택한 단이 실제로 맞물리기 전에는 중립이다.
        p.advance(v,a,{0,.2},0,.02);
        CHECK(p.gear==selected && v==0);
        for(int i=1;i<25;++i) p.advance(v,a,{0,.2},0,.02);
        CHECK(p.gear==0 && v==0);
        for(int i=0;i<5;++i) p.advance(v,a,{1},0,.02);
        CHECK(p.gear==0 && v==0);
        for(int i=5;i<30;++i) p.advance(v,a,{1},0,.02);
        CHECK(p.gear==selected && v>0);
    }
    const auto steady=[](double kmh,int gear,bool trailer,sim::Pedals u,double pitch=0.,double kg=0.) {
        sim::Powertrain p;
        p.reset(kmh/3.6,gear,kg?kg:trailer?20300.:11967.,trailer,false,0,.02);
        double a=0;
        for(int i=0;i<150;++i) {double v=kmh/3.6;p.advance(v,a,u,pitch,.02);}
        return a;
    };
    const auto through=[](sim::Pedals u) {
        sim::Powertrain p;
        double v=70/3.6,a=0;
        p.reset(v,12,11967,false,false,0,.02);
        int n=0;
        while(v>20/3.6 && n<10000) {p.advance(v,a,u,0,.02);++n;}
        return (70/3.6-v)/(.02*n);
    };
    // docs/31: five retarder steps, coast, engine brake and four service points.
    constexpr double tolerance=.035;
    const double measured[]{0,.40,.53,.69,.85,3.07};
    for(int r=0;r<=5;++r) {
        const double decel=through({0,0,r,false});
        const double low=steady(10,5,true,{0,0,r,false}),road=steady(40,10,true,{0,0,r,false});
        std::printf("retarder %d: solo 70-20 %.3f, single 10 %.3f, 40 %.3f m/s^2\n",r,decel,low,road);
        if(r>0) CHECK_NEAR(decel,measured[r],tolerance);
        if(r<5) {
            const double slow=steady(10,5,true,{0,0,r},0,25760),moving=steady(40,10,true,{0,0,r},0,25760);
            std::printf("25.76 t coasting/retarder %d: 10 %.3f, 40 %.3f\n",r,slow,moving);
            // 033429 9절에서 두 속도 구간 모두 타력보다 리타더 4단의 감속이 크다.
            if(r==4) {
                CHECK(slow<steady(10,5,true,{},0,25760));
                CHECK(moving<steady(40,10,true,{},0,25760));
            }
        }
    }
    std::printf("solo coast 80 %.3f, engine 70-20 %.3f\n",steady(80,13,false,{}),through({0,0,0,true}));
    CHECK_NEAR(steady(80,13,false,{}),-.29,tolerance);
    CHECK_NEAR(through({0,0,0,true}),2.54,tolerance);
    for(auto [gear,v]:{std::pair{3,2.0/3.6},std::pair{4,3.0/3.6}}) {
        sim::Powertrain rolling;
        rolling.reset(v,gear,20300,true,false,0,.02);
        double a=0;
        rolling.advance(v,a,{},0,.02);
        std::printf("idle gear %d %.0f rpm, %.3f m/s^2\n",rolling.gear,rolling.rpm,a);
        CHECK(rolling.gear==gear && a>0 && a<1);
    }
    const double brake20=steady(20,7,true,{0,.1});
    const double brake50=steady(50,10,true,{0,.05});
    std::printf("service 20 0.1 %.3f, 50 0.05 %.3f, 50 0.1 %.3f, ret3 + 0.05 %.3f\n",
                brake20,brake50,steady(50,10,true,{0,.1}),steady(50,10,true,{0,.05,3}));
    CHECK_NEAR(brake20,-1.81,tolerance);CHECK_NEAR(brake50,-1.38,tolerance);
    CHECK_NEAR(steady(50,10,true,{0,.1}),-2.50,tolerance);
    CHECK_NEAR(steady(50,10,true,{0,.05,3}),-1.61,tolerance);
    CHECK(steady(50,10,true,{0,.1},0,35000)>steady(50,10,true,{0,.1}));
    CHECK_NEAR(steady(40,10,true,{},.05)-steady(40,10,true,{}),-.4903,.001);
    for(const auto kmh:{10.,40.}) {
        const int gear=kmh==10?5:10;
        std::printf("%.0f km/h throttle 0.2 %.3f, 0.5 %.3f, service 0.02 %.3f, 0.2 %.3f\n",kmh,
                    steady(kmh,gear,true,{.2}),steady(kmh,gear,true,{.5}),steady(kmh,gear,true,{0,.02}),steady(kmh,gear,true,{0,.2}));
        CHECK(steady(kmh,gear,true,{.5})>steady(kmh,gear,true,{.2}));
        std::printf("25.76 t %.0f km/h throttle 0.2 %.3f, 0.5 %.3f, service 0.02 %.3f, 0.2 %.3f\n",kmh,
                    steady(kmh,gear,true,{.2},0,25760),steady(kmh,gear,true,{.5},0,25760),
                    steady(kmh,gear,true,{0,.02},0,25760),steady(kmh,gear,true,{0,.2},0,25760));
    }
    sim::Powertrain p;
    double v=0,a=0;
    p.reset(v,0,20300,true,false,.018,.02);
    p.advance(v,a,{.6},0,.02);
    CHECK(v==0 && p.applied.throttle==0);
    int last=0,shifts=0;
    for(int i=0;i<1200;++i) {
        p.advance(v,a,{.6},0,.02);
        if(p.gear!=last) {CHECK(p.gear>last);last=p.gear;++shifts;}
    }
    CHECK(shifts>2 && v>40/3.6);
}

// 5단 550 rpm의 약한 감속 요청은 전진하고 같은 상태에서 앞차 보호 요청은 실제 브레이크로 정지시킨다.
void CityIdleCreep() {
    sim::Powertrain p;
    double v=5.33/3.6,a=0,x=0;
    p.reset(v,5,11967,false,false,.018,.02);
    AccMpc acc;
    bool brake=false;
    double peak=0;
    for(int i=0;i<450;++i) {
        AccMpc::Input in;in.enable=true;in.ego_speed_mps=v;in.ego_accel_mps2=a;in.set_speed_mps=15.14;
        p.feedback(in,0);
        in.accel_request_mps2=acc_leads::protect_vehicle(-.064,i<200?INFINITY:3.,0,v);
        const auto& out=acc.update(in,.02*i);
        p.advance(v,a,{out.throttle,out.brake,out.retarder_step,out.engine_brake},0,.02);
        x+=v*.02;
        if(i<200) {
            CHECK(out.brake==0 && out.throttle==0 && p.gear==5);
            if(i==199) {
                std::printf("idle %.3f km/h %.0f rpm %.3f m\n",v*3.6,p.rpm,x);
                CHECK(v*3.6>=5.33 && v*3.6<=5.40 && x>5.9);
                CHECK_NEAR(p.rpm,550,1.);
            }
        } else {
            CHECK_NEAR(in.accel_request_mps2,-1.25,1e-8);
            if(v>.1) peak=std::max(peak,p.applied.brake);
            brake|=p.applied.brake>0 && v>.1;
        }
    }
    std::printf("protected brake %d (peak %.4f), v %.4f, total %.3f m\n",int(brake),peak,v,x);
    CHECK(brake && v==0 && x<9);
}

// 26.5 km/h에서 앞의 장애물 정지 위치에 정상 제동으로 서고, 정책이 가속을 요청해도 다시 출발하지 않는다.
void approach_obstacle(double planner_stop_m) {
    AccMpc acc;StopPointBrake stop;
    sim::Powertrain plant;
    double v=26.5/3.6,a=0,x=0;
    plant.reset(v,0,25760,true,false,.018,.02);
    neural::State state;neural::DirectDrive direct;
    json answer={{"controls",{{"dt",.1},{"steer",{0,0}},{"accel",{.73}}}}};
    bool braking=false;
    for(int i=0;i<1000;++i) {
        const double t=i*.02;
        const int64_t ns=1000000000LL+i*20000000LL;
        neural::receive_policy(state,answer,{0,0,0},ns);
        neural::Frame f;f.drive=f.acc_run=f.lcc=f.relative_steering=f.steering_feedback=true;
        if(!i) {
            CHECK(direct.select(f,state,ns,{})==neural::Why::Drives);
            CHECK_NEAR(direct.now->accel,.73,1e-6);
        }
        f.obstacle_stop=true;
        CHECK(direct.select(f,state,ns,{})==neural::Why::ObstacleStop && !direct.now);
        AccMpc::Input in;in.enable=true;in.ego_speed_mps=v;in.ego_accel_mps2=a;in.set_speed_mps=15;
        in.lead_valid=true;in.lead_gap_m=stop_line_lead(planner_stop_m-x+4.658+2,4.658,2).gap;
        plant.feedback(in,0);
        in.accel_request_mps2=stop.update(true,in.lead_gap_m,v,2,acc.output().a_des_mps2,false,AccMpc::comfort_decel_mps2);
        const auto& out=acc.update(in,t);
        CHECK(out.mode!=AccMpc::Emergency);
        braking|=out.brake>0 && v>.1;
        plant.advance(v,a,{out.throttle,out.brake,out.retarder_step,out.engine_brake},0,.02);
        x+=v*.02;
        if(i>=900) CHECK(v==0 && out.throttle==0 && out.brake>0);
    }
    std::printf("정지 목표 %.1f m, 이동 거리 %.3f m, 접촉점까지 %.3f m\n",planner_stop_m,x,38.6-x);
    CHECK(braking && x>0 && x<=36.6);
}

void CityZoneHold() {
    approach_obstacle(34.5);
    // 실주행 디버그의 36.5 m는 ACC가 받는 가상 앞차 간격이므로 정차 간격을 제외한다.
    approach_obstacle(36.5-acc_standstill_gap_m);
}

// 48 ms 지연의 소비 시각, 가상 작업 중 교체된 장면과 300 ms 경계를 넘긴 응답을 확인한다.
void CityPolicyClock() {
    using namespace city;
    const auto scene=[](int ms) {return PolicyClock::Scene{ms*1000000LL,{{"pose",{1.,0.,0.}},{"ego",{{"v",1.}}}}};};
    // 200 ms에 응답이 도착한 직후 새 장면도 발행한다. 배치 추론은 이미 시작된
    // 100 ms 장면을 처리하고 200 ms 장면은 그 다음 빈 시각까지 대기해야 한다.
    {
        PolicyClock clock;clock.latency=200000000;
        std::vector<int64_t> delivered;
        auto tick=[&](int ms){clock.deliver_ready(ms*1000000LL,[&](auto a){delivered.push_back(a.stamp);});};
        clock.offer(scene(0));tick(0);clock.submit({});
        clock.offer(scene(100));tick(100);
        tick(200);clock.offer(scene(200));tick(200);
        CHECK(clock.request() && clock.request()->stamp==100000000);
        clock.submit({});tick(400);
        CHECK(delivered==std::vector<int64_t>({0,100000000}));
        CHECK(clock.request() && clock.request()->stamp==200000000 && clock.dropped==0);
    }
    // 녹화에서는 연속 두 응답이 각각 300 ms 안에 도착해도 다음 응답을
    // 기다리며 이전 장면이 만료됐다. 대기 중 교체된 장면에는 처리 시간을 쓰지 않는다.
    const char* argv[]={"--graph","clock","--policy-service-us","[160000,180000,40000]"};
    auto service=parse_options(int(std::size(argv)),argv,true).policy_service_ns;
    const auto run=[&](int latency,bool recorded=false) {
        PolicyClock clock;clock.latency=latency*1000000LL;
        if(recorded) clock.service_ns=service;
        std::vector<int> stamps,ages;
        neural::State state;
        neural::DirectDrive direct;
        const auto solve=[](const json&) {return json{{"controls",{{"dt",.1},{"steer",{0,0}},{"accel",{0}}}}};};
        const auto deliver=[&](PolicyClock::Answer a){
            stamps.push_back(int(a.stamp/1000000));
            neural::receive_policy(state,a.reply,a.pose,a.stamp);
        };
        for(int t=0;t<=(recorded?380:720);t+=20) {
            const int64_t ns=t*1000000LL;
            clock.advance(ns,solve,deliver);
            if(t%100==0) {clock.offer(scene(t));clock.advance(ns,solve,deliver);}
            neural::Frame f;f.drive=f.acc_run=f.lcc=f.relative_steering=f.steering_feedback=true;
            const auto why=direct.select(f,state,ns,{});
            if(!state.answer) CHECK(why==neural::Why::NoAnswer);
            else if(latency==350 || (recorded && t==320)) CHECK(why==neural::Why::Stale && !direct.now);
            else {
                CHECK(why==neural::Why::Drives);
                if(ages.size()<5) ages.push_back(int(std::lround(1000*f.answer_age_s)));
            }
        }
        if(recorded) {
            CHECK(stamps==std::vector<int>({0,100,300}));
            CHECK(clock.dropped==1 && clock.consumed==3);
        }
        else if(latency==350) {CHECK(stamps==std::vector<int>({0,300}));CHECK(clock.dropped==4);}
        else if(latency==48) CHECK(ages==std::vector<int>({60,80,100,120,140}));
        else CHECK(ages==std::vector<int>({0,20,40,60,80}));
    };
    for(int latency:{0,48,350}) run(latency);
    run(48,true);
}

// 같은 입력에서 한 프레임의 조향 지연, 단독 차량의 관절각, 태그축 상태별 회전 응답을 비교한다.
void CityRigResponse() {
    city::TruckPlant solo,up,down;
    solo.configure(false,false,.018,.02);up.configure(true,false,0,.02);down.configure(true,true,.018,.02);
    solo.step(1,5,.02);down.step(1,5,.02);
    CHECK(solo.applied==0 && down.applied==0);
    for(int i=0;i<30;++i) {solo.step(1,5,.02);up.step(1,5,.02);down.step(1,5,.02);}
    CHECK(solo.trailer_axle_m==0 && solo.hitch==0 && up.hitch>0 && down.hitch>0);
    CHECK_NEAR(up.applied,down.applied,1e-9);
    CHECK_NEAR(up.wheelbase(.5),3.195,.001);
    CHECK_NEAR(down.wheelbase(.5),3.7645,.001);
    CHECK(up.yaw_rate>down.yaw_rate);
}

// 부스 분기 직전의 실측 횡오차와 차체 방향, 적용 조향을 차로 중심으로
// 초기화하면 다시 제어를 시작할 때의 오진입을 놓친다.
void CityRecordedStart() {
    const auto dir=folder("rig_start");
    auto files=ego_config(dir,crossing(),json::array({{{"type","speed_limit"},{"s",107.},{"limit_mps",12.}}}));
    const auto out=dir.string();
    const char* args[]={"--graph",files.graph_file.c_str(),"--lane-file",files.static_lane_file.c_str(),
                        "--out",out.c_str(),"--no-traffic","--rig","solo-lowered",
                        "--start-base","-200,1.25,8.27,0.0914","--start-speed","25.33","--start-gear","8",
                        "--start-limit-kmh","30","--speed-offset-percent","9"};
    city::CitySim sim(city::parse_options(int(std::size(args)),args,true));
    sim.reset();
    const auto e=sim.ego();
    const double rear=1.295*kLiftAxleWeight/(1+kLiftAxleWeight);
    CHECK_NEAR(e.yaw,8.27*std::numbers::pi/180,1e-9);
    CHECK_NEAR(e.x+rear*std::cos(e.yaw),-200,1e-6);
    CHECK_NEAR(e.y+rear*std::sin(e.yaw),1.25,1e-6);
    CHECK_NEAR(sim.lateral_now().applied,.0914,1e-6);

    // 첫 관측에는 녹화된 SDK 제한과 사용자 보정을 쓰고 다음 표지를
    // 지나면 지도가 알려 준 값으로 교체한다.
    bool initial=false,changed=false;
    do {
        if(const auto* request=sim.requested()) {
            const auto& ego=request->data.at("ego");
            const double limit=ego.at("speed_limit").get<double>();
            if(!initial) {
                initial=true;
                CHECK_NEAR(limit*3.6,30,.02);
                CHECK_NEAR(ego.at("set_speed").get<double>()*3.6,32.7,.02);
            }
            if(limit==12.) {changed=true;break;}
            sim.submit({{"branch","neural-only"},{"choice",0},{"lever",0},{"traj",{{0,0,0,0,7},{8,56,0,0,7}}},
                        {"controls",{{"dt",.1},{"steer",{0.,0.}},{"accel",{0.}}}}});
        }
    } while(sim.step() && sim.time()<1);
    CHECK(initial && changed);

    // 회전 출구에서 꺾인 트레일러를 직선으로 펴서 시작하면 첫 관측의
    // 후방 점유와 조향 응답이 달라진다. 부호는 트럭 방향에서 트레일러 방향을 뺀 값이다.
    const char* turn[]={"--graph",files.graph_file.c_str(),"--lane-file",files.static_lane_file.c_str(),
                        "--no-traffic","--rig","single-lowered","--start-base","-200,0,0,-0.106,-21.5"};
    city::CitySim articulated(city::parse_options(int(std::size(turn)),turn,true));
    articulated.reset();
    const double hitch=-21.5*std::numbers::pi/180;
    CHECK_NEAR(articulated.ego().hitch,hitch,1e-6);
    if(articulated.requested()) articulated.submit({{"branch","neural-only"},{"choice",0},{"lever",0},
        {"traj",{{0,0,0,0,8},{8,64,0,0,8}}},{"controls",{{"dt",.1},{"steer",{0.,0.}},{"accel",{0.}}}}});
    CHECK(articulated.step());
    CHECK_NEAR(articulated.ego().hitch,hitch,.02);
}

// 단독 트랙터가 사용 차로를 유지하면서 실제 진행 방향의 정차 차량 앞에 정지한다.
void CityDirectStoppedCar() {
#ifdef ETS2_PYTHON
    const auto dir=folder("direct_stop");
    auto cfg=trajectory_road(dir,json::array());
    // 24도로 꺾는다. 30도를 넘으면 트럭이 달리는 차로를 사용 차로로 다시 찾는다.
    write(dir/"lane.json",lane_file({{-300,0},{-247,0},{-237,-4.5},{300,-4.5}},4.5,json::array(),7));
    write(dir/"lane.left.json",lane_file({{-300,4.5},{-247,4.5},{-237,0},{300,0}},4.5,json::array(),6));
    cfg.direct_control=true;cfg.sample_every_s=.1;cfg.log_dt=.02;
    cfg.start_speed_kmh=5.33;cfg.episode_s=20;cfg.start_gear=5;cfg.trailer=false;
    cfg.policy_latency_ms=48;cfg.actuation_delay_ms=18;
    cfg.injections.push_back(city::parse_injection("pos=-222,0,0;at=0;stand=1"));
    write(dir/"policy.py",R"(import sys, json
for line in sys.stdin:
    ego=json.loads(line)['ego']
    assert ego['trailer']['l2_m']==0 and ego['tag_axle']=='raised'
    print(json.dumps(dict(branch='neural-limited', lever=0, traj=[[0,0,0,0,1.48],[8,60,0,0,1.48]],
                          controls=dict(dt=.1,steer=[0,0],accel=[-.064]))), flush=True)
)");
    cfg.traj_policy=city::LineProcess::quote(ETS2_PYTHON)+" -E "+city::LineProcess::quote((dir/"policy.py").string());
    city::CitySim sim(cfg);
    sim.reset();
    while(sim.step()) {}
    sim.finish();
    const auto& m=sim.metrics();
    CHECK(m.end_reason=="timeout" && m.collisions==0);
    CHECK(sim.lateral_now().path_id==7 && sim.lateral_now().offset>4);
    CHECK(sim.ego().v<.01 && sim.ego().x< -222-4.658);
    // 첫 관측도 48 ms 지연을 거쳐 60 ms 제어 주기부터 쓰며 그 전에는 가속하지 않는다.
    bool protected_stop=false,creeping=false;
    double first_direct=INFINITY;
    std::ifstream log(std::filesystem::path(cfg.out_dir)/"episode.jsonl");
    for(std::string line;std::getline(log,line);) {
        const auto r=json::parse(line);
        if(r["direct"]["gate"]=="drives") first_direct=std::min(first_direct,r.at("t").get<double>());
        else if(!std::isfinite(first_direct)) CHECK(r["powertrain"][2]==0);
        if(r["direct"]["gate"]=="drives" && r["powertrain"][0]==5 && r["powertrain"][1]==550 &&
           r["lat"][1]>2.25 && r["ego"][3]>=1.48 && r["ego"][3]<=1.50) creeping=true;
        if(r["direct"]["gate"]=="drives" && r["lat"][1]>4 && r["lead"].is_array() &&
           r["lead"][0]>0 && r["direct"]["request"].is_number() && r["direct"]["request"]<=-1.25 &&
           r["acc"][2]>0 && r["ego"][3]>.1) protected_stop=true;
    }
    // episode 시각은 적분 후 시각이다.
    CHECK_NEAR(first_direct,.06+.02,1e-8);
    CHECK(creeping && protected_stop);
    std::printf("path %lld, offset %.2f m, x %.2f m, v %.3f m/s, brake %d\n",sim.lateral_now().path_id,
                sim.lateral_now().offset,sim.ego().x,sim.ego().v,int(protected_stop));
#else
    throw std::runtime_error("CityDirectStoppedCar needs Python");
#endif
}

// 주행 차로로 채택하기에는 짧은 목적지 경로에서도 정책을 실행하고, 전 후보 탈락 응답으로 정지한다.
void CityDirectSearchStop() {
#ifdef ETS2_PYTHON
    const auto dir=folder("direct_search");
    auto cfg=trajectory_road(dir,json::array());
    write(dir/"lane.json",lane_file({{-300,0},{-219,0}},3.75,json::array(),7));
    cfg.direct_control=true;cfg.sample_every_s=.1;cfg.log_dt=.02;
    cfg.start_speed_kmh=5.3;cfg.episode_s=7;
    write(dir/"policy.py",R"(import sys, json
for line in sys.stdin:
    stop=json.loads(line)['t']>=2
    print(json.dumps(dict(branch='neural-limited', choice=-1 if stop else 0, lever=0,
                          controls=dict(dt=.1,steer=[0,0],accel=[-4 if stop else 0]))),flush=True)
)");
    cfg.traj_policy=city::LineProcess::quote(ETS2_PYTHON)+" -E "+city::LineProcess::quote((dir/"policy.py").string());
    city::CitySim sim(cfg);
    sim.reset();
    while(sim.step()) {}
    sim.finish();
    CHECK(sim.metrics().end_reason=="timeout" && sim.lateral_now().path_id==0);
    CHECK(sim.metrics().lateral.lcc_search_s>1.5 && sim.ego().v<.01);
    std::ifstream log(std::filesystem::path(cfg.out_dir)/"episode.jsonl");
    bool braked=false;
    for(std::string line;std::getline(log,line);) {
        const auto r=json::parse(line);
        if(r["direct"]["gate"]=="drives" && r["direct"]["request"]==-4 && r["acc"][2]>0 && r["ego"][3]>.1) braked=true;
    }
    CHECK(braked);
#else
    throw std::runtime_error("CityDirectSearchStop needs Python");
#endif
}

// REQ-ETS-TRAJECTORY. 같은 두 차로에서 규칙 스택이 실제로 변경한 궤적과 조향을
// 기록한다. 정책의 차로 변경 선택과 직진 선택을 같은 경로 불일치 조건에서 실행한다.
void recorded_lane_choice(bool change) {
    const auto dir=folder(change?"traj_change":"traj_decline");
    auto cfg=trajectory_road(dir,json::array({{{"type","route_lane_mismatch"},{"s",250.0},{"lanes_ok",{0}},{"lane",1}}}));
    cfg.actuation_delay_ms=18;
    struct Sample {city::CitySim::Ego ego; city::CitySim::LateralNow lat;};
    std::vector<Sample> tape;
    {
        city::CitySim teacher(cfg);
        teacher.reset();
        do {tape.push_back({teacher.ego(),teacher.lateral_now()});} while(teacher.step());
        CHECK(teacher.metrics().lateral.changes_done==1);
    }
    cfg.in_process=true;cfg.traj_policy="recording";cfg.policy_latency_ms=48;cfg.sample_every_s=.1;
    cfg.out_dir=(dir/"replay").string();
    city::CitySim sim(cfg);
    sim.reset();
    int changing=0;
    do {
        if(const auto* request=sim.requested()) {
            const size_t k=std::min(tape.size()-1,size_t(std::llround(request->stamp/2e7)));
            const auto& start=tape[k];
            json steer=json::array(),accel=json::array(),path=json::array();
            for(size_t i=0;i<=80;++i) {
                const auto& row=tape[std::min(tape.size()-1,k+5*i)];
                steer.push_back(change?row.lat.applied:0.);
                if(i<80) accel.push_back(row.ego.a);
                if(i%2==0) {
                    const double dx=row.ego.x-start.ego.x,dy=row.ego.y-start.ego.y;
                    const double c=std::cos(start.ego.yaw),s=std::sin(start.ego.yaw);
                    path.push_back({i*.1,change?dx*c+dy*s:dx,change?dy*c-dx*s:0.,
                                    change?row.ego.yaw-start.ego.yaw:0.,row.ego.v});
                }
            }
            sim.submit({{"branch","neural-only"},{"lever",change?start.lat.lever:0},{"traj",std::move(path)},
                        {"controls",{{"dt",.1},{"steer",std::move(steer)},{"accel",std::move(accel)}}}});
        }
        const auto lat=sim.lateral_now();
        if(lat.changing) {
            if(!changing) CHECK(sim.ego().y<1);
            ++changing;
            CHECK(change && lat.lane_side==-1);
        }
    } while(sim.step());
    sim.finish();
    const auto& m=sim.metrics();
    const auto& l=m.lateral;
    std::printf("변경 요청 %d, 시작 %d, 완료 %d, 끝 차로 %d, y %.3f m\n",
                int(change),l.changes_started,l.changes_done,sim.lateral_now().lane_side,sim.ego().y);
    CHECK(m.collisions==0 && m.end_reason=="timeout");
    CHECK(l.changes_started==int(change) && l.changes_done==int(change) && l.changes_interrupted==0);
    CHECK(l.changes_kept==int(change));
    CHECK((changing>0)==change && !sim.lateral_now().changing);
    CHECK(sim.lateral_now().lane_side==(change?-1:0));
    CHECK(std::abs(sim.ego().y-(change?3.75:0.))<.3);
}
void CityDirectKeepsTheTargetLane() {recorded_lane_choice(true);}
void CityDirectDeclinesRuleLaneChange() {recorded_lane_choice(false);}

void CityHardBrakes() {
    city::CityMetrics metrics;
    for(double decel:{2.99,3.,3.001,4.}) {
        city::CityMetrics::ForEgo e;
        e.max_decel=decel;
        metrics.for_ego.push_back(e);
    }
    CHECK(metrics.hard_brakes()==2);
}

void CityAiStyleAssertiveIgnoresSweep() {
    const auto g=city::Graph::from_json(crossing());
    city::Signals signals;signals.reset(g,1);
    const auto approach=[&](const std::string& style,bool sweep) {
        city::TrafficParams p;p.spawn=false;
        if(!style.empty()) p.ai_style=style;
        city::CityTraffic t;t.reset(&g,&signals,p,1);
        CHECK(t.inject(city::parse_injection("lane=r:c:f:0;s=284;at=0;initial=0"),1,{}));
        city::Mover ego;ego.ego=true;ego.v=8;ego.boxes={{-60,0,0,6.2,2.5}};
        if(sweep) {
            for(int i=1;i<=6;++i) ego.swept.push_back({0,-7.5,0,13.6,2.55,.5*i});
            ego.path={{0,-13,0,13.6,2.55}};
        }
        std::vector<double> trace;
        for(int i=0;i<250;++i) {
            t.step(.02,i*.02,{ego});
            const auto& v=t.vehicles.at(0);
            trace.insert(trace.end(),{v.v,v.a,t.box(v).y});
            if(style=="assertive") CHECK(!v.short_of_ego && v.why!="ego");
        }
        return trace;
    };
    const auto normal=approach("normal",true),fast=approach("assertive",true);
    CHECK(normal==approach("",true));
    CHECK(fast==approach("assertive",false) && fast.back()>-10 && normal.back()<-10);
    const auto follow=[&](const std::string& style) {
        city::TrafficParams p;p.spawn=false;p.ai_style=style;
        city::CityTraffic t;t.reset(&g,&signals,p,1);
        CHECK(t.inject(city::parse_injection("lane=r:a:f:0;s=100;at=0;initial=36"),1,{}));
        t.vehicles.push_back(car(2,g.find("r:a:f:0"),125,8));
        t.step(.02,0,{});
        return t.vehicles[0].a;
    };
    CHECK(follow("yielding")<follow("normal"));
}

void CityAiStyleMixedDistribution() {
    const auto dir=folder("mixed_styles");
    auto cfg=ego_config(dir,crossing(),json::array());
    cfg.traffic_params.ai_style="mixed";cfg.samples=true;cfg.episode_s=10;cfg.out_dir=(dir/"out").string();
    city::CitySim sim(cfg);sim.reset();
    auto& t=sim.traffic();
    const auto spec=city::parse_injection("lane=r:a:f:0;s=160;at=0;initial=30");
    int counts[3]{};
    for(int i=0;i<1000;++i) {
        t.vehicles.clear();
        CHECK(t.inject(spec,7,{}));
        ++counts[int(t.vehicles.at(0).style)];
    }
    for(int i=0;i<3;++i) CHECK(std::abs(counts[i]-(i==1?400:300))<65);
    sim.run();
    std::ifstream in(dir/"out"/"samples.jsonl");
    std::string line;bool seen=false;
    while(std::getline(in,line)) {
        const auto scene=json::parse(line);
        for(const auto& o:scene.at("objects")) {
            CHECK(o.is_array() && o.size()==9 && o.at(8)==7);
            seen=true;
        }
    }
    CHECK(seen);
}

void CitySnapshotBitExact() {
    auto cfg=ego_config(folder("snapshot"),crossing(),json::array());
    city::CitySim sim(cfg),control(cfg);
    for(auto* p:{&sim,&control}) {
        p->reset();
        const int l=p->graph().find("r:a:f:0");
        auto block=car(1,l,135,0);block.length=4.6;block.standing=true;
        p->traffic().vehicles={block};
    }
    // 전방 범퍼가 4초에 정차 차량의 뒤 끝(-169.6 m) 바로 앞에 있고 다음 20 ms에 겹친다.
    const double travel=-169.6-cfg.start_x-4.658-.001;
    const json path={{4.,travel,0.,0.,travel/4},{8.,2*travel,0.,0.,travel/4}};
    const auto fork=sim.run_branches(json::array({path}));
    const auto& hit=fork.at("candidates").at(0);
    CHECK(hit.at("collision")==true);
    CHECK_NEAR(hit.at("first_col_s").get<double>(),4.02,1e-8);
    CHECK(hit.at("induced_decel")>=0 && hit.at("courtesy")>=0 && hit.at("courtesy")<=1);
    for(const auto* branch:{&hit,&fork.at("null")}) {
        CHECK(branch->at("frames").size()==16);
        for(const auto& frame:branch->at("frames")) {
            CHECK(frame.size()==1);
            for(const auto& value:frame.at(0)) CHECK(value.is_number() && std::isfinite(value.get<double>()));
        }
    }
    for(auto* p:{&sim,&control}) p->traffic().vehicles.push_back(car(2,p->graph().find("r:a:f:0"),130,0));
    const auto queued=sim.run_branches(json::array({json::array({{8.,0.,0.,0.,0.,0.}})}));
    CHECK(queued["candidates"][0]["courtesy"]==1.);
    for(const auto& frame:queued["candidates"][0]["frames"])
        for(const auto& v:frame) if(v[0]==2) CHECK(v[4]==0 && v[5]==0);
    for(int i=0;i<=250;++i) {
        const auto a=sim.ego(),b=control.ego();
        CHECK(sim.time()==control.time() && sim.decision()==control.decision() && sim.ego_plan()==control.ego_plan());
        CHECK(a.x==b.x && a.y==b.y && a.z==b.z && a.yaw==b.yaw && a.v==b.v && a.a==b.a && a.hitch==b.hitch);
        CHECK(sim.metrics().collisions==control.metrics().collisions);
        CHECK(sim.traffic().vehicles.size()==control.traffic().vehicles.size());
        for(size_t j=0;j<sim.traffic().vehicles.size();++j) {
            const auto& v=sim.traffic().vehicles[j];const auto& w=control.traffic().vehicles.at(j);
            CHECK(v.id==w.id && v.plan==w.plan && v.s==w.s && v.v==w.v && v.a==w.a);
            if(i==1 && v.id==2) CHECK(v.a<0 && v.v==0);
        }
        if(i<250) CHECK(sim.step()==control.step());
    }
}

void CityBranchesDivergeOnAction() {
    auto cfg=ego_config(folder("branch_merge"),crossing(),json::array());
    city::CitySim sim(cfg);sim.reset();sim.place(-200,4.5,0);
    sim.traffic().vehicles.push_back(car(1,sim.graph().find("r:a:f:0"),78,13));
    const json hold={{8.,0.,0.,0.,0.}};
    const json merge={{1.,2.,-4.5,0.,4.},{8.,30.,-4.5,0.,4.}};
    const auto fork=sim.run_branches(json::array({hold,merge}));
    const auto& a=fork["candidates"][0];const auto& b=fork["candidates"][1];
    CHECK(a["collision"]==false && b["collision"]==true);
    CHECK(a["courtesy"].get<double>()>b["courtesy"].get<double>());
    CHECK(b["induced_decel"].get<double>()-a["induced_decel"].get<double>()>=.8);
}

int main(int argc,char** argv) {
    const std::map<std::string,std::function<void()>> cases{
        {"CityHardBrakes",CityHardBrakes},{"CityAiStyleAssertiveIgnoresSweep",CityAiStyleAssertiveIgnoresSweep},{"CityAiStyleMixedDistribution",CityAiStyleMixedDistribution},
        {"CitySnapshotBitExact",CitySnapshotBitExact},{"CityBranchesDivergeOnAction",CityBranchesDivergeOnAction},
        {"CityDirectKeepsTheTargetLane",CityDirectKeepsTheTargetLane},
        {"CityDirectDeclinesRuleLaneChange",CityDirectDeclinesRuleLaneChange},
        {"CityRouteProgress",CityRouteProgress},{"CityRouteExit",CityRouteExit},
        {"CityGraphOffset",CityGraphOffset},{"CityStripMatch",CityStripMatch},{"CityPlannerParity",CityPlannerParity},{"CityDriveParity",CityDriveParity},{"CityDirectControl",CityDirectControl},{"CityDirectStoppedCar",CityDirectStoppedCar},
        {"CityDirectSignalHold",CityDirectSignalHold},{"CityDirectSearchStop",CityDirectSearchStop},
        {"CityMovingEngagement",CityMovingEngagement},
        {"CityPowertrain",CityPowertrain},{"CityIdleCreep",CityIdleCreep},{"CityZoneHold",CityZoneHold},
        {"CityPolicyClock",CityPolicyClock},{"CityRigResponse",CityRigResponse},{"CityRecordedStart",CityRecordedStart},{"CityStaticWorld",CityStaticWorld},
        {"CityGraphLinks",CityGraphLinks},{"CityGraphNearestEdge",CityGraphNearestEdge},{"CityGeometricConflicts",CityGeometricConflicts},{"CitySignalPlan",CitySignalPlan},
        {"CityAiStopsAtRed",CityAiStopsAtRed},{"CityAiYieldsToPriority",CityAiYieldsToPriority},{"CityRedLineCountsOnce",CityRedLineCountsOnce},{"CityOpenRoadQuality",CityOpenRoadQuality},{"CityTollPassage",CityTollPassage},{"CityEgoStopsAtRedLight",CityEgoStopsAtRedLight},
        {"CityLongDriveUpdates",CityLongDriveUpdates},{"CityEgoArrives",CityEgoArrives},{"CityEgoYieldsToCrossTraffic",CityEgoYieldsToCrossTraffic},
        {"CityAiIntent",CityAiIntent},{"CityEgoGoesWhenTheCarTurnsOff",CityEgoGoesWhenTheCarTurnsOff},{"CityCompletePrefabs",CityCompletePrefabs},
        {"CityPlantTurns",CityPlantTurns},{"CityEgoTracksTheLane",CityEgoTracksTheLane},{"CityEgoTurnsAtTheJunction",CityEgoTurnsAtTheJunction},
        {"CityEgoChangesLane",CityEgoChangesLane},{"CitySamplesV2",CitySamplesV2},
        {"CityAiKeepsOutOfTheEgoSweep",CityAiKeepsOutOfTheEgoSweep},{"CityAiQueueHeadGoes",CityAiQueueHeadGoes},
        {"CityAiMergesBehindTheEgo",CityAiMergesBehindTheEgo},{"CityAiFollowsThroughJunction",CityAiFollowsThroughJunction},
        {"CityRecordedTraffic",CityRecordedTraffic},
        {"CityTrafficWindow",CityTrafficWindow},
        {"CityAiKeepsOffNoVehicleRoads",CityAiKeepsOffNoVehicleRoads},{"CityInjectedVehicle",CityInjectedVehicle},
        {"CityTurnWaitsForOncoming",CityTurnWaitsForOncoming},{"CityTurnGoesPastFarStandingCar",CityTurnGoesPastFarStandingCar},
        {"CityTurnBlockedByStandingVan",CityTurnBlockedByStandingVan},
        {"CityAiTimesTheTruckAsTheGame",CityAiTimesTheTruckAsTheGame},{"CityAiStopsShortOfTheTruckPath",CityAiStopsShortOfTheTruckPath},
        {"CityStyleCurve",CityStyleCurve},{"CityStyleJunctionTurn",CityStyleJunctionTurn},{"CityStyleLaunch",CityStyleLaunch}};
    std::string slow;
#ifdef _WIN32
    char* value=nullptr;size_t size=0;
    if(_dupenv_s(&value,&size,"ETS2_SLOW_TESTS")==0 && value) {slow=value;free(value);}
#else
    if(const char* value=std::getenv("ETS2_SLOW_TESTS")) slow=value;
#endif
    const auto skip=[&](const std::string& name) {return name=="CityLongDriveUpdates" && slow!="1";};
    if(argc<2) {for(const auto& [name,f]:cases) {if(!skip(name)) {std::printf("== %s\n",name.c_str());f();}}}
    else {
        const auto it=cases.find(argv[1]);
        if(it==cases.end()) {std::printf("unknown case %s\n",argv[1]);return 2;}
        if(skip(it->first)) {std::printf("set ETS2_SLOW_TESTS=1 for this 25-minute drive\n");return 77;}
        it->second();
    }
    std::printf(failures?"%d check(s) failed\n":"passed\n",failures);
    return failures?1:0;
}
