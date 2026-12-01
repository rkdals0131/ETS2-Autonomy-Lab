// The city simulator's checks (P3-3a), one ctest case each (city_test <case>), on a synthetic
// crossing in the C1 format (no game, no provider: the ego's lane file is written here and served
// by StaticLaneSource). The crossing: a west-east road through prefab "abc" (curve 0) and a
// south-north road through it (curve 1), crossing at the origin; roads 290 m long each side.
#include "city/city_sim.hpp"
#include <nlohmann/json.hpp>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <numbers>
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

city::CityConfig ego_config(const std::filesystem::path& dir,const std::string& graph,const json& events) {
    write(dir/"graph.json",graph);
    write(dir/"lane.json",we_lane_file(events));
    city::CityConfig cfg;
    cfg.graph_file=(dir/"graph.json").string();cfg.static_lane_file=(dir/"lane.json").string();
    cfg.start_x=-200;cfg.start_y=0;cfg.start_heading_deg=0;cfg.start_speed_kmh=30;cfg.set_speed_kmh=50;
    cfg.traffic=false;cfg.route_goal=false;cfg.samples=false;cfg.episode_s=120;
    return cfg;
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
    const double front=e.x+5.2;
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

void CityEgoArrives() {
    const auto dir=folder("arrive");
    auto cfg=ego_config(dir,crossing(true,false),json::array());
    cfg.route_goal=true;cfg.goal_x=100;cfg.goal_y=0;cfg.out_dir=(dir/"out").string();
    city::CitySim sim(cfg);
    sim.reset();
    bool destination=false;
    for(int i=0;i<120*50 && sim.step();++i) destination|=sim.stop_reason()==3;
    sim.finish();
    CHECK(destination);
    CHECK(sim.metrics().end_reason=="arrived");
    CHECK(std::abs(sim.ego().x+5.2-100)<8);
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
    cfg.start_x=-250;cfg.out_dir=(dir/"out").string();
    city::CitySim sim(cfg);
    sim.reset();
    // A car on the south-north road timed to meet the ego at the crossing.
    auto& t=sim.traffic();
    t.vehicles.push_back(car(1,sim.graph().find("r:c:f:0"),35,13.5));
    bool yielded=false;double min_v=1e9;
    for(int i=0;i<60*50 && sim.step();++i) {
        yielded|=sim.stop_reason()==4;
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

// Closed loop: the car on the south-north road (12) timed to meet the ego but turning off before the
// crossing. Without the intent the ego gives way; with it the ego goes on, and nothing hits.
void CityEgoGoesWhenTheCarTurnsOff() {
    double yield_s[2]{},crossed[2]{-1,-1};int collisions[2]{};
    for(int on=0;on<2;++on) {
        const auto dir=folder(on?"turn_on":"turn_off");
        write(dir/"dump.json",turn_dump());
        auto cfg=ego_config(dir,turn_crossing(),turn_events());
        cfg.junction_dump=(dir/"dump.json").string();cfg.out_dir=(dir/"out").string();cfg.start_x=-250;
        cfg.yield_intent=on?"on":"off";
        city::CitySim sim(cfg);
        sim.reset();
        auto& t=sim.traffic();
        const auto& g=sim.graph();
        auto v=car(1,g.find("r:c:f:0"),35,13.5);v.plan={g.find("r:c:f:0"),g.find("j:abc:3"),g.find("r:f:f:0")};
        t.vehicles.push_back(v);
        for(int i=0;i<60*50 && sim.step();++i) {
            if(sim.stop_reason()==4) yield_s[on]+=.02;
            if(crossed[on]<0 && sim.ego().x+5.2>0) crossed[on]=sim.time();
        }
        sim.finish();
        collisions[on]=sim.metrics().collisions;
    }
    CHECK(yield_s[0]>1);                 // off: it gives way to a car that never comes
    CHECK(yield_s[1]==0);                // on: no yield at all
    CHECK(collisions[0]==0 && collisions[1]==0);
    CHECK(crossed[1]>0 && (crossed[0]<0 || crossed[1]<crossed[0]));
    std::printf("yield %.1f s off, %.1f s on; front at the crossing at %.1f s off, %.1f s on\n",yield_s[0],yield_s[1],crossed[0],crossed[1]);
}
} // namespace

int main(int argc,char** argv) {
    const std::map<std::string,std::function<void()>> cases{
        {"CityGraphLinks",CityGraphLinks},{"CityGeometricConflicts",CityGeometricConflicts},{"CitySignalPlan",CitySignalPlan},
        {"CityAiStopsAtRed",CityAiStopsAtRed},{"CityAiYieldsToPriority",CityAiYieldsToPriority},{"CityEgoStopsAtRedLight",CityEgoStopsAtRedLight},
        {"CityEgoArrives",CityEgoArrives},{"CityEgoYieldsToCrossTraffic",CityEgoYieldsToCrossTraffic},
        {"CityAiIntent",CityAiIntent},{"CityEgoGoesWhenTheCarTurnsOff",CityEgoGoesWhenTheCarTurnsOff},{"CityCompletePrefabs",CityCompletePrefabs}};
    if(argc<2) {for(const auto& [name,f]:cases) {std::printf("== %s\n",name.c_str());f();}}
    else {
        const auto it=cases.find(argv[1]);
        if(it==cases.end()) {std::printf("unknown case %s\n",argv[1]);return 2;}
        it->second();
    }
    std::printf(failures?"%d check(s) failed\n":"passed\n",failures);
    return failures?1:0;
}
