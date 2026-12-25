/// 검증 수준: 통합 시험
// Junction turns in drive_speed without ROS (control/junction_turn.hpp, control/junction_speed.hpp): the speed
// cap's profile before and in a junction's span, the space a turn may use beside its lane and the path planned
// in it, the file sources; with turn conflicts on a 3 m lane right turn a wait for an oncoming car, no wait for
// a far standing one, blocked by one standing in the space, the creep and its confirmation, and three broken
// creeps as a deadlock.
#include "control/junction_turn.hpp"
#include "planning/signal_stop.hpp"
#include "control/stop_point.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <set>
#include <string>
#include <vector>

namespace fs=std::filesystem;
namespace jt=junction_turn;

namespace {
constexpr double pi=std::numbers::pi,kmh=1/3.6;
const std::string uid="4ba11321f870001";
using Points=std::vector<std::array<double,2>>;

// Straight `before` m along +x, a 90 deg arc of radius r to `side` (+1 left), straight `after` m;
// points every `spacing` m, offset `lateral` m to the left .
Points arc_turn(double r,int side,double lateral=0,double before=150,double after=150,double spacing=1.5) {
    Points out;
    const double arc=r*pi/2,total=before+arc+after;
    for(int k=0;k*spacing<=total+1e-9;++k) {
        const double s=k*spacing;
        double x,y,h;
        if(s<=before) {x=s;y=0;h=0;}
        else if(s<=before+arc) {const double th=(s-before)/r;x=before+r*std::sin(th);y=side*(r-r*std::cos(th));h=side*th;}
        else {x=before+r;y=side*(r+s-before-arc);h=side*pi/2;}
        out.push_back({x-lateral*std::sin(h),y+lateral*std::cos(h)});
    }
    return out;
}
nlohmann::json scene_with(const std::vector<Points>& junction_lines) {
    nlohmann::json scene={{"frame_id","world"},{"revision",1},{"lines",nlohmann::json::array()}};
    for(const auto& line:junction_lines) {
        nlohmann::json points=nlohmann::json::array();
        for(const auto& p:line) points.push_back({p[0],p[1],0});
        scene["lines"].push_back({{"kind","junction"},{"s0",0},{"points",points}});
    }
    return scene;
}

// The truck on a lane with one junction span: drives its reference point to provider arc lengths and
// calls Turns::update each step (0.02 s apart).
struct Drive {
    LanePath lane;
    std::vector<jt::Span> spans;
    nlohmann::json scene;long long scene_version=1;bool has_scene=true;
    std::vector<TrafficObject> actors;
    jt::Turns turns;
    double t=0,speed=3,stop_s=NAN;
    std::optional<double> driven;double driven_to=0;      // the driven path's offset, to this lane distance
    bool conflicts=false;
    std::vector<std::string> log;
    Drive(const Points& xy,double width,double start_s,jt::Span span,nlohmann::json scene_json)
        :lane(xy,width),spans{std::move(span)},scene(std::move(scene_json)) {lane.path_id=7;lane.start_s=start_s;lane.revision=1;}
    jt::Frame at(double provider_s,bool cap,bool paths) {
        lane.progress=lane.lane_s(provider_s);lane.tracked=true;
        jt::Inputs in;
        in.t=t;in.speed=speed;in.cap=cap;in.paths=paths;in.actors=&actors;in.stop_s=stop_s;in.conflicts=conflicts;
        in.scene=[this] {return has_scene?jt::Scene{&scene,scene_version}:jt::Scene{};};
        in.path=[this](double s) {return s<=driven_to?driven:std::nullopt;};in.path_end_s=driven_to;
        auto frame=turns.update(lane,spans,in);
        t+=.02;
        log.insert(log.end(),frame.log.begin(),frame.log.end());
        return frame;
    }
    // Drives from provider s `from` to `to` in `step` m.
    void drive(double from,double to,bool paths=true,double step=.25) {for(double s=from;s<=to+1e-9;s+=step) at(s,false,paths);}
    bool said(const std::string& text) const {
        for(const auto& line:log) if(line.find(text)!=std::string::npos) return true;
        return false;
    }
};
// A left turn of radius 10 m, 4.5 m lane, 150 m before and after, the provider's arc length from 1000;
// the scene holds the outer lane (4.5 m to the right through the turn) as a junction curve.
Drive left_turn(double width=4.5,double r=10) {
    const jt::Span span{1150,1150+r*pi/2,uid};
    return Drive(arc_turn(r,1),width,1000,span,scene_with({arc_turn(r,1,-width)}));
}
// Parked cars straddling the outer lane line from 10 m before the turn to 10 m after it.
std::vector<TrafficObject> parked_outside(double r=10) {
    std::vector<TrafficObject> out;
    const auto line=arc_turn(r,1,-3.2,150,150,4);
    uint64_t id=100;
    for(size_t i=1;i<line.size();++i) {
        const double s=4.0*double(i);
        if(s<140 || s>150+r*pi/2+10) continue;
        const double yaw=std::atan2(line[i][1]-line[i-1][1],line[i][0]-line[i-1][0]);
        out.push_back({id++,line[i][0],line[i][1],yaw,0,4.5,2});
    }
    return out;
}
} // namespace

/// @brief 회전 곡률에 따른 횡가속도와 속도 상한 계산
TEST(JunctionSpeed,CapRule) {
    // Lateral acceleration 1.0 m/s^2 to R 6 m, 1.5 at 8 m, 2.5 from 12 m, piecewise linear between.
    EXPECT_DOUBLE_EQ(junction_lateral_acceleration(5),1);EXPECT_DOUBLE_EQ(junction_lateral_acceleration(6),1);
    EXPECT_DOUBLE_EQ(junction_lateral_acceleration(8),1.5);
    EXPECT_DOUBLE_EQ(junction_lateral_acceleration(10),2);
    EXPECT_DOUBLE_EQ(junction_lateral_acceleration(12),2.5);EXPECT_DOUBLE_EQ(junction_lateral_acceleration(25),2.5);
    EXPECT_NEAR(junction_cap(7.0)/kmh,std::sqrt(1.25*7.0)*3.6,1e-9);
    EXPECT_NEAR(junction_cap(8.5)/kmh,13.38,.05);
    EXPECT_NEAR(junction_cap(11.4)/kmh,18.63,.05);
    EXPECT_NEAR(junction_cap(4.0)/kmh,8,1e-9);                        // the 8 km/h floor
    EXPECT_NEAR(junction_cap(29.9),std::sqrt(2.5*29.9),1e-12);
    JunctionCapSettings flat;flat.lateral_acceleration_mps2=1;flat.wide_lateral_acceleration_mps2=1;
    EXPECT_NEAR(junction_cap(8.5,flat)/kmh,10.5,.05);
    EXPECT_NEAR(junction_cap(29.9,flat),std::sqrt(29.9),1e-12);
    EXPECT_TRUE(std::isinf(junction_cap(30)));                        // the curve rule alone from 30 m
    EXPECT_TRUE(std::isinf(junction_cap(INFINITY)));
    // The lane's unblended radius over an arc of 10 m, and none on the straight.
    const LanePath lane(arc_turn(10,1),4.5);
    EXPECT_NEAR(junction_radius(lane,150,150+5*pi),10,.6);
    EXPECT_TRUE(std::isinf(junction_radius(lane,20,80)));
    EXPECT_TRUE(std::isinf(junction_radius(lane,800,900)));            // past the lane
}

/// @brief 회전 전부터 감속하고 구간을 지난 뒤 상한 해제
TEST(JunctionTurn,SpeedCapBeforeAndInTheSpan) {
    auto d=left_turn();
    // In the span: the cap of its radius; before it: down at 0.45 m/s^2 to it; past it: none.
    const auto inside=d.at(1155,true,false);
    ASSERT_TRUE(std::isfinite(inside.cap));
    EXPECT_EQ(inside.cap_prefab,uid);
    EXPECT_NEAR(inside.cap_radius_m,10,.6);
    const double v=junction_cap(inside.cap_radius_m);
    EXPECT_NEAR(inside.cap,v,1e-12);
    EXPECT_LT(inside.cap_distance_m,0);
    for(const double before:{1.0,20.0,100.0,140.0}) {
        const auto f=d.at(1150-before,true,false);
        EXPECT_NEAR(f.cap,std::sqrt(v*v+2*.45*before),1e-9)<<before;
        EXPECT_NEAR(f.cap_distance_m,before,1e-9);
    }
    auto distant=Drive(arc_turn(10,1,0,800),4.5,1000,{1800,1800+5*pi,uid},nlohmann::json::object());
    EXPECT_TRUE(std::isinf(distant.at(1800-701,true,false).cap));         // beyond the 700 m horizon
    EXPECT_NEAR(distant.at(1800-699,true,false).cap,std::sqrt(v*v+2*.45*699),1e-6);
    EXPECT_TRUE(std::isinf(d.at(1150+5*pi+.5,true,false).cap));       // passed
    EXPECT_TRUE(std::isinf(d.at(1150,false,false).cap));              // off
    // A truck slowing on the ACC's ramp (0.5 m/s^2 at most) toward the cap from 50 km/h is at it by the
    // span (the profile asks 0.45 m/s^2).
    double speed=50*kmh,s=1000,hardest=0;
    while(s<1800) {
        const double target=std::min(50*kmh,distant.at(s,true,false).cap);
        const double next=std::max(target,speed-.5*.02);
        hardest=std::max(hardest,(speed-next)/.02);
        speed=next;s+=speed*.02;
    }
    EXPECT_LE(speed,v+.01);EXPECT_LE(hardest,.46);
    // A span on a straight or a curve of 30 m and more is not capped.
    auto gentle=Drive(arc_turn(40,1),4.5,1000,{1150,1150+20*pi,uid},nlohmann::json::object());
    EXPECT_TRUE(std::isinf(gentle.at(1140,true,false).cap));
    gentle.spans={{1050,1080,uid}};
    EXPECT_TRUE(std::isinf(gentle.at(1040,true,false).cap));
}

/// @brief 차로와 장면, 서 있는 차가 바뀔 때만 회전 경로 재계산
TEST(JunctionTurn,PlansOncePerLaneSceneOrStandingVehicle) {
    auto d=left_turn();d.conflicts=true;
    // Not before the span is within 150 m of the front bumper (4.66 m ahead of the reference point).
    d.drive(980,1150-150-4.66-.5);
    EXPECT_FALSE(d.turns.state(uid).known);
    // Then once, however many frames.
    d.drive(1150-150-4.66+.5,1150-60);
    const auto st=d.turns.state(uid);
    EXPECT_TRUE(st.turn);
    EXPECT_EQ(st.plans,1u);
    d.scene_version=2;
    d.drive(1150-60+.25,1150-50);
    EXPECT_EQ(d.turns.state(uid).plans,2u);
    // Cars parked beside the turn.
    d.actors=parked_outside();
    for(auto& o:d.actors) o.parked=true;
    d.drive(1150-50+.25,1150-40);
    EXPECT_EQ(d.turns.state(uid).plans,3u);
    // Passed: the turn is forgotten.
    d.drive(1150-40,1150+5*pi+60);
    EXPECT_FALSE(d.turns.state(uid).known);
}

/// @brief 바깥 차로는 다른 차를 살피는 동안에만 1 m까지 사용
TEST(JunctionTurn,TheOuterSideOpensOnlyWithTurnConflicts) {
    // R 10 left, 4.5 m lane, another lane to its right: 2.25 m from the middle to either edge, 1 m more outside.
    for(const bool conflicts:{false,true}) {
        auto d=left_turn();d.conflicts=conflicts;
        d.drive(1000,1150-60);
        const auto st=d.turns.state(uid);
        EXPECT_EQ(st.wide,conflicts);
        const auto e=d.turns.edges(d.lane,150+5*pi/2);
        ASSERT_TRUE(e);
        EXPECT_NEAR(e->right,conflicts?-3.25:-2.25,.01);
        EXPECT_NEAR(e->left,2.25,.11);
        EXPECT_FALSE(d.turns.edges(d.lane,100));                       // the approach: the lane's own edges
        EXPECT_EQ(d.said("junction "+uid+": wide turn +"),conflicts);
        EXPECT_EQ(d.said("junction "+uid+": turn within the lane's outer edge"),!conflicts);
        // Off again: nothing beside the lane.
        d.at(1150-59,false,false);
        EXPECT_FALSE(d.turns.edges(d.lane,150+5*pi/2));
    }
}

/// @brief 바깥 차로를 쓰면 트레일러가 안쪽 연석을 덜 넘음
TEST(JunctionTurn,TheOuterSideKeepsTheTrailerOffTheInnerKerb) {
    // Nothing but the own lane inside the turn: the bodies' way over its inner edge along the planned path,
    // told by the sweep, which rolls the rig without the path's solver.
    double inner[2]{};
    for(const bool wide:{false,true}) {
        auto d=left_turn();d.conflicts=true;
        if(!wide) {jt::Settings s;s.space.beside_m=0;d.turns=jt::Turns(s);}
        d.drive(1000,1150-60);
        ASSERT_EQ(d.turns.state(uid).wide,wide);
        const auto* sweep=d.turns.sweep(uid);
        ASSERT_NE(sweep,nullptr);
        for(const auto& st:sweep->stations) for(const auto& q:st.trailer) {
            const auto p=d.lane.project(q[0],q[1],100,260);
            inner[wide]=std::max(inner[wide],p.offset-2.25);
            EXPECT_GT(p.offset,-3.25-.2);                               // the outer side: never more than its 1 m
        }
    }
    EXPECT_LT(inner[1],inner[0]-.3);
}

/// @brief 옆에 서 있는 차까지만 바깥쪽 사용
TEST(JunctionTurn,AStandingVehicleNarrowsTheSpace) {
    // Parked cars 2 m wide with their middle 3.2 m right of the lane's: their near side at 2.2 m, 0.3 m off it.
    auto d=left_turn();d.conflicts=true;
    d.actors=parked_outside();
    for(auto& o:d.actors) o.parked=true;
    d.drive(1000,1150-60);
    const auto e=d.turns.edges(d.lane,150+5*pi/2);
    ASSERT_TRUE(e);
    EXPECT_NEAR(e->right,-1.9,.1);
    // Gone: the whole outer side again.
    d.actors.clear();
    d.drive(1150-60,1150-58);
    EXPECT_NEAR(d.turns.edges(d.lane,150+5*pi/2)->right,-3.25,.01);
}

/// @brief 정지선 앞에서는 자기 차로 안에 머묾
TEST(JunctionTurn,BeforeAStopLineTheOuterSideStaysClosed) {
    auto d=left_turn();d.conflicts=true;
    d.stop_s=1148;
    d.drive(1000,1150-60);
    ASSERT_TRUE(d.turns.state(uid).wide);
    EXPECT_NEAR(d.turns.edges(d.lane,147)->right,-2.25,.01);
    EXPECT_NEAR(d.turns.edges(d.lane,150)->right,-3.25,.01);
    d.stop_s=NAN;
    d.drive(1150-60,1150-58);
    EXPECT_NEAR(d.turns.edges(d.lane,147)->right,-3.25,.01);
}

/// @brief 회전 구간에 다다르면 바깥 차로를 쓸지 다시 고르지 않음
TEST(JunctionTurn,TheChoiceStaysOnceTheTruckIsAtTheTurn) {
    auto d=left_turn();d.conflicts=true;
    d.drive(1000,1150-60);
    const auto st=d.turns.state(uid);
    ASSERT_TRUE(st.wide);EXPECT_FALSE(st.fixed);
    d.drive(1150-60,st.from-2);
    EXPECT_TRUE(d.turns.state(uid).fixed);
    d.scene=scene_with({});d.scene_version=2;                          // no lane outside any more
    d.drive(st.from-2,st.from);
    EXPECT_TRUE(d.turns.state(uid).wide);
    // Without a scene file the lane's own band is the only space.
    auto none=left_turn();none.conflicts=true;none.has_scene=false;
    none.drive(1000,1150-60);
    EXPECT_FALSE(none.turns.state(uid).wide);
    EXPECT_TRUE(none.said("(no scene file: the lane's own band only)"));
}

/// @brief 따라가던 경로가 끝나는 곳에서 차체가 차로 밖으로 꺾이지 않음
TEST(JunctionTurn,WhereTheDrivenPathEndsTheBodiesStayInTheLane) {
    // A straight lane of 4.5 m: with 0.3 m of offset, half the width of the body 1.25 m and 0.35 m of margin
    // 1.9 m of the lane's 2.25 m are taken.
    Points straight;
    for(double x=0;x<=300;x+=1.5) straight.push_back({x,0});
    Drive d(straight,4.5,1000,{1050,1150,uid},scene_with({}));
    d.conflicts=true;d.driven=.3;d.driven_to=120;
    d.at(1055,false,true);
    const auto* sweep=d.turns.sweep(uid);
    ASSERT_NE(sweep,nullptr);
    EXPECT_FALSE(std::isfinite(sweep->leave_s));
    EXPECT_LE(sweep->max_out_m,0);
}

namespace {
struct Dir {
    fs::path path;
    explicit Dir(const char* name):path(fs::temp_directory_path()/("ets2_junction_turn_"+std::string(name))) {fs::remove_all(path);fs::create_directories(path);}
    ~Dir() {std::error_code e;fs::remove_all(path,e);}
    std::string file(const char* name) const {return (path/name).string();}
};
// A provider lane file: the points, path_id 7, start_s 1000, one junction event and one other event.
void write_lane(const std::string& file,const Points& xy,long long revision,long long path_id=7,const char* end_reason="distance_limit") {
    nlohmann::json data={{"frame_id","world"},{"lane_width_m",4.5},{"path_id",path_id},{"revision",revision},{"start_s",1000},{"points",nlohmann::json::array()},
                         {"end_reason",end_reason},{"lane_rank",0},{"lane_count",1+revision},
                         {"events",nlohmann::json::array({{{"type","junction"},{"s",1150},{"s_end",1150+5*pi},{"prefab",uid},{"turn_deg",90}},
                                                          {{"type","speed_limit"},{"s",1100},{"limit_mps",13.9}}})}};
    for(const auto& p:xy) data["points"].push_back({p[0],p[1]});
    std::ofstream(file,std::ios::trunc)<<data.dump();
}
} // namespace

/// @brief 부스가 있는 교차로 안에서만 차로 추종과 차단기 정지 규칙을 유지한다.
TEST(JunctionTurn,TollSpanMatchesTheBoothPrefabAndPosition) {
    const auto spans=jt::span_events(nlohmann::json::parse(R"([
        {"type":"toll_gate","s":150,"prefab":"abc","semaphore_type":"BarrierManualTimed"},
        {"type":"junction","s":100,"s_end":210,"prefab":"abc"},
        {"type":"junction","s":300,"s_end":410,"prefab":"abc"}])"));
    EXPECT_TRUE(jt::in_toll_plaza(spans,101,95));
    EXPECT_TRUE(jt::in_toll_plaza(spans,215,209));
    EXPECT_FALSE(jt::in_toll_plaza(spans,320,314));
}

/// @brief 차로와 장면 파일에서 회전 구간 이벤트 복원
TEST(JunctionTurn,FileSourcesAndEvents) {
    const auto events=nlohmann::json::parse(R"([
        {"type":"junction","s":281.2,"s_end":309.8,"prefab":"4ba11321f870001","turn_deg":-89.5},
        {"type":"junction","s":100,"s_end":110},
        {"type":"junction","s":5,"s_end":2,"prefab":"a"},
        {"type":"junction","s":"x","s_end":2},
        {"type":"speed_limit","s":10,"limit_mps":3}])");
    const auto spans=jt::span_events(events);
    ASSERT_EQ(spans.size(),2u);                                       // s order; an inverted and a bad span left out
    EXPECT_DOUBLE_EQ(spans[0].s,100);EXPECT_EQ(spans[0].prefab,"");
    EXPECT_DOUBLE_EQ(spans[1].s_end,309.8);EXPECT_EQ(spans[1].prefab,"4ba11321f870001");
    EXPECT_EQ(jt::scene_file("C:/x/follow-lane.json"),"C:/x/follow-lane.scene.json");
    EXPECT_EQ(jt::scene_file("C:/x.y/follow"),"C:/x.y/follow.scene.json");
    Dir dir("sources");
    const auto file=dir.file("follow.json");
    write_lane(file,arc_turn(10,1),4);
    jt::SpanSource source;
    for(int i=0;i<5;++i) ASSERT_EQ(source.spans(file,7).size(),1u);
    EXPECT_EQ(source.parses(),1u);                                    // once per version
    EXPECT_TRUE(source.spans(file,19).empty());                       // another path's file
    write_lane(file,arc_turn(10,1),5,19);                             // the file moved on to path 19
    EXPECT_EQ(source.spans(file,7).size(),1u);                        // path 7 keeps its spans
    EXPECT_EQ(source.spans(file,19).size(),1u);
    EXPECT_EQ(source.parses(),2u);
    // The scene: parsed once per version; none without a file.
    jt::SceneSource scene(dir.file("follow.scene.json"));
    EXPECT_EQ(scene.scene().json,nullptr);
    std::ofstream(dir.file("follow.scene.json"))<<scene_with({arc_turn(10,1,-4.5)}).dump();
    const auto first=scene.scene();
    ASSERT_NE(first.json,nullptr);
    EXPECT_EQ(scene.scene().version,first.version);
    EXPECT_EQ(scene.parses(),1u);
}

// ---------------------------------------------------------------- turn conflicts

namespace {
// A right turn of radius r on 3 m lanes at a T junction: the approach along +x (lane centre y 0) with the
// main road going on past the junction, its oncoming lane at y +3 beyond the centre line at y +1.5 (scene
// "centre" lines before and after the junction, a "junction" curve for the oncoming lane through it), the
// side road down -y with its centre line 1.5 m to the exit lane's left. The provider's arc length from
// 1000, the span from 1150.
Drive right_turn(double r=8) {
    const double before=150,x_exit=before+r;
    const jt::Span span{1150,1150+r*pi/2,uid};
    nlohmann::json scene={{"frame_id","world"},{"revision",1},{"lines",nlohmann::json::array()}};
    const auto line=[&](const char* kind,std::vector<std::array<double,2>> points) {
        nlohmann::json p=nlohmann::json::array();
        for(const auto& q:points) p.push_back({q[0],q[1],0});
        scene["lines"].push_back({{"kind",kind},{"s0",0},{"points",p}});
    };
    line("centre",{{0,1.5},{before-5,1.5}});
    line("centre",{{x_exit+5,1.5},{x_exit+150,1.5}});
    line("centre",{{x_exit+1.5,-r-5},{x_exit+1.5,-r-150}});
    line("junction",{{x_exit+10,3},{before+r/2,3},{before-10,3}});
    return Drive(arc_turn(r,-1),3,1000,span,scene);
}
// The truck with turn conflicts on, 0.1 s steps: its reference point at provider s, its speed obeying
// the frame (the junction cap, the conflict cap, a stop at the wait line at up to 2 m/s^2, the creep at
// up to 1 m/s to its end), the traffic moving at constant velocity.
struct ConflictDrive {
    Drive d;
    double s=0,v=0,v_set=8,front_m=4.66;
    double stop_s=NAN;       // Inputs::stop_s: the planner's line as drive_speed gives it (provider s)
    double acc_line=NAN;     // the line the ACC stops the front bumper 2 m before (provider s), whatever the turn is given
    bool paths=true;
    std::string predictor;   // Inputs::predictor (empty: the Settings')
    std::vector<planning::SemaphoreEntry> signals;
    jt::Frame f;
    std::string trace;   // plan changes, for failure messages
    explicit ConflictDrive(Drive drive):d(std::move(drive)) {}
    void step(double dt=.1) {
        d.lane.progress=d.lane.lane_s(s);d.lane.tracked=true;
        jt::Inputs in;
        in.t=d.t;in.front_m=front_m;in.speed=v;in.accel=0;in.cap=true;in.paths=paths;in.conflicts=true;in.actors=&d.actors;in.set_speed=v_set;
        in.stop_s=stop_s;
        in.scene=[this] {return d.has_scene?jt::Scene{&d.scene,d.scene_version}:jt::Scene{};};
        in.predictor=predictor;in.signals=&signals;
        const auto before=f.plan+(f.creep?"*":"");
        f=d.turns.update(d.lane,d.spans,in);
        d.log.insert(d.log.end(),f.log.begin(),f.log.end());
        for(const auto& l:f.log) trace+="\n  "+std::to_string(d.t).substr(0,5)+" "+l;
        if(f.plan+(f.creep?"*":"")!=before) trace+="\n  "+std::to_string(d.t).substr(0,5)+" plan "+f.plan+(f.creep?" (creep)":"")+" s "+std::to_string(s)+" v "+std::to_string(v);
        double target=std::min({v_set,f.cap,f.conflict_cap});
        if(std::isfinite(f.wait_line_s)) {
            const double to=f.wait_line_s-2-front_m-s;   // the reference point to where it stops
            target=std::min(target,f.creep?std::min(1.0,std::sqrt(2*.5*std::max(0.0,to))):std::sqrt(2*2.0*std::max(0.0,to)));
            if(to<.02) target=0;
        }
        if(std::isfinite(acc_line)) {
            const double to=acc_line-2-front_m-s;
            target=std::min(target,to<.02?0.0:std::sqrt(2*2.0*std::max(0.0,to)));
        }
        v=target>v?std::min(target,v+.7*dt):std::max(target,v-3.0*dt);
        s+=v*dt;
        for(auto& a:d.actors) {a.x+=std::cos(a.yaw)*a.speed*dt;a.y+=std::sin(a.yaw)*a.speed*dt;}
        d.t+=dt;
    }
    const prediction::EgoSweep& sweep() const {return *d.turns.sweep(uid);}
    double leave() const {const auto& w=sweep();return w.path_s_at(w.leave_s);}
};
TrafficObject vehicle(uint64_t id,double x,double y,double yaw,double speed) {return {id,x,y,yaw,speed,4.5,1.9};}
} // namespace

/// @brief 맞은편 차량이 통과한 뒤 회전 시작
TEST(TurnConflicts,WaitsForAnOncomingCarThenTurns) {
    ConflictDrive c(right_turn());
    c.s=1100;
    c.step();
    ASSERT_NE(c.d.turns.sweep(uid),nullptr);
    ASSERT_TRUE(std::isfinite(c.sweep().leave_s))<<c.trace;
    EXPECT_TRUE(prediction::others(c.sweep().leave_space));
    EXPECT_EQ(c.f.plan,"go");
    const double leave=c.leave();
    // The truck 6 m before the wait at 2 m/s, the oncoming car 42 m past the junction at 8 m/s: it is in the
    // space from about 5 s to 7.5 s, too soon for the truck to be through before it and too soon for a
    // slower truck to come after it (the truck needs the space from about 3 s at 1 m/s as well).
    c.s=leave-2-6;c.v=2;
    c.d.actors={vehicle(4711,150+8+42,3,pi,8)};
    bool waited=false;double stood_at=-INFINITY,car_when_in=NAN;
    for(int k=0;k<600 && c.s<leave+40;++k) {
        c.step();
        waited|=c.f.plan=="wait";
        if(c.v<.05) stood_at=std::max(stood_at,c.s);
        if(std::isnan(car_when_in) && c.s>=leave) car_when_in=c.d.actors[0].x;
    }
    EXPECT_TRUE(waited)<<c.trace;
    EXPECT_GT(stood_at,leave-6)<<c.trace;      // it stood at the wait line,
    EXPECT_LT(stood_at,leave)<<c.trace;        // before its body left its lane
    ASSERT_FALSE(std::isnan(car_when_in))<<c.trace;
    EXPECT_LT(car_when_in,150-10)<<c.trace;    // and turned once the car had passed the junction
    EXPECT_TRUE(c.d.said("wait at s"))<<c.trace;
    EXPECT_TRUE(c.d.said("for vehicle 4711"))<<c.trace;
}

// The scene above with the oncoming flow in the map's conflict: 34 m before the junction at 8 m/s the car needs
// 8^2/(2*34) = 0.9 m/s^2 to stop. Below the truck's priority it is not waited for, above it is;
// of equal priority the one there first goes first: the truck, 8 m before its space, ahead of the car 34 m away but not of one 6 m away.
/// @brief 지도에서 우선순위가 낮은 흐름의 차량에는 양보하지 않음
TEST(TurnConflicts,AFlowBelowTheTrucksPriorityGivesWay) {
    struct Case {int theirs;double car_x;bool go;};
    for(const auto& [theirs,car_x,go]:{Case{0,200,true},Case{1,200,true},Case{1,172,false},Case{2,200,false}}) {
        ConflictDrive c(right_turn());
        planning::Conflict k;k.s=1156;k.prefab_uid=*planning::prefab_uid_from_hex(uid);k.kind="cross";k.radius_m=8;k.own_priority=1;
        planning::ConflictFlow f;f.priority=theirs;f.approach={{300,3},{155,3}};
        k.others={f};
        c.d.spans[0].conflicts=std::make_shared<const std::vector<planning::Conflict>>(std::vector<planning::Conflict>{k});
        c.s=1100;c.step();
        c.s=c.leave()-2-6;c.v=2;
        c.d.actors={vehicle(4711,car_x,3,pi,8)};
        c.step();
        EXPECT_EQ(c.f.plan=="go",go)<<"priority "<<theirs<<", car at "<<car_x<<": "<<c.f.plan<<c.trace;
    }
}

// Straight over a crossing road, the whole body in its own lane: only the map says that others cross here. The truck
// (front bumper 4.66 m ahead) waits with its bumper 2 m before the stop line at 1140, not where the 8 m zone begins (1152).
/// @brief 차체가 차로를 벗어나지 않는 직진 교차로에서도 지도의 교차 흐름에 양보
TEST(TurnConflicts,YieldsAtACrossingItsBodyStaysInTheLaneOf) {
    Points straight;
    for(int i=0;i<=300;++i) straight.push_back({double(i),0});
    const auto drive=[&](std::optional<uint32_t> light,int theirs,bool car) {
        Drive d(straight,4.5,1000,jt::Span{1145,1170,uid},scene_with({}));
        planning::Junction j;j.s=1145;j.s_end=1170;j.prefab_uid=*planning::prefab_uid_from_hex(uid);j.stop_line_s=1140;
        d.spans[0].junction=std::make_shared<const planning::Junction>(j);
        planning::Conflict k;k.s=1156;k.prefab_uid=j.prefab_uid;k.kind="cross";k.radius_m=8;k.own_priority=1;
        planning::ConflictFlow f;f.priority=theirs;f.approach={{156,300},{156,0}};
        if(light) {f.signal=true;f.signal_prefab_uid=j.prefab_uid;f.signal_number=3;}
        k.others={f};
        d.spans[0].conflicts=std::make_shared<const std::vector<planning::Conflict>>(std::vector<planning::Conflict>{k});
        ConflictDrive c(std::move(d));
        if(light) {planning::SemaphoreEntry e;e.prefab_uid=j.prefab_uid;e.number=3;e.state=*light;c.signals={e};}
        c.s=1110;c.v=8;
        if(car) for(int i=0;i<8;++i) c.d.actors.push_back(vehicle(4711+uint64_t(i),156,40+25*i,-pi/2,10));   // one every 2.5 s, to 21.5 s
        c.step();
        return c;
    };
    auto waits=drive(std::nullopt,2,true);
    EXPECT_EQ(waits.f.plan,"wait")<<waits.trace;
    EXPECT_NEAR(waits.f.wait_line_s,1140,.6)<<waits.trace;
    double stood_at=-INFINITY;
    for(int k=0;k<400 && waits.s<1190;++k) {waits.step();if(waits.v<.05) stood_at=std::max(stood_at,waits.s);}
    EXPECT_NEAR(stood_at,1140-2-4.66,1)<<waits.trace;
    EXPECT_GE(waits.s,1190)<<waits.trace;           // and went on once the cars had passed
    const auto red=drive(planning::signal_state::red,2,true);
    EXPECT_EQ(red.f.plan,"go")<<red.trace;
    EXPECT_EQ(drive(planning::signal_state::green,2,true).f.plan,"wait");
    EXPECT_EQ(drive(std::nullopt,0,true).f.plan,"go");
    EXPECT_EQ(drive(std::nullopt,2,false).f.plan,"go");
}

/// @brief 감속해 맞은편 차량을 먼저 보내고 회전
TEST(TurnConflicts,SlowsSoAnOncomingCarPassesFirst) {
    ConflictDrive c(right_turn());
    c.s=1100;
    c.step();
    const double leave=c.leave();
    // The same car, the truck 14 m before the wait: at 1.5 m/s it comes to the space after the car has left it
    // (and the margin), so it slows instead of stopping.
    c.s=leave-2-14;c.v=2;
    c.d.actors={vehicle(4711,150+8+42,3,pi,8)};
    bool slowed=false,waited=false;double slowest=INFINITY,car_when_in=NAN;
    for(int k=0;k<600 && c.s<leave+40;++k) {
        c.step();
        slowed|=c.f.plan=="slow";waited|=c.f.plan=="wait";
        if(c.s<leave) slowest=std::min(slowest,c.v);
        if(std::isnan(car_when_in) && c.s>=leave) car_when_in=c.d.actors[0].x;
    }
    EXPECT_TRUE(slowed)<<c.trace;
    EXPECT_FALSE(waited)<<c.trace;
    EXPECT_GT(slowest,.9)<<c.trace;               // it never stood
    ASSERT_FALSE(std::isnan(car_when_in))<<c.trace;
    EXPECT_LT(car_when_in,150-10)<<c.trace;       // the car was past the junction when the truck came
    EXPECT_TRUE(c.d.said("slow to"))<<c.trace;
    EXPECT_TRUE(c.d.said("vehicle 4711 passes first"))<<c.trace;
}

/// @brief 멀리 정차한 차량 때문에 불필요하게 회전을 중지하지 않음
TEST(TurnConflicts,AFarStandingCarDoesNotStopTheTurn) {
    ConflictDrive c(right_turn());
    c.s=1100;c.v=4;
    c.d.actors={vehicle(4711,150+8+40,3,pi,0)};   // standing in the oncoming lane 40 m past the junction
    double slowest=INFINITY;
    for(int k=0;k<400 && c.s<1150+40;++k) {
        c.step();
        EXPECT_TRUE(c.f.plan=="go" || c.f.plan.empty())<<c.f.plan<<c.trace;
        if(c.s>1110) slowest=std::min(slowest,c.v);
    }
    EXPECT_GT(slowest,1.5)<<c.trace;
}

/// @brief 회전 공간에 정차한 차량은 진입을 차단
TEST(TurnConflicts,AStandingCarInTheSpaceBlocks) {
    ConflictDrive c(right_turn());
    c.s=1100;
    c.d.actors={vehicle(4711,148,2.6,pi,0)};      // standing in the oncoming lane where the truck's body swings
    for(int k=0;k<30;++k) c.step();                // it has stood 3 s
    c.v=4;
    bool blocked=false;
    for(int k=0;k<300;++k) {c.step();blocked|=c.f.plan=="blocked";}
    EXPECT_TRUE(blocked)<<c.trace;
    EXPECT_EQ(c.f.plan,"blocked")<<c.trace;
    EXPECT_LT(c.v,.05);
    EXPECT_LT(c.s,c.leave())<<c.trace;
    EXPECT_TRUE(c.d.said("blocked by standing vehicle 4711"))<<c.trace;
}

// The scene of the creep: a standing car is taken to be about to start however long it has stood.
ConflictDrive creep_drive() {
    jt::Settings settings;settings.predict.launch_until_s=INFINITY;
    ConflictDrive c(right_turn());c.d.turns=jt::Turns(settings);
    return c;
}

/// @brief 상대가 계속 멈춰 있으면 서행 후 통과
TEST(TurnConflicts,CreepsThenGoesWhenTheOtherStaysStanding) {
    ConflictDrive c=creep_drive();
    c.s=1100;
    c.step();
    const double leave=c.leave();
    // A car standing in the oncoming lane just past the space (waiting for the truck, as the game's AI
    // does): it may launch, so the truck waits; after 4 s it creeps, the car stays, the truck turns.
    c.d.actors={vehicle(4711,150+8+4,3,pi,0)};
    c.s=leave-2-8;c.v=1;
    std::set<std::string> phases;bool creep=false;
    for(int k=0;k<900 && c.s<leave+30;++k) {
        c.step();
        if(const auto* ia=c.d.turns.interaction(uid)) phases.insert(prediction::Interaction::phase_name(ia->phase));
        creep|=c.f.plan=="creep";
    }
    EXPECT_TRUE(creep)<<c.trace;
    EXPECT_TRUE(phases.count("waiting") && phases.count("creeping") && phases.count("confirming") && phases.count("going"))<<c.trace;
    EXPECT_GE(c.s,leave+30)<<c.trace;              // turned
    EXPECT_TRUE(c.d.said("creeping to s"))<<c.trace;
    EXPECT_TRUE(c.d.said("it yields"))<<c.trace;
}

// Standing at the space's edge (no room to creep before it), with only the waited-for car's cells in the
// way, the truck creeps on into the space; the car stays, the truck turns (it waited for ever before).
/// @brief 회전 공간 가장자리에서 서행 진입
TEST(TurnConflicts,CreepsIntoTheSpaceFromItsEdge) {
    ConflictDrive c=creep_drive();
    c.s=1100;
    c.step();
    const double leave=c.leave();
    c.d.actors={vehicle(4711,150+8+4,3,pi,0)};
    c.s=leave-.3;c.v=0;
    bool creep=false,going=false;
    for(int k=0;k<900 && c.s<leave+30;++k) {
        c.step();creep|=c.f.plan=="creep";
        if(const auto* ia=c.d.turns.interaction(uid)) going|=ia->phase==prediction::Interaction::Going;
    }
    EXPECT_TRUE(creep)<<c.trace;
    EXPECT_TRUE(going)<<c.trace;                   // the car stayed: it yields
    EXPECT_GE(c.s,leave+30)<<c.trace;
}

/// @brief 서행을 세 차례 중단한 뒤 교착 상태 판단
TEST(TurnConflicts,CreepsBrokenOffThreeTimesAreADeadlock) {
    ConflictDrive c=creep_drive();
    c.s=1100;
    c.step();
    const double leave=c.leave();
    c.d.actors={vehicle(4711,150+8+4,3,pi,0)};
    c.s=leave-2-8;c.v=1;
    int twitches=0;
    for(int k=0;k<1200;++k) {
        // Whenever the truck starts to creep the car starts to move (and stops again).
        const auto* ia=c.d.turns.interaction(uid);
        c.d.actors[0].accel=ia && ia->phase==prediction::Interaction::Creeping?.8:0.0;
        if(c.d.actors[0].accel>0) ++twitches;
        c.step();
    }
    const auto* ia=c.d.turns.interaction(uid);
    ASSERT_NE(ia,nullptr);
    EXPECT_EQ(ia->phase,prediction::Interaction::Deadlock)<<c.trace;
    EXPECT_EQ(ia->creeps,3)<<c.trace;
    EXPECT_GE(ia->deadlocks,1)<<c.trace;
    EXPECT_GE(twitches,3);
    EXPECT_LT(c.s,leave)<<c.trace;                 // still waiting outside the space
    EXPECT_EQ(c.f.plan,"wait")<<c.trace;
    EXPECT_TRUE(c.d.said("deadlock"))<<c.trace;
}

// The last metres to a Wait's line go with CrawlSpeed (Frame::creep, its cap at least the creep's speed), so
// the truck stops at the line and holds there; the frame says when the body is in the space, and what the
// decisions cost.
/// @brief 대기 지점 직전 저속 접근 제어
TEST(TurnConflicts,TheLastMetresToAWaitGoWithCrawlSpeed) {
    ConflictDrive c(right_turn());
    c.s=1100;
    c.step();
    const double leave=c.leave();
    c.s=leave-2-6;c.v=2;
    c.d.actors={vehicle(4711,150+8+42,3,pi,8)};
    bool waited=false,crawled=true,inside=false,inside_before=false,cost=false;double stood_at=-INFINITY,line=NAN;
    for(int k=0;k<600 && c.s<leave+40;++k) {
        c.step();
        cost|=c.f.cost_ms>0;
        if(c.f.plan=="wait") {
            waited=true;line=c.f.wait_line_s-2-c.front_m;
            if(line-c.s<=5.9) crawled&=c.f.creep && c.f.conflict_cap>=1 && c.f.conflict_cap<=3;
        }
        if(c.v<.05) stood_at=std::max(stood_at,c.s);
        if(c.f.inside) (c.s<leave-1?inside_before:inside)=true;
    }
    EXPECT_TRUE(waited)<<c.trace;
    EXPECT_TRUE(crawled)<<c.trace;
    EXPECT_GT(stood_at,line-1)<<c.trace;        // it stood at the line (its hold brake from its speed then:
    EXPECT_LT(stood_at,line+.3)<<c.trace;       // the frame's line is that much before the wait)
    EXPECT_TRUE(inside)<<c.trace;
    EXPECT_FALSE(inside_before)<<c.trace;
    EXPECT_TRUE(cost);
}

// A car standing near the truck's swing but clear of it (only the prediction's growth meets the path)
// does not block the turn for good: its launch is what counts, and standing for the truck it is passed.
/// @brief 경로와 겹치지 않는 정차 차량 때문에 계속 대기하지 않음
TEST(TurnConflicts,AStandingCarClearOfThePathDoesNotBlockForGood) {
    ConflictDrive c(right_turn());
    c.s=1100;
    c.step();
    const double leave=c.leave();
    // The widest swing of the tractor into the oncoming lane.
    double x_at=NAN,y_max=-INFINITY;
    for(const auto& st:c.sweep().stations) if(prediction::others(st.space)) for(const auto& q:st.tractor) if(q[1]>y_max) {y_max=q[1];x_at=q[0];}
    ASSERT_TRUE(std::isfinite(x_at));
    // Its right side 0.75 m off it (touching: its box grown 0.3 m against the tractor's 0.35 m tracking margin).
    c.d.actors={vehicle(4711,x_at,y_max+.75+.95,pi,0)};
    for(int k=0;k<30;++k) c.step();                // it has stood 3 s
    c.v=3;
    bool blocked=false;
    for(int k=0;k<900 && c.s<leave+30;++k) {c.step();blocked|=c.f.plan=="blocked";}
    EXPECT_FALSE(blocked)<<c.trace;
    EXPECT_GE(c.s,leave+30)<<c.trace;              // turned
}

// drive_speed's turn_predictor (Inputs::predictor) chooses the prediction; empty, the Settings'.
/// @brief 예측 입력에 따라 회전 판단이 달라지는지 확인
TEST(TurnConflicts,ThePredictorIsAnInput) {
    for(const std::string predictor:{"","line"}) {
        ConflictDrive c(right_turn());
        c.predictor=predictor;
        c.d.actors={vehicle(4711,150+8+42,3,pi,8)};
        c.s=1120;c.v=3;
        c.step();
        ASSERT_TRUE(c.f.prediction.is_object())<<predictor;
        EXPECT_EQ(c.f.prediction.value("predictor",""),predictor.empty()?"intent":predictor);
    }
}

/// @brief 충돌 예측을 끄면 기존 회전 제어 유지
TEST(TurnConflicts,OffChangesNothing) {
    // turn_conflicts off: no decision, no record (the frames as before; the tests above cover the rest).
    auto d=right_turn();
    d.actors={vehicle(4711,190,3,pi,8)};
    const auto f=d.at(1120,true,true);
    EXPECT_TRUE(f.plan.empty());
    EXPECT_TRUE(f.prediction.is_null());
    EXPECT_TRUE(std::isnan(f.wait_line_s));
    EXPECT_EQ(d.turns.sweep(uid),nullptr);
}

// A LiDAR obstacle stop in force beyond the turn (the 21:35 drive: false stops on roadside things while a
// junction wait was on): drive_speed gives the turn's plan no line for it (stop_point.hpp's junction_stop_line),
// the ACC alone stops for it. The obstacle's line 4 m past where the body leaves its lane, the stop ending 3 s
// on: without the line the turn's decision waits for the oncoming car while the obstacle holds the truck (as
// WaitsForAnOncomingCarThenTurns), and the truck turns once the car has passed. Given the line, the Go profile
// ends at the line short of the car's path and the decision says go with the car coming.
/// @brief 장애물 정지선과 회전 대기 지점을 구별
TEST(TurnConflicts,AnObstacleStopLineIsNoLineForTheTurn) {
    for(const bool given:{false,true}) {
        ConflictDrive c(right_turn());
        c.s=1100;c.step();
        const double leave=c.leave(),line=leave+4;
        StopPointState points;
        points.receive({7,line,stop_reason::obstacle,0,0,{},{}},0);
        c.acc_line=line;c.stop_s=given?line:junction_stop_line(points,line);
        EXPECT_EQ(std::isnan(c.stop_s),!given);
        c.s=leave-2-6;c.v=2;
        c.d.actors={vehicle(4711,150+8+42,3,pi,8)};
        bool waited_held=false;double car_when_in=NAN;
        for(int k=0;k<600;++k) {
            if(k==30) c.acc_line=c.stop_s=NAN;   // the obstacle stop ends 3 s on (cleared, or the driver's throttle)
            c.step();
            if(k<30) waited_held|=c.f.plan=="wait";
            if(std::isnan(car_when_in) && c.s>=leave) car_when_in=c.d.actors[0].x;
        }
        // While the obstacle stop holds: the turn's own decision waits for the car only without the line.
        EXPECT_EQ(waited_held,!given)<<c.trace;
        ASSERT_FALSE(std::isnan(car_when_in))<<c.trace;
        if(!given) EXPECT_LT(car_when_in,150-10)<<c.trace;   // it turned once the car had passed the junction
    }
}
