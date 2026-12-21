/// 검증 수준: 통합 시험
// Junction turns in drive_speed without ROS (control/junction_turn.hpp, control/junction_speed.hpp,
// docs/36 P2-4c): the speed cap's profile before and in a junction's span, the wide turn planned once
// per lane or scene version, the fall back to the lane as is while the space it needs is occupied,
// the splice (continuity, the provider's arc length past it), no switching once committed, the lane
// file's revisions extended into a spliced lane, and the file sources. The width per case: every candidate's
// outer excess against the tractor's front corner on the arc, the own lane's path while a car is in the
// adjacent lane, no switch once the path ahead has begun, and kerb_wait_m with turn conflicts. With turn conflicts (docs/43 bundle
// 43-1) on a 3 m lane right turn: a wait for an oncoming car, no wait for a far standing one, blocked by
// one standing in the space, the creep and its confirmation, and three broken creeps as a deadlock.
#include "control/junction_turn.hpp"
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
// points every `spacing` m, offset `lateral` m to the left (as junction_path_test's arc_turn).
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
    bool conflicts=false;
    std::vector<std::string> log;
    Drive(const Points& xy,double width,double start_s,jt::Span span,nlohmann::json scene_json)
        :lane(xy,width),spans{std::move(span)},scene(std::move(scene_json)) {lane.path_id=7;lane.start_s=start_s;lane.revision=1;}
    jt::Frame at(double provider_s,bool cap,bool paths) {
        lane.progress=turns.lane_s(lane,provider_s);lane.tracked=true;
        jt::Inputs in;
        in.t=t;in.speed=speed;in.cap=cap;in.paths=paths;in.actors=&actors;in.stop_s=stop_s;in.conflicts=conflicts;
        in.scene=[this] {return has_scene?jt::Scene{&scene,scene_version}:jt::Scene{};};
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
double max_gap(const LanePath& lane) {
    double gap=0;
    for(size_t i=1;i<lane.points.size();++i) gap=std::max(gap,lane.points[i].s-lane.points[i-1].s);
    return gap;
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

/// @brief 차로와 장면 버전이 바뀔 때만 회전 경로 재계산
TEST(JunctionTurn,PlansOncePerLaneOrSceneVersion) {
    auto d=left_turn();
    // Not before the span is within 100 m of the front bumper (4.66 m ahead of the reference point).
    d.drive(1000,1150-100-4.66-.5);
    EXPECT_EQ(d.turns.plans(),0u);
    EXPECT_FALSE(d.turns.state(uid).known);
    // Then once, however many frames.
    d.drive(1150-100-4.66+.5,1150-60);
    EXPECT_EQ(d.turns.plans(),1u);
    auto st=d.turns.state(uid);
    EXPECT_TRUE(st.planned && st.turn && st.clear);
    EXPECT_EQ(st.candidates,7u);                                      // shifts 0-1.5 m, no delayed turn-in
    EXPECT_TRUE(st.wide);EXPECT_GE(st.shift_m,.5);
    EXPECT_TRUE(d.said("junction "+uid+": wide turn +"));
    EXPECT_TRUE(d.said(" m right, body "));
    EXPECT_TRUE(d.said(" m over the outer lane edge, trailer "));
    // A new scene version: planned again once.
    d.scene_version=2;
    d.drive(1150-60+.25,1150-50);
    EXPECT_EQ(d.turns.plans(),2u);
    // The lane alone again: no plan.
    const auto lane_before=d.lane.points.size();
    d.drive(1150-50+.25,1150-40);
    EXPECT_EQ(d.turns.plans(),2u);
    EXPECT_EQ(d.lane.points.size(),lane_before);                      // the same splice
}

/// @brief 넓은 회전 공간이 점유되면 원래 차로 유지
TEST(JunctionTurn,LaneAsIsWhileTheSpaceIsOccupied) {
    auto d=left_turn();
    d.actors=parked_outside();
    d.drive(1000,1150-60);
    auto st=d.turns.state(uid);
    EXPECT_TRUE(st.planned && st.clear && st.shift_m>0);
    EXPECT_FALSE(st.wide);
    EXPECT_EQ(d.turns.splices(),0u);
    EXPECT_TRUE(d.said("junction "+uid+": lane as is, trailer "));
    EXPECT_TRUE(d.said("over the inner lane edge (the wide turn's space right of the lane is occupied: vehicle "));
    const auto lane_points=d.lane.points.size();
    EXPECT_EQ(lane_points,LanePath(arc_turn(10,1),4.5).points.size()); // the lane as the provider wrote it
    // The cars leave: the wide turn after 1 s free, not before.
    d.actors.clear();
    d.at(1150-59,false,true);
    EXPECT_FALSE(d.turns.state(uid).wide);
    for(int i=0;i<39;++i) d.at(1150-59,false,true);
    EXPECT_FALSE(d.turns.state(uid).wide);                            // 0.8 s (checks every 0.1 s)
    for(int i=0;i<20;++i) d.at(1150-59,false,true);
    EXPECT_TRUE(d.turns.state(uid).wide);
    EXPECT_EQ(d.turns.splices(),1u);
    // A moving car that will be in the space while the truck passes counts too: one coming from behind
    // across the lane line at 15 m/s, 60 m back (the lane's x is the provider's s less 1000).
    d.actors={{200,30,-3.2,0,15,4.5,2}};
    for(int i=0;i<6;++i) d.at(1150-58,false,true);
    EXPECT_FALSE(d.turns.state(uid).wide);
    EXPECT_TRUE(d.said("occupied: vehicle 200 in "));
    // One driving away from the junction does not.
    d.actors={{201,300,-50,-pi/2,15,4.5,2}};
    for(int i=0;i<60;++i) d.at(1150-57,false,true);
    EXPECT_TRUE(d.turns.state(uid).wide);
}

/// @brief 회전 궤적을 이어 붙여도 위치 연속성과 지도 진행거리 유지
TEST(JunctionTurn,SpliceKeepsTheLaneContinuousAndMapsTheProvidersArcLength) {
    auto d=left_turn();
    const LanePath base=d.lane;
    d.drive(1000,1150-60);
    const auto st=d.turns.state(uid);
    ASSERT_TRUE(st.wide);
    EXPECT_EQ(d.turns.splices(),1u);
    const auto& lane=d.lane;
    // Continuous: no step longer than the provider's 1.5 m; the path leaves and rejoins the lane on it.
    EXPECT_LE(max_gap(lane),1.5+1e-6);
    for(const double s:{st.s_from,st.s_to}) {
        const auto p=lane.at(d.turns.lane_s(lane,s)),q=base.at(s-1000);
        EXPECT_LT(std::hypot(p.x-q.x,p.y-q.y),.05)<<s;
    }
    // No kink at the joints: the polygon's heading just before and just after each one.
    for(const double s:{st.s_from,st.s_to}) {
        const double l=d.turns.lane_s(lane,s);
        EXPECT_LT(std::abs(std::remainder(lane.segment_heading(l+.3)-lane.segment_heading(l-.3),2*pi)),.02)<<s;
    }
    // Out in the turn: the shift to the right of the lane.
    const double mid=1150+5*pi/2;
    const auto p=lane.at(d.turns.lane_s(lane,mid));
    EXPECT_GT(base.project(p.x,p.y,mid-1000-20,mid-1000+20).d,st.shift_m*.8);
    EXPECT_LT(base.project(p.x,p.y,mid-1000-20,mid-1000+20).offset,0);
    // The lane is length_delta_m longer; positions past the splice are length_delta_m further on the lane
    // than in the provider's arc length, and name the same point.
    EXPECT_NEAR(lane.points.back().s-base.points.back().s,st.length_delta_m,.05);
    EXPECT_GT(st.length_delta_m,.5);
    for(const double s:{1000.0,1050.0,st.s_from-.1,st.s_to+.1,1300.0,1150+5*pi+140}) {
        const double l=d.turns.lane_s(lane,s);
        EXPECT_NEAR(d.turns.provider_s(lane,l),s,1e-9)<<s;
        const auto a=lane.at(l),b=base.at(s-1000);
        EXPECT_LT(std::hypot(a.x-b.x,a.y-b.y),.01)<<s;
        if(s<st.s_from) EXPECT_NEAR(l,s-1000,1e-9);
        if(s>st.s_to) EXPECT_NEAR(l-(s-1000),lane.points.back().s-base.points.back().s,1e-9);
    }
    // Inside the splice the map is monotonic.
    double last=-1;
    for(double s=st.s_from;s<=st.s_to;s+=.1) {const double l=d.turns.lane_s(lane,s);EXPECT_GE(l,last);last=l;}
    // Another lane object (not this one's): the plain arc length.
    EXPECT_DOUBLE_EQ(d.turns.lane_s(base,1300),300);EXPECT_DOUBLE_EQ(d.turns.provider_s(base,300),1300);
    // The truck's progress is kept through the rebuild.
    EXPECT_NEAR(d.turns.provider_s(lane,lane.progress),1150-60,1e-9);
}

/// @brief 회전 경로를 확정한 뒤 다른 후보로 변경하지 않음
TEST(JunctionTurn,NoSwitchingOnceCommitted) {
    auto d=left_turn();
    d.drive(1000,1150-60);
    auto st=d.turns.state(uid);
    ASSERT_TRUE(st.wide);
    EXPECT_FALSE(st.committed);
    // Up to 3 m before the shift start the choice can change; then it is final.
    d.drive(1150-60,st.s_from-3.1);
    EXPECT_FALSE(d.turns.state(uid).committed);
    d.drive(st.s_from-3,st.s_from-2.5);
    st=d.turns.state(uid);
    EXPECT_TRUE(st.committed && st.wide);
    EXPECT_TRUE(d.said("junction "+uid+": committed to the wide turn +"));
    // The space fills: the wide turn goes on (the ACC and the emergency logic act). A new scene is not
    // planned.
    const auto plans=d.turns.plans();
    d.actors=parked_outside();
    d.scene_version=5;
    d.drive(st.s_from-2.5,st.s_to);
    EXPECT_TRUE(d.turns.state(uid).wide);
    EXPECT_EQ(d.turns.plans(),plans);
    EXPECT_FALSE(d.said("occupied"));
    // Passed: the junction's state goes, its splice stays behind the truck.
    d.drive(st.s_to,st.s_to+20);
    EXPECT_FALSE(d.turns.state(uid).known);
    EXPECT_EQ(d.turns.splices(),1u);
    // Before the commit, a filled space takes the lane back (lane as is, the splice removed).
    auto e=left_turn();
    e.drive(1000,1150-60);
    ASSERT_TRUE(e.turns.state(uid).wide);
    const auto from=e.turns.state(uid).s_from;
    e.actors=parked_outside();
    e.drive(1150-60,from-3.5);
    EXPECT_FALSE(e.turns.state(uid).wide);
    EXPECT_EQ(e.turns.splices(),0u);
    // Committed to the lane as is: the space clears, the lane stays.
    e.drive(from-3.5,from);
    EXPECT_TRUE(e.turns.state(uid).committed);
    e.actors.clear();
    e.drive(from,from+5);
    EXPECT_FALSE(e.turns.state(uid).wide);
    EXPECT_TRUE(e.said("junction "+uid+": committed to the lane as is"));
    // Planned for the first time at the shift start: too late for the wide turn.
    auto late=left_turn();
    late.turns.update(late.lane,{},{});                                // the lane held, no spans yet
    const auto plan_from=from;
    late.at(plan_from-1,false,true);
    EXPECT_FALSE(late.turns.state(uid).wide);
    EXPECT_TRUE(late.said("planned too late"));
}

/// @brief 정지선이 이동 구간에 있거나 공간이 부족할 때 원래 경로 유지
TEST(JunctionTurn,StopLineInsideTheShiftAndNoRoomLeaveTheLaneAsIs) {
    // A stop line where the wide path is well off the lane: the lane as is while it holds.
    auto d=left_turn();
    d.stop_s=1152;
    d.drive(1000,1150-60);
    EXPECT_FALSE(d.turns.state(uid).wide);
    EXPECT_TRUE(d.said("a stop line holds the truck where the wide turn is "));
    d.stop_s=NAN;
    d.drive(1150-60,1150-58);
    EXPECT_TRUE(d.turns.state(uid).wide);
    // The lane's own band only (a scene without lines): no candidate keeps the tractor in with its margin
    // and the least-bad is the lane.
    auto own=left_turn();
    own.scene=scene_with({});
    own.drive(1000,1150-60);
    auto st=own.turns.state(uid);
    EXPECT_TRUE(st.planned && st.turn && !st.clear && !st.wide);
    EXPECT_TRUE(own.said("no path keeps the tractor inside the junction's lanes"));
    // No scene file at all: the same, and said.
    auto none=left_turn();
    none.has_scene=false;
    none.drive(1000,1150-60);
    EXPECT_FALSE(none.turns.state(uid).wide);
    EXPECT_TRUE(none.said("(no scene file: the lane's own band only)"));
    // A 3 m lane: shifts up to 0.75 * 3 - 1 = 1.25 m (the provider's follow restarts 2.25 m off the lane).
    auto narrow=left_turn(3.0);
    narrow.scene=scene_with({arc_turn(10,1,-3)});
    narrow.drive(1000,1150-60);
    EXPECT_EQ(narrow.turns.state(uid).candidates,6u);
    EXPECT_LE(narrow.turns.state(uid).shift_m,1.25);
    // Junction paths off: an uncommitted wide turn is taken out.
    auto off=left_turn();
    off.drive(1000,1150-60);
    ASSERT_EQ(off.turns.splices(),1u);
    off.at(1150-59,false,false);
    EXPECT_EQ(off.turns.splices(),0u);
    EXPECT_EQ(off.lane.points.size(),LanePath(arc_turn(10,1),4.5).points.size());
}

/// @brief 차로 교체 시 이전 회전 계획의 유효성 판단
TEST(JunctionTurn,ReplacedLanes) {
    auto d=left_turn();
    d.drive(1000,1150-60);
    const auto st=d.turns.state(uid);
    ASSERT_TRUE(st.wide);
    // The same path read again from its file (find_lane): the splice is put back on it.
    LanePath again(arc_turn(10,1),4.5);again.path_id=7;again.start_s=1000;again.revision=1;
    again.track(1150-60-1000,0);
    const auto spliced_points=d.lane.points.size();
    d.lane=again;
    d.at(1150-59,false,true);
    EXPECT_EQ(d.turns.splices(),1u);
    EXPECT_EQ(d.lane.points.size(),spliced_points);
    EXPECT_NEAR(d.turns.provider_s(d.lane,d.lane.progress),1150-59,1e-6);
    // Committed and in the turn, then a lane of another path: the splice and the choices go, said.
    d.drive(1150-59,st.s_from+5);
    ASSERT_TRUE(d.turns.state(uid).committed);
    LanePath other(arc_turn(10,1),4.5);other.path_id=8;other.start_s=1000;
    d.lane=other;
    d.at(st.s_from+6,false,true);
    EXPECT_EQ(d.turns.splices(),0u);
    EXPECT_TRUE(d.said("junction "+uid+": the lane was replaced during the wide turn; following the new lane as is"));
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
                         {"end_reason",end_reason},
                         {"events",nlohmann::json::array({{{"type","junction"},{"s",1150},{"s_end",1150+5*pi},{"prefab",uid},{"turn_deg",90}},
                                                          {{"type","speed_limit"},{"s",1100},{"limit_mps",13.9}}})}};
    for(const auto& p:xy) data["points"].push_back({p[0],p[1]});
    std::ofstream(file,std::ios::trunc)<<data.dump();
}
} // namespace

/// @brief 새 차로 구간을 기존 회전 궤적에 연결
TEST(JunctionTurn,NewerRevisionsAreExtendedIntoTheSplicedLane) {
    Dir dir("extend");
    const auto file=dir.file("follow.json");
    auto xy=arc_turn(10,1,0,150,100);
    write_lane(file,xy,1);
    auto d=left_turn();
    d.lane=LanePath(file);
    d.drive(1000,1150-60);
    ASSERT_TRUE(d.turns.state(uid).wide);
    const auto points=d.lane.points.size();const auto progress=d.lane.progress;
    // The provider's next revision: 60 m more.
    auto longer=arc_turn(10,1,0,150,160);
    write_lane(file,longer,2);
    const auto added=d.turns.extend(d.lane,file);
    EXPECT_EQ(added,longer.size()-xy.size());
    EXPECT_EQ(d.lane.points.size(),points+added);
    EXPECT_EQ(d.lane.revision,2);
    EXPECT_EQ(d.lane.progress,progress);
    EXPECT_DOUBLE_EQ(d.lane.points.back().x,longer.back()[0]);EXPECT_DOUBLE_EQ(d.lane.points.back().y,longer.back()[1]);
    EXPECT_EQ(d.turns.splices(),1u);
    // The same revision again: nothing; the lane revision changed: planned once more (not committed yet).
    EXPECT_EQ(d.turns.extend(d.lane,file),0u);
    const auto plans=d.turns.plans();
    d.drive(1150-59.75,1150-58);
    EXPECT_EQ(d.turns.plans(),plans+1);
    EXPECT_TRUE(d.turns.state(uid).wide);
    // A file of another path does not continue this one: the caller reads the lane anew.
    write_lane(file,longer,3,8);
    EXPECT_THROW(d.turns.extend(d.lane,file),std::runtime_error);
    // Without a splice it is LanePath::extend.
    write_lane(file,xy,1);
    LanePath plain(file);
    write_lane(file,longer,2);
    jt::Turns idle;
    EXPECT_EQ(idle.extend(plain,file),longer.size()-xy.size());
}

// P1-16: the lane file's end_reason survives the Turns object's rebuild of the lane (each revision after the
// first with the junction speed cap or wide turns on) and the extension of a spliced lane: the fifth drive's
// route end arrival never matched (revision 5 of a lane ending route_end read as no end reason).
/// @brief 차로 갱신 후에도 종점 사유 유지
TEST(JunctionTurn,TheLaneEndReasonSurvivesRevisions) {
    Dir dir("end_reason");
    const auto file=dir.file("follow.json");
    // The cap alone (no splice): revision 1 continues, revision 2 ends at the route's end.
    auto xy=arc_turn(10,1,0,150,100);
    write_lane(file,xy,1);
    auto d=left_turn();
    d.lane=LanePath(file);
    EXPECT_EQ(d.lane.end_reason,"distance_limit");
    d.at(1000,true,false);d.at(1001,true,false);
    write_lane(file,arc_turn(10,1,0,150,160),2,7,"route_end");
    ASSERT_GT(d.turns.extend(d.lane,file),0u);
    EXPECT_EQ(d.lane.end_reason,"route_end");
    d.at(1002,true,false);                        // the lane changed: the Turns object rebuilds it
    EXPECT_EQ(d.lane.revision,2);EXPECT_EQ(d.lane.end_reason,"route_end");
    // A spliced lane (a wide turn in use): the extension through the unspliced copy carries it too.
    write_lane(file,xy,1);
    auto w=left_turn();
    w.lane=LanePath(file);
    w.drive(1000,1150-60);
    ASSERT_TRUE(w.turns.state(uid).wide);ASSERT_EQ(w.turns.splices(),1u);
    EXPECT_EQ(w.lane.end_reason,"distance_limit");
    write_lane(file,arc_turn(10,1,0,150,160),2,7,"site_entry");
    ASSERT_GT(w.turns.extend(w.lane,file),0u);
    EXPECT_EQ(w.lane.end_reason,"site_entry");
    w.drive(1150-59.75,1150-58);
    EXPECT_EQ(w.lane.end_reason,"site_entry");EXPECT_EQ(w.lane.revision,2);
}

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

/// @brief 회전 공간을 점유한 차량과 통과 예상 시간 계산
TEST(JunctionTurn,OccupantAndPassingTime) {
    const LanePath lane(arc_turn(10,1),4.5);
    // The area right of the lane from s 150 to 166, out to 4 m.
    const std::vector<jt::Area> areas{{150,166,-1,4}};
    // A car crossing from the right at 5 m/s, about 10 m from the area's outer edge: in it after about 2 s.
    const std::vector<TrafficObject> crossing{{1,158,-14,pi/2,5,4.5,2}};
    const auto o=jt::occupant(lane,areas,crossing,5,0,NAN,NAN);
    ASSERT_TRUE(o);
    EXPECT_EQ(o->id,1u);EXPECT_GT(o->t,1);EXPECT_LT(o->t,3);
    EXPECT_FALSE(jt::occupant(lane,areas,crossing,o->t-.3,0,NAN,NAN)); // after the window
    // Going away, on the left side, or on another level: none.
    EXPECT_FALSE(jt::occupant(lane,areas,{{2,158,-14,-pi/2,5,4.5,2}},5,0,NAN,NAN));
    EXPECT_FALSE(jt::occupant(lane,areas,{{3,158,5,0,0,4.5,2}},5,0,NAN,NAN));
    EXPECT_FALSE(jt::occupant(lane,areas,{{4,158,-3,0,0,4.5,2,9,3}},5,0,0,0));
    EXPECT_TRUE(jt::occupant(lane,areas,{{5,158,-3,0,0,4.5,2,1.5,3}},5,0,0,0));
    // An AI trailer moves at its tractor's speed.
    const std::vector<TrafficObject> combination{{6,158,-40,pi/2,6,6,2.5},{7,158,-50,pi/2,0,13.6,2.5,NAN,NAN,6}};
    const auto c=jt::occupant(lane,areas,combination,30,0,NAN,NAN);
    ASSERT_TRUE(c);EXPECT_EQ(c->id,6u);
    // Passing time: 10 m from standstill at the 2 m/s cap; a faster truck slows to it on 0.45 m/s^2.
    EXPECT_NEAR(jt::passing_time(10,0,2,0,.45),5,1e-9);
    EXPECT_LT(jt::passing_time(100,14,3,80,.45),100/3.0);
    EXPECT_GT(jt::passing_time(100,14,3,80,.45),20/3.0+80/14.0);
    EXPECT_EQ(jt::passing_time(-1,5,3,0,.45),0);
}

// ---------------------------------------------------------------- the width chosen per case

namespace {
// The tractor (drive axle on a circle of radius R + h about the turn centre, the reference rig's 4.658 m
// front overhang and 1.25 m half width) puts its outer front corner at sqrt((R + h + 1.25)^2 + 4.658^2)
// from the centre; the lane's outer edge is R + w / 2 from it.
double hand_outer_excess(double r,double h,double w) {return std::hypot(r+h+1.25,4.658)-(r+w/2);}
// Standing cars in the middle of a 3.5 m lane beside the outer edge of left_turn's lane, 6 m apart from
// 30 m before the turn to 20 m after it (s on the lane's straight-arc-straight shape).
std::vector<TrafficObject> adjacent_lane_cars(double width,double r=10) {
    std::vector<TrafficObject> out;
    const auto line=arc_turn(r,1,-(width/2+1.75),150,150,1);
    uint64_t id=300;
    for(size_t i=6;i<line.size();i+=6) {
        const double s=double(i);
        if(s<120 || s>150+r*pi/2+20) continue;
        const double yaw=std::atan2(line[i][1]-line[i-1][1],line[i][0]-line[i-1][0]);
        out.push_back({id++,line[i][0],line[i][1],yaw,0,4.5,2});
    }
    return out;
}
} // namespace

/// @brief 원호 바깥쪽으로 벗어나는 트랙터 앞 모서리의 거리 계산
TEST(JunctionWidth,OuterExcessIsTheTractorsFrontCornerOnTheArc) {
    // Every candidate's outer excess (the side opposite the turn: right of a left turn) against the hand
    // geometry; the polygon of 1.5 m chords sits up to 1.5^2 / (8 R) = 0.03 m inside the circle.
    for(const double w:{4.5,5.0}) {
        auto d=left_turn(w);
        d.drive(1000,1150-60);
        const auto* p=d.turns.plan_of(uid);
        ASSERT_NE(p,nullptr);ASSERT_EQ(p->side,1);ASSERT_EQ(p->candidates.size(),7u);
        for(const auto& c:p->candidates) EXPECT_NEAR(c.excess(-1),hand_outer_excess(10,c.shift_m,w),.06)<<"w "<<w<<" shift "<<c.shift_m;
    }
    // The values the next tests rely on: 5 m lane, shift 0.25: -0.09 m (inside); 1.25: 0.84; 1.5: 1.07.
    EXPECT_NEAR(hand_outer_excess(10,.25,5),-.092,.001);
    EXPECT_NEAR(hand_outer_excess(10,1.25,5),.840,.001);
    EXPECT_NEAR(hand_outer_excess(10,1.5,5),1.074,.001);
}

/// @brief 옆 차로 차량 때문에 넓은 회전을 포기하고 차로 안에서 회전
TEST(JunctionWidth,ACarInTheAdjacentLaneKeepsTheTurnInTheOwnLane) {
    // 5 m lane, R 10 left turn, the adjacent lane's cars 4.25 m right of the centre line (their inner side
    // 3.25 m out, 0.75 m beyond the lane edge).
    auto d=left_turn(5.0);
    d.actors=adjacent_lane_cars(5.0);
    d.drive(1000,1150-60);
    const auto* p=d.turns.plan_of(uid);
    ASSERT_NE(p,nullptr);
    auto st=d.turns.state(uid);
    // The own lane's widest path: shift 0.25 (hand: corner 0.09 m inside the edge; 0.5 m would be 0.14 m
    // out), clear of the cars by about 0.8 m.
    ASSERT_TRUE(st.wide);
    EXPECT_DOUBLE_EQ(st.shift_m,.25);
    EXPECT_LE(p->best().excess(-1),.1);
    EXPECT_TRUE(d.said("junction "+uid+": own lane +0.25 m right, body 0.00 m over the outer lane edge"));
    EXPECT_TRUE(d.said("the wide turn's space right of the lane is occupied: vehicle 3"));
    // The cars gone: after free_hold_s the wide path, at most 1 m over the outer edge (hand: 1.25 m gives
    // 0.84 m, 1.5 m would give 1.07 m).
    d.actors.clear();
    for(int i=0;i<60;++i) d.at(1150-59,false,true);
    st=d.turns.state(uid);
    ASSERT_TRUE(st.wide);
    EXPECT_GT(st.shift_m,.25);EXPECT_LE(st.shift_m,1.25);
    EXPECT_LE(d.turns.plan_of(uid)->best().excess(-1),1.0);
    EXPECT_NEAR(d.turns.plan_of(uid)->best().excess(-1),hand_outer_excess(10,st.shift_m,5),.06);
    // A car coming from behind in the adjacent lane at 15 m/s, 60 m back, is in the space while the truck
    // passes: the own lane's path again.
    d.actors={{400,1150-60-1000-60,-(2.5+1.75),0,15,4.5,2}};
    for(int i=0;i<6;++i) d.at(1150-58,false,true);
    EXPECT_DOUBLE_EQ(d.turns.state(uid).shift_m,.25);
    EXPECT_TRUE(d.said("occupied: vehicle 400 in "));
}

/// @brief 이미 시작된 전방 회전 경로를 중간에 교체하지 않음
TEST(JunctionWidth,NoSwitchOnceThePathAheadHasBegun) {
    // The own lane's path while the cars stand; they leave once the truck is within 3 m of the wide path's
    // start but still before the own path's: the truck keeps the own path (the wide one would begin
    // behind or under it) and commits to it 3 m before its start.
    auto d=left_turn(5.0);
    d.actors=adjacent_lane_cars(5.0);
    d.drive(1000,1150-60);
    const auto* p=d.turns.plan_of(uid);
    ASSERT_NE(p,nullptr);
    ASSERT_DOUBLE_EQ(d.turns.state(uid).shift_m,.25);
    // Candidates' s_from are on the stretch given to the plan; the state's is the provider's.
    const double offset=d.turns.state(uid).s_from-p->best().s_from;
    double wide_from=NAN,own_from=NAN;
    for(const auto& c:p->candidates) {
        if(c.shift_m==1.25) wide_from=c.s_from+offset;
        if(c.shift_m==.25) own_from=c.s_from+offset;
    }
    ASSERT_LT(wide_from+1,own_from);                                  // the wider shift's ramp starts earlier
    d.drive(1150-60,wide_from-2.5);
    d.actors.clear();
    for(int i=0;i<100;++i) d.at(wide_from-2.5,false,true);              // 2 s, past free_hold_s
    auto st=d.turns.state(uid);
    EXPECT_TRUE(st.wide);EXPECT_DOUBLE_EQ(st.shift_m,.25);EXPECT_FALSE(st.committed);
    d.drive(wide_from-2.25,own_from-3.25);
    st=d.turns.state(uid);
    EXPECT_TRUE(st.wide);EXPECT_DOUBLE_EQ(st.shift_m,.25);EXPECT_FALSE(st.committed);
    d.drive(own_from-3,own_from+5);
    st=d.turns.state(uid);
    EXPECT_TRUE(st.committed);EXPECT_DOUBLE_EQ(st.shift_m,.25);
    EXPECT_TRUE(d.said("junction "+uid+": committed to the wide turn +0.25 m right"));
    // The cars gone well before the wide path's start: the switch to it is taken.
    auto e=left_turn(5.0);
    e.actors=adjacent_lane_cars(5.0);
    e.drive(1000,1150-60);
    e.actors.clear();
    e.drive(1150-60,wide_from-4);
    EXPECT_GT(e.turns.state(uid).shift_m,.25);
}

/// @brief 연석 침범이 예상되면 무리한 차로 내 회전 대신 대기
TEST(JunctionWidth,WithTurnConflictsAnOwnLanePathOverTheKerbWaitsInstead) {
    // The scene has nothing inside the turn, so the own lane's smaller shift leaves the trailer farther over
    // the inner kerb than the wide one. kerb_wait_m decides between the own lane's path and the wide one
    // timed by the C9 decision. The car in the adjacent lane moves (15 m/s from 60 m behind the truck):
    // standing ones rule the wide candidates out in the plan already (stage 1).
    for(const double kerb:{0.0,100.0}) {
        auto d=left_turn(5.0);
        jt::Settings s;s.kerb_wait_m=kerb;
        d.turns=jt::Turns(s);d.conflicts=true;
        d.drive(1000,1150-62);
        d.actors={{400,1150-62-1000-60,-(2.5+1.75),0,15,4.5,2}};
        d.drive(1150-61.75,1150-60);
        const auto* p=d.turns.plan_of(uid);
        ASSERT_NE(p,nullptr);
        const auto st=d.turns.state(uid);
        ASSERT_TRUE(st.wide);
        if(kerb==0) {
            EXPECT_GT(st.shift_m,.25)<<kerb;
            EXPECT_TRUE(d.said("the turn waits for the space"));
        } else {
            EXPECT_DOUBLE_EQ(st.shift_m,.25);
            EXPECT_LE(p->best().excess(-1),.1);
        }
    }
}

// ---------------------------------------------------------------- turn conflicts (docs/43 bundle 43-1)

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
    jt::Frame f;
    std::string trace;   // plan changes, for failure messages
    explicit ConflictDrive(Drive drive):d(std::move(drive)) {}
    void step(double dt=.1) {
        d.lane.progress=d.turns.lane_s(d.lane,s);d.lane.tracked=true;
        jt::Inputs in;
        in.t=d.t;in.front_m=front_m;in.speed=v;in.accel=0;in.cap=true;in.paths=paths;in.conflicts=true;in.actors=&d.actors;in.set_speed=v_set;
        in.stop_s=stop_s;
        in.scene=[this] {return d.has_scene?jt::Scene{&d.scene,d.scene_version}:jt::Scene{};};
        in.predictor=predictor;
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

/// @brief 상대가 계속 멈춰 있으면 서행 후 통과
TEST(TurnConflicts,CreepsThenGoesWhenTheOtherStaysStanding) {
    ConflictDrive c(right_turn());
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

// 43-1b: standing at the space's edge (no room to creep before it), with only the waited-for car's cells in the
// way, the truck creeps on into the space; the car stays, the truck turns (it waited for ever before).
/// @brief 회전 공간 가장자리에서 서행 진입
TEST(TurnConflicts,CreepsIntoTheSpaceFromItsEdge) {
    ConflictDrive c(right_turn());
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
    ConflictDrive c(right_turn());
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

// 43-1b: the last metres to a Wait's line go with CrawlSpeed (Frame::creep, its cap at least the creep's speed), so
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

// 43-1b: a car standing near the truck's swing but clear of it (only the prediction's growth meets the path)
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

// 43-1b: drive_speed's turn_predictor (Inputs::predictor) chooses the prediction; empty, the Settings'.
/// @brief 예측 입력에 따라 회전 판단이 달라지는지 확인
TEST(TurnConflicts,ThePredictorIsAnInput) {
    for(const std::string predictor:{"","line"}) {
        ConflictDrive c(right_turn());
        c.predictor=predictor;
        c.d.actors={vehicle(4711,150+8+42,3,pi,8)};
        c.s=1120;c.v=3;
        c.step();
        ASSERT_TRUE(c.f.prediction.is_object())<<predictor;
        EXPECT_EQ(c.f.prediction.value("predictor",""),predictor.empty()?"velocity":predictor);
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
