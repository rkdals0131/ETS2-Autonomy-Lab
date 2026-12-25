/// 검증 수준: 통합 시험
// Zone detour: the local obstacle map, the lane sweep and the zone planner on real lane geometry.
// Obstacles reach the planner only through occupancy frames (cells a polygon overlaps are 100, as a
// LiDAR return anywhere in a cell marks it, or the occupancy's grids from LiDAR-like returns), and every
// plan is checked here with separate geometry: the rig's rectangles from the trajectory's base_link
// points, the trailer re-integrated as a tractrix of the kingpin, and convex-polygon distances to the
// obstacle polygons the scenario placed.
#include "control/stop_point.hpp"
#include "control/yard_follow.hpp"
#include "perception/local_map.hpp"
#include "perception/occupancy.hpp"
#include "planning/zone_detour.hpp"
#include "planning/zone_planner.hpp"

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <numbers>
#include <string>
#include <vector>

namespace {

using Xy=std::array<double,2>;
using Poly=std::vector<Xy>;
constexpr double kPi=std::numbers::pi;

// ---- separate geometry

double cross(const Xy& o,const Xy& a,const Xy& b) {return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0]);}
double point_segment(const Xy& p,const Xy& a,const Xy& b) {
    const double dx=b[0]-a[0],dy=b[1]-a[1],l2=dx*dx+dy*dy;
    const double t=l2>0?std::clamp(((p[0]-a[0])*dx+(p[1]-a[1])*dy)/l2,0.0,1.0):0;
    return std::hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy);
}
bool segments_cross(const Xy& a,const Xy& b,const Xy& c,const Xy& d) {
    const double d1=cross(c,d,a),d2=cross(c,d,b),d3=cross(a,b,c),d4=cross(a,b,d);
    return ((d1>0)!=(d2>0)) && ((d3>0)!=(d4>0));
}
bool inside(const Xy& p,const Poly& q) {
    bool in=false;
    for(std::size_t i=0,j=q.size()-1;i<q.size();j=i++)
        if((q[i][1]>p[1])!=(q[j][1]>p[1]) && p[0]<(q[j][0]-q[i][0])*(p[1]-q[i][1])/(q[j][1]-q[i][1])+q[i][0]) in=!in;
    return in;
}
// Distance between two simple polygons; negative (-1) when they overlap.
double polygon_distance(const Poly& a,const Poly& b) {
    for(std::size_t i=0;i<a.size();++i) for(std::size_t j=0;j<b.size();++j)
        if(segments_cross(a[i],a[(i+1)%a.size()],b[j],b[(j+1)%b.size()])) return -1;
    if(inside(a[0],b) || inside(b[0],a)) return -1;
    double d=1e300;
    for(std::size_t i=0;i<a.size();++i) for(const auto& p:b) d=std::min(d,point_segment(p,a[i],a[(i+1)%a.size()]));
    for(std::size_t j=0;j<b.size();++j) for(const auto& p:a) d=std::min(d,point_segment(p,b[j],b[(j+1)%b.size()]));
    return d;
}
Poly rect(double x,double y,double yaw,double ahead,double behind,double half) {
    const double c=std::cos(yaw),s=std::sin(yaw);
    Poly out;
    for(const auto& [u,v]:std::array<Xy,4>{{{ahead,half},{-behind,half},{-behind,-half},{ahead,-half}}}) out.push_back({x+u*c-v*s,y+u*s+v*c});
    return out;
}

// The rig along a base_link path: tractor rectangles, and the trailer kept as the tractrix of the fifth
// wheel (its axle point stays at L2 behind the kingpin and moves only along the trailer's axis).
struct RigTrace {std::vector<Poly> bodies;std::vector<double> hitch;};
RigTrace trace_rig(const std::vector<std::array<double,3>>& base,double hitch0,bool trailer,const control::RigModel& m) {
    RigTrace out;
    const double fw=m.rear_point_behind_base_m+m.hitch_offset_m,L2=m.trailer_wheelbase_m;
    Xy axle{};
    for(std::size_t k=0;k<base.size();++k) {
        const auto [x,y,yaw]=base[k];
        out.bodies.push_back(rect(x,y,yaw,m.front_m,m.rear_m,m.half_width_m));
        if(!trailer) continue;
        const Xy kp{x-fw*std::cos(yaw),y-fw*std::sin(yaw)};
        if(k==0) {const double ty=yaw-hitch0;axle={kp[0]-L2*std::cos(ty),kp[1]-L2*std::sin(ty)};}
        else {
            const double dx=kp[0]-axle[0],dy=kp[1]-axle[1],l=std::hypot(dx,dy);
            axle={kp[0]-L2*dx/l,kp[1]-L2*dy/l};
        }
        const double ty=std::atan2(kp[1]-axle[1],kp[0]-axle[0]);
        out.hitch.push_back(std::remainder(yaw-ty,2*kPi));
        out.bodies.push_back(rect(kp[0],kp[1],ty,m.trailer_front_m,m.trailer_rear_m,m.trailer_half_width_m));
    }
    return out;
}
double clearance(const RigTrace& t,const std::vector<Poly>& obstacles) {
    double d=1e300;
    for(const auto& b:t.bodies) for(const auto& o:obstacles) d=std::min(d,polygon_distance(b,o));
    return d;
}
std::vector<std::array<double,3>> base_path(const control::Trajectory& t) {
    std::vector<std::array<double,3>> out;
    for(const auto& p:t.points) out.push_back({p.x_m,p.y_m,p.yaw_rad});
    return out;
}

// ---- the real lane

struct Lane {std::vector<Xy> pts;std::vector<double> s;};
Lane toll_lane() {
    std::ifstream in(std::string(ETS2_TEST_DATA)+"/drive-20261207-toll-not-in-game.json");
    const auto j=nlohmann::json::parse(in);
    Lane l;
    double s=j["lane"]["start_s"].get<double>();
    for(const auto& p:j["lane"]["points"]) {
        const Xy q{p[0].get<double>(),p[1].get<double>()};
        if(!l.pts.empty()) s+=std::hypot(q[0]-l.pts.back()[0],q[1]-l.pts.back()[1]);
        l.pts.push_back(q);l.s.push_back(s);
    }
    return l;
}
// A point at lane s, lateral offset (left +) and the lane heading there.
struct Frame {double x,y,h;};
Frame lane_frame(const planning::ZoneLane& lane,double s,double lateral=0) {
    const auto p=lane.at(s);
    return {p.x-lateral*std::sin(p.heading),p.y+lateral*std::cos(p.heading),p.heading};
}
// A box along the lane: from s0 to s1, lateral lo..hi (left +), straight along the heading at the middle.
Poly lane_box(const planning::ZoneLane& lane,double s0,double s1,double lo,double hi) {
    const auto f=lane_frame(lane,(s0+s1)/2,(lo+hi)/2);
    return rect(f.x,f.y,f.h,(s1-s0)/2,(s1-s0)/2,(hi-lo)/2);
}

// ---- occupancy frames as the occupancy node publishes them (ego-aligned, 20 m behind, 100 m ahead,
// 20 m each side, 0.5 m cells unless given): 100 where a polygon overlaps the cell, else 0.
struct Grid {perception::GridFrame f;std::vector<std::int8_t> cells;};
Grid occupancy(double ex,double ey,double eyaw,const std::vector<Poly>& obstacles,double cell=.5) {
    Grid g;auto& f=g.f;
    f.cell=cell;f.nx=int(std::lround(120/cell));f.ny=int(std::lround(40/cell));f.yaw=eyaw;f.ego_x=ex;f.ego_y=ey;
    const double c=std::cos(eyaw),s=std::sin(eyaw);
    f.origin_x=ex+(-20)*c-(-20)*s;f.origin_y=ey+(-20)*s+(-20)*c;
    g.cells.assign(std::size_t(f.nx*f.ny),perception::kCellRoad);
    for(int j=0;j<f.ny;++j) for(int i=0;i<f.nx;++i) {
        const double u=(i+.5)*f.cell,w=(j+.5)*f.cell;
        const Poly sq=rect(f.origin_x+u*c-w*s,f.origin_y+u*s+w*c,eyaw,cell/2,cell/2,cell/2);
        for(const auto& o:obstacles) if(polygon_distance(sq,o)<0) {g.cells[std::size_t(j*f.nx+i)]=perception::kCellObstacle;break;}
    }
    f.cells=g.cells;
    return g;
}
void observe(perception::LocalObstacleMap& map,const Frame& ego,const std::vector<Poly>& obstacles,double t0,int frames=3,double cell=.5) {
    const auto g=occupancy(ego.x,ego.y,ego.h,obstacles,cell);
    for(int k=0;k<frames;++k) map.integrate(g.f,t0+.1*k);
}

planning::YardStart start_on(const planning::ZoneLane& lane,double s) {
    const auto f=lane_frame(lane,s);
    return {f.x,f.y,f.h,0,0};
}

void print_plan(const char* name,const planning::ZoneResult& r) {
    std::printf("%s: world %.1f ms, sweep %.1f ms (contact P s %.1f..%.1f), plan %s in %.0f ms, %d expansions, %d closed-loop tries, shifted lane %.2f m, %.1f m, max lateral %.2f m%s%s\n",
                name,r.world_ms,r.sweep_ms,r.sweep.first_s,r.sweep.last_s,r.plan.ok?"ok":"failed",r.plan.ms,r.plan.expansions,r.plan.rejoin_tries,r.plan.offset_m,r.plan.length_m,
                r.plan.max_lateral_m,r.plan.ok?"":": ",r.plan.why.c_str());
}

}  // namespace

// Evidence rules, values by hand: hit 1, miss 0.5, decay exp(-dt / 30 s), obstacle at 1.5.
/// @brief 장애물 관측과 통과 증거에 따른 점유 상태 갱신
TEST(LocalObstacleMap,EvidenceRules) {
    perception::LocalObstacleMap map;
    std::vector<std::int8_t> cells(4*4,perception::kCellUnknown);
    perception::GridFrame f;f.nx=4;f.ny=4;f.cell=.5;f.origin_x=10;f.origin_y=20;f.yaw=0;f.cells=cells;
    cells[1*4+2]=perception::kCellObstacle;   // square x 11..11.5, y 20.5..21
    cells[3*4+0]=perception::kCellRoad;       // x 10..10.5, y 21.5..22
    cells[0*4+0]=perception::kCellExplained;  // x 10..10.5, y 20..20.5
    map.integrate(f,0);
    EXPECT_NEAR(map.evidence(11.1,20.6,0),1.0,1e-6);
    EXPECT_NEAR(map.evidence(11.4,20.9,0),1.0,1e-6);   // the same frame cell, another 0.25 m world cell
    EXPECT_FALSE(map.obstacle(11.1,20.6,0));
    EXPECT_NEAR(map.evidence(10.2,21.7,0),-.5,1e-6);
    EXPECT_TRUE(map.seen(10.2,21.7));
    EXPECT_FALSE(map.seen(10.2,20.2));
    EXPECT_EQ(map.evidence(10.2,20.2,0),0);
    map.integrate(f,.1);
    EXPECT_NEAR(map.evidence(11.1,20.6,.1),std::exp(-.1/30)+1,1e-5);
    EXPECT_TRUE(map.obstacle(11.1,20.6,.1));
    EXPECT_NEAR(map.evidence(11.1,20.6,30.1),(std::exp(-.1/30)+1)*std::exp(-1.0),1e-5);
    EXPECT_FALSE(map.obstacle(11.1,20.6,30.1));
    EXPECT_FALSE(map.obstacle(11.6,20.6,.1));
    // Road seen afterwards clears it: 2 - 0.5 per frame.
    std::vector<std::int8_t> road(4*4,perception::kCellRoad);f.cells=road;
    map.integrate(f,.2);map.integrate(f,.3);
    EXPECT_LT(map.evidence(11.1,20.6,.3),1.5);
    // A rotated frame: its 0.5 m cell covers the world cells around its centre, not only the one under it.
    perception::LocalObstacleMap rot;
    std::vector<std::int8_t> one(1,perception::kCellObstacle);
    perception::GridFrame g;g.nx=1;g.ny=1;g.cell=.5;g.origin_x=0;g.origin_y=0;g.yaw=kPi/6;g.cells=one;
    rot.integrate(g,0);rot.integrate(g,.1);
    const double c=std::cos(kPi/6),s=std::sin(kPi/6);
    for(const auto& [u,w]:std::array<Xy,4>{{{.1,.1},{.4,.1},{.1,.4},{.4,.4}}}) EXPECT_TRUE(rot.obstacle(u*c-w*s,u*s+w*c,.1)) << u << "," << w;
    EXPECT_FALSE(rot.obstacle(-.6,-.6,.1));
}

// A world-aligned frame of the map's own 0.25 m cells at the toll lane's coordinates (origin -20108.25,
// 8976.5, both multiples of 0.25): each frame cell is one world cell, none spreads into a neighbour.
/// @brief 세계 좌표 기준의 격자 이동 시 같은 위치의 셀 유지
TEST(LocalObstacleMap,WorldAlignedFrameMapsCellOntoCell) {
    perception::LocalObstacleMap map;
    std::vector<std::int8_t> cells(3*2,perception::kCellRoad);
    cells[0]=perception::kCellObstacle;        // x -20108.25..-20108.0, y 8976.5..8976.75
    cells[1*3+2]=perception::kCellObstacle;    // x -20107.75..-20107.5, y 8976.75..8977.0
    perception::GridFrame f;f.nx=3;f.ny=2;f.cell=.25;f.origin_x=-20108.25;f.origin_y=8976.5;f.yaw=0;f.cells=cells;
    f.ego_x=f.origin_x;f.ego_y=f.origin_y;
    map.integrate(f,0);map.integrate(f,.1);
    EXPECT_EQ(map.size(),6u);
    EXPECT_TRUE(map.obstacle(-20108.24,8976.51,.1));
    EXPECT_TRUE(map.obstacle(-20108.01,8976.74,.1));
    EXPECT_TRUE(map.obstacle(-20107.74,8976.76,.1));
    // Their neighbours inside the frame: road twice, -0.5 exp(-0.1 / 30) - 0.5.
    EXPECT_NEAR(map.evidence(-20107.99,8976.51,.1),-.5*std::exp(-.1/30)-.5,1e-5);
    EXPECT_NEAR(map.evidence(-20108.24,8976.76,.1),-.5*std::exp(-.1/30)-.5,1e-5);
    EXPECT_TRUE(map.seen(-20107.76,8976.74));
    // Outside the frame: nothing.
    EXPECT_FALSE(map.seen(-20108.26,8976.6));
    EXPECT_FALSE(map.seen(-20108.1,8977.01));
}

// A bollard on the inside of the real toll lane's right turn (s 589-618, about 14 m radius, then 29 m):
// steady off-tracking at R 14 m puts the trailer's no-slip point on sqrt(14.01^2 - 7.94^2) = 11.5 m, its
// inner side 10.3 m from the centre, 3.7 m inside the lane; the tractor's inner side stays 1.25 m inside.
// A 0.4 m bollard 2.5 m right of the lane is clear of the tractor alone by about 1 m and inside the
// trailer's sweep.
/// @brief 요금소 회전 중 트레일러만 닿는 말뚝을 피해 경로 생성
/// [우회 계획](../src/planning/zone_planner.cpp)과 [Hybrid A*](../src/planning/hybrid_search.hpp)
TEST(ZonePlanner,BollardTheTrailerClipsInTheTollTurn) {
    const auto l=toll_lane();
    const planning::ZoneLane lane(l.pts,l.s.front());
    const control::RigModel model;
    const auto b=lane_frame(lane,600,-2.5);
    const std::vector<Poly> bollard{rect(b.x,b.y,b.h,.2,.2,.2)};
    perception::LocalObstacleMap map;
    observe(map,lane_frame(lane,570),bollard,0);
    planning::ZoneRequest r;
    r.t_s=.2;r.lane=l.pts;r.lane_s0=l.s.front();r.map=map;r.start=start_on(lane,570);r.model=model;r.plan=true;r.id=7;
    // The tractor alone passes.
    r.trailer=false;
    const auto alone=planning::run_zone_request(r);
    EXPECT_FALSE(alone.sweep.hit);
    r.trailer=true;
    const auto res=planning::run_zone_request(r);
    print_plan("bollard",res);
    ASSERT_TRUE(res.sweep.hit);
    EXPECT_GT(res.sweep.first_s,590);EXPECT_LT(res.sweep.first_s,615);
    ASSERT_TRUE(res.plan.ok) << res.plan.why;
    EXPECT_TRUE(control::validate(res.plan.trajectory).empty()) << control::validate(res.plan.trajectory);
    const auto tr=trace_rig(base_path(res.plan.trajectory),0,true,model);
    const double d=clearance(tr,bollard);
    std::printf("bollard: closest body to the bollard %.2f m\n",d);
    EXPECT_GT(d,.1);
    // The planner's hitch agrees with the tractrix.
    double worst=0;
    for(std::size_t k=0;k<tr.hitch.size();++k) worst=std::max(worst,std::abs(std::remainder(tr.hitch[k]-res.plan.trajectory.points[k].hitch_rad,2*kPi)));
    EXPECT_LT(worst,1.5*kPi/180);
    // It ends on the lane, straight.
    const auto& e=res.plan.trajectory.points.back();
    const auto pe=lane.project(e.x_m,e.y_m);
    EXPECT_LT(std::abs(pe.lateral),.35);
    EXPECT_LT(std::abs(std::remainder(e.yaw_rad-pe.heading,2*kPi)),4*kPi/180);
    // The search alone (no shifted-lane tries) finds a way round too.
    r.settings.planner.max_offsets=0;
    const auto searched=planning::run_zone_request(r);
    print_plan("bollard, search only",searched);
    ASSERT_TRUE(searched.plan.ok) << searched.plan.why;
    const double ds=clearance(trace_rig(base_path(searched.plan.trajectory),0,true,model),bollard);
    std::printf("bollard, search only: closest body to the bollard %.2f m\n",ds);
    EXPECT_GT(ds,.1);
}

// A checkpoint with three marked lanes on the straight of the real toll lane (s 531-589, heading 119
// deg); the lane file has one, through the middle booth. Booth islands 1.5 m wide on lane lines 5.5 m
// apart (between the lanes at +-2.75 m, outside at +-8.25 m), s 560 to 575. The middle booth is blocked
// (an obstacle no GT vehicle explains, s 563-567); a truck stands in the right booth (GT). The left
// booth is 4.0 m wide, so a 2.55 m rig has at most 0.725 m each side: P's lateral offset through it is
// within 0.725 m of 5.5 m.
// Seen in 0.5 m cells each island may grow by up to a cell: the booth can look 3.0 m wide, against the
// rig's 2.55 m plus 2 x 0.15 m margin, so the plan there is measured and printed only; in 0.25 m cells
// (at most 3.5 m seen) it must pass.
namespace {
struct Checkpoint {
    planning::ZoneResult look,res;
    std::vector<Poly> all;
    double gap_lo=NAN,gap_hi=NAN;
};
struct CheckpointScene {std::vector<Poly> observed;Poly truck;};
CheckpointScene checkpoint_scene(const planning::ZoneLane& lane) {
    CheckpointScene out;
    for(const double c:{-8.25,-2.75,2.75,8.25}) out.observed.push_back(lane_box(lane,560,575,c-.75,c+.75));
    out.observed.push_back(lane_box(lane,563,567,-1.5,1.5));
    out.truck=lane_box(lane,558,574,-5.5-1.25,-5.5+1.25);
    return out;
}
Checkpoint plan_checkpoint(const perception::LocalObstacleMap& map,const CheckpointScene& scene);
Checkpoint checkpoint(double cell) {
    const auto l=toll_lane();
    const planning::ZoneLane lane(l.pts,l.s.front());
    const auto scene=checkpoint_scene(lane);
    perception::LocalObstacleMap map;
    observe(map,lane_frame(lane,520),scene.observed,0,3,cell);
    return plan_checkpoint(map,scene);
}
Checkpoint plan_checkpoint(const perception::LocalObstacleMap& map,const CheckpointScene& scene) {
    const auto l=toll_lane();
    const planning::ZoneLane lane(l.pts,l.s.front());
    const control::RigModel model;
    const auto& truck=scene.truck;
    Checkpoint out;
    out.all=scene.observed;out.all.push_back(truck);
    // The narrowest free lateral span the map leaves in the left booth.
    for(double s=560.25;s<575;s+=.5) {
        const auto free_at=[&](double v) {const auto f=lane_frame(lane,s,v);return !map.obstacle(f.x,f.y,.2);};
        double lo=5.5,hi=5.5;
        while(lo>0 && free_at(lo-.05)) lo-=.05;
        while(hi<9 && free_at(hi+.05)) hi+=.05;
        if(std::isnan(out.gap_lo) || hi-lo<out.gap_hi-out.gap_lo) {out.gap_lo=lo;out.gap_hi=hi;}
    }
    planning::ZoneRequest r;
    r.t_s=.2;r.lane=l.pts;r.lane_s0=l.s.front();r.map=map;r.model=model;r.trailer=true;r.id=8;
    r.vehicles={truck};
    r.plan=false;r.start=start_on(lane,520);
    out.look=planning::run_zone_request(r);
    if(!out.look.sweep.hit) return out;
    // Standing where the detour holds: P hold_before_m before where the sweep first touches.
    r.plan=true;r.start=start_on(lane,out.look.sweep.first_s-r.settings.hold_before_m);
    out.res=planning::run_zone_request(r);
    return out;
}
void expect_through_left_booth(const Checkpoint& c,const char* name) {
    const auto l=toll_lane();
    const planning::ZoneLane lane(l.pts,l.s.front());
    const control::RigModel model;
    const auto path=base_path(c.res.plan.trajectory);
    const auto tr=trace_rig(path,0,true,model);
    const double d=clearance(tr,c.all);
    std::printf("%s: closest body to an island, the obstacle or the truck %.2f m\n",name,d);
    EXPECT_GT(d,.05);
    for(const auto& p:path) {
        const auto q=lane.project(p[0],p[1]);
        if(q.s>=561 && q.s<=574) EXPECT_NEAR(q.lateral,5.5,.725) << "s " << q.s;
    }
}
}  // namespace

/// @brief 검문소의 원래 통로가 막힌 경우 대체 경로 생성
TEST(ZonePlanner,CheckpointWithTheLaneBoothBlocked) {
    const control::RigModel model;
    for(const double cell:{.5,.25}) {
        const auto c=checkpoint(cell);
        char name[48];std::snprintf(name,sizeof name,"checkpoint, %.2f m cells",cell);
        std::printf("%s: the map's narrowest free span in the left booth %.2f..%.2f m (4.0 m between the islands)\n",name,c.gap_lo,c.gap_hi);
        ASSERT_TRUE(c.look.sweep.hit);
        // The tractor's nose meets the obstacle at P s 563 - 4.658, less the sweep's 0.15 m margin, up to
        // one cell earlier where the cell only touches the box, give or take a 0.25 m grid cell and a 0.2 m
        // check step.
        EXPECT_GE(c.look.sweep.first_s,563-model.front_m-.15-cell-.25-.2);
        EXPECT_LE(c.look.sweep.first_s,563-model.front_m-.15+.25);
        print_plan(name,c.res);
        if(cell<.5) {ASSERT_TRUE(c.res.plan.ok) << c.res.plan.why;}
        if(c.res.plan.ok) expect_through_left_booth(c,name);
    }
}

// The same checkpoint as LiDAR returns through the occupancy (perception/occupancy.hpp) from the truck at
// lane s 520: every face of the islands and the obstacle every 0.1 m at 0.6-2.0 m (a superset of what one
// scan sees; the map gathers the faces over the approach), the GT truck's faces (explained), and road
// returns every 0.15 m around them.
// - The near grid's world-aligned 0.25 m cells: a face marks only the cell it lies in, which reaches at
//   most 0.25 (|cos h| + |sin h|) across the lane at heading h (0.34 m at 119 deg), so the left booth
//   looks at least 4.0 - 2 x 0.34 = 3.32 m wide and the plan must pass it.
// - The ego-aligned 0.5 m grid re-sampled into the map's 0.25 m cells widens each island by up to a frame
//   cell plus a world cell: the booth looks narrower than that, and no plan is found (the zone detour's
//   finding on this checkpoint).
/// @brief 근접 라이다 격자에서만 식별 가능한 검문소 통로로 우회
TEST(ZonePlanner,CheckpointFromLidarReturnsPassesOnlyThroughTheNearGrid) {
    const auto l=toll_lane();
    const planning::ZoneLane lane(l.pts,l.s.front());
    const auto scene=checkpoint_scene(lane);
    const control::RigModel model;
    std::vector<perception::Point> pts;
    const auto outline=[&](const Poly& q,double top) {
        for(std::size_t a=0;a<q.size();++a) {
            const auto& p0=q[a];const auto& p1=q[(a+1)%q.size()];
            const int n=std::max(1,int(std::ceil(std::hypot(p1[0]-p0[0],p1[1]-p0[1])/.1)));
            for(int k=0;k<n;++k) for(double z=.6;z<=top+1e-9;z+=.35)
                pts.push_back({p0[0]+(p1[0]-p0[0])*k/n,p0[1]+(p1[1]-p0[1])*k/n,z});
        }
    };
    for(const auto& q:scene.observed) outline(q,2.0);
    outline(scene.truck,3.4);
    auto solid=scene.observed;solid.push_back(scene.truck);
    for(double s=500;s<=620;s+=.15) for(double v=-12;v<=12;v+=.15) {
        const auto f=lane_frame(lane,s,v);
        if(std::none_of(solid.begin(),solid.end(),[&](const Poly& q){return inside({f.x,f.y},q);})) pts.push_back({f.x,f.y,0});
    }
    const auto ego=lane_frame(lane,520);
    const auto tf=lane_frame(lane,566,-5.5);
    perception::Params params;params.near_cell=perception::LocalMapSettings{}.cell_m;
    const auto t0=std::chrono::steady_clock::now();
    const auto r=perception::analyze(pts,ego.x,ego.y,ego.h,{perception::Box{tf.x,tf.y,tf.h,16,2.5}},{},{},model.front_m,params);
    std::printf("checkpoint returns: %zu points, analyze with the near grid %.1f ms, near grid %d x %d\n",pts.size(),
                std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count(),r.near_grid.nx,r.near_grid.ny);
    ASSERT_GT(r.near_grid.nx,0);
    ASSERT_FALSE(r.unexplained.empty());
    ASSERT_FALSE(r.explained.empty());
    perception::LocalObstacleMap near_map,coarse_map;
    for(int k=0;k<3;++k) {
        perception::GridFrame f;
        f.nx=r.near_grid.nx;f.ny=r.near_grid.ny;f.cell=r.near_grid.cell;f.origin_x=r.near_grid.origin_x;f.origin_y=r.near_grid.origin_y;f.yaw=0;
        f.cells=r.near_grid.cells;f.ego_x=ego.x;f.ego_y=ego.y;
        near_map.integrate(f,.1*k);
        perception::GridFrame g;
        g.nx=r.nx;g.ny=r.ny;g.cell=r.cell;g.origin_x=r.origin_x;g.origin_y=r.origin_y;g.yaw=r.yaw;
        g.cells=r.cells;g.ego_x=ego.x;g.ego_y=ego.y;
        coarse_map.integrate(g,.1*k);
    }
    const auto fine=plan_checkpoint(near_map,scene);
    std::printf("checkpoint returns, near grid: the map's narrowest free span in the left booth %.2f..%.2f m\n",fine.gap_lo,fine.gap_hi);
    ASSERT_TRUE(fine.look.sweep.hit);
    print_plan("checkpoint returns, near grid",fine.res);
    const double h=lane.at(567).heading,narrowest=4.0-2*.25*(std::abs(std::cos(h))+std::abs(std::sin(h)));
    EXPECT_GE(fine.gap_hi-fine.gap_lo,narrowest-.05);
    EXPECT_LE(fine.gap_hi-fine.gap_lo,4.0);
    ASSERT_TRUE(fine.res.plan.ok) << fine.res.plan.why;
    expect_through_left_booth(fine,"checkpoint returns, near grid");
    const auto coarse=plan_checkpoint(coarse_map,scene);
    std::printf("checkpoint returns, 0.5 m grid: the map's narrowest free span in the left booth %.2f..%.2f m\n",coarse.gap_lo,coarse.gap_hi);
    ASSERT_TRUE(coarse.look.sweep.hit);
    print_plan("checkpoint returns, 0.5 m grid",coarse.res);
    EXPECT_LT(coarse.gap_hi-coarse.gap_lo,narrowest);
    EXPECT_FALSE(coarse.res.plan.ok);
}

// The yard follower drives the 0.25 m checkpoint plan on the rig model (steering rate 0.58 rad/s: 0.83
// unit/s measured) without touching anything.
/// @brief 야드 추종기로 검문소 우회 경로를 실제 주행
/// [우회 계획](../src/planning/zone_planner.cpp)과 [야드 추종](../src/control/yard_follow.cpp)
TEST(ZonePlanner,CheckpointPlanDrivenByTheYardFollower) {
    const control::RigModel model;
    const auto c=checkpoint(.25);
    ASSERT_TRUE(c.res.plan.ok) << c.res.plan.why;
    const auto path=base_path(c.res.plan.trajectory);
    control::YardFollower follower(model);
    ASSERT_TRUE(follower.set(c.res.plan.trajectory).empty());
    control::RigState st=control::state_from_base(path[0][0],path[0][1],path[0][2],0,model);
    double front=0,v=0;const double dt=.05;
    std::vector<std::array<double,3>> driven;
    bool done=false;
    for(int k=0;k<20000 && !done;++k) {
        const auto b=control::base_pose(st,model);
        control::YardFollowInput in;in.t_s=k*dt;in.x_m=b.x;in.y_m=b.y;in.yaw_rad=b.yaw;in.hitch_rad=st.hitch;in.speed_mps=v;
        in.steer_applied=front/model.front_per_unit;in.gear=1;
        const auto o=follower.update(in);
        done=o.phase==control::YardPhase::Done;
        ASSERT_NE(o.phase,control::YardPhase::Replan) << "at step " << k;
        front+=std::clamp(o.front_rad-front,-.58*dt,.58*dt);
        v=std::max(0.0,o.speed_mps);
        for(int q=0;q<5 && v>0;++q) control::rig_step(st,1,front,v*dt/5,model,true);
        driven.push_back({b.x,b.y,b.yaw});
    }
    EXPECT_TRUE(done);
    const double d=clearance(trace_rig(driven,0,true,model),c.all);
    std::printf("checkpoint driven by the yard follower: closest body %.2f m\n",d);
    EXPECT_GT(d,0);
}

// Every lane of the checkpoint blocked: no path, and the detour hands over with the reason after its tries.
/// @brief 통과 경로가 없을 때 제어권 반환
TEST(ZonePlanner,NoPathHandsOver) {
    const auto l=toll_lane();
    const planning::ZoneLane lane(l.pts,l.s.front());
    const control::RigModel model;
    const std::vector<Poly> wall{lane_box(lane,563,565,-10,10)};
    perception::LocalObstacleMap map;
    observe(map,lane_frame(lane,520),wall,0);
    planning::ZoneRequest r;
    r.t_s=.2;r.lane=l.pts;r.lane_s0=l.s.front();r.map=map;r.model=model;r.plan=true;r.trailer=true;r.start=start_on(lane,535);
    const auto res=planning::run_zone_request(r);
    print_plan("wall",res);
    ASSERT_TRUE(res.sweep.hit);
    EXPECT_FALSE(res.plan.ok);
    EXPECT_FALSE(res.why.empty());
    planning::ZoneDetour detour;
    planning::ZoneDetourInput in;in.enabled=true;in.zone={true,NAN};in.s_now=res.s_now;in.sweep=&res;
    double t=0;
    for(int k=0;k<detour.settings().max_tries;++k) {
        in.t_s=t;in.sweep_t_s=t;
        auto d=detour.decide(in);
        in.t_s=t+=1.1;in.sweep_t_s=t;d=detour.decide(in);
        ASSERT_EQ(d.call,planning::ZoneCall::Plan);
        detour.plan_started();detour.plan_finished(t,false,res.why);
        t+=detour.settings().retry_s;
    }
    in.t_s=t;in.sweep_t_s=t;
    const auto d=detour.decide(in);
    EXPECT_EQ(d.call,planning::ZoneCall::Handover);
    EXPECT_NE(d.text.find(res.why),std::string::npos) << d.text;
}

// The trigger rule on a sweep result: contact 20 m ahead of P.
/// @brief 정차를 유지한 뒤 우회 계획 시작
/// [우회 시작](../src/planning/zone_detour.hpp)에 쓰이는 [정지 기준](../src/control/standstill.hpp)
TEST(ZoneDetour,HoldThenPlan) {
    planning::ZoneResult sweep;sweep.sweep.hit=true;sweep.sweep.first_s=120;sweep.sweep.last_s=126;
    planning::ZoneDetour detour;
    planning::ZoneDetourInput in;in.enabled=true;in.zone={true,NAN};in.s_now=100;in.speed_mps=3;in.sweep=&sweep;in.sweep_t_s=0;in.t_s=0;
    // Outside a zone or switched off: nothing.
    in.zone.inside=false;EXPECT_EQ(detour.decide(in).call,planning::ZoneCall::None);
    in.zone.inside=true;in.enabled=false;EXPECT_EQ(detour.decide(in).call,planning::ZoneCall::None);
    in.enabled=true;
    auto d=detour.decide(in);
    EXPECT_EQ(d.call,planning::ZoneCall::Hold);
    EXPECT_DOUBLE_EQ(d.hold_m,4.8)<<"3 m/s에서 1.5 m/s²로 정지할 거리";
    // 감속해도 정지 목표가 앞으로 밀리지 않고 새 접촉점이 가까워지면 여유 거리를 지킨다.
    in.s_now=101;in.speed_mps=2;
    EXPECT_NEAR(detour.decide(in).hold_m,3.8,1e-9);
    sweep.sweep.first_s=104;
    EXPECT_NEAR(detour.decide(in).hold_m,1.,1e-9);
    sweep.sweep.first_s=120;
    // Standing: a plan after standing_s.
    in.speed_mps=0;in.t_s=.5;EXPECT_EQ(detour.decide(in).call,planning::ZoneCall::Hold);
    in.t_s=1.4;EXPECT_EQ(detour.decide(in).call,planning::ZoneCall::Hold);
    in.t_s=1.6;in.sweep_t_s=1.5;EXPECT_EQ(detour.decide(in).call,planning::ZoneCall::Plan);
    detour.plan_started();
    in.plan_running=true;in.t_s=2;EXPECT_EQ(detour.decide(in).call,planning::ZoneCall::Hold);
    // A sweep too old or a clear lane: nothing.
    in.plan_running=false;in.t_s=10;EXPECT_EQ(detour.decide(in).call,planning::ZoneCall::None);
    in.sweep_t_s=10;sweep.sweep.hit=false;EXPECT_EQ(detour.decide(in).call,planning::ZoneCall::None);
    // Driving the detour: nothing new.
    sweep.sweep.hit=true;in.driving=true;EXPECT_EQ(detour.decide(in).call,planning::ZoneCall::None);
    // A contact beyond look_ahead_m: nothing.
    in.driving=false;in.s_now=120-detour.settings().look_ahead_m-1;EXPECT_EQ(detour.decide(in).call,planning::ZoneCall::None);
}

// The hold as drive_speed's virtual lead (session.cpp: the line hold_s - progress + front + margin ahead of P,
// stop_line_lead): the gap is hold_m + 5 m (acc_standstill_gap_m), whatever the front and margin. The ACC
// takes a lead with a gap of 0 or less for none and drives on (the 2026-12-09 18:04:31 contact: hold_m
// 25 - 40 = -15, a gap of -10 m). Contact 55 m ahead: hold 15 m, gap 20 m; contact 25 m at 3 m/s: hold 4.8, gap 9.8 m.
/// @brief 대기 정지선을 현재 트럭 뒤쪽에 두지 않음
TEST(ZoneDetour,TheHoldIsNeverBehindTheTruck) {
    planning::ZoneResult sweep;sweep.sweep.hit=true;sweep.sweep.last_s=160;
    planning::ZoneDetour detour;
    planning::ZoneDetourInput in;in.enabled=true;in.zone={true,NAN};in.s_now=100;in.speed_mps=3;in.sweep=&sweep;in.sweep_t_s=0;in.t_s=0;
    const double front=7.2,margin=2;
    for(const auto& [first,hold,gap]:std::array<std::array<double,3>,3>{{{155,15,20},{125,4.8,9.8},{100.5,0,5}}}) {
        detour.reset();
        sweep.sweep.first_s=first;
        const auto d=detour.decide(in);
        ASSERT_EQ(d.call,planning::ZoneCall::Hold)<<first;
        EXPECT_NEAR(d.hold_m,hold,1e-9)<<first;
        EXPECT_NEAR(stop_line_lead(d.hold_m+front+margin,front,margin).gap,gap,1e-9)<<first;
    }
}

// With the planner's barrier stop in force the detour holds and never plans round the arm, also standing.
/// @brief 차단기 때문에 정지할 때 별도 우회를 계획하지 않음
TEST(ZoneDetour,ABarrierStopHoldsWithoutAPlan) {
    planning::ZoneResult sweep;sweep.sweep.hit=true;sweep.sweep.first_s=110;sweep.sweep.last_s=112;
    planning::ZoneDetour detour;
    planning::ZoneDetourInput in;in.enabled=true;in.zone={true,NAN};in.s_now=100;in.speed_mps=0;in.sweep=&sweep;in.barrier_stop=true;
    for(double t=0;t<=20;t+=.5) {
        in.t_s=in.sweep_t_s=t;
        const auto d=detour.decide(in);
        EXPECT_EQ(d.call,planning::ZoneCall::Hold)<<t;EXPECT_EQ(d.hold_m,0)<<t;
    }
    // The barrier opens (its stop ends): the plan after standing_s as before.
    in.barrier_stop=false;in.t_s=in.sweep_t_s=20.5;
    EXPECT_EQ(detour.decide(in).call,planning::ZoneCall::Plan);
}

// 2026-12-22 18:28:45: a contact 21.4 m ahead at 8.3 m/s was the vehicle in front, then the toll arm 64 m ahead.
/// @brief 앞차가 떠나면 정지 지점이 풀리고, 차단기 정지선이 먼저면 별도로 서지 않음
TEST(ZoneDetour,TheHoldFollowsTheContactThatIsLeft) {
    planning::ZoneResult sweep;sweep.sweep.hit=true;sweep.sweep.first_s=121.4;sweep.sweep.last_s=126;
    planning::ZoneDetour detour;
    planning::ZoneDetourInput in;in.enabled=true;in.zone={true,NAN};in.s_now=100;in.speed_mps=8.3;in.sweep=&sweep;in.sweep_t_s=0;in.t_s=0;
    EXPECT_NEAR(detour.decide(in).hold_m,19.4,1e-9)<<"the margin before the contact";
    in.s_now=116;in.speed_mps=0;in.t_s=in.sweep_t_s=6;sweep.sweep.first_s=164;
    EXPECT_NEAR(detour.decide(in).hold_m,8,1e-9)<<"40 m before the contact at 164";
    in.barrier_stop=true;in.planner_hold_m=45;
    EXPECT_EQ(detour.decide(in).call,planning::ZoneCall::None);
    // Something in front of the barrier's line still holds the truck.
    sweep.sweep.first_s=150;
    EXPECT_EQ(detour.decide(in).call,planning::ZoneCall::Hold);
}

// A GT vehicle near the remaining path within the window is reported, one beyond it or aside is not.
/// @brief 계획 경로 위의 다른 차량 식별
TEST(ZoneDetour,VehicleOnPath) {
    control::Trajectory t;
    for(int k=0;k<=40;++k) {control::TrajectoryPoint p;p.s_m=k;p.x_m=k;p.y_m=0;t.points.push_back(p);}
    std::vector<TrafficObject> cars{{1,20,3.0,0,0,4,2},{2,35,1.5,0,0,4,2},{3,10,6,0,0,4,2}};
    EXPECT_EQ(planning::vehicle_on_path(t,5,20,cars,2.5),1u);   // car 1's side is 2.0 m from the path
    EXPECT_EQ(planning::vehicle_on_path(t,5,20,cars,1.9),0u);   // car 2 is beyond s 25, car 3 5 m aside
    EXPECT_EQ(planning::vehicle_on_path(t,15,25,cars,1.0),2u);  // car 2: 0.5 m from the path
}
