/// 검증 수준: 구성요소 시험
// LiDAR occupancy over synthetic returns (perception/occupancy.hpp): ground from the lowest
// returns, obstacles above it, GT vehicles explaining theirs, the columns standing on the ground, the
// path check against the rig's swept body.
#include "perception/barrier_arm.hpp"
#include "perception/local_map.hpp"
#include "perception/near_visibility.hpp"
#include "perception/occupancy.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <numbers>
#include <vector>

using perception::Box;
using perception::Point;

namespace {
// Road returns every 0.5 m over x 0..100, y -10..10, at height grade * x.
std::vector<Point> road(double grade=0) {
    std::vector<Point> out;
    for(double x=0;x<=100;x+=.5) for(double y=-10;y<=10;y+=.5) out.push_back({x,y,grade*x});
    return out;
}
// A block of returns (the side facing the truck and its top) at x0..x1, y0..y1, up to height.
void block(std::vector<Point>& pts,double x0,double x1,double y0,double y1,double height,double base=0) {
    for(double y=y0;y<=y1;y+=.25) for(double z=.3;z<=height;z+=.25) pts.push_back({x0,y,base+z});
    for(double x=x0;x<=x1;x+=.5) for(double y=y0;y<=y1;y+=.5) pts.push_back({x,y,base+height});
}
std::vector<std::array<double,2>> straight() {std::vector<std::array<double,2>> p;for(double x=0;x<=120;x+=2) p.push_back({x,0});return p;}
// The tractor alone at the origin heading +x along straight(): its swept body 1 m apart (rig_model.hpp's
// tractor: 4.658 m to the front bumper, half width 1.25 m).
perception::Result analyze(const std::vector<Point>& pts,const std::vector<Box>& objects={},const std::vector<Box>& own={}) {
    const control::RigModel rig;
    return perception::analyze(pts,0,0,0,objects,own,perception::sweep(straight(),0,0,0,NAN,rig),rig.front_m);
}
// A face at x on the lane: the body + 0.15 m reaches it at the first 1 m station k with k + 4.658 + 0.15 >= x,
// and blocked_m is that station's front bumper, k + 4.658.
double met_at(double x) {return std::ceil(x-4.658-.15)+4.658;}
} // namespace

// The trailer's box as the HUD and the occupancy draw it, against the game's geometry of the 3-axle box
// trailer: the kingpin 0.50 m behind base_link (recordings 20261207-021022 and -213520: the GT trailer
// pose's origin plus its configuration hook, median -0.499 and -0.502 m along the tractor, 0.000 across),
// the trailer's origin 5.066 m behind the kingpin (configuration hook), the parking check point, the body's
// rear end, 7.045 m behind the origin (job target). A turned rig, so the yaws cannot stand in for each other.
/// @brief 킹핀 위치에서 트레일러 차체 외곽 복원
TEST(Occupancy,TrailerBoxHangsFromTheKingpin) {
    const double x=10,y=-4,yaw=.3,trailer_yaw=-.2,kingpin=.50,rear=5.066+7.045;
    const auto body=perception::rig_boxes(x,y,yaw,trailer_yaw,control::RigModel{});
    ASSERT_TRUE(body.trailer.has_value());
    const auto& t=*body.trailer;
    EXPECT_DOUBLE_EQ(t.yaw,trailer_yaw);
    const double kx=x-kingpin*std::cos(yaw),ky=y-kingpin*std::sin(yaw);
    // The rear edge's middle: the check point.
    const double rx=t.x-t.length/2*std::cos(trailer_yaw),ry=t.y-t.length/2*std::sin(trailer_yaw);
    EXPECT_NEAR(rx,kx-rear*std::cos(trailer_yaw),.03);
    EXPECT_NEAR(ry,ky-rear*std::sin(trailer_yaw),.03);
    // The front edge: the body's collision box (scs_box dry_van_136.pmc) ends 6.654 m ahead of the origin,
    // 1.588 m ahead of the kingpin. Its centre line runs through the kingpin.
    const double fx=t.x+t.length/2*std::cos(trailer_yaw),fy=t.y+t.length/2*std::sin(trailer_yaw);
    EXPECT_NEAR((fx-kx)*std::cos(trailer_yaw)+(fy-ky)*std::sin(trailer_yaw),6.654-5.066,.03);
    EXPECT_NEAR(-(t.x-kx)*std::sin(trailer_yaw)+(t.y-ky)*std::cos(trailer_yaw),0,.03);
    EXPECT_DOUBLE_EQ(t.width,2.55);   // the EU limit for a semitrailer's width
    // Without a trailer pose no trailer.
    EXPECT_FALSE(perception::rig_boxes(x,y,yaw,NAN,control::RigModel{}).trailer.has_value());
}

/// @brief 두 번째 연결점이 앞 트레일러 축을 따라가며 후미가 정렬되는 과정
TEST(Occupancy,SecondKingpinFollowsTheLeadAxleAndTheTailStraightens) {
    control::RigModel m;
    m.hitch_offset_m=.5;m.trailer_wheelbase_m=7;m.trailer_front_m=-1;m.trailer_rear_m=9;
    m.trailer_chassis={1.5,9.3,.7};
    m.following_trailers={{1.5,8,1.5,12,1.25}};
    // The first pin is at -0.5, the next at -9. The last body starts turned right by 30 degrees.
    const double h=std::numbers::pi/6;
    const auto sweep=perception::sweep(straight(),0,0,0,0,m,{},h);
    const auto& at=sweep.front().body;
    ASSERT_TRUE(at.trailer);ASSERT_EQ(at.additional.size(),2u);
    EXPECT_DOUBLE_EQ(at.additional.front().width,1.4);
    const auto& tail=at.additional.back();
    EXPECT_NEAR(tail.x-tail.length/2*std::cos(tail.yaw),-9-12*std::cos(h),1e-9);
    EXPECT_NEAR(tail.y-tail.length/2*std::sin(tail.yaw),6.,1e-9);
    // On a straight path tan(beta/2) decays exponentially with axle travel.
    EXPECT_NEAR(sweep.at(16).body.additional.back().yaw,-2*std::atan(std::tan(h/2)*std::exp(-16./8)),.001);
}

/// @brief 정상 선회하는 이중 트레일러 마지막 축의 반경 유지
TEST(Occupancy,DoubleSweepKeepsTheLastAxleOnItsSteadyCircle) {
    control::RigModel m;
    m.hitch_offset_m=.5;m.trailer_wheelbase_m=7;
    m.following_trailers={{1.5,8,1.5,12,1.25}};
    // Each kingpin adds the squared offset to the preceding squared radius.
    // Each axle subtracts its own squared wheelbase.
    const double radius=14,tail_radius=std::sqrt(radius*radius+.5*.5-7*7+1.5*1.5-8*8);
    const auto state=control::steady_chain(1/tail_radius,m).first;
    std::vector<std::array<double,2>> lane;
    for(int i=0;i<=300;++i) {
        const double a=.1*i/radius;
        lane.push_back({radius*std::sin(a),radius*(1-std::cos(a))});
    }
    const auto path=perception::sweep(lane,0,0,0,-state.hitch,m,{},state.following_hitches[0]);
    for(const auto& station:path) {
        if(station.s>27) break;
        const auto& box=station.body.additional.back();
        const double axle=(12-1.5)/2-8;
        const double x=box.x+axle*std::cos(box.yaw),y=box.y+axle*std::sin(box.yaw);
        EXPECT_NEAR(std::hypot(x,y-radius),tail_radius,.01);
    }
}

// The near grid, by hand. Truck at (100.3, 50.1) heading 30 deg; window 10 m behind, 60 m ahead, 12 m each
// side. Its corners: x 100.3 + {-14.660, -2.660, 45.962, 57.962}, y 50.1 + {5.392, -15.392, 40.392, 19.608},
// so x 85.640..158.262 and y 34.708..90.492: 0.25 m cells 342..633 and 138..361, origin (85.5, 34.5),
// 292 x 224 cells. A post of returns at x 110.05..110.55, y 52.1..52.4, 0.6..2.0 m (u 9.7, v -3.1 from the
// truck) marks exactly cells 440..442 x 208..209. Road returns at every cell centre of x 85..125,
// y 34..70 (none under the post).
/// @brief 세계 좌표 기준의 근접 격자에서 반사점마다 셀 하나 갱신
TEST(Occupancy,NearGridIsWorldAlignedAndOneCellPerReturn) {
    const double ex=100.3,ey=50.1,eyaw=std::numbers::pi/6;
    std::vector<Point> pts;
    const auto under_post=[](double x,double y){return x>=110.05 && x<=110.55 && y>=52.1 && y<=52.4;};
    for(int i=340;i<500;++i) for(int j=136;j<280;++j) {
        const double x=(i+.5)*.25,y=(j+.5)*.25;
        if(!under_post(x,y)) pts.push_back({x,y,0});
    }
    for(double z=.6;z<=2.0+1e-9;z+=.35) {
        for(double x=110.05;x<=110.55+1e-9;x+=.05) {pts.push_back({x,52.1,z});pts.push_back({x,52.4,z});}
        for(double y=52.1;y<=52.4+1e-9;y+=.05) {pts.push_back({110.05,y,z});pts.push_back({110.55,y,z});}
    }
    perception::Params plain,with_near;with_near.near_cell=.25;with_near.near_behind=10;with_near.near_ahead=60;with_near.near_side=12;
    const auto a=perception::analyze(pts,ex,ey,eyaw,{},{},{},4.658,plain);
    const auto r=perception::analyze(pts,ex,ey,eyaw,{},{},{},4.658,with_near);
    EXPECT_EQ(a.near_grid.nx,0);
    EXPECT_EQ(a.cells,r.cells);   // the ego-aligned grid as without the near grid
    const auto& g=r.near_grid;
    EXPECT_DOUBLE_EQ(g.cell,.25);EXPECT_DOUBLE_EQ(g.origin_x,85.5);EXPECT_DOUBLE_EQ(g.origin_y,34.5);
    ASSERT_EQ(g.nx,292);ASSERT_EQ(g.ny,224);
    const auto at=[&](int i,int j){return g.cells[size_t(j-138)*size_t(g.nx)+size_t(i-342)];};
    int obstacles=0;
    for(int8_t v:g.cells) obstacles+=v==100;
    EXPECT_EQ(obstacles,6);
    for(int i=440;i<=442;++i) for(int j=208;j<=209;++j) EXPECT_EQ(at(i,j),100) << i << "," << j;
    EXPECT_EQ(at(439,208),0);EXPECT_EQ(at(443,209),0);EXPECT_EQ(at(441,207),0);EXPECT_EQ(at(441,210),0);
    // The truck's own cell (u 0.07): road. The cell at (89.875, 44.125), u -12.02: outside the window (-1),
    // though the ego-aligned grid (20 m behind) sees it.
    EXPECT_EQ(at(401,200),0);
    EXPECT_EQ(at(359,176),-1);
    // Beyond the road returns (x 125..): unknown.
    EXPECT_EQ(at(520,220),-1);
}

/// @brief 차로 안 장애물까지 통과 가능한 거리 계산
TEST(Occupancy,ObstacleOnTheLaneIsBlocked) {
    auto pts=road();block(pts,40,42,-1,1,1.5);
    const auto r=analyze(pts);
    EXPECT_GT(r.unexplained.size(),20u);
    EXPECT_NEAR(r.blocked_m,met_at(40),1e-9);
    // The grid: observed road 0, the obstacle 100 (ego-aligned, x fastest; origin 20 m behind, 20 m right).
    const auto at=[&](double u,double v){return r.cells[size_t(int((v+20)/.5))*r.nx+size_t(int((u+20)/.5))];};
    EXPECT_EQ(at(20,5),0);EXPECT_EQ(at(40.1,0),100);EXPECT_EQ(at(-10,0),-1);
}

// A barrier arm across the lane (perception/barrier_arm.hpp): the pivot 3 m left of the lane at x 30, its
// forward axis along the lane (yaw 0), the arm 1.0-1.1 m up from y 3 to -2.5 (the side of the lane it closes).
// Its band: x 29.5..30.5, y -3..3, explained with the GT margin (0.6 m). A pivot 3 m right of the lane reaches
// to the right, y -3..-9 (-2.4 with the margin): it explains only the arm's last 0.1 m.
/// @brief 차단봉의 점유 영역을 구별하고 상승 후 이전 흔적 제거
TEST(Occupancy,ABarrierArmIsExplainedByItsBandAndForgottenOnceRaised) {
    std::vector<Point> arm;
    for(double y=-2.5;y<=3+1e-9;y+=.1) for(const double x:{29.95,30.05}) for(const double z:{1.0,1.1}) arm.push_back({x,y,z});
    auto pts=road();pts.insert(pts.end(),arm.begin(),arm.end());
    block(pts,30,30.4,-4.4,-4,1.5);   // a post beside the lane, outside the band
    const auto band=perception::arm_band(30,3,0);
    EXPECT_NEAR(band.x,30,1e-12);EXPECT_NEAR(band.y,0,1e-12);
    EXPECT_NEAR(analyze(pts).blocked_m,met_at(29.95),1e-9);
    const auto r=analyze(pts,{band});
    EXPECT_TRUE(std::isinf(r.blocked_m));
    for(const auto& q:r.unexplained) EXPECT_LT(q.y,-3.5)<<"only the post: "<<q.x<<","<<q.y;
    EXPECT_FALSE(r.unexplained.empty());
    const auto other=analyze(pts,{perception::arm_band(30,-3,0)});
    EXPECT_NEAR(other.blocked_m,met_at(29.95),1e-9);
    // Raised: the band's cells of the near grid become road, the post's stay. The maps that remembered the
    // arm (evidence 4 after six frames) forget it in five frames of 0.1 s: 4 e^(-0.1/30) - 0.5, four times
    // 1.957, five times 1.450, under 1.5.
    perception::Params p;p.near_cell=perception::LocalMapSettings{}.cell_m;
    const control::RigModel rig;
    auto seen=perception::analyze(pts,0,0,0,{},{},perception::sweep(straight(),0,0,0,NAN,rig),rig.front_m,p);
    auto raised=seen;
    perception::clear_cells(raised,{band});
    const auto& g=raised.near_grid;
    const auto at=[&](const perception::WorldGrid& w,double x,double y){return w.cells[size_t(std::floor((y-w.origin_y)/w.cell))*size_t(w.nx)+size_t(std::floor((x-w.origin_x)/w.cell))];};
    EXPECT_EQ(at(seen.near_grid,30.1,.1),100);EXPECT_EQ(at(g,30.1,.1),0);
    EXPECT_EQ(at(g,29.6,2.9),0);                        // inside the band without a return: road too
    EXPECT_EQ(at(seen.near_grid,30.1,-4.1),100);EXPECT_EQ(at(g,30.1,-4.1),100);
    const auto frame=[](const perception::WorldGrid& w) {
        perception::GridFrame f;f.nx=w.nx;f.ny=w.ny;f.origin_x=w.origin_x;f.origin_y=w.origin_y;f.cell=w.cell;f.cells=w.cells;
        return f;
    };
    perception::LocalObstacleMap map;
    double t=0;
    for(int k=0;k<6;++k,t+=.1) map.integrate(frame(seen.near_grid),t);
    EXPECT_NEAR(map.evidence(30.1,.1,t-.1),4,1e-9);
    for(int k=0;k<4;++k,t+=.1) map.integrate(frame(g),t);
    EXPECT_NEAR(map.evidence(30.1,.1,t-.1),1.957,1e-3);EXPECT_TRUE(map.obstacle(30.1,.1,t-.1));
    map.integrate(frame(g),t);
    EXPECT_NEAR(map.evidence(30.1,.1,t),1.450,1e-3);EXPECT_FALSE(map.obstacle(30.1,.1,t));
    EXPECT_TRUE(map.obstacle(30.1,-4.1,t));
}

/// @brief 관측된 차량의 반사점을 미확인 장애물에서 제외
TEST(Occupancy,GtVehicleExplainsItsReturns) {
    auto pts=road();block(pts,40,44.5,-.9,.9,1.5);
    const auto r=analyze(pts,{Box{42.25,0,0,4.5,1.8}});
    EXPECT_TRUE(r.unexplained.empty());
    EXPECT_GT(r.explained.size(),20u);
    EXPECT_TRUE(std::isinf(r.blocked_m));
}

/// @brief 경사면을 지면으로 분류
TEST(Occupancy,SlopesStayGround) {
    for(double grade:{.08,-.08,.1}) {
        const auto r=analyze(road(grade));
        EXPECT_TRUE(r.unexplained.empty())<<"grade "<<grade;
        EXPECT_TRUE(std::isinf(r.blocked_m));
    }
    // On a 10 % slope a block still stands out.
    auto pts=road(.1);block(pts,60,62,-1,1,1.5,6);
    EXPECT_NEAR(analyze(pts).blocked_m,met_at(60),1e-9);
}

/// @brief 내리막의 횡경사와 지상 장애물 구별
TEST(Occupancy,DownhillCrossfallDoesNotBecomeAnObstacle) {
    auto pts=road(-.1);
    for(auto& p:pts) p.z+=.06*p.y;
    const auto body=perception::sweep(straight(),0,0,0,NAN,control::RigModel{});
    const perception::RoadPlane tangent{0,0,0,.1,-.06,1};
    EXPECT_TRUE(std::isfinite(perception::analyze(pts,0,0,0,{},{},body,4.658).blocked_m));
    const auto pavement=perception::analyze(pts,0,0,0,{},{},body,4.658,{},tangent);
    EXPECT_TRUE(pavement.unexplained.empty());
    EXPECT_TRUE(std::isinf(pavement.blocked_m));
    // A low box on the same slope remains a hit, and the rig stops before its face.
    for(double y=-.75;y<=.75;y+=.25) pts.push_back({30,y,-3+.06*y+.6});
    const auto with_box=perception::analyze(pts,0,0,0,{},{},body,4.658,{},tangent);
    EXPECT_NEAR(with_box.blocked_m,met_at(30),1e-9);
}

/// @brief 과거에 반사된 모든 높이를 확인한 뒤 근접 장애물 해제
TEST(Occupancy,NearClearanceRequiresPassingThroughAllPreviouslyHitHeights) {
    perception::WorldGrid grid{5,1,0,0,.25,std::vector<std::int8_t>(5,perception::kCellUnknown)};
    const auto frame=[&] {return perception::GridFrame{5,1,0,0,0,.25,grid.cells,0,0};};
    const std::array<Point,2> hits={Point{.625,.125,.625},Point{.625,.125,.875}};
    const std::array<Point,1> high_end={Point{1.125,.125,.875}};
    const std::array<Point,1> hit_end={hits[0]};
    const std::array<Point,1> low_end={Point{1.125,.125,.625}};
    perception::NearVisibility visibility;
    perception::LocalObstacleMap map;
    grid.cells[2]=perception::kCellObstacle;
    visibility.update(grid,hits,{},0,0,0,0);
    map.integrate(frame(),0);
    visibility.update(grid,hits,{},.1,.1,0,0);
    map.integrate(frame(),.1);
    ASSERT_TRUE(map.obstacle(.625,.125,.1));

    grid.cells[2]=perception::kCellUnknown;
    const std::array high_and_hit={
        perception::ScanRays{{.125,.125,.875},high_end,.2},
        perception::ScanRays{{.125,.125,.625},hit_end,.2},
        perception::ScanRays{{.125,.125,.625},low_end,.1},
    };
    visibility.update(grid,{},high_and_hit,.2,.2,0,0);
    EXPECT_EQ(grid.cells[2],perception::kCellUnknown);
    map.integrate(frame(),.2);
    EXPECT_TRUE(map.obstacle(.625,.125,.2));

    const std::array clear={perception::ScanRays{{.125,.125,.625},low_end,.3}};
    visibility.update(grid,{},clear,.3,.3,0,0);
    EXPECT_EQ(grid.cells[2],perception::kCellCleared);
    map.integrate(frame(),.3);
    EXPECT_FALSE(map.obstacle(.625,.125,.3));
    EXPECT_FALSE(map.seen(.625,.125));
}

// Recording 20261211-010236 at 517.22 s, braking 7 -> 3 m/s in a toll booth's exit lane: L_F's lowest rows
// reached a drain channel beside the lane, returns 0.69-0.94 m below the road at 20.7-21.2 m ahead and
// 2.6-3.2 m right, and the lane's road returns 18-24 m ahead stood 0.9 m above that ground in two frames
// (the truck stopped in front of them; the driver later drove over the spot). The truck's up axis then
// (0.0159 ahead, 0.0011 left, 0.99987 up): the nose down 0.9 deg.
/// @brief 차로 옆 움푹 팬 지형이 도로 지면 추정에 미치는 영향 확인
TEST(Occupancy,AHoleBesideTheLaneLeavesTheRoadGround) {
    const control::RigModel rig;
    const auto body=perception::sweep(straight(),0,0,0,NAN,rig);
    const perception::RoadPlane plane{0,0,0,.0159,.0011,.99987};
    auto pts=road();
    for(const double x:{20.7,20.9,21.2}) for(const double y:{-3.2,-2.9,-2.6}) for(const double z:{-.94,-.69}) pts.push_back({x,y,z});
    const auto lowest=perception::analyze(pts,0,0,0,{},{},body,rig.front_m);
    EXPECT_TRUE(std::isfinite(lowest.blocked_m));
    const auto r=perception::analyze(pts,0,0,0,{},{},body,rig.front_m,{},plane);
    for(const auto& q:r.unexplained) EXPECT_GT(std::abs(q.y),1.6)<<q.x<<" "<<q.y;
    EXPECT_TRUE(std::isinf(r.blocked_m));
    // A 0.6 m box in the lane beside the hole still stands out.
    auto box=pts;block(box,20,20.5,-.5,.5,.6);
    EXPECT_NEAR(perception::analyze(box,0,0,0,{},{},body,rig.front_m,{},plane).blocked_m,met_at(20),1e-9);
}

// L_F (3.03 m above the road, its lowest beam 13 deg down) meets the road from 17.3 m ahead of base_link;
// nearer, the mirror LiDARs see ground in few tiles beside the cab and the lowest beam passes 1.74 m above
// the road 10 m ahead. A car standing 8-12.5 m ahead, seen from 1.0 m up, with the ground seen in one tile
// beside it: that tile lies on the truck's road plane, so it stays the ground.
/// @brief 상부 구조물만으로 지면을 추정하지 않음
TEST(Occupancy,AnOverheadStructureAloneDoesNotEstablishGround) {
    // 01:44:58: the road under the structure was hidden. Its lowest returns
    // at 6.1 m made the rest of the structure look like a low obstacle.
    const control::RigModel rig;
    const auto body=perception::sweep(straight(),0,0,0,NAN,rig);
    const perception::RoadPlane plane{0,0,0,0,0,1};
    std::vector<Point> pts;
    for(double x:{14.,14.1,14.2,14.3}) for(double z:{6.1,6.8}) pts.push_back({x,0,z});
    const auto clear=perception::analyze(pts,0,0,0,{},{},body,rig.front_m,{},plane);
    EXPECT_TRUE(clear.unexplained.empty());
    EXPECT_TRUE(std::isinf(clear.blocked_m));
    // Seeing the support from pavement to bumper height must still block this path.
    for(double x:{14.,14.1,14.2,14.3}) for(double z:{0.,.8}) pts.push_back({x,0,z});
    EXPECT_TRUE(std::isfinite(perception::analyze(pts,0,0,0,{},{},body,rig.front_m,{},plane).blocked_m));
}

/// @brief 노면이 고개에 가려진 터널에서 천장은 지면이 되지 않고, 가려진 노면에 선 물체와 다시 보이는 오르막은 구별됨
TEST(Occupancy,ACeilingOverAHiddenRoadIsNotGround) {
    const control::RigModel rig;
    const auto body=perception::sweep(straight(),0,0,0,NAN,rig);
    const auto blocked=[&](const std::vector<Point>& pts) {
        return perception::analyze(pts,0,0,0,{},{},body,rig.front_m,{},perception::RoadPlane{0,0,0,0,0,1}).blocked_m;
    };
    std::vector<Point> seen;
    for(double x=0;x<=20;x+=.5) for(double y=-10;y<=10;y+=.5) seen.push_back({x,y,0});
    auto tunnel=seen;
    for(double x=15;x<=45;x+=.5) for(double y=-4;y<=4;y+=.5) for(double z:{5.,5.8}) tunnel.push_back({x,y,z});
    EXPECT_TRUE(std::isinf(blocked(tunnel)));
    auto behind=tunnel;block(behind,40,42,-1,1,1.5);
    EXPECT_NEAR(blocked(behind),met_at(40),1e-9);
    auto uphill=seen;
    for(double x=30;x<=60;x+=.5) for(double y=-10;y<=10;y+=.5) uphill.push_back({x,y,.08*(x-20)});
    EXPECT_TRUE(std::isinf(blocked(uphill)));
}

/// @brief 지면 관측이 적더라도 앞차를 장애물로 유지
TEST(Occupancy,ACarInFrontWithLittleGroundSeenStays) {
    const control::RigModel rig;
    const auto body=perception::sweep(straight(),0,0,0,NAN,rig);
    std::vector<Point> pts;
    for(double x=8;x<10;x+=.25) for(double y=2;y<3.9;y+=.25) pts.push_back({x,y,0});
    for(double y=-.9;y<=.9;y+=.25) for(double z=1;z<=1.5;z+=.1) pts.push_back({8,y,z});
    for(double x=8;x<=12.5;x+=.5) for(double y=-.9;y<=.9;y+=.5) pts.push_back({x,y,1.5});
    const auto r=perception::analyze(pts,0,0,0,{},{},body,rig.front_m,{},perception::RoadPlane{0,0,0,0,0,1});
    EXPECT_GT(r.unexplained.size(),20u);
    EXPECT_NEAR(r.blocked_m,met_at(8),1e-9);
}

/// @brief 자차 트레일러와 노변 물체를 전방 장애물에서 제외
TEST(Occupancy,OwnTrailerAndRoadsideAreNotOnThePath) {
    auto pts=road();
    block(pts,-15,-2,-1.2,1.2,4);          // the trailer behind the cab
    block(pts,0,100,4,4.2,.9);             // a guardrail 4 m to the left
    const auto r=analyze(pts,{},{Box{-8,0,0,13.6,2.55}});
    for(const auto& q:r.unexplained) EXPECT_GT(q.y,3.5);    // the guardrail only
    EXPECT_TRUE(std::isinf(r.blocked_m));
    // A few stray returns are not a blocked stretch.
    auto stray=road();stray.push_back({30,0,1});stray.push_back({50,0,1});
    EXPECT_TRUE(std::isinf(analyze(stray).blocked_m));
}

/// @brief 라이다 측정 시각에 맞춰 차량 위치 보정
TEST(Occupancy,GtBoxGoesBackToTheCloudTime) {
    // 80 km/h lead: the cloud shows it where it was 0.13 s before the GT box (2.9 m back).
    const double v=80/3.6,dt=-.13;
    auto pts=road();block(pts,40-2.9,44.5-2.9,-.9,.9,1.5);
    const Box gt{42.25,0,0,4.5,1.8};
    EXPECT_NEAR(analyze(pts,{gt}).blocked_m,met_at(37.1),1e-9);   // the live false positive
    const auto r=analyze(pts,{perception::moved(gt,v,dt)});
    EXPECT_TRUE(r.unexplained.empty());
    EXPECT_TRUE(std::isinf(r.blocked_m));
    // Clouds 0.1 s apart: the box covers both positions.
    const auto both=perception::moved(gt,v,dt,.1);
    EXPECT_NEAR(both.length,4.5+v*.1,1e-9);
    EXPECT_TRUE(both.contains(42.25-2.9-2.25-1,0) && both.contains(42.25-2.9+2.25+1,0));
}

/// @brief 다른 트레일러의 반사점을 차체 상자와 대조
TEST(Occupancy,PointsOnAnAiTrailerAreExplainedByItsBox) {
    // A semi ahead in the lane: tractor x 54..60, trailer x 40..53.6 (core 0.65.0 publishes the
    // trailer's own box). With the tractor's box alone the trailer's returns were obstacles.
    auto pts=road();block(pts,40,53.6,-1.2,1.2,3.6);block(pts,54,60,-1.2,1.2,3.6);
    const Box tractor{57,0,0,6,2.5},trailer{46.8,0,0,13.6,2.5};
    const auto before=analyze(pts,{tractor});
    EXPECT_GT(before.unexplained.size(),20u);EXPECT_NEAR(before.blocked_m,met_at(40),1e-9);
    const auto after=analyze(pts,{tractor,trailer});
    EXPECT_TRUE(after.unexplained.empty());EXPECT_TRUE(std::isinf(after.blocked_m));
    // Moving at 20 m/s, GT 0.13 s after the clouds: the box goes back to the cloud time.
    const Box ahead_trailer{46.8+20*.13,0,0,13.6,2.5},ahead_tractor{57+20*.13,0,0,6,2.5};
    const auto moved=analyze(pts,{perception::moved(ahead_tractor,20,-.13),perception::moved(ahead_trailer,20,-.13)});
    EXPECT_TRUE(moved.unexplained.empty());
}

// Hanging over the lane with the clearance below it free (the 21:35 drive's branches and canopies: lowest
// returns 1.86-4.2 m): overhead, shown, not counted. A post from the ground, and an arm across the lane at
// 0.9-1.1 m, count.
/// @brief 지면에서 이어지는 기둥과 떠 있는 반사점 구분
TEST(Occupancy,OnlyColumnsStandingOnTheGroundCount) {
    auto canopy=road();
    for(double x=30;x<=36;x+=.25) for(double y=-2;y<=2;y+=.25) for(double z=1.9;z<=4.2;z+=.3) canopy.push_back({x,y,z});
    const auto r=analyze(canopy);
    EXPECT_TRUE(r.unexplained.empty());
    EXPECT_GT(r.overhead.size(),1000u);
    EXPECT_TRUE(std::isinf(r.blocked_m));
    auto post=road();block(post,30,30.3,-.15,.15,6);
    EXPECT_NEAR(analyze(post).blocked_m,met_at(30),1e-9);
    auto arm=road();
    for(double y=-3;y<=3;y+=.1) for(double z=.9;z<=1.1;z+=.1) arm.push_back({30,y,z});
    EXPECT_NEAR(analyze(arm).blocked_m,met_at(30),1e-9);
}

// The swept body, not a band around the lane centre: beside the tractor on a straight a post 1.25 + 0.15 m
// out is met, 1.5 m out is not; in a 90 deg left turn of radius 15 m, a post 2.5 m inside the lane centre
// (outside the old +-1.6 m band) is met by the trailer only: its no-slip point runs on sqrt(15^2 + 0.513^2 -
// 7.937^2) = 12.74 m, its inner edge at 11.46 m, while the tractor's inner edge stays at 13.75 m.
/// @brief 회전 시 안쪽으로 파고드는 트레일러 궤적까지 장애물 검사
TEST(Occupancy,TheSweptBodyHasTheTrailerOffTrackingInTurns) {
    auto edge=road();block(edge,30,30.3,1.38,1.6,1.5);
    EXPECT_TRUE(std::isfinite(analyze(edge).blocked_m));
    auto beyond=road();block(beyond,30,30.3,1.5,1.8,1.5);
    EXPECT_TRUE(std::isinf(analyze(beyond).blocked_m));
    // Straight 0..30 along +x, then the arc about (30, 15).
    std::vector<std::array<double,2>> turn;
    for(double x=0;x<30;x+=1) turn.push_back({x,0});
    for(double a=0;a<=std::numbers::pi/2+1e-9;a+=1/15.0) turn.push_back({30+15*std::sin(a),15-15*std::cos(a)});
    std::vector<Point> pts;
    for(double x=0;x<=60;x+=.5) for(double y=-10;y<=30;y+=.5) pts.push_back({x,y,0});
    const double a=std::numbers::pi/4,r=12.5;
    block(pts,30+r*std::sin(a)-.15,30+r*std::sin(a)+.15,15-r*std::cos(a)-.15,15-r*std::cos(a)+.15,2);
    const control::RigModel rig;
    const auto with=perception::analyze(pts,0,0,0,{},{},perception::sweep(turn,0,0,0,0,rig),rig.front_m);
    const auto without=perception::analyze(pts,0,0,0,{},{},perception::sweep(turn,0,0,0,NAN,rig),rig.front_m);
    EXPECT_TRUE(std::isfinite(with.blocked_m));
    EXPECT_TRUE(std::isinf(without.blocked_m));
    // The trailer meets it after the tractor has passed it (the post is 30 + 15 pi/4 = 41.8 m along the lane).
    EXPECT_GT(with.blocked_m,41.8);
}

/// @brief 회전된 차체 내부 판정 두 구현의 일치 여부 확인
TEST(Occupancy,BoxTestAgreesWithBoxContains) {
    // Hand-worked: a 4 x 2 m box turned 90 degrees with a 0.5 m margin spans x -1.5..1.5, y -2.5..2.5.
    const perception::BoxTest turned({0,0,std::numbers::pi/2,4,2},.5);
    EXPECT_TRUE(turned.contains(1.4,2.4));EXPECT_TRUE(turned.contains(-1.4,-2.4));
    EXPECT_FALSE(turned.contains(1.6,0));EXPECT_FALSE(turned.contains(0,2.6));EXPECT_FALSE(turned.contains(2.4,1.4));
    // Box::contains decides the rest: points around and on the corners of boxes at many headings, sizes and margins.
    for(int k=0;k<24;++k) {
        const Box b{1000.5+k,-2000.25-k,k*std::numbers::pi/12-3,2+k*.7,1.5+k*.1};
        for(const double margin:{0.0,.4,.6}) {
            const perception::BoxTest test(b,margin);
            const double c=std::cos(b.yaw),s=std::sin(b.yaw);
            for(const double fu:{-1.2,-1.0,-.999999,-.5,0.0,.5,.999999,1.0,1.000001,1.2})
                for(const double fv:{-1.2,-1.0,-.5,0.0,.5,.999999,1.0,1.000001,1.2}) {
                    const double u=fu*(b.length/2+margin),v=fv*(b.width/2+margin);
                    const double px=b.x+u*c-v*s,py=b.y+u*s+v*c;
                    EXPECT_EQ(test.contains(px,py),b.contains(px,py,margin)) << k << " " << margin << " " << fu << " " << fv;
                }
        }
    }
}
