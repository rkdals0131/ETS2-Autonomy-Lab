/// 검증 수준: 통합 시험
// A lane change whose target lane file goes away, and an engagement while a side lane file goes
// away, replayed from the 2026-12-07 drives.
//   A (15:43, highway, 54 t; logs 20261207-151929): "Lane change to the right over 297.569 m" at
//     15:43:20.177 toward the right file's path 38 revision 17, a lane that joined the road from the
//     right at about 10 degrees (provider: prefab ch_4200c, exit 10.1, lane rank 0 -> 2). The merge
//     offsets the drive logged against it and then path 39 (22.8: -2.05, 23.8: -4.05, 24.86: -5.25 m)
//     are the old merge's quintic from 6.93 m and -0.18 rad (fitted by hand to the four 1 Hz values,
//     residuals under 0.1 m): it kept the lanes' angle as a heading error and ran 5 m beyond the target
//     lane's centre. At 15:43:21.726 the provider reset its followed file to path 39 revision 115 (the
//     target lane, from the truck), the right file went and the left file became path 40 (the lane
//     left); 15:43:21.905 the drive took path 39 from the main file. 15:43:23.77-26.35 the provider
//     wrote nothing (the truck 4.06-5.23 m off every mapped lane).
//   B (21:37, bag 20261207-213520-df755633; test/data/drive-20261207-lane-swap-engage.json): the
//     autopilot engaged at 21:37:36.737 at 3.17 m/s with the truck 1.99 m left of the right file's
//     path 7 revision 5, heading -0.328 rad against it; LCC searched (it took a lane only within
//     1.85 m and 0.1 rad), nobody steered, the autopilot stopped and set the parking brake. At
//     21:37:37.508 the provider reset to path 8 revision 13 (the same lane) and removed the right file.
//   A junction lane change (21:54:50.98, the same bag; test/data/drive-20261207-junction-lane-change.json):
//     started with the truck turning across the lanes; its merge passed the target's centre by 2.5 m.
#include "control/lane_change_request.hpp"
#include "control/lane_source.hpp"
#include "control/lateral_limits.hpp"
#include "control/lcc_state.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <numbers>
#include <string>
#include <vector>

namespace fs=std::filesystem;

namespace {
struct Dir {
    fs::path path;
    explicit Dir(const char* name):path(fs::temp_directory_path()/("ets2_lane_change_files_"+std::string(name))) {fs::remove_all(path);fs::create_directories(path);}
    ~Dir() {std::error_code e;fs::remove_all(path,e);}
};
using Points=std::vector<std::array<double,2>>;
void write_lane(const std::string& file,const Points& xy,long long path_id,long long revision,double width=4.5) {
    std::ofstream out(file,std::ios::trunc);
    out.precision(10);
    out<<"{\"frame_id\":\"world\",\"lane_width_m\":"<<width<<",\"path_id\":"<<path_id<<",\"revision\":"<<revision
       <<",\"start_s\":0,\"end_reason\":\"distance_limit\",\"points\":[";
    for(size_t i=0;i<xy.size();++i) out<<(i?",":"")<<"["<<xy[i][0]<<","<<xy[i][1]<<"]";
    out<<"]}";
}

// Case A's geometry: the followed lane along y = 0; the target lane coming in from the right at 0.18 rad
// (straight to (8.66, -5.4696), a 60 m arc to (19.40, -4.5), then along y = -4.5): at x = 0 it is 6.93 m
// right of the truck on the followed lane's centre, measured along its own normal, as the merge fit says.
struct Joining {
    static constexpr double angle=.18,radius=60,before=150,xe=8.66;
    struct Pose {double x,y,heading;};
    // At arc length sigma from the target's first point.
    static Pose target(double sigma) {
        const double arc=radius*angle,c=std::cos(angle),s=std::sin(angle);
        const double ye_=-4.5-radius*(1-c);
        if(sigma<=before) return {xe-(before-sigma)*c,ye_-(before-sigma)*s,angle};
        if(sigma<=before+arc) {
            const double h=angle-(sigma-before)/radius,cx=xe+radius*s,cy=ye_-radius*c;
            return {cx-radius*std::sin(h),cy+radius*std::cos(h),h};
        }
        return {xe+radius*s+(sigma-before-arc),-4.5,0};
    }
    // The followed lane's centre from the target's along the target's normal.
    static double spacing(double sigma) {const auto p=target(sigma);return -p.y/std::cos(p.heading);}
    static Points target_points(double from_sigma=0,double length=1700) {
        Points xy;for(double s=from_sigma;s<=from_sigma+length;s+=1.5) {const auto p=target(s);xy.push_back({p.x,p.y});}
        return xy;
    }
    static Points line(double y,double x0=-300,double x1=1500) {Points xy;for(double x=x0;x<=x1;x+=1.5) xy.push_back({x,y});return xy;}
};

// Curvature of the circle through three points.
double curvature(const std::array<double,2>& a,const std::array<double,2>& b,const std::array<double,2>& c) {
    const double ab=std::hypot(b[0]-a[0],b[1]-a[1]),bc=std::hypot(c[0]-b[0],c[1]-b[1]),ca=std::hypot(a[0]-c[0],a[1]-c[1]);
    const double cross=(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);
    return 2*cross/(ab*bc*ca);
}
// The merge's reference in the world: the target's point at its arc length s plus the offset along its normal.
std::array<double,2> world(const LanePath& target,const LaneMerge& merge,double s) {
    const auto l=target.local(s);const double r=merge.at(s).offset;
    return {l.x-std::sin(l.heading)*r,l.y+std::cos(l.heading)*r};
}
struct Fit {double s,offset,heading_error;};
Fit fit_on(LanePath& lane,double x,double y,double yaw) {
    const auto p=lane.track(x,y);
    return {p.s,lane.offset(x,y,p.s),std::remainder(yaw-lane.heading(p.s),2*std::numbers::pi)};
}
} // namespace

/// @brief 차량 모델과 조향 응답에 따른 가속도 및 저크 한계 계산
TEST(LateralLimit,FromTheRigModelAndTheSteeringPlant) {
    // 85 km/h: rate 0.320 - (0.320 - 0.284) * (23.6 - 22.22) / (24.50 - 22.22) = 0.2982 /s at full stick;
    // 23.6^2 * 0.2982 * 0.698 / 3.126 = 37.1 m/s^3, half of it planned. The lateral response was
    // identified up to 2.0 m/s^2.
    const auto limit=control::planned_lateral_limit(23.6);
    EXPECT_NEAR(limit.jerk_mps3,18.5,.2);
    EXPECT_DOUBLE_EQ(limit.acceleration_mps2,2.0);
}

/// @brief 목표 차로 접속 방향을 역조향 오차로 해석하지 않음
TEST(LaneChangeFiles,JoiningTargetLaneIsNoHeadingErrorToTurnBack) {
    const LanePath followed(Joining::line(0),4.5);
    LanePath target(Joining::target_points(),4.5);
    const double v=23.6;
    const auto f=fit_on(target,0,0,0);
    // The start as the drive saw it.
    EXPECT_NEAR(f.offset,6.93,.05);EXPECT_NEAR(f.heading_error,-.18,.005);
    // The old plan (LaneMerge::start against the target): the logged 297.569 m, and its reference
    // 5 m right of the target's centre, beyond the lane's right edge (the logged -5.25 m at 24.86).
    const auto old=LaneMerge::start(f.s,f.offset,f.heading_error,v,.9,4);
    EXPECT_NEAR(old.length,297.6,6);
    double old_lowest=0;for(double s=f.s;s<f.s+old.length;s+=1) old_lowest=std::min(old_lowest,old.at(s).offset);
    EXPECT_LT(old_lowest,-4.5);
    // The plan now: a lane one lane over, the change may start.
    const auto plan=plan_lane_change(followed,target,f.s,f.offset,f.heading_error,v,.9,4,1);
    EXPECT_EQ(plan.along,LaneAlong::Beside);
    const auto& m=plan.merge;
    // Between the two lanes' centres all along (0.3 m for the polyline and the lane's smoothing).
    for(double s=f.s;s<=f.s+m.length;s+=1) {
        const double d=Joining::spacing(s),r=m.at(s).offset;
        EXPECT_GE(r,std::min(0.0,d)-.3)<<s-f.s;EXPECT_LE(r,std::max(0.0,d)+.3)<<s-f.s;
    }
    // In the world: from y = 0 to y = -4.5 on a straight road. Its lateral acceleration within the
    // lane change setting (0.9 m/s^2) and its jerk within the planned limit, from the path's own
    // curvature (circles through points 4 m apart).
    std::vector<std::array<double,2>> w;
    for(double s=f.s;s<=f.s+m.length+40;s+=2) w.push_back(world(target,m,s));
    EXPECT_NEAR(w.front()[1],0,.05);EXPECT_NEAR(w.back()[1],-4.5,.05);
    std::vector<double> a;
    for(size_t i=2;i+2<w.size();++i) a.push_back(v*v*curvature(w[i-2],w[i],w[i+2]));
    double peak=0,jerk=0;
    for(size_t i=0;i<a.size();++i) {
        peak=std::max(peak,std::abs(a[i]));
        if(i>=2) jerk=std::max(jerk,std::abs(a[i]-a[i-2])/4*v);
    }
    EXPECT_LT(peak,.9*1.05);
    EXPECT_LT(jerk,control::planned_lateral_limit(v).jerk_mps3);
    std::printf("[ case A   ] change %.1f m, world peak %.2f m/s^2, jerk %.2f m/s^3; old %.1f m reaching %.2f m\n",m.length,peak,jerk,old.length,old_lowest);
}

/// @brief 주 차로 갱신과 목표 파일 소실이 겹쳐도 기준 경로 유지
TEST(LaneChangeFiles,TargetFileGoneWithTheMainResetKeepsTheReference) {
    Dir dir("case_a");
    LaneSource source((dir.path/"follow.json").string());
    write_lane(source.file(0),Joining::line(0),14,114);
    write_lane(source.file(-1),Joining::line(4.5),35,20);
    write_lane(source.file(1),Joining::target_points(),38,17);
    const double v=23.6;
    auto followed=source.load(0);auto lane=source.load(1);
    const auto f=fit_on(*lane,0,0,0);
    auto merge=plan_lane_change(*followed,*lane,f.s,f.offset,f.heading_error,v,.9,4,1).merge;
    // 1.73 s on (15:43:21.905), the truck on the reference.
    const double s1=f.s+v*1.73;
    const auto truck=world(*lane,merge,s1);
    lane->track(truck[0],truck[1]);
    // What the reference would be from here on with the lane in use.
    std::vector<std::array<double,2>> before;
    for(double s=s1;s<=merge.s0+merge.length;s+=5) before.push_back(world(*lane,merge,s));
    // The provider's reset: the followed file is the target lane from the truck (path 39), the left
    // file the lane left (path 40), no right file.
    Points from_truck;for(const auto& p:lane->points) if(p.x>=truck[0]-1) from_truck.push_back({p.x,p.y});
    write_lane(source.file(0),from_truck,39,115);
    write_lane(source.file(-1),Joining::line(0,truck[0]),40,1);
    fs::remove(source.file(1));
    EXPECT_THROW(lane->extend(source.file(1)),std::runtime_error);
    auto taken=take_over_lane(source,*lane,truck[0],truck[1]);
    ASSERT_TRUE(taken.lane);
    EXPECT_EQ(taken.lane->path_id,39);EXPECT_EQ(taken.side,0);
    merge.s0+=taken.ds;
    // The same reference in the world from the new file.
    size_t k=0;
    for(double s=s1+taken.ds;s<=merge.s0+merge.length && k<before.size();s+=5,++k) {
        const auto p=world(*taken.lane,merge,s);
        EXPECT_LT(std::hypot(p[0]-before[k][0],p[1]-before[k][1]),.05)<<k;
    }
    EXPECT_EQ(k,before.size());
    // 15:43:23.77-26.35: no provider update; the files stay and nothing moves.
    EXPECT_EQ(taken.lane->extend(source.file(0)),0u);
    // Had the provider reset to the lane left instead (the truck nearer it), no file has the lane in
    // use: it stays, with its reference.
    write_lane(source.file(0),Joining::line(0,truck[0]),41,116);
    write_lane(source.file(-1),Joining::line(4.5,truck[0]),42,1);
    auto none=take_over_lane(source,*taken.lane,truck[0],truck[1]);
    EXPECT_FALSE(none.lane);EXPECT_EQ(none.seen[1],41);
}

namespace {
const nlohmann::json& swap_fixture() {
    static const nlohmann::json data=[] {
        std::ifstream in(ETS2_TEST_DATA "/drive-20261207-lane-swap-engage.json");
        return nlohmann::json::parse(in);
    }();
    return data;
}
Points points_of(const nlohmann::json& lane) {
    Points xy;for(const auto& p:lane.at("points")) xy.push_back({p.at(0).get<double>(),p.at(1).get<double>()});
    return xy;
}
} // namespace

/// @brief 주행 중 차로를 확보한 뒤 파일 교체를 거쳐 제어 유지
TEST(LaneChangeFiles,EngagedWhileDrivingTakesTheLaneAndKeepsItThroughTheSwap) {
    const auto& data=swap_fixture();
    const auto& lanes=data.at("lanes");
    Dir dir("case_b");
    LaneSource source((dir.path/"follow.json").string());
    write_lane(source.file(1),points_of(lanes.at("right")),7,5);
    auto lane=source.load(1);
    const auto& samples=data.at("samples");
    const auto& first=samples.at(0);
    const double x0=first.at("x"),y0=first.at("y"),yaw0=first.at("yaw"),v0=first.at("speed");
    const auto f=fit_on(*lane,x0,y0,yaw0);
    // As the drive logged it at 21:37:36.737.
    EXPECT_NEAR(f.offset,1.994,.05);EXPECT_NEAR(f.heading_error,-.328,.012);EXPECT_NEAR(v0,3.17,.02);
    const double width=lane->width;
    EXPECT_FALSE(lane_fit(f.offset,f.heading_error,0,width,v0).settled);
    // An engagement while the autopilot drives: within the lane, heading along it, LCC takes it.
    LccState lcc;
    auto step=lcc.update(true,true,true,false,lane_fit(f.offset,f.heading_error,0,width,v0),false,true);
    ASSERT_EQ(lcc.state,Lcc::Active);ASSERT_TRUE(step.merge_start);
    // The merge from there stays within the lane: heading 0.328 rad toward the centre at 3.17 m/s
    // (5 m/s in the merge's length) turns back within v^2 h^2 / 2 = 25 * 0.108 / 2 = 1.3 m of travel
    // at 1 m/s^2, short of the lane's far half (2.25 m).
    auto merge=LaneMerge::start(f.s,f.offset,f.heading_error,v0);
    for(double s=f.s;s<=f.s+merge.length;s+=.5) EXPECT_LE(std::abs(merge.at(s).offset),width/2)<<s-f.s;
    // The recorded truck (its wheel held, nobody steering) through the provider's reset at 21:37:37.508.
    bool swapped=false;
    for(const auto& sample:samples) {
        const double x=sample.at("x"),y=sample.at("y"),yaw=sample.at("yaw"),v=sample.at("speed");
        if(!swapped && sample.at("time").get<std::string>()>="21:37:37.508") {
            write_lane(source.file(0),points_of(lanes.at("main")),8,13);
            write_lane(source.file(-1),points_of(lanes.at("left")),9,2);
            fs::remove(source.file(1));
            EXPECT_THROW(lane->extend(source.file(1)),std::runtime_error);
            lane->track(x,y);
            const double s_old=lane->progress;
            auto taken=take_over_lane(source,*lane,x,y);
            ASSERT_TRUE(taken.lane);
            EXPECT_EQ(taken.lane->path_id,8);EXPECT_EQ(taken.side,0);
            // The reset file starts ahead of the truck: its lane distance there is negative.
            EXPECT_LT(s_old+taken.ds,0);
            // The merge's reference in the world over the rest of it, before and after (path 8 is path 7
            // from its first point on).
            const auto moved=merge;merge.s0+=taken.ds;
            int compared=0;
            for(double s=s_old+3;s<=moved.s0+moved.length;s+=2,++compared) {
                const auto at_old=world(*lane,moved,s),at_new=world(*taken.lane,merge,s+taken.ds);
                EXPECT_LT(std::hypot(at_new[0]-at_old[0],at_new[1]-at_old[1]),.05)<<s-s_old;
            }
            EXPECT_GT(compared,10);
            lane=std::move(taken.lane);swapped=true;
        }
        const auto g=fit_on(*lane,x,y,yaw);
        lcc.update(true,true,true,false,lane_fit(g.offset,g.heading_error,merge.at(g.s).offset,width,v),false,v>.1);
        EXPECT_EQ(lcc.state,Lcc::Active)<<sample.at("time").get<std::string>();
    }
    EXPECT_TRUE(swapped);
}

// A, 15:43:26.709-26.724 (after the truck had run 5 m right of the target lane): LCC lost the lane at
// 61 km/h with the truck -1.83 m off it heading 0.4526 rad back across it, and took it back 15 ms later
// "merging over 559.848 m from -1.71534 m". Turning 0.45 rad back takes v^2 h^2 / (2 a) = 16.9^2 *
// 0.205 / 2 = 29 m of lateral travel at the merge's 1 m/s^2 (15 m at 2 m/s^2): no path from there stays
// in a 4.5 m lane. That merge carried the reference tens of metres left; the truck crossed the lanes
// to 9.97 m off the next lane taken (15:43:28.886).
/// @brief 고속에서 여러 차로를 가로지르는 복귀 거부
TEST(LaneChangeFiles,RetakeAcrossTheLaneAtSpeedIsRefused) {
    const double v=61/3.6,width=4.5;
    const auto merge=LaneMerge::start(0,-1.71534,.4526,v);
    EXPECT_NEAR(merge.length,559.848,559.848*.03);
    EXPECT_GT(merge.widest_m(),29);
    const auto fit=lane_fit(-1.83222,.452572,0,width,v);
    EXPECT_FALSE(fit.retake);
    LccState lcc;lcc.state=Lcc::Search;lcc.lost=true;
    EXPECT_EQ((lcc.update(true,true,true,false,fit,false,true),lcc.state),Lcc::Search);
}

namespace {
const nlohmann::json& junction_fixture() {
    static const nlohmann::json data=[] {
        std::ifstream in(ETS2_TEST_DATA "/drive-20261207-junction-lane-change.json");
        return nlohmann::json::parse(in);
    }();
    return data;
}
LanePath lane_of(const nlohmann::json& lane) {
    return LanePath(points_of(lane),lane.at("lane_width_m").get<double>());
}
} // namespace

// 21:54:50.98 (bag 20261207-213520-df755633, test/data/drive-20261207-junction-lane-change.json):
// "Lane change to the left over 51.4928 m" at walking pace inside a right turn, toward the left file's
// path 125 revision 60 from the main file's path 116, the truck 5.42 m right of path 125 heading
// 0.561 rad across it (its rear point short of path 125's first point; 116 still turning there,
// 0.37 rad from 125, parallel 4.5 m right of it 12 m on). The logged merge offset rose past the
// target's centre to +2.50 m (21:54:59.62) and came back by 21:55:03.9; at 21:54:57.067 the provider
// reset its files (main: path 126 revision 48, the same lane from its first point on; left gone)
// and the drive took path 126 from the main file.
/// @brief 교차로에서 차로 간 방향 차이가 크면 변경 보류
TEST(LaneChangeFiles,JunctionChangeHeadingAcrossTheLanesWaits) {
    const auto& data=junction_fixture();
    const auto& lanes=data.at("lanes");
    const auto& samples=data.at("samples");
    const auto followed=lane_of(lanes.at("116"));
    auto target=lane_of(lanes.at("125"));
    // The first frame of the change.
    const nlohmann::json* start=nullptr;
    for(const auto& s:samples) if(s.at("lane_change").get<int>()==-1) {start=&s;break;}
    ASSERT_NE(start,nullptr);
    const double x=start->at("x"),y=start->at("y"),yaw=start->at("yaw"),v=start->at("speed");
    const auto f=fit_on(target,x,y,yaw);
    EXPECT_NEAR(f.offset,start->at("offset").get<double>(),.05);
    EXPECT_NEAR(f.heading_error,start->at("heading_error").get<double>(),.01);
    // The plan then (LaneMerge::start against the target, the lane change's 0.9 m/s^2 and 4 s): 51.49 m,
    // and the logged merge offsets on path 125 are its reference at the truck's lane distance.
    const auto old=LaneMerge::start(f.s,f.offset,f.heading_error,v,.9,4);
    EXPECT_NEAR(old.length,51.4928,.3);   // the logged start frame is 0.2 s before this sample
    int compared=0;double highest=-INFINITY;
    for(double s=f.s;s<f.s+old.length;s+=.5) highest=std::max(highest,old.at(s).offset);
    EXPECT_NEAR(highest,2.5,.3);
    for(const auto& s:samples) {
        if(s.at("lane_change").get<int>()!=-1 || s.at("path_id").get<int>()!=125) continue;
        const auto g=fit_on(target,s.at("x"),s.at("y"),s.at("yaw"));
        if(g.s<=0) continue;
        EXPECT_NEAR(old.at(g.s).offset,s.at("merge_offset").get<double>(),.25)<<s.at("time").get<std::string>();
        ++compared;
    }
    EXPECT_GT(compared,10);
    // Now: from there no change starts. Against path 116 (as filed, without the drive's wide turn) the
    // truck is 1.5 m left heading about 0.4 rad across it, and a merge of at least 20 m that starts
    // along that heading carries it about 0.2 * 20 * 0.4 = 1.6 m past the target's centre, more than
    // the 0.5 m allowed.
    const auto plan=plan_lane_change(followed,target,f.s,f.offset,f.heading_error,v,.9,4,-1);
    EXPECT_EQ(plan.along,LaneAlong::Across);
    std::printf("[ case C   ] old %.1f m up to %+.2f m; now %.1f m, %.2f m past the lanes (e0 %.2f, m0 %.3f)\n",old.length,highest,plan.merge.length,plan.merge.outside_m(),plan.merge.e0,plan.merge.m0);
    EXPECT_FALSE(lane_along_ok(plan.along));
    // Whatever it plans, a plan that may start stays short of 0.5 m past the target's centre.
    if(lane_along_ok(plan.along))
        for(double s=f.s;s<=f.s+plan.merge.length;s+=.5) EXPECT_LE(plan.merge.at(s).offset,.5)<<s-f.s;
}

// The same drive at 21:54:57.067: the left file (path 125) gone, the main file path 126 (the same lane
// from its first point on, the truck short of that point): the drive takes path 126 and the merge's
// reference ahead stays where it was in the world.
/// @brief 교차로 차로 변경 도중 파일 초기화에도 기준 유지
TEST(LaneChangeFiles,JunctionChangeKeepsItsReferenceThroughTheReset) {
    const auto& data=junction_fixture();
    const auto& lanes=data.at("lanes");
    const auto& samples=data.at("samples");
    Dir dir("case_c");
    LaneSource source((dir.path/"follow.json").string());
    write_lane(source.file(0),points_of(lanes.at("116")),116,47);
    write_lane(source.file(-1),points_of(lanes.at("125")),125,60);
    auto lane=source.load(-1);
    const nlohmann::json* start=nullptr;const nlohmann::json* reset=nullptr;
    for(const auto& s:samples) {
        if(!start && s.at("lane_change").get<int>()==-1) start=&s;
        if(!reset && s.at("path_id").get<int>()==126) reset=&s;
    }
    ASSERT_NE(start,nullptr);ASSERT_NE(reset,nullptr);
    const auto f=fit_on(*lane,start->at("x"),start->at("y"),start->at("yaw"));
    auto merge=LaneMerge::start(f.s,f.offset,f.heading_error,start->at("speed").get<double>(),.9,4);
    const double x=reset->at("x"),y=reset->at("y");
    for(const auto& s:samples) {
        if(&s==reset) break;
        lane->track(s.at("x"),s.at("y"));
    }
    write_lane(source.file(0),points_of(lanes.at("126")),126,48);
    fs::remove(source.file(-1));
    const double s_old=lane->progress;
    auto taken=take_over_lane(source,*lane,x,y);
    ASSERT_TRUE(taken.lane);
    EXPECT_EQ(taken.lane->path_id,126);EXPECT_EQ(taken.side,0);
    EXPECT_EQ(taken.seen[0],0);EXPECT_EQ(taken.seen[1],126);
    const auto moved=merge;merge.s0+=taken.ds;
    int compared=0;
    for(double s=s_old+3;s<=moved.s0+moved.length;s+=2,++compared) {
        const auto a=world(*lane,moved,s),b=world(*taken.lane,merge,s+taken.ds);
        EXPECT_LT(std::hypot(a[0]-b[0],a[1]-b[1]),.05)<<s-s_old;
    }
    EXPECT_GT(compared,5);
}
