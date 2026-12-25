/// 검증 수준: 단위 시험
// 원호 도로에서 차체 모서리가 차로 안에 드는지 도로의 원 중심에서 잰 거리로 확인한다. 기대값은 손으로 푼 정상 선회다:
// 반경 R로 도는 구동축에서 핀은 sqrt(R^2+0.513^2), 트레일러 축은 sqrt(핀^2-7.937^2)를 돌고, 트랙터 앞 바깥 모서리는
// sqrt((R+1.25)^2+4.658^2)에 있다. R 27 m면 안쪽 2.46 m, 바깥쪽 1.63 m라 폭 4.5 m 차로에는 바깥으로 0.21~0.62 m 비켜야 든다.
#include "control/rig_path.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <vector>

namespace {
using namespace control;
constexpr double pi=std::numbers::pi,before=120;

// 직선 before m, 왼쪽(side 1)이나 오른쪽(-1)으로 angle만큼 도는 반경 R의 원호, 직선.
struct ArcRoad {
    double R,angle;int side=1;
    std::vector<std::array<double,2>> points() const {
        std::vector<std::array<double,2>> out;
        const double arc=R*angle;
        for(double s=0;s<=before+arc+150;s+=1) {
            if(s<=before) {out.push_back({s,0});continue;}
            const double a=std::min(angle,(s-before)/R),rest=std::max(0.,s-before-arc);
            out.push_back({before+R*std::sin(a)+rest*std::cos(a),side*(R-R*std::cos(a)+rest*std::sin(a))});
        }
        return out;
    }
    // 차로 중심에서 왼쪽으로 잰 거리.
    double offset(double x,double y) const {
        y*=side;
        if(x<=before && y<R) return side*y;
        const double a=std::atan2(x-before,R-y);
        if(a>=0 && a<=angle) return side*(R-std::hypot(x-before,y-R));
        return side*(-(x-before-R*std::sin(angle))*std::sin(angle)+(y-R+R*std::cos(angle))*std::cos(angle));
    }
};

struct Extent {double left=-1e9,right=-1e9;   // 차로 중심에서 왼쪽, 오른쪽으로 가장 멀리 나간 거리
    void add(double d) {left=std::max(left,d);right=std::max(right,-d);}
    double largest() const {return std::max(left,right);}
};
void box(const ArcRoad& road,double x,double y,double yaw,double from,double to,double half,Extent& out) {
    for(double a=from;a<=to+1e-9;a+=(to-from)/20) for(const double b:{half,-half})
        out.add(road.offset(x+a*std::cos(yaw)-b*std::sin(yaw),y+a*std::sin(yaw)+b*std::cos(yaw)));
}

struct Drive {Extent tractor,trailer;double middle=0,largest_step=0,end_offset=0,end_hitch=0;bool solved=true;};
// 0.1초마다 경로를 새로 풀고, 경로의 곡률에 작은 되먹임을 더해 따라간다.
Drive drive(const ArcRoad& road,double width,double speed,const RigModel& rig,bool trailer,double start_offset=0) {
    LanePath lane(road.points(),width);
    RigPath path;RigPath::Input in;
    in.lane=&lane;in.rig=rig;in.trailer=trailer;in.speed=speed;
    RigState truck{30,start_offset,0,0};
    Drive out;double s=30,curvature=0;
    const double end=before+road.R*road.angle+100;
    while(s<end) {
        const auto place=[&] {s=lane.project(truck.x,truck.y,std::max(0.,s-5),s+10).s;};
        place();
        const auto was=path.at(s,lane,6);
        in.s=s;in.offset=lane.offset(truck.x,truck.y,s);in.heading=std::remainder(truck.yaw-lane.heading(s),2*pi);
        in.curvature=curvature;in.hitch=truck.hitch;in.following=truck.following_hitches;
        if(!path.update(in)) {out.solved=false;return out;}
        if(const auto now=path.at(s,lane,6);was && now) out.largest_step=std::max(out.largest_step,std::abs(now->offset-was->offset));
        for(int i=0;i<5;++i) {
            place();
            const auto r=path.at(s,lane,6);
            if(!r) {out.solved=false;return out;}
            const double e=lane.offset(truck.x,truck.y,s)-r->offset,h=std::remainder(truck.yaw-lane.heading(s),2*pi)-r->heading;
            curvature=r->curvature+lane.curvature(s,6)-.02*e-.28*h;
            rig_step(truck,1,rig.front_for_curvature(curvature),speed*.02,rig,trailer);
            box(road,truck.x,truck.y,truck.yaw,-rig.rear_m,rig.front_m,rig.half_width_m,out.tractor);
            if(trailer) visit_trailers(truck,rig,[&](std::size_t,const RigPose& pin,const TrailerLink& l) {
                box(road,pin.x,pin.y,pin.yaw,-l.rear_m,l.front_m,l.half_width_m,out.trailer);return true;});
            if(std::abs(s-(before+road.R*road.angle*.7))<speed*.02) out.middle=road.offset(truck.x,truck.y);
        }
    }
    out.end_offset=road.offset(truck.x,truck.y);out.end_hitch=truck.hitch;
    return out;
}
} // namespace

/// @brief 반경 27 m 좌우 커브에서 두 차체가 차로를 지키고 직선에서 정렬되는지 확인
TEST(RigPath,TrailerAndTractorStayInTheLaneOnA27mCurve) {
    for(const int side:{1,-1}) {
        const auto r=drive({27,pi,side},4.5,6,RigModel{},true);
        ASSERT_TRUE(r.solved);
        EXPECT_LE(r.tractor.largest(),2.25)<<side;
        EXPECT_LE(r.trailer.largest(),2.25)<<side;
        EXPECT_GE(-side*r.middle,.21)<<side;EXPECT_LE(-side*r.middle,.62)<<side;
        EXPECT_NEAR(r.end_offset,0,.05);EXPECT_NEAR(r.end_hitch,0,.01);
    }
}

// 트레일러가 없으면 27 m 커브에서 트레일러 때문에 비켜야 하던 0.21 m가 필요 없다.
/// @brief 트레일러가 없을 때 불필요한 바깥쪽 이동 방지
TEST(RigPath,WithoutATrailerTheTractorDoesNotSwingOut) {
    const auto r=drive({27,pi},4.5,6,RigModel{},false);
    ASSERT_TRUE(r.solved);
    EXPECT_LE(r.tractor.largest(),2.25);
    EXPECT_LT(std::abs(r.middle),.21);
}

// 폭 3.5 m 차로에는 4.09 m짜리 쓸림이 들지 않는다. 남는 넘침은 트레일러가 안쪽에서 맡는다.
/// @brief 폭이 부족한 커브에서 트랙터를 차로 안에 유지
TEST(RigPath,WhereTheRigCannotFitTheTrailerTakesTheExcess) {
    const auto r=drive({27,pi},3.5,6,RigModel{},true);
    ASSERT_TRUE(r.solved);
    EXPECT_LE(r.tractor.largest(),1.75+.05);
    EXPECT_GT(r.trailer.left,1.75+.3);
}

/// @brief 트레일러 두 대를 연결한 차량의 커브 차로 유지
TEST(RigPath,TwoTrailersStayInTheLane) {
    RigModel rig;
    rig.trailer_wheelbase_m=6.5;rig.trailer_rear_m=7.5;
    rig.following_trailers={{.2,6.5,1.3,9,1.275}};
    const auto r=drive({45,pi},4.5,8,rig,true);
    ASSERT_TRUE(r.solved);
    EXPECT_LE(r.tractor.largest(),2.25);
    EXPECT_LE(r.trailer.largest(),2.25);
}

/// @brief 편심 상태에서 경로가 튀지 않고 차로 중앙으로 복귀
TEST(RigPath,ReturnsToTheCentreWithoutAStep) {
    const auto r=drive({5000,.01},4.5,15,RigModel{},true,.6);
    ASSERT_TRUE(r.solved);
    EXPECT_LE(r.largest_step,.02);
    EXPECT_LE(r.tractor.right,1.25+.1);
    EXPECT_NEAR(r.end_offset,0,.05);
}

/// @brief 계획 실패 시 기존 경로를 해당 차로와 유효 구간 안에서만 재사용
TEST(RigPath,KeepsTheLastPathWhenItCannotPlanAndAnswersOnlyForItsLane) {
    const LanePath lane(ArcRoad{100,1}.points(),4.5);
    LanePath other(ArcRoad{100,1,-1}.points(),4.5);other.path_id=lane.path_id+1;
    RigPath path;RigPath::Input in;in.lane=&lane;in.s=30;in.speed=10;in.trailer=true;
    ASSERT_TRUE(path.update(in));
    EXPECT_TRUE(path.at(30,lane,6));
    EXPECT_FALSE(path.at(30+path.end_s(),lane,6));
    in.hitch=NAN;
    EXPECT_FALSE(path.update(in));
    EXPECT_TRUE(path.at(30,lane,6));
    EXPECT_FALSE(path.at(30,other,6));
    path.reset();
    EXPECT_FALSE(path.at(30,lane,6));
}
