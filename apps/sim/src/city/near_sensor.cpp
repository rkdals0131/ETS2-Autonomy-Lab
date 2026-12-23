#include "city/near_sensor.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>

namespace city {
namespace {
constexpr double deg=std::numbers::pi/180;
constexpr double kSeenBehindTrailerM=20;
// 노면이 앞에서 오르더라도 격자가 장애물로 세는 높이까지는 광선을 쏜다.
constexpr double kRiseM=2;
constexpr float kUnderGroundM=5;
// 수평 0.2° 간격 가운데 일곱에 하나만, 줄마다 한 칸씩 밀어 쏜다. 가는 막대에 닿는 광선은 모두 쏜다.
constexpr int kAzimuthStride=7;

struct Beam {double x,y,z;bool through,bars_only;};   // base_link 기준 방향
struct Mount {perception::Point at;std::vector<Beam> beams;};

// 녹화한 빔 표와 /tf의 설치 자세 (Scania S). yaw와 pitch는 ROS 부호다.
Mount mount(perception::Point at,double yaw,double pitch,double half_deg,const std::vector<double>& rows) {
    Mount m{at,{}};
    const int columns=int(std::lround(2*half_deg/.2))+1;
    const double cy=std::cos(yaw*deg),sy=std::sin(yaw*deg),cp=std::cos(pitch*deg),sp=std::sin(pitch*deg);
    for(std::size_t r=0;r<rows.size();++r) for(int c=0;c<columns;++c) {
        const double el=rows[r]*deg,az=(-half_deg+.2*c)*deg;
        const double x=std::cos(el)*std::cos(az),y=std::cos(el)*std::sin(az),z=std::sin(el);
        const double px=x*cp+z*sp;
        m.beams.push_back({px*cy-y*sy,px*sy+y*cy,-x*sp+z*cp,(int(r)+c/kAzimuthStride)%2==0,c%kAzimuthStride!=int(r)%kAzimuthStride});
    }
    return m;
}
const std::array<Mount,3>& mounts() {
    static const std::array<Mount,3> all=[] {
        std::vector<double> front,side;
        for(int k=0;k<10;++k) front.push_back(-5+.8*k);
        for(int k=0;k<=50;++k) front.push_back(3+.2*k);
        for(int k=1;k<=10;++k) front.push_back(13+.8*k);
        for(int k=0;k<64;++k) side.push_back(-13+40.*k/63);
        return std::array<Mount,3>{mount({4.602,0,3.066},0,8,60,front),mount({3.861,1.529,2.489},145,12,50,side),mount({3.861,-1.529,2.489},-145,12,50,side)};
    }();
    return all;
}

// 시야를 막는 차체: 바닥 상자와 높이 구간.
struct Block {
    double x,y,c,s,half_length,half_width,low,high;
    Block(const perception::Box& b,double lo,double hi):x(b.x),y(b.y),c(std::cos(b.yaw)),s(std::sin(b.yaw)),half_length(b.length/2),half_width(b.width/2),low(lo),high(hi) {}
    // o에서 단위 방향 d로 갈 때 들어가는 거리. o가 안에 있으면 막지 않는다.
    double enter(const perception::Point& o,const perception::Point& d,double far) const {
        const double ox=(o.x-x)*c+(o.y-y)*s,oy=-(o.x-x)*s+(o.y-y)*c,dx=d.x*c+d.y*s,dy=-d.x*s+d.y*c;
        double from=0,to=far;
        const auto slab=[&](double p,double v,double lo,double hi) {
            if(v==0) return p>=lo && p<=hi;
            const double a=(lo-p)/v,b=(hi-p)/v;
            from=std::max(from,std::min(a,b));to=std::min(to,std::max(a,b));
            return from<=to;
        };
        if(!slab(ox,dx,-half_length,half_length) || !slab(oy,dy,-half_width,half_width) || !slab(o.z,d.z,low,high)) return far;
        return from>0?from:far;
    }
};

// 뒷바퀴 양쪽 밑의 도로 면에 놓인 base_link 축. 한쪽이라도 면이 없으면 옆으로는 수평이다.
struct Axes {perception::Point ahead,left,up;};
Axes axes(const StaticWorld& world,const NearSensor::Truck& truck) {
    const double c=std::cos(truck.yaw),s=std::sin(truck.yaw),cs=std::cos(truck.slope),ss=std::sin(truck.slope);
    const auto below=[&](double y) {return world.cast(world.local(truck.x-y*s,truck.y+y*c,truck.z+1),{0,0,-1},2);};
    const auto left=below(1),right=below(-1);
    const double bank=left && right?std::atan((double(right->distance)-double(left->distance))/2):0,cb=std::cos(bank),sb=std::sin(bank);
    const perception::Point up{-ss*c,-ss*s,cs};
    return {{cs*c,cs*s,ss},{-s*cb+up.x*sb,c*cb+up.y*sb,up.z*sb},{up.x*cb+s*sb,up.y*cb-c*sb,up.z*cb}};
}
} // namespace

void NearSensor::scan(const StaticWorld& world,const Truck& truck,const std::vector<TrafficObject>& objects,const std::vector<Bar>& bars) {
    const perception::Params window;
    const double c=std::cos(truck.yaw),s=std::sin(truck.yaw);
    const auto [ahead,left,up]=axes(world,truck);
    const auto turned=[&](double x,double y,double z) {
        return perception::Point{ahead.x*x+left.x*y+up.x*z,ahead.y*x+left.y*y+up.y*z,ahead.z*x+left.z*y+up.z*z};
    };
    const auto own=perception::rig_boxes(truck.x,truck.y,truck.yaw,truck.trailer_yaw,truck.rig);
    std::vector<Block> blocks;
    {
        const auto& rig=truck.rig;
        const auto part=[&](double from,double to,double top) {
            const double mid=(from+to)/2;
            blocks.emplace_back(perception::Box{truck.x+mid*c,truck.y+mid*s,truck.yaw,to-from,2*rig.half_width_m},truck.z,truck.z+top);
        };
        part(rig.cab_back_m,rig.front_m,4);part(-rig.rear_m,rig.cab_back_m,1.1);
        if(own.trailer) blocks.emplace_back(*own.trailer,truck.z-1,truck.z+4);
    }
    for(const auto& o:objects) {
        if(std::hypot(o.x-truck.x,o.y-truck.y)>window.ahead+window.side) continue;
        const double z=std::isfinite(o.z)?o.z:truck.z,height=std::isfinite(o.height) && o.height>0?o.height:o.length>7?4.:1.6;
        blocks.emplace_back(perception::Box{o.x,o.y,o.yaw,o.length,o.width},z-.5,z+height);
    }
    std::vector<Block> arms;
    for(const auto& b:bars) if(std::hypot(b.box.x-truck.x,b.box.y-truck.y)<=window.ahead+window.side)
        arms.emplace_back(b.box,truck.z+b.low,truck.z+b.high);
    const double behind=std::isfinite(truck.trailer_yaw)?truck.rig.trailer_rear_behind_base_m()+kSeenBehindTrailerM:window.behind;
    points_.clear();
    std::size_t k=0;
    for(const auto& m:mounts()) {
        const auto offset=turned(m.at.x,m.at.y,m.at.z);
        const perception::Point o{truck.x+offset.x,truck.y+offset.y,truck.z+offset.z};
        const auto from=world.local(o.x,o.y,o.z);
        origins_[k]=o;ends_[k++]=points_.size();
        for(const auto& b:m.beams) {
            if(b.bars_only && arms.empty()) continue;
            double far=150;
            if(b.x!=0) far=std::min(far,((b.x>0?window.ahead:-behind)-m.at.x)/b.x);
            if(b.y!=0) far=std::min(far,((b.y>0?window.side:-window.side)-m.at.y)/b.y);
            if(b.z>0) far=std::min(far,(window.max_height+kRiseM-m.at.z)/b.z);
            // 지도 파일에는 땅이 도로와 구조물에만 있다. 나머지는 트럭이 선 평면으로 채운다.
            const double ground=b.z<0?-m.at.z/b.z:far;
            if(!(far>0)) continue;
            const auto d=turned(b.x,b.y,b.z);
            double arm=far;
            for(const auto& a:arms) arm=a.enter(o,d,arm);
            if(b.bars_only && arm>=far) continue;
            double seen=far;
            for(const auto& block:blocks) seen=std::min(seen,block.enter(o,d,seen));
            arm=std::min(arm,seen);
            const auto hit=world.cast(from,{float(d.x),float(d.y),float(d.z)},float(arm),b.through);
            const double r=hit?double(hit->distance):arm<seen?arm:seen<far?far:ground;
            if(!(r<far)) continue;
            const perception::Point p{o.x+r*d.x,o.y+r*d.y,o.z+r*d.z};
            // 메운 땅 밑에 실제 면이 있으면, 광선은 그 위를 지나 지도에 땅이 없는 곳까지 간 것이다.
            if(!hit && arm>=far && world.cast(world.local(p.x,p.y,p.z),{0,0,-1},kUnderGroundM)) continue;
            points_.push_back(p);
        }
    }
    ends_[k]=points_.size();
}

void NearSensor::update(double t,const StaticWorld& world,const Truck& truck,const std::vector<TrafficObject>& objects,
                        const std::vector<Bar>& bars,const std::vector<std::array<double,2>>& path) {
    scan(world,truck,objects,bars);
    perception::Params params;
    if(std::isfinite(truck.trailer_yaw)) {
        params.near_behind=truck.rig.trailer_rear_behind_base_m()+kSeenBehindTrailerM;
        params.behind=std::ceil(params.near_behind/params.tile)*params.tile;
    }
    params.near_cell=map_.settings().cell_m;
    std::vector<perception::Box> own,vehicles;
    perception::rig_boxes(truck.x,truck.y,truck.yaw,truck.trailer_yaw,truck.rig).each([&](const auto& b){own.push_back(b);});
    for(const auto& o:objects) vehicles.push_back({o.x,o.y,o.yaw,o.length,o.width});
    const auto body=perception::sweep(path,truck.x,truck.y,truck.yaw,truck.trailer_yaw,truck.rig);
    const auto up=axes(world,truck).up;
    auto r=perception::analyze(points_,truck.x,truck.y,truck.yaw,vehicles,own,body,truck.rig.front_m,params,
                               perception::RoadPlane{truck.x,truck.y,truck.z,up.x,up.y,up.z});
    std::vector<perception::ScanRays> rays;
    for(std::size_t k=0;k<origins_.size();++k)
        rays.push_back({origins_[k],std::span(points_).subspan(ends_[k],ends_[k+1]-ends_[k]),t});
    visibility_.update(r.near_grid,r.unexplained,rays,t,t,truck.x,truck.y);
    grid_=std::move(r.near_grid);at_={truck.x,truck.y};
    map_.integrate(frame(),t);
    blocked_m_=r.blocked_m;stamp_=t;
}

} // namespace city
