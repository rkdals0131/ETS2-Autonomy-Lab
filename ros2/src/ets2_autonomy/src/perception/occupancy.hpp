#pragma once
// LiDAR occupancy around the truck fused with GT traffic (plan stage 5): what the LiDAR sees
// that ground truth does not explain (accidents, random encounters, anything on the road
// without an AI vehicle) and where along the lane the rig would first meet it. No ROS here.
// - Ground: the lowest return in 2 m tiles, taken over the tiles within ground_tiles around
//   each (no plane assumed, so slopes and crests stay ground: a point is at most 4 m from the
//   window's far edge, 0.32 m at 8 %, 0.4 m at 10 %; two tiles would be 0.48 m at 8 %).
// - A hole beside the road (the gap at a toll booth island's curb: returns up to 0.94 m below the
//   road) would lift the road around it by its depth. With the truck's road plane given
//   (analyze's road), a window whose lowest tile lies more than ground_band below that plane takes the
//   level ground_support_tiles of its tiles reach (their lowest within ground_band of it) instead;
//   ground beside a vehicle or a railing lies on the plane and keeps the lowest.
// - A return min_height..max_height above that ground is an obstacle point (max_height: the rig's
//   4.0 m plus a margin; bridges and gantries above), within ground_band of it observed road.
// - Points on the truck and its trailer are dropped; an obstacle point inside one of the objects (a GT
//   vehicle, or the band of a GT barrier arm the game has raised, perception/barrier_arm.hpp; plus
//   margin) is explained by it.
// - Columns: an unexplained point counts only when the lowest return above ground_band in its grid
//   cell is at most ground_reach_m up (a thing standing on the ground: posts, vehicles, people, an arm
//   across the lane). A column whose lowest return is higher hangs over clearance left free below it
//   (canopies, branches, sign boards): overhead, shown, not counted.
// - The grid (ego-aligned, x ahead) holds -1 unknown, 0 observed road, 30 overhead, 60 explained,
//   100 counted obstacle.
// - The near grid (Params::near_cell): the same values for the returns near the truck, binned straight
//   into world-aligned cells, so a gap between two obstacles is seen narrower by at most one cell at
//   each side (the ego-aligned grid's cell, re-sampled into world cells, loses up to both sizes at each).
// - The path check: the rig's swept body (sweep below: tractor and trailer footprints along the
//   followed lane, the trailer off-tracking by control/rig_model.hpp's kinematics) plus sweep_margin_m;
//   a stretch is blocked when min_points counted points within cluster_m of each other along the path
//   meet it. blocked_m: the lane distance from the truck to where the front bumper is when the body
//   first meets the stretch.
#include "control/rig_model.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <vector>

namespace perception {

struct Point {double x,y,z;};
// A ground footprint: centre, heading, length along it and width.
struct Box {
    double x,y,yaw,length,width;
    bool contains(double px,double py,double margin=0) const {
        const double dx=px-x,dy=py-y,c=std::cos(yaw),s=std::sin(yaw);
        return std::abs(dx*c+dy*s)<=length/2+margin && std::abs(-dx*s+dy*c)<=width/2+margin;
    }
};

// Box::contains for many points against one box and margin: the heading's cosine and sine once, the
// same comparisons, and a circle around the box (radius slightly over its half diagonal) that rejects
// far points before them.
class BoxTest {
public:
    BoxTest(const Box& b,double margin)
        :x_(b.x),y_(b.y),c_(std::cos(b.yaw)),s_(std::sin(b.yaw)),half_length_(b.length/2+margin),half_width_(b.width/2+margin),
         radius2_((half_length_*half_length_+half_width_*half_width_)*(1+1e-9)) {}
    bool contains(double px,double py) const {
        const double dx=px-x_,dy=py-y_;
        if(dx*dx+dy*dy>radius2_) return false;
        return std::abs(dx*c_+dy*s_)<=half_length_ && std::abs(-dx*s_+dy*c_)<=half_width_;
    }
private:
    double x_,y_,c_,s_,half_length_,half_width_,radius2_;
};
inline std::vector<BoxTest> box_tests(const std::vector<Box>& boxes,double margin) {
    std::vector<BoxTest> out;out.reserve(boxes.size());
    for(const auto& b:boxes) out.emplace_back(b,margin);
    return out;
}

// A GT vehicle at another time: moved dt seconds along its heading at speed (dt < 0: back to
// when the clouds were taken, which trail GT by about 0.13 s, p95 0.5 s), lengthened by
// speed * spread to cover clouds taken over spread seconds.
inline Box moved(Box b,double speed,double dt,double spread=0) {
    b.x+=speed*dt*std::cos(b.yaw);b.y+=speed*dt*std::sin(b.yaw);b.length+=std::abs(speed)*spread;
    return b;
}

// The rig's footprints with base_link at x, y, yaw: the tractor, and the trailer about the kingpin
// (rig_model.hpp: hitch_offset_m behind the rear point) at trailer_yaw (NaN: no trailer).
struct RigBoxes {Box tractor;std::optional<Box> trailer;};
inline RigBoxes rig_boxes(double x,double y,double yaw,double trailer_yaw,const control::RigModel& m) {
    const double c=std::cos(yaw),s=std::sin(yaw),mid=(m.front_m-m.rear_m)/2;
    RigBoxes out{{x+mid*c,y+mid*s,yaw,m.front_m+m.rear_m,2*m.half_width_m},std::nullopt};
    if(std::isfinite(trailer_yaw)) {
        const double back=m.fifth_wheel_behind_base_m(),kx=x-back*c,ky=y-back*s,tc=std::cos(trailer_yaw),ts=std::sin(trailer_yaw);
        const double tmid=(m.trailer_front_m-m.trailer_rear_m)/2;
        out.trailer=Box{kx+tmid*tc,ky+tmid*ts,trailer_yaw,m.trailer_front_m+m.trailer_rear_m,2*m.trailer_half_width_m};
    }
    return out;
}

// One place of the rig along its path: s, the lane distance from the truck's place (the reference
// point's travel), and its footprints there.
struct Station {double s;RigBoxes body;};
struct SweepParams {
    double step=1,ahead=100;
    // The reference point goes from the truck's place onto the lane over converge_m (its lateral offset
    // falls off linearly): LCC's merge onto the lane after an engagement or a driver's correction.
    double converge_m=20;
};
// The rig's swept body: base_link along path (world xy, the followed lane ahead, its first point near
// the truck) from the truck at x, y, yaw with its trailer at trailer_yaw (NaN: none), the trailer's yaw
// following by the kinematics (rig_model.hpp: beta' = yaw' (1 + c cos beta / L2) - sin beta / L2).
inline std::vector<Station> sweep(const std::vector<std::array<double,2>>& path,double x,double y,double yaw,double trailer_yaw,
                                  const control::RigModel& m,const SweepParams& p={}) {
    std::vector<Station> out;
    if(path.size()<2) {out.push_back({0,rig_boxes(x,y,yaw,trailer_yaw,m)});return out;}
    std::vector<double> at(path.size(),0);
    for(size_t i=1;i<path.size();++i) at[i]=at[i-1]+std::hypot(path[i][0]-path[i-1][0],path[i][1]-path[i-1][1]);
    // The truck's place on the path and its signed offset (left +).
    double best=std::numeric_limits<double>::infinity(),s0=0,offset=0;
    for(size_t i=0;i+1<path.size();++i) {
        const double ax=path[i][0],ay=path[i][1],dx=path[i+1][0]-ax,dy=path[i+1][1]-ay,l2=dx*dx+dy*dy;
        if(l2<=0) continue;
        const double t=std::clamp(((x-ax)*dx+(y-ay)*dy)/l2,0.0,1.0),qx=ax+t*dx,qy=ay+t*dy,d=std::hypot(x-qx,y-qy);
        if(d<best) {best=d;s0=at[i]+t*(at[i+1]-at[i]);offset=(dx*(y-ay)-dy*(x-ax))/std::sqrt(l2);}
    }
    const auto on_path=[&](double s) {
        const size_t i=std::min(size_t(std::upper_bound(at.begin(),at.end(),s)-at.begin()),path.size()-1);
        const size_t a=i==0?0:i-1,b=std::max<size_t>(i,1);
        const double l=at[b]-at[a],u=l>0?std::clamp((s-at[a])/l,0.0,1.0):0;
        const double dx=path[b][0]-path[a][0],dy=path[b][1]-path[a][1],n=std::max(1e-9,std::hypot(dx,dy));
        return std::array<double,4>{path[a][0]+u*dx,path[a][1]+u*dy,-dy/n,dx/n};   // point and left normal
    };
    const double end=std::min(at.back(),s0+p.ahead);
    std::vector<std::array<double,2>> base;
    for(double s=s0;s<=end+1e-9;s+=p.step) {
        const auto q=on_path(s);const double w=offset*std::max(0.0,1-(s-s0)/std::max(p.converge_m,1e-9));
        base.push_back({q[0]+w*q[2],q[1]+w*q[3]});
    }
    if(base.size()<2) {out.push_back({0,rig_boxes(x,y,yaw,trailer_yaw,m)});return out;}
    const bool coupled=std::isfinite(trailer_yaw);
    double heading=std::atan2(base[1][1]-base[0][1],base[1][0]-base[0][0]);
    double hitch=coupled?std::remainder(heading-trailer_yaw,2*std::numbers::pi):0;
    const double c=m.hitch_offset_m,L2=m.trailer_wheelbase_m;
    for(size_t k=0;k<base.size();++k) {
        if(k>0) {
            const size_t a=k-1,b=k;
            const double next=std::atan2(base[b][1]-base[a][1],base[b][0]-base[a][0]);
            const double ds=std::max(1e-9,std::hypot(base[b][0]-base[a][0],base[b][1]-base[a][1]));
            const double turn=std::remainder(next-heading,2*std::numbers::pi);
            if(coupled) hitch+=turn*(1+c*std::cos(hitch)/L2)-ds*std::sin(hitch)/L2;
            heading=next;
        }
        out.push_back({double(k)*p.step,rig_boxes(base[k][0],base[k][1],heading,coupled?heading-hitch:NAN,m)});
    }
    return out;
}

struct Params {
    double behind=20,ahead=100,side=20,cell=.5;   // grid extent (m) and cell size
    double tile=2;int ground_tiles=1;              // ground tiles and the window around each
    int ground_support_tiles=3;                    // of the window's 9: a hole fills up to 2
    double min_height=.5,max_height=4.2,ground_band=.3;
    double own_margin=.4,object_margin=.6;
    // A column standing on the ground: its lowest return at most this high (posts, trunks, an arm across the
    // lane, anything a front bumper meets); leaves and branches over the lane hang higher.
    double ground_reach_m=1.2;
    double sweep_margin_m=.15;                     // around the swept body
    double cluster_m=2;int min_points=3;
    // The near grid (Result::near_grid): the returns from near_behind behind to near_ahead ahead and near_side
    // each side of the truck (within the grid's extent), with the grid's value of each return, in
    // world-aligned cells of near_cell. near_cell 0: none.
    double near_behind=10,near_ahead=60,near_side=20,near_cell=0;
};

// World-aligned cells: cell (i, j) is [(ix0 + i) cell, (ix0 + i + 1) cell) x [(iy0 + j) cell, ...) with
// origin = (ix0 cell, iy0 cell), ix0 and iy0 integers, so a world-fixed map of the same cell size
// (perception/local_map.hpp) takes each cell as one of its own. Row-major by j.
struct WorldGrid {
    int nx=0,ny=0;double origin_x=0,origin_y=0,cell=0;
    std::vector<int8_t> cells;
};

struct Result {
    int nx=0,ny=0;double origin_x=0,origin_y=0,yaw=0,cell=0;   // grid: cell (i,j) at origin + R(yaw)*((i+.5)c,(j+.5)c)
    std::vector<int8_t> cells;
    WorldGrid near_grid;                                           // Params::near_cell > 0; -1 outside the near window
    // Unexplained obstacle points: counted (on the ground) and overhead (hanging); explained.
    std::vector<Point> unexplained,overhead,explained;
    double blocked_m=std::numeric_limits<double>::infinity();      // the first blocked stretch (the header)
};

// The road under the truck: the plane through base_link (on the road between the drive wheels) normal to
// its up axis (nx, ny, nz).
struct RoadPlane {
    double x,y,z,nx,ny,nz;
    double height_at(double px,double py) const {return z-(nx*(px-x)+ny*(py-y))/nz;}
};

// ego: the truck's position and heading (base_link); own: its footprints (rig_boxes); body: the swept
// body (sweep) and front_m, the front bumper ahead of base_link; road: the truck's road plane (none: the
// ground is the window's lowest return everywhere).
inline Result analyze(const std::vector<Point>& points,double ego_x,double ego_y,double ego_yaw,
                      const std::vector<Box>& objects,const std::vector<Box>& own,
                      const std::vector<Station>& body,double front_m,const Params& p={},
                      const std::optional<RoadPlane>& road=std::nullopt) {
    Result r;
    r.cell=p.cell;r.yaw=ego_yaw;
    r.nx=int(std::lround((p.behind+p.ahead)/p.cell));r.ny=int(std::lround(2*p.side/p.cell));
    const double c=std::cos(ego_yaw),s=std::sin(ego_yaw);
    r.origin_x=ego_x-p.behind*c+p.side*s;r.origin_y=ego_y-p.behind*s-p.side*c;
    r.cells.assign(size_t(r.nx)*r.ny,-1);
    // Ego frame: u ahead, v left.
    const auto local=[&](double x,double y) {const double dx=x-ego_x,dy=y-ego_y;return std::array<double,2>{dx*c+dy*s,-dx*s+dy*c};};
    const int tx=int(std::ceil((p.behind+p.ahead)/p.tile)),ty=int(std::ceil(2*p.side/p.tile));
    const double inf=std::numeric_limits<double>::infinity();
    std::vector<double> lowest(size_t(tx)*ty,inf);
    struct Kept {Point w;double u,v;int ti,tj;double h;};
    std::vector<Kept> kept;kept.reserve(points.size());
    const auto own_tests=box_tests(own,p.own_margin),object_tests=box_tests(objects,p.object_margin);
    for(const auto& q:points) {
        if(!std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z)) continue;
        const auto [u,v]=local(q.x,q.y);
        if(u< -p.behind || u>=p.ahead || v< -p.side || v>=p.side) continue;
        if(std::any_of(own_tests.begin(),own_tests.end(),[&](const BoxTest& b){return b.contains(q.x,q.y);})) continue;
        const int ti=int((u+p.behind)/p.tile),tj=int((v+p.side)/p.tile);
        auto& low=lowest[size_t(ti)*ty+tj];low=std::min(low,q.z);
        kept.push_back({q,u,v,ti,tj,0});
    }
    std::vector<double> ground(lowest.size(),inf);
    const size_t support=size_t(std::max(1,p.ground_support_tiles));
    std::vector<double> window;
    for(int i=0;i<tx;++i) for(int j=0;j<ty;++j) {
        window.clear();
        for(int a=std::max(0,i-p.ground_tiles);a<=std::min(tx-1,i+p.ground_tiles);++a)
            for(int b=std::max(0,j-p.ground_tiles);b<=std::min(ty-1,j+p.ground_tiles);++b)
                if(std::isfinite(lowest[size_t(a)*ty+b])) window.push_back(lowest[size_t(a)*ty+b]);
        if(window.empty()) continue;
        double g=*std::min_element(window.begin(),window.end());
        if(road && window.size()>=support) {
            const double u=(i+.5)*p.tile-p.behind,v=(j+.5)*p.tile-p.side;
            if(g<road->height_at(ego_x+u*c-v*s,ego_y+u*s+v*c)-p.ground_band) {
                std::nth_element(window.begin(),window.begin()+std::ptrdiff_t(support-1),window.end());
                g=std::max(g,window[support-1]-p.ground_band);
            }
        }
        ground[size_t(i)*ty+j]=g;
    }
    const auto index=[&](double u,double v)->std::optional<size_t> {
        const int i=int((u+p.behind)/p.cell),j=int((v+p.side)/p.cell);
        if(i<0 || j<0 || i>=r.nx || j>=r.ny) return std::nullopt;
        return size_t(j)*r.nx+i;   // row-major by v (OccupancyGrid: x fastest)
    };
    // Each cell's lowest return above ground_band (the column's foot).
    std::vector<double> foot(r.cells.size(),inf);
    for(auto& k:kept) {
        k.h=k.w.z-ground[size_t(k.ti)*ty+k.tj];
        if(k.h>p.ground_band) if(const auto i=index(k.u,k.v)) foot[*i]=std::min(foot[*i],k.h);
    }
    // The near window in the ego frame and its world-aligned bounding cells.
    const double near_behind=std::min(p.near_behind,p.behind),near_ahead=std::min(p.near_ahead,p.ahead),near_side=std::min(p.near_side,p.side);
    const bool with_near=p.near_cell>0 && near_behind+near_ahead>0 && near_side>0;
    std::int64_t near_i0=0,near_j0=0;
    if(with_near) {
        double lo_x=inf,hi_x=-inf,lo_y=inf,hi_y=-inf;
        for(const double u:{-near_behind,near_ahead}) for(const double v:{-near_side,near_side}) {
            const double x=ego_x+u*c-v*s,y=ego_y+u*s+v*c;
            lo_x=std::min(lo_x,x);hi_x=std::max(hi_x,x);lo_y=std::min(lo_y,y);hi_y=std::max(hi_y,y);
        }
        auto& g=r.near_grid;
        g.cell=p.near_cell;
        near_i0=std::int64_t(std::floor(lo_x/g.cell));near_j0=std::int64_t(std::floor(lo_y/g.cell));
        g.origin_x=double(near_i0)*g.cell;g.origin_y=double(near_j0)*g.cell;
        g.nx=int(std::int64_t(std::floor(hi_x/g.cell))-near_i0+1);g.ny=int(std::int64_t(std::floor(hi_y/g.cell))-near_j0+1);
        g.cells.assign(size_t(g.nx)*size_t(g.ny),-1);
    }
    const auto set=[&](const Kept& k,int8_t value) {
        if(const auto i=index(k.u,k.v)) r.cells[*i]=std::max(r.cells[*i],value);
        if(!with_near || k.u< -near_behind || k.u>=near_ahead || k.v< -near_side || k.v>=near_side) return;
        auto& g=r.near_grid;
        const std::int64_t i=std::int64_t(std::floor(k.w.x/g.cell))-near_i0,j=std::int64_t(std::floor(k.w.y/g.cell))-near_j0;
        if(i<0 || j<0 || i>=g.nx || j>=g.ny) return;
        auto& cell=g.cells[size_t(j)*size_t(g.nx)+size_t(i)];
        cell=std::max(cell,value);
    };
    for(const auto& k:kept) {
        if(k.h<=p.ground_band) {set(k,0);continue;}
        if(k.h<p.min_height || k.h>p.max_height) continue;
        const bool explained=std::any_of(object_tests.begin(),object_tests.end(),[&](const BoxTest& b){return b.contains(k.w.x,k.w.y);});
        if(explained) {r.explained.push_back(k.w);set(k,60);continue;}
        const auto i=index(k.u,k.v);
        const bool standing=i && foot[*i]<=p.ground_reach_m;
        (standing?r.unexplained:r.overhead).push_back(k.w);
        set(k,standing?100:30);
    }
    // Counted points the swept body meets, by the front bumper's lane distance at the first station that does.
    if(!body.empty()) {
        // A circle about the tractor's centre that holds both footprints at any hitch angle: the tractor's
        // half diagonal plus the trailer's length and width (the kingpin lies inside the tractor's footprint).
        const auto& b0=body.front().body;
        const double reach=std::hypot(b0.tractor.length,b0.tractor.width)/2+(b0.trailer?b0.trailer->length+b0.trailer->width:0)+p.sweep_margin_m;
        // Squared distances decide away from reach; within 1e-9 of it hypot does, as the plain test.
        const double far2=reach*reach*(1+1e-9),near2=reach*reach*(1-1e-9);
        struct StationTest {double s;BoxTest tractor;std::optional<BoxTest> trailer;double x,y;};
        std::vector<StationTest> stations;stations.reserve(body.size());
        for(const auto& st:body) {
            std::optional<BoxTest> trailer;
            if(st.body.trailer) trailer.emplace(*st.body.trailer,p.sweep_margin_m);
            stations.push_back({st.s,BoxTest(st.body.tractor,p.sweep_margin_m),trailer,st.body.tractor.x,st.body.tractor.y});
        }
        std::vector<double> along;
        for(const auto& q:r.unexplained) for(const auto& st:stations) {
            const double dx=q.x-st.x,dy=q.y-st.y,d2=dx*dx+dy*dy;
            if(d2>far2 || (d2>=near2 && std::hypot(dx,dy)>reach)) continue;
            if(st.tractor.contains(q.x,q.y) || (st.trailer && st.trailer->contains(q.x,q.y))) {along.push_back(st.s+front_m);break;}
        }
        std::sort(along.begin(),along.end());
        for(size_t i=0;i+p.min_points<=along.size();++i)
            if(along[i+p.min_points-1]-along[i]<=p.cluster_m) {r.blocked_m=along[i];break;}
    }
    return r;
}

// The cells of both grids whose centre lies inside one of the boxes become observed road (0), whatever
// the returns there: ground that GT says is free (the band under a raised barrier arm), so a map that
// remembers obstacles (local_map.hpp) lets them go also where the LiDAR does not see the ground.
inline void clear_cells(Result& r,const std::vector<Box>& boxes) {
    if(boxes.empty()) return;
    const auto inside=[&](double x,double y) {return std::any_of(boxes.begin(),boxes.end(),[&](const Box& b){return b.contains(x,y);});};
    const double c=std::cos(r.yaw),s=std::sin(r.yaw);
    for(int j=0;j<r.ny;++j) for(int i=0;i<r.nx;++i) {
        const double u=(i+.5)*r.cell,v=(j+.5)*r.cell;
        if(inside(r.origin_x+u*c-v*s,r.origin_y+u*s+v*c)) r.cells[size_t(j)*r.nx+i]=0;
    }
    auto& g=r.near_grid;
    for(int j=0;j<g.ny;++j) for(int i=0;i<g.nx;++i)
        if(inside(g.origin_x+(i+.5)*g.cell,g.origin_y+(j+.5)*g.cell)) g.cells[size_t(j)*size_t(g.nx)+size_t(i)]=0;
}

} // namespace perception
