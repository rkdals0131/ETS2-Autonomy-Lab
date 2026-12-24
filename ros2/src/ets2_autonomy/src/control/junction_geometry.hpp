#pragma once
// Geometry for turns through a junction: the lane's radius, the space the junction's lanes cover, and the
// bodies of the tractor and trailer rolled along a path.
#include "rig_model.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace junction_geometry {

using Xy=std::array<double,2>;
inline constexpr double kInf=std::numeric_limits<double>::infinity();

// Distances along the combination, m, from a RigModel (default: the measured one). Tractor values from
// its drive axle (the path's reference point: the kinematic rear point with the tag axle raised), forward +.
struct Vehicle {
    double wheelbase;                // steering axle ahead of the drive axle
    double front;                    // drive axle to the front bumper
    double cab_rear;                 // drive axle to the tractor frame's end
    double cab_half_width;
    double hitch;                    // fifth wheel behind the drive axle
    double trailer_axle;             // hitch to the trailer's effective axle
    double trailer_front;            // kingpin to the body's front
    double trailer_rear;             // kingpin to its rear end (the game's parking check point)
    double trailer_half_width;
    explicit Vehicle(const control::RigModel& m)
        :wheelbase(m.wheelbase_m),front(m.front_m),cab_rear(m.rear_m),cab_half_width(m.half_width_m),hitch(m.fifth_wheel_behind_base_m()),
         trailer_axle(m.trailer_wheelbase_m),trailer_front(m.trailer_front_m),trailer_rear(m.trailer_rear_m),trailer_half_width(m.trailer_half_width_m) {}
    Vehicle():Vehicle(control::RigModel{}) {}
};

// A piece of drivable region: points of a centre line and the half width around it.
struct Band {std::vector<Xy> points;double half_width=2.25;};

struct Settings {
    double turn_radius_m=20;         // a turn: the lane's radius under this
    double min_run_deg=10;           // stretches turning less than this are wiggles (unless none turns more)
    double onset_radius_m=80;        // its onset and end: where the radius passes this, at most 10 m out
    double fit_half_m=2,curvature_window_m=3; // headings: tricube line fit over +-fit; curvature: heading change over the window
    double step_m=.25;               // lane sampling
    double trailer_step_m=.2;        // trailer integration step (hitch travel)
    double body_every_m=.5;          // a body pose every this much drive-axle travel
    double outline_spacing_m=1;      // points along the outlines' sides
    double cell_m=.75;               // region grid cell (speed only: distances are exact at any size)
    double cap_m=4;                  // distances outside the region reported up to this
    double seam_m=.05;               // added to every band's half width (slivers between touching bands)
};

namespace detail {

constexpr double pi=std::numbers::pi;

// A polyline with arc length; positions continue straight past either end.
struct Polyline {
    std::vector<Xy> p;std::vector<double> s;
    explicit Polyline(const std::vector<Xy>& xy) {
        for(const auto& q:xy) {
            if(!std::isfinite(q[0]) || !std::isfinite(q[1])) throw std::invalid_argument("junction_geometry: nonfinite lane point");
            if(!p.empty() && q==p.back()) continue;
            s.push_back(p.empty()?0:s.back()+std::hypot(q[0]-p.back()[0],q[1]-p.back()[1]));
            p.push_back(q);
        }
        if(p.size()<2) throw std::invalid_argument("junction_geometry: the lane needs two distinct points");
    }
    Xy at(double t) const {
        size_t i=0;
        if(t>=s.back()) i=p.size()-2;
        else if(t>0) i=size_t(std::upper_bound(s.begin(),s.end(),t)-s.begin())-1;
        const double u=(t-s[i])/(s[i+1]-s[i]);
        return {p[i][0]+u*(p[i+1][0]-p[i][0]),p[i][1]+u*(p[i+1][1]-p[i][1])};
    }
};

// Curvature: heading change across window / its length.
inline void curvatures(const std::vector<double>& heading,const std::vector<double>& arc,double window,std::vector<double>& curvature) {
    const size_t n=heading.size();curvature.assign(n,0);
    size_t lo=0,hi=0;
    for(size_t i=0;i<n;++i) {
        while(arc[lo]<arc[i]-window/2) ++lo;
        hi=std::max(hi,i);
        while(hi+1<n && arc[hi+1]<=arc[i]+window/2) ++hi;
        curvature[i]=hi>lo?(heading[hi]-heading[lo])/(arc[hi]-arc[lo]):0;
    }
}
// Headings: direction of a tricube-weighted line fit over +-half of arc (unwrapped), which averages
// the provider's 1.5 m polygon corners away.
void headings(const std::vector<Xy>& p,const std::vector<double>& arc,double half,double window,
                     std::vector<double>& heading,std::vector<double>& curvature);

// The followed lane sampled every h from s0: positions on the given polygon, smoothed headings.
struct Track {
    double s0=0,h=.25;
    std::vector<Xy> p;std::vector<double> s,heading,curvature;
    size_t index(double t) const {return size_t(std::clamp<long long>(std::llround((t-s0)/h),0,(long long)p.size()-1));}
    Xy normal_point(size_t k,double offset) const {return {p[k][0]-offset*std::sin(heading[k]),p[k][1]+offset*std::cos(heading[k])};}
};
// first_s: the arc length of the polyline's first point.
inline Track sample(const Polyline& lane,double from,double to,const Settings& set,double first_s=0) {
    Track t;t.h=set.step_m;t.s0=std::floor(from/t.h)*t.h;
    const auto n=size_t(std::ceil((to-t.s0)/t.h))+1;
    for(size_t k=0;k<n;++k) {const double s=t.s0+double(k)*t.h;t.s.push_back(s);t.p.push_back(lane.at(s-first_s));}
    headings(t.p,t.s,set.fit_half_m,set.curvature_window_m,t.heading,t.curvature);
    return t;
}

// Region: min over segments of (distance to the segment - its half width), capped. Each grid cell lists
// the segments that can be the minimum somewhere in it: within 2r (r: half the cell diagonal) of the
// best value at its centre and under cap + r there. The value is 1-Lipschitz, so the centre's best + r
// bounds every point of the cell.
class Region {
public:
    // Band polylines are simplified first (Douglas-Peucker, 1 cm): the map's straight stretches come as
    // 1-2 m points, and the grid's cost grows with the number of segments.
    Region(const std::vector<Band>& bands,double cap,double seam=0):cap_(cap) {
        for(const auto& b:bands) {
            if(b.points.empty() || !(b.half_width>=0)) continue;
            if(b.points.size()==1) {add(b.points[0],b.points[0],b.half_width+seam);continue;}
            const auto keep=simplified(b.points,.01);
            for(size_t i=1;i<keep.size();++i) add(b.points[keep[i-1]],b.points[keep[i]],b.half_width+seam);
        }
    }
    void index(double x0,double y0,double x1,double y1,double cell) {
        // At most ~4 M cells: a larger box (bad input) gets coarser cells.
        cell=std::max(cell,std::sqrt((x1-x0)*(y1-y0)/4e6));
        ox_=x0;oy_=y0;cell_=cell;
        nx_=std::max(1,int(std::ceil((x1-x0)/cell)));ny_=std::max(1,int(std::ceil((y1-y0)/cell)));
        const size_t n=size_t(nx_)*size_t(ny_);
        const double r=cell*std::numbers::sqrt2/2;
        // Pass 1: the best value at cell centres up to 1 m outside the bands (elsewhere unknown: an
        // upper bound of the true best is all the lists and the bounds need). Pass 2: the lists.
        std::vector<double> best(n,kInf);
        std::vector<std::pair<uint32_t,uint32_t>> pairs;
        const auto visit=[&](double beyond,auto&& f) {
            for(uint32_t k=0;k<seg_.size();++k) {
                const auto& g=seg_[k];const double reach=g.hw+beyond+r;
                const int i0=std::max(0,int(std::ceil((g.x0-reach-ox_)/cell_-.5))),i1=std::min(nx_-1,int(std::floor((g.x1+reach-ox_)/cell_-.5)));
                const int j0=std::max(0,int(std::ceil((g.y0-reach-oy_)/cell_-.5))),j1=std::min(ny_-1,int(std::floor((g.y1+reach-oy_)/cell_-.5)));
                for(int j=j0;j<=j1;++j) {
                    const double cy=oy_+(j+.5)*cell_;
                    for(int i=i0;i<=i1;++i) f(k,size_t(j)*size_t(nx_)+size_t(i),value(g,ox_+(i+.5)*cell_,cy));
                }
            }
        };
        visit(std::min(1.0,cap_),[&](uint32_t,size_t c,double v){best[c]=std::min(best[c],v);});
        visit(cap_,[&](uint32_t k,size_t c,double v){if(v<=best[c]+2*r && v-r<cap_) pairs.emplace_back(uint32_t(c),k);});
        start_.assign(n+1,0);
        for(const auto& [c,k]:pairs) ++start_[c+1];
        for(size_t c=0;c<n;++c) start_[c+1]+=start_[c];
        list_.resize(pairs.size());
        std::vector<uint32_t> fill(start_.begin(),start_.end()-1);
        for(const auto& [c,k]:pairs) list_[fill[c]++]=k;
        upper_.resize(n);
        for(size_t c=0;c<n;++c) upper_[c]=std::min(cap_,best[c]+r);
    }
    // > 0: that far outside every band; <= 0: inside one (at least that deep). At most cap. Where the
    // cell's bound is at most `floor`, the bound is returned instead (a running maximum at or above
    // floor does not change).
    double distance(double x,double y,double floor=-kInf) const {
        const double fx=(x-ox_)/cell_,fy=(y-oy_)/cell_;
        double best=cap_;
        if(!(fx>=0 && fy>=0 && fx<nx_ && fy<ny_)) {
            for(const auto& g:seg_) best=std::min(best,value(g,x,y));
            return best;
        }
        const size_t c=size_t(fy)*size_t(nx_)+size_t(fx);
        if(upper_[c]<=floor) return upper_[c];
        for(auto k=start_[c];k<start_[c+1];++k) best=std::min(best,value(seg_[list_[k]],x,y));
        return best;
    }
    size_t segments() const {return seg_.size();}
private:
    struct Segment {double ax,ay,dx,dy,inv,hw,x0,y0,x1,y1;};
    static double value(const Segment& g,double x,double y) {
        const double px=x-g.ax,py=y-g.ay,t=std::clamp((px*g.dx+py*g.dy)*g.inv,0.0,1.0),ex=px-t*g.dx,ey=py-t*g.dy;
        return std::sqrt(ex*ex+ey*ey)-g.hw;
    }
    static std::vector<size_t> simplified(const std::vector<Xy>& p,double tolerance) {
        std::vector<char> kept(p.size(),0);kept.front()=kept.back()=1;
        std::vector<std::pair<size_t,size_t>> todo{{0,p.size()-1}};
        while(!todo.empty()) {
            const auto [a,b]=todo.back();todo.pop_back();
            const double dx=p[b][0]-p[a][0],dy=p[b][1]-p[a][1],l2=dx*dx+dy*dy;
            double worst=-1;size_t at=a;
            for(size_t i=a+1;i<b;++i) {
                const double ex=p[i][0]-p[a][0],ey=p[i][1]-p[a][1],t=l2>0?std::clamp((ex*dx+ey*dy)/l2,0.0,1.0):0;
                const double d=std::hypot(ex-t*dx,ey-t*dy);
                if(d>worst) {worst=d;at=i;}
            }
            if(worst>tolerance) {kept[at]=1;todo.emplace_back(a,at);todo.emplace_back(at,b);}
        }
        std::vector<size_t> out;
        for(size_t i=0;i<p.size();++i) if(kept[i]) out.push_back(i);
        return out;
    }
    void add(const Xy& a,const Xy& b,double hw) {
        const double dx=b[0]-a[0],dy=b[1]-a[1],l2=dx*dx+dy*dy;
        seg_.push_back({a[0],a[1],dx,dy,l2>1e-12?1/l2:0,hw,std::min(a[0],b[0]),std::min(a[1],b[1]),std::max(a[0],b[0]),std::max(a[1],b[1])});
    }
    std::vector<Segment> seg_;
    double cap_,ox_=0,oy_=0,cell_=1;int nx_=0,ny_=0;
    std::vector<uint32_t> start_,list_;
    std::vector<double> upper_;
};

// Turn runs: lane curvature beyond 1/turn_radius of one side; a_in/b_out: the onset before a and the
// end after b (curvature beyond 1/onset_radius on that side, at most 10 m out); deg: heading change
// from a_in to b_out.
struct Run {double a,b,a_in,b_out;int side;double deg=0;};
std::vector<Run> find_runs(const Track& t,double s,double s_end,const Settings& set);

struct Path {std::vector<Xy> p;std::vector<double> lane_s,arc,heading,curvature;};

// Outline points in the body frame (x forward, y left) of the box front..rear x +-half, at most spacing apart.
inline std::vector<Xy> outline(double front,double rear,double half,double spacing) {
    std::vector<Xy> out;
    const int n=std::max(1,int(std::ceil((front-rear)/spacing))),m=std::max(1,int(std::ceil(2*half/spacing)));
    for(int i=0;i<=n;++i) {const double x=rear+(front-rear)*i/n;out.push_back({x,half});out.push_back({x,-half});}
    for(int j=1;j<m;++j) {const double y=-half+2*half*j/m;out.push_back({front,y});out.push_back({rear,y});}
    return out;
}

// Rolls the combination along the path (tractor exactly on it, trailer on a tractrix from the hitch
// angle hitch0 at the first point: tractor yaw - trailer yaw, 0 aligned) and calls visit(i, tractor x y cos sin, kingpin x y cos sin) every
// body_every_m of travel while the drive axle's lane arc length is in [from, to].
template<class F> void roll(const Path& path,const Vehicle& v,const Settings& set,double from,double to,F&& visit,double hitch0=0) {
    const size_t n=path.p.size();
    if(n<2) return;
    const auto hitch_at=[&](size_t i){return Xy{path.p[i][0]-v.hitch*std::cos(path.heading[i]),path.p[i][1]-v.hitch*std::sin(path.heading[i])};};
    const double trailer0=path.heading[0]-(std::isfinite(hitch0)?hitch0:0.0);
    Xy hitch=hitch_at(0),axle{hitch[0]-v.trailer_axle*std::cos(trailer0),hitch[1]-v.trailer_axle*std::sin(trailer0)};
    double next=-kInf;
    for(size_t i=0;i<n;++i) {
        if(i>0) {
            const Xy h1=hitch_at(i);
            const int m=std::max(1,int(std::ceil(std::hypot(h1[0]-hitch[0],h1[1]-hitch[1])/set.trailer_step_m)));
            for(int k=1;k<=m;++k) {
                const double u=double(k)/m,hx=hitch[0]+u*(h1[0]-hitch[0]),hy=hitch[1]+u*(h1[1]-hitch[1]);
                const double dx=hx-axle[0],dy=hy-axle[1],d=std::hypot(dx,dy);
                axle={hx-v.trailer_axle*dx/d,hy-v.trailer_axle*dy/d};
            }
            hitch=h1;
        }
        if(path.lane_s[i]<from || path.lane_s[i]>to || path.arc[i]<next) continue;
        next=path.arc[i]+set.body_every_m;
        const double dx=hitch[0]-axle[0],dy=hitch[1]-axle[1],d=std::hypot(dx,dy);
        visit(i,path.p[i][0],path.p[i][1],std::cos(path.heading[i]),std::sin(path.heading[i]),hitch[0],hitch[1],dx/d,dy/d);
    }
}

// Signed distance from the followed lane (the track's polygon), searched from a hint index.
struct LaneHit {double s,offset;size_t k;};
inline double segment_d2(const Track& t,size_t k,const Xy& q) {
    const auto& a=t.p[k];const auto& b=t.p[k+1];
    const double dx=b[0]-a[0],dy=b[1]-a[1],l2=dx*dx+dy*dy;
    const double u=l2>0?std::clamp(((q[0]-a[0])*dx+(q[1]-a[1])*dy)/l2,0.0,1.0):0;
    const double ex=q[0]-a[0]-u*dx,ey=q[1]-a[1]-u*dy;
    return ex*ex+ey*ey;
}
// Hill climb from segment k, 2 m steps first: inside a tight arc the distance is nearly flat and the
// polygon's corners make shallow local minima that unit steps stop in.
LaneHit project(const Track& t,const Xy& q,size_t k);
// Nearest of the hill climbs from several seeds: inside a tight corner the approach and the exit leg
// are both local minima, so a point moving round it must also be tried from the leg it moves to.
inline LaneHit project(const Track& t,const Xy& q,std::initializer_list<size_t> seeds) {
    LaneHit best{0,kInf,0};
    for(const auto k:seeds) {
        const auto hit=project(t,q,k);
        if(std::abs(hit.offset)<std::abs(best.offset)) best=hit;
    }
    return best;
}

} // namespace detail

// The LCC MPC hands over to its fallback under 7.2 km/h: the floor.
inline double junction_speed_cap(double radius_m,double lateral_acceleration=1.0,double floor_mps=8/3.6) {
    if(!(radius_m>0) || std::isinf(radius_m)) return kInf;
    return std::max(floor_mps,std::sqrt(lateral_acceleration*radius_m));
}
// Smallest radius of a polyline between arc lengths from and to.
inline double min_radius(const std::vector<Xy>& xy,double from,double to,const Settings& set={}) {
    const detail::Polyline line(xy);
    const auto t=detail::sample(line,from-set.fit_half_m-set.curvature_window_m,to+set.fit_half_m+set.curvature_window_m,set);
    double r=kInf;
    for(size_t k=0;k<t.p.size();++k) if(t.s[k]>=from && t.s[k]<=to && std::abs(t.curvature[k])>1e-9) r=std::min(r,1/std::abs(t.curvature[k]));
    return r;
}

// Region bands from the provider's scene file (map_lane_provider README, the scene section): junction
// lines (the prefabs' navigation curves, small-vehicle-only ones already left out) as lane_width / 2
// bands; lane and centre lines (between two lanes of a road) as lane_width bands, which cover the
// lanes on both sides of them; edge lines bound the road and give nothing. The scene carries no
// widths, so every band takes the followed lane's. Lines with a point within near_m of a point of
// `around` (e.g. the followed lane over the turn) are kept. (Not `near`: windows.h defines it away.)
std::vector<Band> bands_from_scene(const nlohmann::json& scene,double lane_width,const std::vector<Xy>& around,double near_m=60);

} // namespace junction_geometry
