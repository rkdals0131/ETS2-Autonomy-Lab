#pragma once
// The truck's own occupancy along the path it follows (docs/43 contract C9-1, stage 2, occupancy). No ROS.
//
// Stations every step_m (0.5 m) of the reference point (the drive axle, junction_path::Vehicle): the
// tractor on the path exactly, the trailer on a tractrix from the present hitch angle (hitch_now; NaN:
// straight), with both outlines' corners (no margin). The time is not here: stage 4 (st_plan.hpp)
// puts a speed profile s(t) on the stations.
//
// Each station is measured against the own lane's band (the own lane's centre line +- half its
// width; with a wide turn spliced in, the unspliced lane: SweepOptions::own): out_m is the largest
// distance of an outline point outside it (1 m spacing along the sides and ends; negative: inside),
// side the side of that point. A point out by more than tolerance_m (0.1 m) is classified by the
// scene's lines (docs/43 stage 2, an approximation: the scene has no lane directions):
//   Oncoming  beyond a road's centre line (a "centre" line within centre_reach_m, 6 m, roughly
//             parallel to the own lane, with the own lane on its other side)
//   SameWay   beyond a "lane" line between two lanes of one direction (as above), or inside the band
//             of a side lane given (SceneSpace::side_lanes)
//   Junction  inside another junction curve's band (junction_half_m, 2.25 m). The curves that run with
//             the own lane (60 % of their points within its band) and the branches of its own entry
//             (first point within 1 m of its centre, heading within 30 deg) are its own.
//   OffRoad   none of these (a trailer cutting a corner over the kerb)
//   Unknown   no scene lines at all
// The station's space is that of its farthest point in someone else's space (SameWay, Oncoming,
// Junction, Unknown), else of its farthest point out (OffRoad), else Own.
//
// leave_s: the first station with a point in someone else's space; back_s: the first one after it
// with the whole body back in the band. The wait (docs/43, the wait line): the reference point wait_back_m
// (2 m; docs/43 says 0.5, see wait_back_m) before leave_s, as a StopPoint line (provider s, the front
// bumper stop_margin_m before it): wait_line_s.
#include "control/junction_path.hpp"
#include "control/path_following.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

namespace prediction {

inline constexpr int c9_version=2;   // 2: 43-1b (contact, follower, approach cap, crawl, the wait held, creeps per turn)
using Xy=std::array<double,2>;

enum class Space : std::uint8_t {Own=0,SameWay=1,Oncoming=2,Junction=3,OffRoad=4,Unknown=9};
inline const char* space_name(Space s) {
    switch(s) {
    case Space::Own: return "own";case Space::SameWay: return "same_way";case Space::Oncoming: return "oncoming";
    case Space::Junction: return "junction";case Space::OffRoad: return "off_road";default: return "unknown";
    }
}
// The words for the log: "the oncoming lane", "a lane of the same direction", ...
inline const char* space_words(Space s) {
    switch(s) {
    case Space::SameWay: return "a lane of the same direction";case Space::Oncoming: return "the oncoming lane";
    case Space::Junction: return "another junction curve";case Space::OffRoad: return "off the road";
    case Space::Unknown: return "space outside its lane";default: return "its own lane";
    }
}
// Someone else's space: a body there needs the time decision (stage 4).
inline bool others(Space s) {return s==Space::SameWay || s==Space::Oncoming || s==Space::Junction || s==Space::Unknown;}

// The lines that tell what lies beside the own lane (all optional).
// A scene junction line's prefab (map uid) and navigation curve (the descriptor's index, as C1's
// j:<uid>:<curve> and the game's AI plan E4); 0 and -1 when the provider does not give them.
struct LineTag {std::uint64_t prefab=0;int curve=-1;};
struct SceneSpace {
    std::vector<std::vector<Xy>> centre;     // lines between the two directions of a road
    std::vector<std::vector<Xy>> lane;       // lines between two lanes of one direction
    std::vector<std::vector<Xy>> junction;   // junction navigation curves
    std::vector<LineTag> junction_tags;      // junction's prefab and curve, one each (the intent predictor)
    std::vector<const LanePath*> side_lanes; // lanes beside the own one going its way (the provider's side files)
    double junction_half_m=2.25;             // a junction curve's band (docs/43)
    double reach_m=6;                        // a centre or lane line counts within this of the point
    bool known() const {return !centre.empty() || !lane.empty() || !junction.empty() || !side_lanes.empty();}
};
// The provider's scene file (map_lane_provider README, scene section): its centre, lane and junction lines.
inline SceneSpace scene_space(const nlohmann::json& scene) {
    SceneSpace out;
    if(!scene.is_object() || !scene.contains("lines") || !scene.at("lines").is_array()) return out;
    for(const auto& line:scene.at("lines")) {
        if(!line.is_object() || !line.contains("points") || !line.at("points").is_array()) continue;
        const auto kind=line.value("kind",std::string());
        std::vector<std::vector<Xy>>* to=kind=="centre"?&out.centre:kind=="lane"?&out.lane:kind=="junction"?&out.junction:nullptr;
        if(!to) continue;
        std::vector<Xy> points;
        for(const auto& p:line.at("points")) {
            if(!p.is_array() || p.size()<2 || !p.at(0).is_number() || !p.at(1).is_number()) continue;
            const Xy q{p.at(0).get<double>(),p.at(1).get<double>()};
            if(std::isfinite(q[0]) && std::isfinite(q[1]) && (points.empty() || q!=points.back())) points.push_back(q);
        }
        if(points.size()<2) continue;
        to->push_back(std::move(points));
        if(to==&out.junction) {
            LineTag tag;
            if(line.contains("prefab") && line.at("prefab").is_string()) {
                try {tag.prefab=std::stoull(line.at("prefab").get<std::string>(),nullptr,16);} catch(...) {tag.prefab=0;}
            }
            if(line.contains("curve") && line.at("curve").is_number_integer()) tag.curve=line.at("curve").get<int>();
            out.junction_tags.push_back(tag);
        }
    }
    return out;
}

struct Station {
    double s=0;                  // the reference point's arc length on the followed path (step_m apart)
    double path_s=NAN;           // the same place's provider s
    double x=0,y=0,yaw=0;        // the reference point's pose
    double hitch=NAN;            // hitch angle (tractor - trailer yaw); NaN without a trailer
    std::array<Xy,4> tractor{};  // tractor outline corners (front left, front right, rear right, rear left), no margin
    std::array<Xy,4> trailer{};  // trailer outline corners; all NaN without one
    float out_m=-INFINITY;       // largest distance outside the own lane's band (negative: inside)
    std::int8_t side=0;          // the side of that point: +1 left, -1 right, 0 inside
    Space space=Space::Own;      // where the body is out (the header's rule)
};

struct EgoSweep {
    std::uint64_t path_id=0;long long revision=-1;std::string splice;  // the path, its revision and splice this is of
    double step_m=.5,tractor_margin_m=.35;
    double front_m=0,rear_m=0;   // reference point to the front bumper, to the trailer's rear end (straight)
    std::vector<Station> stations;
    double leave_s=NAN;          // the first s with the body in SameWay, Oncoming, Junction or Unknown; NaN none
    double back_s=NAN;           // after it the first s with the whole body back in the band
    double wait_line_s=NAN;      // the wait as a StopPoint line (provider s); NaN without leave_s
    // Beyond docs/43's C9-1 (readers ignore what they do not know):
    double wait_s=NAN;           // the reference point's s at the wait (the stations' s)
    Space leave_space=Space::Own;// where the body goes at leave_s
    float max_out_m=-INFINITY;   // the largest out_m in someone else's space (the log)
    double own_half_m=0;         // half the own lane's width
    std::vector<std::array<double,3>> own;   // the own lane's centre (x, y, heading) every own_step_m
    double own_step_m=.5;
    std::vector<std::uint32_t> own_hint;     // per station: the index in own nearest its reference point
    // The provider s at a stations' s (between stations linear, beyond them along the path).
    double path_s_at(double s) const {
        if(stations.empty()) return NAN;
        if(stations.size()==1 || s<=stations.front().s) return stations.front().path_s+(s-stations.front().s);
        if(s>=stations.back().s) return stations.back().path_s+(s-stations.back().s);
        const auto it=std::lower_bound(stations.begin(),stations.end(),s,[](const Station& a,double v){return a.s<v;});
        const auto& b=*it;const auto& a=*(it-1);
        return a.path_s+(b.path_s-a.path_s)*(s-a.s)/(b.s-a.s);
    }
    // The stations' s of a provider s (the inverse of path_s_at).
    double s_at_path(double path_s) const {
        if(stations.empty()) return NAN;
        if(stations.size()==1 || path_s<=stations.front().path_s) return stations.front().s+(path_s-stations.front().path_s);
        if(path_s>=stations.back().path_s) return stations.back().s+(path_s-stations.back().path_s);
        const auto it=std::lower_bound(stations.begin(),stations.end(),path_s,[](const Station& a,double v){return a.path_s<v;});
        const auto& b=*it;const auto& a=*(it-1);
        return b.path_s>a.path_s?a.s+(b.s-a.s)*(path_s-a.path_s)/(b.path_s-a.path_s):b.s;
    }
    // A point's signed offset (left +) from the own lane's centre and the index of the nearest centre
    // point, searched from hint (hill climb; the own lane is sampled densely, so the local minimum is it).
    std::pair<double,std::size_t> own_offset(double x,double y,std::size_t hint) const {
        if(own.size()<2) return {NAN,0};
        std::size_t k=std::min(hint,own.size()-1);
        const auto d2=[&](std::size_t i){const double dx=x-own[i][0],dy=y-own[i][1];return dx*dx+dy*dy;};
        double d=d2(k);
        for(const std::size_t step:{std::size_t(16),std::size_t(4),std::size_t(1)})
            for(bool moved=true;moved;) {
                moved=false;
                if(k>=step && d2(k-step)<d) {k-=step;d=d2(k);moved=true;continue;}
                if(k+step<own.size() && d2(k+step)<d) {k+=step;d=d2(k);moved=true;}
            }
        const auto& c=own[k];
        return {-(x-c[0])*std::sin(c[2])+(y-c[1])*std::cos(c[2]),k};
    }
};

struct SweepOptions {
    const LanePath* own=nullptr;               // the own lane's band centre when it is not the path (a wide turn's unspliced lane)
    std::function<double(double)> provider_s;  // path s -> provider s; empty: path.start_s + s
    std::function<double(double)> own_s;       // path s -> own lane s (projection seeds); empty: provider_s(s) - own.start_s
    double front_m=NAN;                        // reference point to the front bumper; NaN: vehicle.wheelbase + front_overhang
    double tolerance_m=.1;                     // out of the band by more than this counts
    double stop_margin_m=2;                    // StopPoint meaning: the front bumper stops this far before a line
    // The wait this far before leave_s. docs/43 asks 0.5 m; 2 m leaves the creep (interaction.hpp, which
    // ends 0.5 m before leave_s) 1.5 m to show the truck's intent.
    double wait_back_m=2;
    bool trailer=true;                         // a trailer is coupled
    double tractor_margin_m=.35;               // tracking error allowance on the tractor (junction_path's)
    junction_path::Settings path;              // headings (fit_half_m, curvature_window_m), trailer step, outline spacing
};

namespace detail {
struct Seg {double ax,ay,bx,by;std::uint8_t kind;double half;int line;};
enum : std::uint8_t {CentreLine=0,LaneLine=1,JunctionCurve=2,SideLane=3};
// Segments of the scene's lines in a uniform grid over a box.
class LineGrid {
public:
    LineGrid(std::vector<Seg> segs,double x0,double y0,double x1,double y1,double cell=4):seg_(std::move(segs)),x0_(x0),y0_(y0),cell_(cell) {
        nx_=std::max(1,int(std::ceil((x1-x0)/cell)));ny_=std::max(1,int(std::ceil((y1-y0)/cell)));
        if(double(nx_)*double(ny_)>4e6) {cell_=std::sqrt((x1-x0)*(y1-y0)/4e6);nx_=std::max(1,int(std::ceil((x1-x0)/cell_)));ny_=std::max(1,int(std::ceil((y1-y0)/cell_)));}
        cells_.assign(std::size_t(nx_)*std::size_t(ny_),{});
        for(std::size_t k=0;k<seg_.size();++k) {
            const auto& g=seg_[k];
            const int i0=cx(std::min(g.ax,g.bx)),i1=cx(std::max(g.ax,g.bx)),j0=cy(std::min(g.ay,g.by)),j1=cy(std::max(g.ay,g.by));
            for(int j=j0;j<=j1;++j) for(int i=i0;i<=i1;++i) cells_[std::size_t(j)*std::size_t(nx_)+std::size_t(i)].push_back(std::uint32_t(k));
        }
        stamp_.assign(seg_.size(),0);
    }
    // f(segment) for every segment in the cells within r of (x, y), each once.
    template<class F> void around(double x,double y,double r,F&& f) const {
        ++visit_;
        for(int j=cy(y-r);j<=cy(y+r);++j) for(int i=cx(x-r);i<=cx(x+r);++i)
            for(const auto k:cells_[std::size_t(j)*std::size_t(nx_)+std::size_t(i)]) {
                if(stamp_[k]==visit_) continue;
                stamp_[k]=visit_;f(seg_[k]);
            }
    }
private:
    int cx(double x) const {return std::clamp(int(std::floor((x-x0_)/cell_)),0,nx_-1);}
    int cy(double y) const {return std::clamp(int(std::floor((y-y0_)/cell_)),0,ny_-1);}
    std::vector<Seg> seg_;double x0_,y0_,cell_;int nx_=1,ny_=1;
    std::vector<std::vector<std::uint32_t>> cells_;
    mutable std::vector<std::uint32_t> stamp_;mutable std::uint32_t visit_=0;
};
// Distance from (x, y) to the segment, and the cross product sign of the point against its direction.
inline double seg_distance(const Seg& g,double x,double y,double* side=nullptr) {
    const double dx=g.bx-g.ax,dy=g.by-g.ay,l2=dx*dx+dy*dy;
    const double t=l2>0?std::clamp(((x-g.ax)*dx+(y-g.ay)*dy)/l2,0.0,1.0):0;
    if(side) *side=dx*(y-g.ay)-dy*(x-g.ax);
    return std::hypot(x-g.ax-t*dx,y-g.ay-t*dy);
}
} // namespace detail

// path: the followed lane (a wide turn spliced in), vehicle: junction_path::Vehicle (rig_model.hpp values),
// hitch_now: the present hitch angle, own_width: the own lane's width, scene: the lines the spaces are
// told by (nullptr: Unknown everywhere out of the band), from_s..to_s: the range on path.
inline EgoSweep ego_sweep(const LanePath& path,const junction_path::Vehicle& vehicle,double hitch_now,double own_width,
                          const SceneSpace* scene,double from_s,double to_s,double step_m=.5,const SweepOptions& options={}) {
    namespace jd=junction_path::detail;
    EgoSweep out;
    out.path_id=std::uint64_t(path.path_id);out.revision=path.revision;
    out.step_m=step_m>0?step_m:.5;out.tractor_margin_m=options.tractor_margin_m;
    out.front_m=std::isfinite(options.front_m)?options.front_m:vehicle.wheelbase+vehicle.front_overhang;
    out.rear_m=options.trailer?vehicle.hitch+vehicle.trailer_rear:vehicle.cab_rear;
    out.own_half_m=own_width/2;
    if(path.points.size()<2 || !(own_width>0) || !std::isfinite(from_s) || !std::isfinite(to_s) || to_s<=from_s) return out;
    const auto provider=[&](double s) {return options.provider_s?options.provider_s(s):path.start_s+s;};
    const LanePath& own=options.own?*options.own:path;
    const auto own_s=[&](double s) {return options.own_s?options.own_s(s):provider(s)-own.start_s;};
    const auto& set=options.path;
    // The followed path from from_s: points every 0.25 m, headings as junction_path::plan measures them.
    std::vector<Xy> xy;std::vector<double> arc;
    const double h=.25,pre=set.fit_half_m+set.curvature_window_m;
    // LanePath::at continues past the end; before the start straight back along the first segment.
    const auto& p0=path.points[0];const auto& p1=path.points[1];
    const double l01=std::max(1e-9,p1.s-p0.s),ux=(p1.x-p0.x)/l01,uy=(p1.y-p0.y)/l01;
    for(double s=from_s-pre;s<=to_s+pre+1e-9;s+=h) {
        if(s<0) xy.push_back({p0.x+ux*s,p0.y+uy*s});
        else {const auto p=path.at(s);xy.push_back({p.x,p.y});}
        arc.push_back(s);
    }
    std::vector<double> heading,curvature;
    jd::headings(xy,arc,set.fit_half_m,set.curvature_window_m,heading,curvature);
    jd::Path p;
    for(std::size_t i=0;i<xy.size();++i) {
        if(arc[i]<from_s-1e-9 || arc[i]>to_s+1e-9) continue;
        p.p.push_back(xy[i]);p.lane_s.push_back(arc[i]);p.heading.push_back(heading[i]);p.curvature.push_back(curvature[i]);
        p.arc.push_back(p.arc.empty()?0:p.arc.back()+std::hypot(xy[i][0]-p.p[p.p.size()-2][0],xy[i][1]-p.p[p.p.size()-2][1]));
    }
    if(p.p.size()<2) return out;
    // The own lane's centre over the range and 30 m around it.
    std::vector<Xy> own_xy;
    for(const auto& q:own.points) if(own_xy.empty() || own_xy.back()!=Xy{q.x,q.y}) own_xy.push_back({q.x,q.y});
    if(own_xy.size()<2) return out;
    const jd::Polyline own_line(own_xy);
    const double own_from=std::min(own_s(from_s),own_s(to_s))-30,own_to=std::max(own_s(from_s),own_s(to_s))+30;
    const auto track=jd::sample(own_line,own_from,own_to,set);
    for(std::size_t k=0;k<track.p.size();k+=2) out.own.push_back({track.p[k][0],track.p[k][1],track.heading[k]});
    out.own_step_m=2*track.h;
    // The scene's lines near the range, in a grid.
    double bx0=INFINITY,by0=INFINITY,bx1=-INFINITY,by1=-INFINITY;
    for(const auto& q:track.p) {bx0=std::min(bx0,q[0]);by0=std::min(by0,q[1]);bx1=std::max(bx1,q[0]);by1=std::max(by1,q[1]);}
    const double pad=20;bx0-=pad;by0-=pad;bx1+=pad;by1+=pad;
    const bool known=scene && scene->known();
    std::vector<detail::Seg> segs;
    const auto inside=[&](const Xy& q){return q[0]>=bx0 && q[0]<=bx1 && q[1]>=by0 && q[1]<=by1;};
    const auto nearest_track=[&](const Xy& q) {
        std::size_t best=0;double d=INFINITY;
        for(std::size_t k=0;k<track.p.size();k+=8) {const double e=std::hypot(q[0]-track.p[k][0],q[1]-track.p[k][1]);if(e<d) {d=e;best=k;}}
        return jd::project(track,q,best);
    };
    if(scene) {
        int id=0;
        const auto add=[&](const std::vector<Xy>& line,std::uint8_t kind,double half) {
            for(std::size_t i=1;i<line.size();++i) if(inside(line[i-1]) || inside(line[i]))
                segs.push_back({line[i-1][0],line[i-1][1],line[i][0],line[i][1],kind,half,id});
            ++id;
        };
        for(const auto& l:scene->centre) add(l,detail::CentreLine,0);
        for(const auto& l:scene->lane) add(l,detail::LaneLine,0);
        for(const auto& l:scene->junction) {
            // The own lane's curves and the branches of its own entry are left out.
            std::size_t inside_count=0,count=0;bool own_curve=false;
            for(std::size_t i=0;i<l.size();++i) {
                if(!inside(l[i])) continue;
                ++count;
                const auto hit=nearest_track(l[i]);
                const double dir=i+1<l.size()?std::atan2(l[i+1][1]-l[i][1],l[i+1][0]-l[i][0]):std::atan2(l[i][1]-l[i-1][1],l[i][0]-l[i-1][0]);
                const bool aligned=std::cos(dir-track.heading[hit.k])>std::cos(30*std::numbers::pi/180);
                if(std::abs(hit.offset)<=own_width/2 && aligned) ++inside_count;
                if(i==0 && std::abs(hit.offset)<=1 && aligned) own_curve=true;
            }
            if(count && double(inside_count)>=.6*double(count)) own_curve=true;
            if(own_curve) {++id;continue;}
            add(l,detail::JunctionCurve,scene->junction_half_m);
        }
        for(const auto* side:scene->side_lanes) {
            if(!side || side->points.size()<2) continue;
            std::vector<Xy> line;for(const auto& q:side->points) line.push_back({q.x,q.y});
            add(line,detail::SideLane,side->width/2);
        }
    }
    const detail::LineGrid grid(std::move(segs),bx0,by0,bx1,by1);
    const double reach=scene?std::max(scene->reach_m,scene->junction_half_m):0;
    const auto classify=[&](const Xy& q,std::size_t k) {
        if(!known) return Space::Unknown;
        const Xy c=track.p[k];const double hc=track.heading[k];
        double centre=INFINITY,lane=INFINITY;bool beyond_centre=false,beyond_lane=false,same=false,junction=false;
        grid.around(q[0],q[1],reach,[&](const detail::Seg& g) {
            double side_q=0;const double d=detail::seg_distance(g,q[0],q[1],&side_q);
            if(g.kind==detail::SideLane) {same|=d<=g.half;return;}
            if(g.kind==detail::JunctionCurve) {junction|=d<=g.half;return;}
            if(d>scene->reach_m) return;
            const double dir=std::atan2(g.by-g.ay,g.bx-g.ax);
            if(std::abs(std::cos(dir-hc))<.7) return;              // a line across the own lane says nothing
            double side_c=0;detail::seg_distance(g,c[0],c[1],&side_c);
            const bool beyond=side_q*side_c<0;
            if(g.kind==detail::CentreLine && d<centre) {centre=d;beyond_centre=beyond;}
            if(g.kind==detail::LaneLine && d<lane) {lane=d;beyond_lane=beyond;}
        });
        if(beyond_centre) return Space::Oncoming;
        if(same || beyond_lane) return Space::SameWay;
        if(junction) return Space::Junction;
        return Space::OffRoad;
    };
    // Rolled.
    const double front=vehicle.wheelbase+vehicle.front_overhang,rear=-vehicle.cab_rear;
    const auto tractor_points=jd::outline(front,rear,vehicle.cab_half_width,set.outline_spacing_m);
    const auto trailer_points=jd::outline(vehicle.trailer_front,-vehicle.trailer_rear,vehicle.trailer_half_width,set.outline_spacing_m);
    std::vector<std::size_t> hint_t(tractor_points.size(),SIZE_MAX),hint_r(trailer_points.size(),SIZE_MAX);
    auto roll_set=set;roll_set.body_every_m=out.step_m;
    const double half=own_width/2;
    const auto world=[](double x,double y,double ca,double sa,const Xy& b){return Xy{x+ca*b[0]-sa*b[1],y+sa*b[0]+ca*b[1]};};
    jd::roll(p,vehicle,roll_set,from_s,to_s,[&](std::size_t i,double x,double y,double ca,double sa,double hx,double hy,double cb,double sb) {
        Station st;
        st.s=p.lane_s[i];st.path_s=provider(st.s);st.x=x;st.y=y;st.yaw=std::atan2(sa,ca);
        const double hw=vehicle.cab_half_width,tw=vehicle.trailer_half_width;
        st.tractor={world(x,y,ca,sa,{front,hw}),world(x,y,ca,sa,{front,-hw}),world(x,y,ca,sa,{rear,-hw}),world(x,y,ca,sa,{rear,hw})};
        if(options.trailer) {
            st.hitch=std::remainder(st.yaw-std::atan2(sb,cb),2*std::numbers::pi);
            const double tf=vehicle.trailer_front,tr=-vehicle.trailer_rear;
            st.trailer={world(hx,hy,cb,sb,{tf,tw}),world(hx,hy,cb,sb,{tf,-tw}),world(hx,hy,cb,sb,{tr,-tw}),world(hx,hy,cb,sb,{tr,tw})};
        } else for(auto& c:st.trailer) c={NAN,NAN};
        double counted=-INFINITY;Space counted_space=Space::Own;int counted_side=0;
        double worst=-INFINITY;int worst_side=0;
        const auto add=[&](const Xy& q,double behind,std::size_t& hint) {
            const auto seed=track.index(own_s(st.s)-behind);
            const auto hit=jd::project(track,q,{hint==SIZE_MAX?seed:hint,seed});hint=hit.k;
            const double e=std::abs(hit.offset)-half;
            const int side=hit.offset>=0?1:-1;
            if(e>worst) {worst=e;worst_side=side;}
            if(e<=options.tolerance_m) return;
            const auto space=classify(q,hit.k);   // OffRoad, or someone else's
            if(others(space) && e>counted) {counted=e;counted_space=space;counted_side=side;}
        };
        for(std::size_t k=0;k<tractor_points.size();++k) add(world(x,y,ca,sa,tractor_points[k]),-tractor_points[k][0],hint_t[k]);
        if(options.trailer) for(std::size_t k=0;k<trailer_points.size();++k) add(world(hx,hy,cb,sb,trailer_points[k]),vehicle.hitch-trailer_points[k][0],hint_r[k]);
        st.out_m=float(worst);
        if(std::isfinite(counted)) {st.space=counted_space;st.side=std::int8_t(counted_side);}
        else if(worst>options.tolerance_m) {st.space=Space::OffRoad;st.side=std::int8_t(worst_side);}
        else {st.space=Space::Own;st.side=0;}
        out.own_hint.push_back(std::uint32_t(jd::project(track,{x,y},track.index(own_s(st.s))).k/2));
        out.stations.push_back(st);
        if(std::isfinite(counted)) out.max_out_m=std::max(out.max_out_m,float(counted));
    },options.trailer?hitch_now:0.0);
    for(const auto& st:out.stations) {
        if(!std::isfinite(out.leave_s)) {
            if(others(st.space)) {out.leave_s=st.s;out.leave_space=st.space;}
            continue;
        }
        if(st.out_m<=options.tolerance_m) {out.back_s=st.s;break;}
    }
    if(std::isfinite(out.leave_s)) {
        out.wait_s=out.leave_s-options.wait_back_m;
        out.wait_line_s=provider(out.wait_s+out.front_m+options.stop_margin_m);
    }
    return out;
}

} // namespace prediction
