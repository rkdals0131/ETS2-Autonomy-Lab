#pragma once
// The truck's own occupancy along the path it follows in its lane. No ROS.
//
// Stations every step_m (0.5 m) of the reference point (the drive axle, junction_geometry::Vehicle): the
// tractor on the path exactly, the trailer on a tractrix from the present hitch angle (hitch_now; NaN:
// straight), with both outlines' corners (no margin). The time is not here: stage 4 (st_plan.hpp)
// puts a speed profile s(t) on the stations.
//
// Each station is measured against the own lane's band (its centre line +- half its width): out_m is the largest
// distance of an outline point outside it (1 m spacing along the sides and ends; negative: inside),
// side the side of that point. A point out by more than tolerance_m (0.1 m) is classified by the
// scene's lines (an approximation: the scene has no lane directions):
//   Oncoming  beyond a road's centre line (a "centre" line within centre_reach_m, 6 m, roughly
//             parallel to the own lane, with the own lane on its other side)
//   SameWay   beyond a "lane" line between two lanes of one direction (as above), inside the band
//             of a side lane given (SceneSpace::side_lanes), or inside the band of a junction curve of the
//             same direction: its points out of the own lane's band on one side only, its last point outside
//             the band with its heading there within aligned_deg (30 deg) of the own lane's, or leading into
//             such a curve (its traffic leaves the junction the truck's way in the lane beside)
//   Junction  inside the band (junction_half_m, 2.25 m) of another junction curve (one that crosses the
//             own lane, or one that comes into its band from outside and ends there: a merge into the own
//             path; it wins over a curve of the same direction). The curves that run with the own lane (their
//             first point and 60 % of their points within its band) and the branches of its own entry (first
//             point within 1 m of its centre, heading within 30 deg) are its own.
//   OffRoad   none of these (a trailer cutting a corner over the kerb)
//   Unknown   no scene lines at all
// The station's space is that of its farthest point in someone else's space (SameWay, Oncoming,
// Junction, Unknown), else of its farthest point out (OffRoad), else Own.
//
// A junction's conflict zone on the own lane (SweepOptions::zones: where the map has other flows cross or join it) is
// someone else's space too while the body is in it (Junction), inside the lane's band as well. A zone whose flows all
// give way to the truck gives cells but no place to wait.
//
// leave_s: the first station with a point in someone else's space, other than such a zone's; back_s: the first one after it
// with the whole body back in the band and out of the zones. The wait: the reference point wait_back_m before leave_s, as a StopPoint line (provider s, the front
// bumper stop_margin_m before it): wait_line_s.
#include "control/junction_geometry.hpp"
#include "control/path_following.hpp"
#include "control/turn_space.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <numbers>
#include <optional>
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
    // A junction curve within this of the own lane's heading runs with it: its own curve (most of its points in the own
    // band), or one of the same direction (the header's SameWay); a box in a lane of the same direction going within
    // this of the own lane's heading is alongside (st_plan.hpp).
    static constexpr double aligned_deg=30;
    double reach_m=6;                        // a centre or lane line counts within this of the point
    bool known() const {return !centre.empty() || !lane.empty() || !junction.empty() || !side_lanes.empty();}
};
// The provider's scene file (map_lane_provider README, scene section): its centre, lane and junction lines.
SceneSpace scene_space(const nlohmann::json& scene);

struct Station {
    double s=0;                  // the lane distance beside the reference point (step_m apart)
    double path_s=NAN;           // the same place's provider s
    double x=0,y=0,yaw=0;        // the reference point's pose
    double hitch=NAN;            // hitch angle (tractor - trailer yaw); NaN without a trailer
    std::array<Xy,4> tractor{};  // tractor outline corners (front left, front right, rear right, rear left), no margin
    std::array<Xy,4> trailer{};  // trailer outline corners; all NaN without one
    float out_m=-INFINITY;       // largest distance outside the own lane's band (negative: inside)
    std::int8_t side=0;          // the side of that point: +1 left, -1 right, 0 inside
    Space space=Space::Own;      // where the body is out (the header's rule)
    bool zone=false;             // Junction by a conflict zone alone: the body is in its own band
};

struct EgoSweep {
    std::uint64_t path_id=0;long long revision=-1;   // the lane and its revision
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
    bool own_cut=false;                      // own starts after the lane's start (SweepOptions::own_from_s)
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
    std::function<double(double)> offset;      // the path's offset from the lane's middle at a lane distance (left +); empty: the middle
    double front_m=NAN;                        // reference point to the front bumper; NaN: vehicle.front
    double roll_from_s=NAN;                    // the rig rolled from here (hitch_now there) when it is before from_s; NaN: from_s
    double own_from_s=-INFINITY;               // the own lane's centre is kept from this lane distance on, at least the rig's length back
    double tolerance_m=.1;                    // out of the band by more than this counts
    double stop_margin_m=2;                    // StopPoint meaning: the front bumper stops this far before a line
    // The wait this far before leave_s: 2 m leaves the creep (interaction.hpp, which ends 0.5 m before
    // leave_s) 1.5 m to show the truck's intent.
    double wait_back_m=2;
    bool trailer=true;                         // a trailer is coupled
    double tractor_margin_m=.35;               // tracking error allowance on the tractor
    // A conflict zone's stretch of the own lane (lane distance); waits: a flow there does not give way to the truck.
    struct Zone {double from=0,to=0;bool waits=true;bool operator==(const Zone&) const=default;};
    std::vector<Zone> zones;
    junction_geometry::Settings path;          // headings (fit_half_m, curvature_window_m), trailer step, outline spacing
};

namespace detail {
struct Seg {double ax,ay,bx,by;std::uint8_t kind;double half;int line;};
enum : std::uint8_t {CentreLine=0,LaneLine=1,JunctionCurve=2,SideLane=3,BesideCurve=4};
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

// lane: the followed lane, vehicle: rig_model.hpp's values, hitch_now: the present hitch angle, scene: the
// lines the spaces are told by (nullptr: Unknown everywhere out of the band), from_s..to_s: the range on lane.
EgoSweep ego_sweep(const LanePath& lane,const junction_geometry::Vehicle& vehicle,double hitch_now,
                          const SceneSpace* scene,double from_s,double to_s,double step_m=.5,const SweepOptions& options={});

// The first station out of the own lane whose tractor or trailer meets one of the vehicles, their boxes grown
// by margin_m.
struct Touch {std::uint64_t id=0;double s=NAN;};
std::optional<Touch> first_touch(const EgoSweep& sweep,const std::vector<control::StandingVehicle>& vehicles,double margin_m);

} // namespace prediction
