#pragma once
// The scene has no traffic direction for a road marking. Lane membership
// and oncoming traffic are inferred from the centre line and junction curves.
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

inline constexpr int c9_version=2;
using Xy=std::array<double,2>;

enum class Space : std::uint8_t {Own=0,SameWay=1,Oncoming=2,Junction=3,OffRoad=4,Unknown=9};
inline const char* space_name(Space s) {
    switch(s) {
    case Space::Own: return "own";case Space::SameWay: return "same_way";case Space::Oncoming: return "oncoming";
    case Space::Junction: return "junction";case Space::OffRoad: return "off_road";default: return "unknown";
    }
}
inline const char* space_words(Space s) {
    switch(s) {
    case Space::SameWay: return "a lane of the same direction";case Space::Oncoming: return "the oncoming lane";
    case Space::Junction: return "another junction curve";case Space::OffRoad: return "off the road";
    case Space::Unknown: return "space outside its lane";default: return "its own lane";
    }
}
inline bool others(Space s) {return s==Space::SameWay || s==Space::Oncoming || s==Space::Junction || s==Space::Unknown;}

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
    static constexpr double aligned_deg=30;
    double reach_m=6;                        // a centre or lane line counts within this of the point
    bool known() const {return !centre.empty() || !lane.empty() || !junction.empty() || !side_lanes.empty();}
};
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
    double wait_s=NAN;           // the reference point's s at the wait (the stations' s)
    Space leave_space=Space::Own;// where the body goes at leave_s
    float max_out_m=-INFINITY;   // the largest out_m in someone else's space (the log)
    double own_half_m=0;         // half the own lane's width
    std::vector<std::array<double,3>> own;   // the own lane's centre (x, y, heading) every own_step_m
    double own_step_m=.5;
    bool own_cut=false;                      // own starts after the lane's start (SweepOptions::own_from_s)
    std::vector<std::uint32_t> own_hint;     // per station: the index in own nearest its reference point
    double path_s_at(double s) const {
        if(stations.empty()) return NAN;
        if(stations.size()==1 || s<=stations.front().s) return stations.front().path_s+(s-stations.front().s);
        if(s>=stations.back().s) return stations.back().path_s+(s-stations.back().s);
        const auto it=std::lower_bound(stations.begin(),stations.end(),s,[](const Station& a,double v){return a.s<v;});
        const auto& b=*it;const auto& a=*(it-1);
        return a.path_s+(b.path_s-a.path_s)*(s-a.s)/(b.s-a.s);
    }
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

struct Touch {std::uint64_t id=0;double s=NAN;};
std::optional<Touch> first_touch(const EgoSweep& sweep,const std::vector<control::StandingVehicle>& vehicles,double margin_m);

} // namespace prediction
