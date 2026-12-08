#pragma once
// A company yard (C6, docs/42) as a structure, and the occupancy grid the yard planner searches
// (P2-11; the rules of research/yard_parking make_scenarios.py and yard_sim.cpp). No ROS and no file
// reading: the node (or a test) reads the C6 JSON and fills YardMap.
//
// Meaning (docs/42 C6): world coordinates (x, y), yaw counter-clockwise from +x. A spot's (x, y) is its
// map node, the trailer's rear-end reference point the game copies into player_job.target_placement;
// its yaw points from the trailer's rear end to its nose. Outlines are the yard floor (UI map polygons
// coloured Light, road_over); obstacles every other UI map polygon (buildings, dock partitions, green).
// Fences, posts and props are not in the file (no collision model parser, docs/41 D9).
//
// Occupancy (make_scenarios.py, assumption A2 of the study), cells of grid.res (0.1 m), a cell judged by
// its centre: free = inside an outline, or inside the straight entry corridor outside an entrance (24 m
// out, 4.5 m to each side, 1 m in: assumption A3, the rig starts there), minus every obstacle polygon,
// plus the yard road lines buffered by 2.5 m (the roads are freed after the obstacles, as the study).
// The extent is the outlines and corridors plus 5 m, on whole metres.
//
// Per goal (yard_sim.cpp): the target spot's trailer box is cleared (the UI map polygons are
// approximate: one hard spot of kaarfor_budapest lies 0.8 m inside its building outline): the 13.6 m
// box from 0.3 m behind the spot point to 1.0 m beyond the nose, 0.3 m wider each side. Optionally
// (assumption A5, on by default) a 13.6 m x 2.55 m job trailer stands on every other Load spot, its rear
// end on the spot point. Coupling: the target trailer is two exact boxes instead of grid cells: from its
// rear end to 2 m behind the kingpin (the landing gear; blocks the whole tractor) and its whole length
// (the raised nose; blocks only the cab, from cab_back_m ahead of base_link).
//
// The distance fields: clearance (cell centre to the nearest blocked cell's edge) and depth (to the
// nearest free cell's edge), Euclidean distance transform of Felzenszwalb and Huttenlocher (2012).
//
// S38 (P2-11f) additions, none of which changes a yard without them:
//   - An entrance's lanes (C8, docs/42): lanes_in end at the entrance, lanes_out start there (one per
//     branch). build_yard_grid frees a band along each (half its width plus lane_band_extra_m, 1 m) after
//     the obstacles, as the yard roads, and counts their points into the extent: a rig standing at a
//     lane's end on the road outside the outline (where the autopilot stops at a company) or a goal on a
//     lane outside (leaving the yard) is then on free cells.
//   - Triggers (C6 "triggers"): read and kept; nothing uses them (the parking choice opens at the
//     company's marker, not at a trigger: S41, research/job_target 9.4); not used by the grid.
//   - The marker (C6 "marker", S45): the point the yard session drives the tractor over before the
//     choice (S48, planning/yard_session.hpp); not used by the grid.
//   - build_yard_world with YardWorldExtras: more blocked boxes (the traffic GT's parked and standing
//     vehicles), and boxes to keep free: a job trailer (A5) or a blocked box overlapping one of them is
//     left out (the trailer to couple, the rig's own trailer standing on its Load spot). clear_target
//     false leaves the target box as the grid has it (a goal that is not a spot: a lane outside).
//   - YardWorldExtras::cells: obstacle cells of a LiDAR grid (squares of cell_m around each centre),
//     blocked after the boxes; a cell whose centre lies in a keep-free box or in the cleared target box
//     is left out.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace planning {

using YardXy=std::array<double,2>;
using YardPolygon=std::vector<YardXy>;

enum class YardDepot : std::uint8_t {Load,Unload};

struct YardSpot {
    int index=0;
    std::string uid;
    YardDepot depot=YardDepot::Unload;
    std::string difficulty;            // "easy", "medium", "hard", "rigid"; empty for Load spots (null)
    double trailer_length_m=std::numeric_limits<double>::quiet_NaN(); // NaN: no limit (null)
    std::string trailer_type;
    double x=0,y=0,z=0,yaw=0;          // spot node (trailer rear end), yaw rear -> nose
};

// A C1 lane at an entrance (C8): centre line every 2 m, 40 m long. lanes_in: in the direction of travel,
// the last point at the entrance; lanes_out: from the entrance outward.
struct YardLane {
    std::string lane;                  // C1 lane id
    double width_m=3.5;
    std::vector<YardXy> pts;
};

struct YardEntrance {
    double x=0,y=0,yaw_in=0;           // on the outline (within 3 m); yaw_in points into the yard
    std::string how;                   // node_joins_road, node_joins_prefab, prefab_exit
    std::vector<YardLane> lanes_in,lanes_out;   // C8; empty when the file has none
};

// A descriptor trigger point around the yard (C6 "triggers").
struct YardTrigger {
    std::string action,id;
    double x=0,y=0,range_m=0;
    bool manual=false;
};

struct YardMap {
    std::string company,city,company_item_uid,prefab_uid,descriptor;
    YardXy company_point{0,0};
    std::vector<YardSpot> spots;
    std::vector<YardPolygon> outlines,obstacles;
    std::vector<std::vector<YardXy>> yard_roads;
    std::vector<YardEntrance> entrances;
    std::vector<YardTrigger> triggers;
    // C6 "marker" (S45): where the choice screen opens (the company's marker under the tractor, S41 9.4).
    // source "comp_off" (the company prefab's locator) or "company_point" (no locator: the company item's
    // position, S41's reading of the fallback, unconfirmed); valid false when the file has none.
    struct Marker {bool valid=false;double x=0,y=0,z=0;std::string source;} marker;
    std::string game_version,file;     // C6 game_version; the file it was read from (yard_library.hpp)
};

// Oriented box: centre line through (x, y) along yaw, from -behind to +ahead, +-half across.
struct YardBox {double x=0,y=0,yaw=0,ahead=0,behind=0,half=0;};

inline std::array<YardXy,4> yard_box_corners(const YardBox& b) {
    const double c=std::cos(b.yaw),s=std::sin(b.yaw);
    const std::array<YardXy,4> local{{{b.ahead,b.half},{b.ahead,-b.half},{-b.behind,-b.half},{-b.behind,b.half}}};
    std::array<YardXy,4> out{};
    for(std::size_t k=0;k<4;++k) out[k]={b.x+local[k][0]*c-local[k][1]*s,b.y+local[k][0]*s+local[k][1]*c};
    return out;
}
inline YardPolygon yard_box_polygon(const YardBox& b) {const auto c=yard_box_corners(b);return {c.begin(),c.end()};}

// Separating axis test: the smallest overlap over the four box axes (> 0: the boxes intersect by at
// least that along every axis; <= 0: separated, its magnitude a gap along one axis).
inline double yard_box_overlap(const YardBox& a,const YardBox& b) {
    const auto ca=yard_box_corners(a),cb=yard_box_corners(b);
    double worst=std::numeric_limits<double>::infinity();
    for(const double th:{a.yaw,a.yaw+std::numbers::pi/2,b.yaw,b.yaw+std::numbers::pi/2}) {
        const double ux=std::cos(th),uy=std::sin(th);
        double a0=1e300,a1=-1e300,b0=1e300,b1=-1e300;
        for(const auto& p:ca) {const double q=p[0]*ux+p[1]*uy;a0=std::min(a0,q);a1=std::max(a1,q);}
        for(const auto& p:cb) {const double q=p[0]*ux+p[1]*uy;b0=std::min(b0,q);b1=std::max(b1,q);}
        worst=std::min(worst,std::min(a1,b1)-std::max(a0,b0));
    }
    return worst;
}

namespace yard_detail {
constexpr double kEdtInf=1e30;
// Squared distance transform of a sampled function (lower envelope of parabolas; only finite samples
// enter the envelope, a line without any gives infinity).
void dt1d(const std::vector<double>& f,std::vector<double>& d,std::vector<int>& v,std::vector<double>& z,int n);
// Euclidean distance (cells) from every cell to the nearest site.
std::vector<float> edt(const std::vector<std::uint8_t>& site,int nx,int ny);
} // namespace yard_detail

struct YardGrid {
    int nx=0,ny=0;double res=.1,x0=0,y0=0;
    std::vector<std::uint8_t> blocked;     // row-major, row = y index
    std::vector<float> clear,depth;        // m from a cell centre to the nearest blocked / free cell edge (compute_fields)

    long long index(double x,double y) const {
        const double fi=std::floor((x-x0)/res),fj=std::floor((y-y0)/res);
        if(!(fi>=0) || !(fj>=0) || fi>=nx || fj>=ny) return -1;
        return (long long)(fj)*nx+(long long)(fi);
    }
    double clearance(double x,double y) const {const auto k=index(x,y);return k<0?0.0:double(clear[std::size_t(k)]);}
    double penetration(double x,double y) const {const auto k=index(x,y);return k<0?5.0:double(depth[std::size_t(k)]);}
    bool is_blocked(double x,double y) const {const auto k=index(x,y);return k<0 || blocked[std::size_t(k)]!=0;}

    // Sets every cell whose centre is inside the polygon (even-odd rule) to `value`.
    void fill(const YardPolygon& poly,std::uint8_t value) {fill_cells(blocked,poly,value);}
    void fill_cells(std::vector<std::uint8_t>& cells,const YardPolygon& poly,std::uint8_t value) const {
        if(poly.size()<3) return;
        double lo_y=1e300,hi_y=-1e300;
        for(const auto& p:poly) {lo_y=std::min(lo_y,p[1]);hi_y=std::max(hi_y,p[1]);}
        const int j0=std::max(0,int(std::floor((lo_y-y0)/res))-1),j1=std::min(ny-1,int(std::ceil((hi_y-y0)/res))+1);
        std::vector<double> xs;
        for(int j=j0;j<=j1;++j) {
            const double py=y0+(j+.5)*res;
            xs.clear();
            for(std::size_t a=0,b=poly.size()-1;a<poly.size();b=a++) {
                if((poly[a][1]>py)!=(poly[b][1]>py)) xs.push_back((poly[b][0]-poly[a][0])*(py-poly[a][1])/(poly[b][1]-poly[a][1])+poly[a][0]);
            }
            std::sort(xs.begin(),xs.end());
            for(std::size_t k=0;k+1<xs.size();k+=2) {
                // Centres px with xs[k] <= px < xs[k+1]: an odd number of crossings right of px (the study's test).
                const int i0=std::max(0,int(std::ceil((xs[k]-x0)/res-.5))),i1=std::min(nx-1,int(std::ceil((xs[k+1]-x0)/res-.5))-1);
                for(int i=i0;i<=i1;++i) cells[std::size_t(j)*std::size_t(nx)+std::size_t(i)]=value;
            }
        }
    }
    // Sets every cell whose centre is within `half_width` of the segment a-b.
    void fill_segment(std::vector<std::uint8_t>& cells,const YardXy& a,const YardXy& b,double half_width,std::uint8_t value) const {
        const double dx=b[0]-a[0],dy=b[1]-a[1],l2=std::max(dx*dx+dy*dy,1e-9);
        const int i0=std::max(0,int(std::floor((std::min(a[0],b[0])-half_width-x0)/res))),i1=std::min(nx-1,int(std::ceil((std::max(a[0],b[0])+half_width-x0)/res)));
        const int j0=std::max(0,int(std::floor((std::min(a[1],b[1])-half_width-y0)/res))),j1=std::min(ny-1,int(std::ceil((std::max(a[1],b[1])+half_width-y0)/res)));
        for(int j=j0;j<=j1;++j) for(int i=i0;i<=i1;++i) {
            const double px=x0+(i+.5)*res,py=y0+(j+.5)*res;
            const double t=std::clamp(((px-a[0])*dx+(py-a[1])*dy)/l2,0.0,1.0);
            if(std::hypot(px-a[0]-t*dx,py-a[1]-t*dy)<=half_width) cells[std::size_t(j)*std::size_t(nx)+std::size_t(i)]=value;
        }
    }
    void compute_fields() {
        const auto a=yard_detail::edt(blocked,nx,ny);
        std::vector<std::uint8_t> free(blocked.size());
        for(std::size_t k=0;k<free.size();++k) free[k]=blocked[k]?0:1;
        const auto b=yard_detail::edt(free,nx,ny);
        clear.resize(a.size());depth.resize(b.size());
        const float half=float(res/2),r=float(res);
        for(std::size_t k=0;k<a.size();++k) {clear[k]=std::max(0.0f,a[k]*r-half);depth[k]=std::max(0.0f,b[k]*r-half);}
    }
};

struct YardGridSettings {
    double res_m=.1;
    double margin_m=5;                 // around the outlines and corridors
    double road_half_width_m=2.5;      // yard road lines taken as free
    double corridor_length_m=24,corridor_half_width_m=4.5,corridor_inside_m=1.0; // entry corridor (A3)
    // Which entrances get a corridor: all when empty.
    std::vector<std::size_t> corridor_entrances;
    // Bands along the entrances' lanes (C8) taken as free: half the lane width plus this.
    bool lane_bands=true;
    double lane_band_extra_m=1.0;
    // Fixed extent (x0, y0, nx, ny) instead of the computed one (to compare with another rasterisation).
    std::optional<std::array<double,4>> extent;
};

// The straight entry corridor outside an entrance (make_scenarios.py).
inline YardPolygon yard_entry_corridor(const YardEntrance& e,const YardGridSettings& s={}) {
    const double nx=std::cos(e.yaw_in),ny=std::sin(e.yaw_in);
    YardPolygon out;
    for(const auto& [a,t]:std::array<std::array<double,2>,4>{{{s.corridor_inside_m,-s.corridor_half_width_m},{s.corridor_inside_m,s.corridor_half_width_m},
                                                              {-s.corridor_length_m,s.corridor_half_width_m},{-s.corridor_length_m,-s.corridor_half_width_m}}})
        out.push_back({e.x+a*nx+t*-ny,e.y+a*ny+t*nx});
    return out;
}

// The yard's base occupancy (no goal yet; distance fields not computed).
YardGrid build_yard_grid(const YardMap& map,const YardGridSettings& s={});

// The planning world of one goal: grid cells (with distance fields) plus, when coupling, the target
// trailer as exact boxes.
struct YardWorld {
    YardGrid grid;
    std::optional<YardBox> low,nose;   // coupling: from the trailer's rear end to its landing gear (every part), its whole length (the cab only)
};

struct YardWorldSettings {
    double trailer_length_m=13.6,trailer_half_width_m=1.275;  // job trailers and the cleared target box
    double clear_behind_m=.3,clear_beyond_m=1.0,clear_wider_m=.3;
    bool job_trailers_on_load_spots=true;  // A5
    double landing_gear_behind_kingpin_m=2.0;
    double same_spot_m=.05,same_spot_rad=.5*std::numbers::pi/180;  // docs/42 pairing of spots
    bool clear_target=true;                // clear the target spot's box (false: a goal that is not a spot)
};

// More of the world than the yard file has (the header's S38 rule).
struct YardWorldExtras {
    std::vector<YardBox> blocked;          // filled as blocked cells (boxes already include any margin)
    std::vector<YardBox> keep_free;        // A5 job trailers and blocked boxes overlapping one of these are left out
    std::vector<YardXy> cells;             // LiDAR obstacle cell centres (the header's rule)
    double cell_m=.25;
};

namespace yard_detail {
inline bool overlaps_any(const YardBox& b,const std::vector<YardBox>& others) {
    for(const auto& o:others) if(yard_box_overlap(b,o)>0) return true;
    return false;
}
inline bool inside_box(const YardBox& b,double x,double y) {
    const double c=std::cos(b.yaw),s=std::sin(b.yaw),dx=x-b.x,dy=y-b.y;
    const double a=dx*c+dy*s,l=-dx*s+dy*c;
    return a>=-b.behind && a<=b.ahead && std::abs(l)<=b.half;
}
} // namespace yard_detail

// target: the spot (park: the Unload spot; couple: the Load spot under the target trailer, its rear end
// on the spot point). couple_kingpin_ahead_m: the trailer's kingpin distance ahead of its rear end.
YardWorld build_yard_world(const YardGrid& base,const YardMap& map,const YardSpot& target,bool couple,double couple_kingpin_ahead_m,
                                  const YardWorldSettings& s,const YardWorldExtras& extras);
inline YardWorld build_yard_world(const YardGrid& base,const YardMap& map,const YardSpot& target,bool couple,double couple_kingpin_ahead_m,
                                  const YardWorldSettings& s={}) {
    return build_yard_world(base,map,target,couple,couple_kingpin_ahead_m,s,YardWorldExtras{});
}

} // namespace planning
