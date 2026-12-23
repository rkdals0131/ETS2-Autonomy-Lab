#pragma once
// World-frame memory of the occupancy grids (perception/occupancy.hpp, /ets2/perception/occupancy) while
// the truck moves. No ROS.
//
// A frame cell (i, j) is the square centred at origin + R(yaw) ((i + 0.5) cell, (j + 0.5) cell), values
// -1 unknown, 0 observed road, 1 clear of the previous hits, 60 an obstacle a GT vehicle explains,
// 100 one no GT vehicle explains.
// Each frame cell is sampled at sub-points cell_m apart, so a world cell gets the value of every frame
// cell that covers part of it; per frame a world cell keeps its sources' largest value. A world-aligned
// frame of the map's own cells (perception/occupancy.hpp WorldGrid, /ets2/perception/occupancy_near)
// maps each frame cell onto exactly one world cell. 100 adds hit, 0
// subtracts miss (clamped to [min_evidence, max_evidence]); 1 removes positive evidence without
// marking the ground seen. 60 and -1 leave the evidence as it is (GT vehicles come from GT, a cell out
// of view keeps what was seen). Between frames the evidence decays as
// exp(-dt / decay_s). Obstacle: evidence >= obstacle_at. Seen: observed as road at least once.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <unordered_map>
#include <vector>

namespace perception {

inline constexpr std::int8_t kCellUnknown=-1,kCellRoad=0,kCellCleared=1,kCellExplained=60,kCellObstacle=100;

struct GridFrame {
    int nx=0,ny=0;
    double origin_x=0,origin_y=0,yaw=0,cell=.5;
    std::span<const std::int8_t> cells;     // row-major by j
    double ego_x=0,ego_y=0;
};

// A frame from a nav_msgs/OccupancyGrid (the origin's yaw from its z-axis quaternion); ego_x, ego_y: the
// truck's place for the map's keep radius.
template<class OccupancyGrid> GridFrame grid_frame(const OccupancyGrid& m,double ego_x,double ego_y) {
    const auto& q=m.info.origin.orientation;
    GridFrame f;
    f.nx=int(m.info.width);f.ny=int(m.info.height);f.cell=m.info.resolution;f.yaw=2*std::atan2(q.z,q.w);
    f.origin_x=m.info.origin.position.x;f.origin_y=m.info.origin.position.y;
    f.cells=std::span<const std::int8_t>(m.data.data(),m.data.size());
    f.ego_x=ego_x;f.ego_y=ego_y;
    return f;
}

// Yard obstacles are fixed: remembered through a whole manoeuvre, until a later ray passes through them.
inline constexpr double kYardDecayS=600;

struct LocalMapSettings {
    double cell_m=.25;
    double hit=1.0,miss=.5,max_evidence=4,min_evidence=-2;
    double obstacle_at=1.5;
    double decay_s=30;
    double keep_radius_m=80;
};

class LocalObstacleMap {
public:
    explicit LocalObstacleMap(const LocalMapSettings& s={}):s_(s) {}
    const LocalMapSettings& settings() const {return s_;}

    void integrate(const GridFrame& f,double t_s) {
        if(f.nx<=0 || f.ny<=0 || !(f.cell>0) || f.cells.size()<std::size_t(f.nx)*std::size_t(f.ny)) return;
        const double c=std::cos(f.yaw),s=std::sin(f.yaw);
        const int n=std::max(1,int(std::ceil(f.cell/s_.cell_m-1e-9)));
        frame_.clear();
        for(int j=0;j<f.ny;++j) for(int i=0;i<f.nx;++i) {
            const std::int8_t v=f.cells[std::size_t(j)*std::size_t(f.nx)+std::size_t(i)];
            if(v!=kCellRoad && v!=kCellCleared && v!=kCellObstacle) continue;
            for(int b=0;b<n;++b) for(int a=0;a<n;++a) {
                const double u=(i+(a+.5)/n)*f.cell,w=(j+(b+.5)/n)*f.cell;
                const auto k=key(f.origin_x+u*c-w*s,f.origin_y+u*s+w*c);
                auto [it,fresh]=frame_.try_emplace(k,v);
                if(!fresh) it->second=std::max(it->second,v);
            }
        }
        for(const auto& [k,v]:frame_) {
            if(v==kCellCleared) {
                const auto it=cells_.find(k);
                if(it!=cells_.end() && it->second.e>0) {
                    it->second.e=0;
                    it->second.t=t_s;
                }
                continue;
            }
            Cell& cell=cells_[k];
            const double e=decayed(cell,t_s)+(v==kCellObstacle?s_.hit:-s_.miss);
            cell.e=float(std::clamp(e,s_.min_evidence,s_.max_evidence));cell.t=t_s;
            if(v==kCellRoad) cell.seen=true;
        }
        const double r2=s_.keep_radius_m*s_.keep_radius_m;
        std::erase_if(cells_,[&](const auto& kv) {
            const auto [x,y]=centre(kv.first);
            return (x-f.ego_x)*(x-f.ego_x)+(y-f.ego_y)*(y-f.ego_y)>r2;
        });
    }

    // What is remembered so far keeps its present strength.
    void decay(double t_s,double decay_s) {
        if(decay_s==s_.decay_s) return;
        for(auto& [k,cell]:cells_) {cell.e=float(decayed(cell,t_s));cell.t=t_s;}
        s_.decay_s=decay_s;
    }

    double evidence(double x,double y,double t_s) const {
        const auto it=cells_.find(key(x,y));
        return it==cells_.end()?0.0:decayed(it->second,t_s);
    }
    bool obstacle(double x,double y,double t_s) const {return evidence(x,y,t_s)>=s_.obstacle_at;}
    // Hit often enough, and since then neither ground seen there nor a ray through it, however long ago.
    bool held(double x,double y) const {
        const auto it=cells_.find(key(x,y));
        return it!=cells_.end() && it->second.e>=s_.obstacle_at;
    }
    bool seen(double x,double y) const {
        const auto it=cells_.find(key(x,y));
        return it!=cells_.end() && it->second.seen;
    }

    // Centres of the obstacle cells within radius of (x, y).
    std::vector<std::array<double,2>> obstacles(double t_s,double x,double y,double radius) const {
        std::vector<std::array<double,2>> out;
        for(const auto& [k,cell]:cells_) {
            if(decayed(cell,t_s)<s_.obstacle_at) continue;
            const auto p=centre(k);
            if(std::hypot(p[0]-x,p[1]-y)<=radius) out.push_back(p);
        }
        return out;
    }

    // f(i, j) for each obstacle cell, the square [i cell_m, (i + 1) cell_m) x [j cell_m, (j + 1) cell_m).
    template<class F> void for_each_obstacle_cell(double t_s,F&& f) const {
        for(const auto& [k,cell]:cells_) {
            if(s_.obstacle_at>0 && double(cell.e)<s_.obstacle_at) continue;
            if(decayed(cell,t_s)<s_.obstacle_at) continue;
            const auto [i,j]=index(k);
            f(i,j);
        }
    }

    // Removes the cells whose centre (x, y) satisfies inside(x, y); returns how many.
    template<class F> std::size_t forget_if(F&& inside) {
        return std::erase_if(cells_,[&](const auto& kv) {const auto p=centre(kv.first);return bool(inside(p[0],p[1]));});
    }
    void clear() {cells_.clear();}
    std::size_t size() const {return cells_.size();}

private:
    struct Cell {float e=0;double t=0;bool seen=false;};
    std::int64_t key(double x,double y) const {
        const auto i=std::int64_t(std::floor(x/s_.cell_m)),j=std::int64_t(std::floor(y/s_.cell_m));
        return (i<<32)^(j&0xFFFFFFFFLL);
    }
    static std::array<std::int64_t,2> index(std::int64_t k) {return {std::int64_t(k>>32),std::int64_t(std::int32_t(k&0xFFFFFFFFLL))};}
    std::array<double,2> centre(std::int64_t k) const {
        const auto [i,j]=index(k);
        return {(double(i)+.5)*s_.cell_m,(double(j)+.5)*s_.cell_m};
    }
    double decayed(const Cell& c,double t_s) const {
        const double dt=t_s-c.t;
        return dt>0?double(c.e)*std::exp(-dt/s_.decay_s):double(c.e);
    }
    LocalMapSettings s_;
    std::unordered_map<std::int64_t,Cell> cells_;
    std::unordered_map<std::int64_t,std::int8_t> frame_;
};

} // namespace perception
