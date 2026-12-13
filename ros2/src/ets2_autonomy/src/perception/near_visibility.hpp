#pragma once
// Clear previous near-grid hits when later LiDAR rays traverse their measured volume.
#include "perception/local_map.hpp"
#include "perception/occupancy.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <span>
#include <unordered_map>
#include <vector>

namespace perception {

struct ScanRays {
    Point origin;
    std::span<const Point> returns;
    double stamp;
};

class NearVisibility {
public:
    // The clearance state need only outlive the longest an unsupported hit can remain occupied.
    explicit NearVisibility(const LocalMapSettings& map={})
        : cell_(map.cell_m),keep_radius2_(map.keep_radius_m*map.keep_radius_m),
          remember_s_(map.decay_s*std::log(map.max_evidence/map.obstacle_at)) {}

    void clear() {columns_.clear();}

    void update(WorldGrid& grid,std::span<const Point> hits,std::span<const ScanRays> scans,
                double stamp,double now,double ego_x,double ego_y) {
        if(grid.nx==0 || grid.cell!=cell_) return;
        const int x0=voxel(grid.origin_x),y0=voxel(grid.origin_y);
        std::erase_if(columns_,[&](const auto& entry) {
            const Column& column=entry.second;
            const double dx=(column.x+.5)*cell_-ego_x,dy=(column.y+.5)*cell_-ego_y;
            return now-column.updated>remember_s_ || dx*dx+dy*dy>keep_radius2_;
        });
        for(const Point& p:hits) {
            const int x=voxel(p.x),y=voxel(p.y),z=voxel(p.z);
            const int i=x-x0,j=y-y0;
            if(i<0 || j<0 || i>=grid.nx || j>=grid.ny || grid.cells[index(grid,i,j)]!=kCellObstacle) continue;
            Column& column=columns_.try_emplace(key(x,y),Column{x,y,now,{}}).first->second;
            column.updated=now;
            auto found=std::find_if(column.hits.begin(),column.hits.end(),[z](const Hit& hit) {return hit.z==z;});
            if(found==column.hits.end()) column.hits.push_back({z,stamp});
            else found->stamp=std::max(found->stamp,stamp);
        }
        visible_.assign(grid.cells.size(),nullptr);
        bool candidates=false;
        for(auto& entry:columns_) {
            auto& column=entry.second;
            const int i=column.x-x0,j=column.y-y0;
            if(i<0 || j<0 || i>=grid.nx || j>=grid.ny) continue;
            const std::size_t k=index(grid,i,j);
            if(grid.cells[k]==kCellObstacle || grid.cells[k]==kCellExplained) continue;
            visible_[k]=&column;
            candidates|=!column.hits.empty();
        }
        if(candidates) for(const ScanRays& scan:scans) trace(grid,scan);
        for(std::size_t k=0;k<visible_.size();++k) {
            // Keep ground returns as road evidence. The clearance code removes old hits
            // in cells where the rays passed through the prior obstacle, above unseen ground.
            if(visible_[k] && visible_[k]->hits.empty() && grid.cells[k]!=kCellRoad) grid.cells[k]=kCellCleared;
        }
    }

private:
    struct Hit {int z;double stamp;};
    struct Column {int x,y;double updated;std::vector<Hit> hits;};
    struct Crossing {Column* column;double x,y;};

    int voxel(double v) const {return int(std::floor(v/cell_));}
    static std::uint64_t key(int x,int y) {return std::uint64_t(std::uint32_t(x))<<32 | std::uint32_t(y);}
    static std::size_t index(const WorldGrid& g,int i,int j) {return std::size_t(j)*g.nx+i;}

    // Index only the candidate columns by their azimuth spans at the scan origin, then
    // intersect a return ray with the candidates in its bin. The bin width corresponds
    // to at most one cell at the grid's diagonal; slab intersections decide clearance.
    void trace(const WorldGrid& grid,const ScanRays& scan) {
        constexpr double turn=2*std::numbers::pi;
        const int bins=int(std::ceil(turn*std::hypot(grid.nx,grid.ny)));
        const double scale=bins/turn;
        azimuth_.resize(bins);
        for(auto& bin:azimuth_) bin.clear();
        bool any=false;
        for(Column* column:visible_) {
            if(!column || std::none_of(column->hits.begin(),column->hits.end(),
                                        [&](const Hit& hit){return hit.stamp<scan.stamp;})) continue;
            any=true;
            const double x=column->x-scan.origin.x/cell_,y=column->y-scan.origin.y/cell_;
            const Crossing crossing{column,x,y};
            if(x<=0 && x>=-1 && y<=0 && y>=-1) {
                for(auto& bin:azimuth_) bin.push_back(crossing);
                continue;
            }
            const double center=std::atan2(y+.5,x+.5);
            double low=0,high=0;
            for(double u:{x,x+1}) for(double v:{y,y+1}) {
                const double offset=std::remainder(std::atan2(v,u)-center,turn);
                low=std::min(low,offset);high=std::max(high,offset);
            }
            const int first=int(std::floor((center+low)*scale)),last=int(std::floor((center+high)*scale));
            for(int b=first;b<=last;++b) azimuth_[(b+bins)%bins].push_back(crossing);
        }
        if(!any) return;
        const double oz=scan.origin.z/cell_;
        for(const Point& q:scan.returns) {
            const Point d{(q.x-scan.origin.x)/cell_,(q.y-scan.origin.y)/cell_,(q.z-scan.origin.z)/cell_};
            const int b=int(std::floor(std::atan2(d.y,d.x)*scale));
            const double dx=d.x==0?0:1/d.x,dy=d.y==0?0:1/d.y;
            for(const Crossing& c:azimuth_[(b+bins)%bins]) {
                auto& hits=c.column->hits;
                if(hits.empty()) continue;
                double enter=0,leave=1;
                if(!clip(c.x,dx,enter,leave) || !clip(c.y,dy,enter,leave)) continue;
                const double a=oz+enter*d.z,end=oz+leave*d.z;
                std::erase_if(hits,[&](const Hit& hit) {
                    if(hit.stamp>=scan.stamp || (leave==1 && int(std::floor(end))==hit.z)) return false;
                    return std::min(a,end)<hit.z+1 && (std::max(a,end)>hit.z || (a==end && a==hit.z));
                });
            }
        }
    }

    static bool clip(double lo,double inverse,double& enter,double& leave) {
        if(inverse==0) return lo<=0 && lo+1>0;
        const double a=lo*inverse,b=(lo+1)*inverse;
        enter=std::max(enter,std::min(a,b));leave=std::min(leave,std::max(a,b));
        return enter<leave;
    }

    double cell_,keep_radius2_,remember_s_;
    std::unordered_map<std::uint64_t,Column> columns_;
    std::vector<Column*> visible_;
    std::vector<std::vector<Crossing>> azimuth_;
};

} // namespace perception
