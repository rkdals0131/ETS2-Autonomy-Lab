#include "planning/yard_map.hpp"

namespace planning {
namespace yard_detail {

void dt1d(const std::vector<double>& f,std::vector<double>& d,std::vector<int>& v,std::vector<double>& z,int n) {
    int k=-1;
    for(int q=0;q<n;++q) {
        const auto uq=std::size_t(q);
        if(f[uq]>=kEdtInf) continue;
        if(k<0) {k=0;v[0]=q;z[0]=-kEdtInf;z[1]=kEdtInf;continue;}
        double s;
        while(true) {
            const auto vk=std::size_t(v[std::size_t(k)]);
            s=((f[uq]+double(q)*q)-(f[vk]+double(vk)*double(vk)))/(2.0*q-2.0*double(vk));
            if(s<=z[std::size_t(k)] && k>0) {--k;continue;}
            break;
        }
        ++k;v[std::size_t(k)]=q;z[std::size_t(k)]=s;z[std::size_t(k)+1]=kEdtInf;
    }
    if(k<0) {for(int q=0;q<n;++q) d[std::size_t(q)]=kEdtInf;return;}
    std::size_t j=0;
    for(int q=0;q<n;++q) {
        while(z[j+1]<q) ++j;
        const double dq=double(q-v[j]);
        d[std::size_t(q)]=dq*dq+f[std::size_t(v[j])];
    }
}

std::vector<float> edt(const std::vector<std::uint8_t>& site,int nx,int ny) {
    const auto ux=std::size_t(nx),uy=std::size_t(ny);
    std::vector<double> g(ux*uy);
    const auto n=std::size_t(std::max(nx,ny));
    std::vector<double> f(n),d(n),z(n+1);std::vector<int> v(n);
    for(std::size_t i=0;i<ux;++i) {
        for(std::size_t j=0;j<uy;++j) f[j]=site[j*ux+i]?0:kEdtInf;
        dt1d(f,d,v,z,ny);
        for(std::size_t j=0;j<uy;++j) g[j*ux+i]=d[j];
    }
    std::vector<float> out(g.size());
    for(std::size_t j=0;j<uy;++j) {
        for(std::size_t i=0;i<ux;++i) f[i]=g[j*ux+i];
        dt1d(f,d,v,z,nx);
        for(std::size_t i=0;i<ux;++i) out[j*ux+i]=float(std::sqrt(std::min(d[i],1e12)));
    }
    return out;
}

}  // namespace yard_detail
}  // namespace planning

namespace planning {

static void fill_enclosed_gaps(const YardGrid& grid,const YardMap& map,std::vector<std::uint8_t>& free) {
    std::vector<std::uint8_t> excluded(free.size());
    for(const auto& poly:map.non_floor) grid.fill_cells(excluded,poly,1);
    for(std::size_t i=0;i<map.fixed_count;++i) grid.fill_cells(excluded,map.obstacles[i],1);
    std::vector<int> cells;
    const int width=grid.nx,size=int(free.size());
    const auto add=[&](int k) {
        if(!free[k]) {free[k]=2;cells.push_back(k);}
    };
    for(int start=0;start<size;++start) {
        if(free[start]) continue;
        cells.clear();
        add(start);
        bool enclosed=true;
        for(std::size_t i=0;i<cells.size();++i) {
            const int k=cells[i],col=k%width;
            if(excluded[k] || !col || col==width-1 || k<width || k>=size-width) enclosed=false;
            if(col) add(k-1);
            if(col<width-1) add(k+1);
            if(k>=width) add(k-width);
            if(k<size-width) add(k+width);
        }
        if(enclosed) for(int k:cells) free[k]=1;
    }
    for(auto& cell:free) if(cell==2) cell=0;
}

YardGrid build_yard_grid(const YardMap& map,const YardGridSettings& s) {
    std::vector<YardPolygon> free_polys=map.outlines;
    free_polys.insert(free_polys.end(),map.floor.begin(),map.floor.end());
    for(std::size_t e=0;e<map.entrances.size();++e) {
        if(!s.corridor_entrances.empty() && std::find(s.corridor_entrances.begin(),s.corridor_entrances.end(),e)==s.corridor_entrances.end()) continue;
        free_polys.push_back(yard_entry_corridor(map.entrances[e],s));
    }
    // The entrances' lanes (C8), as bands.
    std::vector<const YardLane*> lanes;
    if(s.lane_bands) for(const auto& e:map.entrances) {
        for(const auto& l:e.lanes_in) if(!l.pts.empty()) lanes.push_back(&l);
        for(const auto& l:e.lanes_out) if(!l.pts.empty()) lanes.push_back(&l);
    }
    YardGrid g;g.res=s.res_m;
    if(s.extent) {
        g.x0=(*s.extent)[0];g.y0=(*s.extent)[1];g.nx=int((*s.extent)[2]);g.ny=int((*s.extent)[3]);
    } else {
        double lo_x=1e300,hi_x=-1e300,lo_y=1e300,hi_y=-1e300;
        const auto grow=[&](const YardXy& p,double r) {lo_x=std::min(lo_x,p[0]-r);hi_x=std::max(hi_x,p[0]+r);lo_y=std::min(lo_y,p[1]-r);hi_y=std::max(hi_y,p[1]+r);};
        for(const auto& poly:free_polys) for(const auto& p:poly) grow(p,0);
        for(const auto* l:lanes) for(const auto& p:l->pts) grow(p,l->width_m/2+s.lane_band_extra_m);
        if(!(lo_x<=hi_x)) return g;
        g.x0=std::floor(lo_x-s.margin_m);g.y0=std::floor(lo_y-s.margin_m);
        g.nx=int(std::lround((std::ceil(hi_x+s.margin_m)-g.x0)/g.res));g.ny=int(std::lround((std::ceil(hi_y+s.margin_m)-g.y0)/g.res));
    }
    std::vector<std::uint8_t> free(std::size_t(g.nx)*std::size_t(g.ny),0);
    for(const auto& poly:map.terrain) g.fill_cells(free,poly,1);
    for(const auto& poly:free_polys) g.fill_cells(free,poly,1);
    for(const auto& line:map.yard_roads) for(std::size_t k=0;k+1<line.size();++k) g.fill_segment(free,line[k],line[k+1],s.road_half_width_m,1);
    for(const auto* l:lanes) {
        const double half=std::max(0.5,l->width_m/2+s.lane_band_extra_m);
        if(l->pts.size()==1) g.fill_segment(free,l->pts[0],l->pts[0],half,1);
        for(std::size_t k=0;k+1<l->pts.size();++k) g.fill_segment(free,l->pts[k],l->pts[k+1],half,1);
    }
    if(!map.floor.empty()) fill_enclosed_gaps(g,map,free);
    for(const auto& poly:map.obstacles) g.fill_cells(free,poly,0);
    g.blocked.resize(free.size());
    for(std::size_t k=0;k<free.size();++k) g.blocked[k]=free[k]?0:1;
    return g;
}

namespace {
YardBox cleared_box(const YardSpot& target,const YardWorldSettings& s) {
    return {target.x,target.y,target.yaw,s.trailer_length_m+s.clear_beyond_m,s.clear_behind_m,s.trailer_half_width_m+s.clear_wider_m};
}
}  // namespace

std::vector<YardXy> blocking_cells(const YardSpot& target,bool couple,const YardWorldSettings& s,const YardWorldExtras& extras) {
    const auto cleared=cleared_box(target,s);
    const YardBox floor{target.x,target.y,target.yaw,s.trailer_length_m,-s.rim_rear_m,s.trailer_half_width_m-s.rim_side_m};
    std::vector<YardXy> out,on_floor;
    for(const auto& c:extras.cells) {
        if(std::any_of(extras.keep_free.begin(),extras.keep_free.end(),[&](const YardBox& k) {return yard_detail::inside_box(k,c[0],c[1]);})) continue;
        if(!s.clear_target || !yard_detail::inside_box(cleared,c[0],c[1])) out.push_back(c);
        else if(!couple && yard_detail::inside_box(floor,c[0],c[1])) on_floor.push_back(c);
    }
    if(on_floor.size()>1) out.insert(out.end(),on_floor.begin(),on_floor.end());
    return out;
}

YardWorld build_yard_world(const YardGrid& base,const YardMap& map,const YardSpot& target,bool couple,double couple_kingpin_ahead_m,const YardWorldSettings& s,const YardWorldExtras& extras) {
    YardWorld w;w.grid=base;
    const auto cleared=cleared_box(target,s);
    if(s.clear_target) w.grid.fill(yard_box_polygon(cleared),0);
    if(map.kind=="company") for(const auto& k:extras.keep_free) {
        std::vector<std::uint8_t> under(base.blocked.size(),0);
        w.grid.fill_cells(under,yard_box_polygon(k),1);
        bool overlap=false;
        for(std::size_t c=0;c<under.size() && !overlap;++c) overlap=under[c] && base.blocked[c];
        const double m=s.standing_clear_m;
        if(overlap) w.grid.fill(yard_box_polygon({k.x,k.y,k.yaw,k.ahead+m,k.behind+m,k.half+m}),0);
    }
    if(s.job_trailers_on_load_spots) {
        for(const auto& o:map.spots) {
            if(o.depot!=YardDepot::Load) continue;
            if(std::hypot(o.x-target.x,o.y-target.y)<=s.same_spot_m && std::abs(std::remainder(o.yaw-target.yaw,2*std::numbers::pi))<=s.same_spot_rad) continue;
            const YardBox box{o.x,o.y,o.yaw,s.trailer_length_m,0,s.trailer_half_width_m};
            if(yard_detail::overlaps_any(box,extras.keep_free)) continue;
            w.grid.fill(yard_box_polygon(box),1);
        }
    }
    for(const auto& b:extras.blocked) {
        if(yard_detail::overlaps_any(b,extras.keep_free)) continue;
        w.grid.fill(yard_box_polygon(b),1);
    }
    const double half=extras.cell_m/2;
    for(const auto& c:blocking_cells(target,couple,s,extras))
        w.grid.fill({{c[0]-half,c[1]-half},{c[0]+half,c[1]-half},{c[0]+half,c[1]+half},{c[0]-half,c[1]+half}},1);
    if(couple) {
        w.low=YardBox{target.x,target.y,target.yaw,couple_kingpin_ahead_m-s.landing_gear_behind_kingpin_m,0,s.trailer_half_width_m};
        w.nose=YardBox{target.x,target.y,target.yaw,s.trailer_length_m,0,s.trailer_half_width_m};
    }
    w.grid.compute_fields();
    return w;
}

}  // namespace planning
