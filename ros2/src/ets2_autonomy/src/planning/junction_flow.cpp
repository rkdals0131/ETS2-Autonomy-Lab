#include "planning/junction_flow.hpp"

namespace planning::junction_flow {
FlowLine flow_line(const LanePath* followed,const FlowSettings& s,const Conflict& c,const ConflictFlow& f) {
    FlowLine out;
    out.points=f.approach;out.extend_m=s.extend_m;
    if(out.points.size()<2) return out;
    // Short: back to approach_full_m.
    const double length=polyline_length(out.points);
    if(length<s.approach_full_m-1) {
        const auto& a=out.points[0];const auto& b=out.points[1];
        const double d=std::hypot(b[0]-a[0],b[1]-a[1]),back=s.approach_full_m-length;
        if(d>1e-6) out.points.insert(out.points.begin(),{a[0]-(b[0]-a[0])/d*back,a[1]-(b[1]-a[1])/d*back});
    }
    double at=polyline_length(out.points);
    // The conflict point on the path.
    if(!followed || followed->points.size()<2) {out.conflict_at=at;return out;}
    const auto& lane=*followed;
    const double ls=c.s-lane.start_s;
    if(ls<0 || ls>lane.points.back().s) {out.conflict_at=at;return out;}
    const auto P=lane.at(ls);
    const auto& last=out.points.back();const auto& before=out.points[out.points.size()-2];
    const double gap=std::hypot(P.x-last[0],P.y-last[1]);
    if(gap>s.approach_join_m) {
        const double h_end=std::atan2(last[1]-before[1],last[0]-before[0]),h_chord=std::atan2(P.y-last[1],P.x-last[0]);
        const double phi=std::min(2*std::abs(std::remainder(h_chord-h_end,2*std::numbers::pi)),std::numbers::pi);
        out.bridge_from=at;out.points.push_back({P.x,P.y});at+=gap;out.bridge_to=at;
        out.bridge_lateral_m=gap/2*std::tan(phi/4);out.bridge_heading_deg=phi/2*180/std::numbers::pi;
    }
    out.conflict_at=at;
    if(c.kind=="merge") {
        // On along the truck's lane.
        const double to=std::min(ls+s.extend_m,lane.points.back().s);
        for(double x=ls+1.5;x<to+1e-9;x+=1.5) {const auto p=lane.at(std::min(x,to));out.points.push_back({p.x,p.y});}
        out.extend_m=0;
    }
    return out;
}

OnFlow on_flow(const FlowLine& f,double x,double y) {
    OnFlow out;
    const auto& line=f.points;
    if(line.size()<2) return out;
    double along=0;
    for(size_t i=0;i+1<line.size();++i) {
        const double dx=line[i+1][0]-line[i][0],dy=line[i+1][1]-line[i][1],length=std::hypot(dx,dy);
        if(!(length>0)) continue;
        const bool last=i+2==line.size();
        const double t=std::clamp(((x-line[i][0])*dx+(y-line[i][1])*dy)/(length*length),0.0,last?1+f.extend_m/length:1.0);
        const double d=std::hypot(x-line[i][0]-t*dx,y-line[i][1]-t*dy);
        if(d<out.d) {
            out.d=d;out.left=f.conflict_at-(along+t*length);out.heading=std::atan2(dy,dx);
            out.bridge=along>=f.bridge_from-1e-9 && along<f.bridge_to-1e-9;
        }
        along+=length;
    }
    return out;
}

std::optional<OnFlow> flow_match(const FlowLine& f,const FlowSettings& s,double x,double y,double yaw) {
    const auto p=on_flow(f,x,y);
    const double lateral=s.lateral_m+(p.bridge?f.bridge_lateral_m:0),heading=s.heading_deg+(p.bridge?f.bridge_heading_deg:0);
    if(!(p.d<=lateral) || std::cos(yaw-p.heading)<=std::cos(heading*std::numbers::pi/180)) return std::nullopt;
    return p;
}

} // namespace junction_flow
namespace planning {
std::vector<SideStopLine> junction_side_stop_lines(const World& w,double s,uint64_t prefab_uid,const FlowSettings& settings) {
    std::vector<SideStopLine> out;
    if(!w.lane || !std::isfinite(s)) return out;
    const auto line=w.lane->at(s-w.lane->start_s);
    for(const int side:{-1,1}) {
        const auto& lane=w.side(side);
        if(!lane || lane->path_id==w.lane->path_id) continue;
        double nearest=INFINITY,best_s=NAN;
        for(const auto& j:w.side_junctions(side)) {
            if(j.prefab_uid!=prefab_uid || !std::isfinite(j.stop_s())) continue;
            const auto p=lane->at(j.stop_s()-lane->start_s);
            const double distance=std::hypot(p.x-line.x,p.y-line.y);
            if(distance<nearest) {nearest=distance;best_s=j.stop_s();}
        }
        if(nearest<=settings.side_match_m) out.push_back({uint64_t(lane->path_id),best_s,side,0});
    }
    return out;
}

} // namespace planning
