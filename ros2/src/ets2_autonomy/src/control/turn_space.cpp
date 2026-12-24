#include "control/turn_space.hpp"
#include <algorithm>
#include <cmath>

namespace control {
namespace jg=junction_geometry;

std::optional<TurnSpace> TurnSpace::of(const LanePath& lane,double s,double s_end,std::vector<jg::Band> bands,const TurnSpaceSettings& settings) {
    const auto& g=settings.geometry;
    constexpr double around=60;
    std::vector<jg::Xy> xy;double first=NAN;
    for(const auto& p:lane.points) {
        if(p.s<s-around) continue;
        if(p.s>s_end+around) break;
        if(xy.empty()) first=p.s;
        xy.push_back({p.x,p.y});
    }
    if(xy.size()<2) return std::nullopt;
    const auto runs=jg::detail::find_runs(jg::detail::sample(jg::detail::Polyline(xy),s-first-25,s_end-first+25,g),s-first,s_end-first,g);
    if(runs.empty()) return std::nullopt;
    TurnSpace out;
    out.set_=settings;out.half_=lane.width/2;
    const double from=std::max(0.,runs.front().a_in+first-settings.before_m),to=runs.back().b_out+first+settings.after_m;
    out.from_=lane.start_s+from;
    out.outer_=-std::max_element(runs.begin(),runs.end(),[](const auto& a,const auto& b) {return std::abs(a.deg)<std::abs(b.deg);})->side;
    bands.push_back({xy,out.half_});
    jg::detail::Region region(bands,g.cap_m,g.seam_m);
    const auto count=std::size_t(std::ceil((to-from)/settings.step_m))+1;
    std::vector<LanePath::Local> middle;
    double x0=INFINITY,y0=INFINITY,x1=-INFINITY,y1=-INFINITY;
    for(std::size_t i=0;i<count;++i) {
        const auto q=lane.local(from+double(i)*settings.step_m);
        middle.push_back(q);
        x0=std::min(x0,q.x);y0=std::min(y0,q.y);x1=std::max(x1,q.x);y1=std::max(y1,q.y);
    }
    const double pad=out.half_+settings.reach_m+1;
    region.index(x0-pad,y0-pad,x1+pad,y1+pad,g.cell_m);
    for(std::size_t i=0;i<count;++i) {
        const auto& q=middle[i];
        const double nx=-std::sin(q.heading),ny=std::cos(q.heading),at=from+double(i)*settings.step_m-first;
        // The normals of a bend meet at its centre.
        const auto reach=[&](int side) {
            const double centre=q.curvature*side>0?.8/std::abs(q.curvature):INFINITY,most=std::min(out.half_+settings.reach_m,centre);
            double inside=out.half_;
            for(double d=out.half_;d<=most;d+=.1) {
                const double off=region.distance(q.x+side*d*nx,q.y+side*d*ny);
                if(off>2*g.seam_m) break;
                if(off<=0) inside=d;
            }
            return inside;
        };
        Node node;
        node.left=reach(1);node.right=-reach(-1);
        const auto* run=&runs.front();
        for(std::size_t k=1;k<runs.size();++k) if(at>(runs[k-1].b_out+runs[k].a_in)/2) run=&runs[k];
        node.outer=-run->side;
        out.road_.push_back(node);
    }
    return out;
}

void TurnSpace::stand(const LanePath& lane,const std::vector<StandingVehicle>& vehicles) {
    for(auto& node:road_) {node.clear_left=INFINITY;node.clear_right=-INFINITY;}
    const double from=from_-lane.start_s,to=this->to()-lane.start_s;
    for(const auto& v:vehicles) {
        const double l=v.length/2+set_.standing_margin_m,w=v.width/2+set_.standing_margin_m,c=std::cos(v.yaw),s=std::sin(v.yaw);
        const bool left=lane.project(v.x,v.y,std::max(0.,from-10),to+10).offset>0;
        for(const auto& q:jg::detail::outline(l,-l,w,set_.step_m)) {
            const auto p=lane.project(v.x+c*q[0]-s*q[1],v.y+s*q[0]+c*q[1],std::max(0.,from-10),to+10);
            const double k=(p.s-from)/set_.step_m;
            if(!(k>-1 && k<double(road_.size()))) continue;
            for(const double at:{std::floor(k),std::floor(k)+1}) if(at>=0 && at<double(road_.size())) {
                auto& node=road_[std::size_t(at)];
                if(left) node.clear_left=std::min(node.clear_left,p.offset);
                else node.clear_right=std::max(node.clear_right,p.offset);
            }
        }
    }
}

std::optional<TurnSpace::Edges> TurnSpace::edges(double p,bool outside) const {
    const double k=(p-from_)/set_.step_m;
    if(!(k>=0 && k<=double(road_.size()-1))) return std::nullopt;
    const auto i=std::min(std::size_t(k),road_.size()-2);
    const double t=k-double(i);
    const auto at=[&](const Node& node) {
        const double beside=half_+set_.beside_m,outer=outside?beside:half_;
        const double left=std::min(node.outer>0?std::min(node.left,outer):node.left,node.clear_left);
        const double right=std::max(node.outer<0?std::max(node.right,-outer):node.right,node.clear_right);
        return Edges{left,right,std::min(left,beside),std::max(right,-beside)};
    };
    const auto a=at(road_[i]),b=at(road_[i+1]);
    return Edges{a.left+t*(b.left-a.left),a.right+t*(b.right-a.right),
                 a.tractor_left+t*(b.tractor_left-a.tractor_left),a.tractor_right+t*(b.tractor_right-a.tractor_right)};
}

} // namespace control
