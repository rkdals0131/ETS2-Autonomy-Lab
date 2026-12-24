#include "control/junction_geometry.hpp"

namespace junction_geometry::detail {

void headings(const std::vector<Xy>& p,const std::vector<double>& arc,double half,double window,
                     std::vector<double>& heading,std::vector<double>& curvature) {
    const size_t n=p.size();heading.assign(n,0);curvature.assign(n,0);
    size_t lo=0,hi=0;
    for(size_t i=0;i<n;++i) {
        while(arc[lo]<arc[i]-half) ++lo;
        hi=std::max(hi,i);
        while(hi+1<n && arc[hi+1]<=arc[i]+half) ++hi;
        double sw=0,st=0,sx=0,sy=0,stx=0,sty=0;
        for(size_t j=lo;j<=hi;++j) {
            const double t=arc[j]-arc[i],u=std::abs(t)/half,a=1-u*u*u,w=a*a*a;
            const double x=p[j][0]-p[i][0],y=p[j][1]-p[i][1];
            sw+=w;st+=w*t;sx+=w*x;sy+=w*y;stx+=w*t*x;sty+=w*t*y;
        }
        double bx=stx-st*sx/sw,by=sty-st*sy/sw;
        if(bx==0 && by==0) {
            const size_t a=i>0?i-1:i,b=i+1<n?i+1:i;
            bx=p[b][0]-p[a][0];by=p[b][1]-p[a][1];
        }
        double h=std::atan2(by,bx);
        if(i>0) h=heading[i-1]+std::remainder(h-heading[i-1],2*pi);
        heading[i]=h;
    }
    curvatures(heading,arc,window,curvature);
}

std::vector<Run> find_runs(const Track& t,double s,double s_end,const Settings& set) {
    const double k_turn=1/set.turn_radius_m,k_onset=1/set.onset_radius_m;
    std::vector<Run> runs;
    for(size_t i=0;i<t.p.size();++i) {
        if(t.s[i]<s-5 || t.s[i]>s_end+5 || std::abs(t.curvature[i])<=k_turn) continue;
        const int side=t.curvature[i]>0?1:-1;
        if(!runs.empty() && runs.back().side==side && t.s[i]-runs.back().b<=3) runs.back().b=t.s[i];
        else runs.push_back({t.s[i],t.s[i],t.s[i],t.s[i],side});
    }
    const auto turning=[&](const Run& r){return std::abs(t.heading[t.index(r.b)]-t.heading[t.index(r.a)])*180/pi;};
    // Wiggles (a kink before the curve, threshold flicker) go unless nothing turns more; then
    // neighbours of one side join.
    if(!runs.empty()) {
        const auto most=*std::max_element(runs.begin(),runs.end(),[&](const Run& a,const Run& b){return turning(a)<turning(b);});
        std::erase_if(runs,[&](const Run& r){return turning(r)<set.min_run_deg;});
        if(runs.empty()) runs.push_back(most);
    }
    std::vector<Run> joined;
    for(const auto& r:runs) {
        if(!joined.empty() && joined.back().side==r.side) joined.back().b=r.b;
        else joined.push_back(r);
    }
    for(auto& r:joined) {
        for(auto k=t.index(r.a);k>0 && t.s[k]>r.a-10 && t.curvature[k]*r.side>k_onset;--k) r.a_in=t.s[k];
        for(auto k=t.index(r.b);k+1<t.p.size() && t.s[k]<r.b+10 && t.curvature[k]*r.side>k_onset;++k) r.b_out=t.s[k];
        r.a_in=std::min(r.a_in,r.a);r.b_out=std::max(r.b_out,r.b);
        r.deg=(t.heading[t.index(r.b_out)]-t.heading[t.index(r.a_in)])*180/pi;
    }
    return joined;
}

LaneHit project(const Track& t,const Xy& q,size_t k) {
    const size_t last=t.p.size()-2;
    k=std::min(k,last);
    auto d=segment_d2(t,k,q);
    for(const size_t step:{size_t(8),size_t(2),size_t(1)}) {
        for(bool moved=true;moved;) {
            moved=false;
            if(k>=step) {const auto e=segment_d2(t,k-step,q);if(e<d) {d=e;k-=step;moved=true;continue;}}
            if(k+step<=last) {const auto e=segment_d2(t,k+step,q);if(e<d) {d=e;k+=step;moved=true;}}
        }
    }
    const auto& a=t.p[k];const auto& b=t.p[k+1];
    const double dx=b[0]-a[0],dy=b[1]-a[1],l2=dx*dx+dy*dy;
    const double u=l2>0?std::clamp(((q[0]-a[0])*dx+(q[1]-a[1])*dy)/l2,0.0,1.0):0;
    const double cross=dx*(q[1]-a[1])-dy*(q[0]-a[0]);
    return {t.s[k]+u*(t.s[k+1]-t.s[k]),std::copysign(std::sqrt(d),cross),k};
}

} // namespace junction_geometry::detail

namespace junction_geometry {

std::vector<Band> bands_from_scene(const nlohmann::json& scene,double lane_width,const std::vector<Xy>& around,double near_m) {
    std::vector<Band> out;
    if(!scene.contains("lines")) return out;
    for(const auto& line:scene.at("lines")) {
        const auto kind=line.value("kind",std::string());
        double half=0;
        if(kind=="junction") half=lane_width/2;
        else if(kind=="lane" || kind=="centre") half=lane_width;
        else continue;
        Band band;band.half_width=half;
        bool close=around.empty();
        for(const auto& p:line.at("points")) {
            const Xy q{p.at(0).get<double>(),p.at(1).get<double>()};
            band.points.push_back(q);
            for(size_t i=0;!close && i<around.size();++i) close=std::hypot(q[0]-around[i][0],q[1]-around[i][1])<=near_m;
        }
        if(close && !band.points.empty()) out.push_back(std::move(band));
    }
    return out;
}

} // namespace junction_geometry
