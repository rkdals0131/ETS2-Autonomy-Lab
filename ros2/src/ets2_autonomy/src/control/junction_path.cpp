#include "control/junction_path.hpp"

namespace junction_path::detail {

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

Path build_path(const Track& t,const std::vector<Run>& runs,double H,double D,double from,double to,const Settings& set) {
    Path path;
    std::vector<Ramp> ramps;
    const auto push=[&](double s,const Xy& q,double heading){path.p.push_back(q);path.lane_s.push_back(s);path.heading.push_back(heading);};
    const auto shifted=[&](size_t k) {
        const auto [o,slope]=offset_at(ramps,t.s[k]);
        push(t.s[k],t.normal_point(k,o),t.heading[k]+std::atan2(slope,1-t.curvature[k]*o));
    };
    const auto& r0=runs.front();const auto& rn=runs.back();
    ramps.push_back({r0.a_in-ramp_length(H,set,set.lead_m),r0.a_in,0,-r0.side*H});
    if(D<=0) {
        for(size_t k=0;k+1<runs.size();++k) {
            if(runs[k].side==runs[k+1].side) continue;
            const double mid=(runs[k].b_out+runs[k+1].a_in)/2,len=std::max(std::abs(runs[k+1].a_in-runs[k].b_out),ramp_length(2*H,set,0));
            ramps.push_back({mid-len/2,mid+len/2,-runs[k].side*H,-runs[k+1].side*H});
        }
        ramps.push_back({rn.b_out,rn.b_out+ramp_length(H,set,set.exit_m),-rn.side*H,0});
        for(size_t k=1;k<ramps.size();++k) if(ramps[k].from<ramps[k-1].to) {
            const double d=ramps[k-1].to-ramps[k].from;ramps[k].from+=d;ramps[k].to+=d;
        }
        for(size_t k=t.index(from);k<t.p.size() && t.s[k]<=to;++k) shifted(k);
    } else {
        // Shift up to the onset, straight on for D, the curve moved forward by D, back to the lane.
        const size_t kin=t.index(r0.a_in),kout=t.index(r0.b_out);
        const double hin=t.heading[kin],hout=t.heading[kout];
        const Xy tin{std::cos(hin),std::sin(hin)};
        const double o=-r0.side*H;
        const double e=o+D*(-tin[0]*std::sin(hout)+tin[1]*std::cos(hout)),along=D*(tin[0]*std::cos(hout)+tin[1]*std::sin(hout));
        const double s_exit=t.s[kout]+along;
        ramps.push_back({s_exit,s_exit+ramp_length(e,set,set.exit_m),e,0});
        size_t k=t.index(from);
        for(;k<=kin;++k) shifted(k);
        const Xy start=t.normal_point(kin,o);
        const int steps=std::max(1,int(std::ceil(D/set.step_m)));
        for(int i=1;i<=steps;++i) {const double d=D*i/steps;push(t.s[kin],{start[0]+d*tin[0],start[1]+d*tin[1]},hin);}
        for(k=kin+1;k<=kout;++k) {const auto q=t.normal_point(k,o);push(t.s[k],{q[0]+D*tin[0],q[1]+D*tin[1]},t.heading[k]);}
        for(k=t.index(s_exit);k<t.p.size() && t.s[k]<=s_exit;++k) {}
        for(;k<t.p.size() && t.s[k]<=to;++k) shifted(k);
    }
    path.s_from=ramps.front().from;path.s_to=ramps.back().to;
    path.arc.assign(path.p.size(),0);
    for(size_t i=1;i<path.p.size();++i) path.arc[i]=path.arc[i-1]+std::hypot(path.p[i][0]-path.p[i-1][0],path.p[i][1]-path.p[i-1][1]);
    curvatures(path.heading,path.arc,set.curvature_window_m,path.curvature);
    return path;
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

} // namespace junction_path::detail

namespace junction_path {

Plan plan(const std::vector<Xy>& lane_xy,double lane_width,double s,double s_end,const std::vector<Band>& bands,
                 const Vehicle& v,const Settings& set,const Constraints& constraints) {
    using namespace detail;
    if(!(lane_width>0)) throw std::invalid_argument("junction_path: invalid lane width");
    const Polyline lane(lane_xy);
    Plan out;
    const auto look=sample(lane,s-25,s_end+25,set);
    const auto runs=find_runs(look,s,s_end,set);
    if(runs.empty()) return out;
    out.turn=true;out.turn_s=runs.front().a;out.turn_s_end=runs.back().b;
    out.side=std::max_element(runs.begin(),runs.end(),[](const Run& a,const Run& b){return std::abs(a.deg)<std::abs(b.deg);})->side;
    out.turn_deg=(look.heading[look.index(runs.back().b_out)]-look.heading[look.index(runs.front().a_in)])*180/pi;
    // Candidates and the common stretch they are compared on.
    const double h_max=set.shifts.empty()?0:*std::max_element(set.shifts.begin(),set.shifts.end());
    const bool can_delay=runs.size()==1 && std::abs(out.turn_deg)>=30 && std::abs(out.turn_deg)<=150;
    std::vector<double> delays{0};
    if(can_delay) for(const double d:set.delays) if(d>0) delays.push_back(d);
    std::vector<std::pair<double,double>> grid;
    for(const double d:delays) for(const double h:set.shifts) grid.emplace_back(std::max(0.0,h),d);
    if(grid.empty()) grid.emplace_back(0,0);
    double d_max=0;for(const auto& [h,d]:grid) d_max=std::max(d_max,d);
    const double eval_from=runs.front().a_in-ramp_length(h_max,set,set.lead_m)-2;
    double latest=runs.back().b_out+d_max+ramp_length(h_max+d_max,set,set.exit_m);
    for(size_t k=0;k+1<runs.size();++k) latest+=std::max(0.0,ramp_length(2*h_max,set,0)-std::abs(runs[k+1].a_in-runs[k].b_out));
    const double eval_to=latest+set.settle_m,roll_from=eval_from-set.approach_m;
    out.evaluated_from=eval_from;out.evaluated_to=eval_to;
    const auto track=sample(lane,roll_from-5,eval_to+10,set);
    for(const auto& r:runs) for(auto k=track.index(r.a_in);k<=track.index(r.b_out);++k)
        if(std::abs(track.curvature[k])>1e-9) out.lane_min_radius_m=std::min(out.lane_min_radius_m,1/std::abs(track.curvature[k]));
    std::vector<Path> paths;
    for(const auto& [h,d]:grid) paths.push_back(build_path(track,runs,h,d,roll_from,eval_to+5,set));
    // Region: the caller's bands and the lane's own band over the stretch, indexed around the paths.
    std::vector<Band> all=bands;
    {
        Band own;own.half_width=lane_width/2;
        own.points.push_back(lane.at(roll_from-5));
        for(size_t i=0;i<lane.p.size();++i) if(lane.s[i]>roll_from-5 && lane.s[i]<eval_to+10) own.points.push_back(lane.p[i]);
        own.points.push_back(lane.at(eval_to+10));
        all.push_back(std::move(own));
    }
    Region region(all,set.cap_m,set.seam_m);
    {
        double x0=kInf,y0=kInf,x1=-kInf,y1=-kInf;
        for(const auto& p:paths) for(const auto& q:p.p) {x0=std::min(x0,q[0]);y0=std::min(y0,q[1]);x1=std::max(x1,q[0]);y1=std::max(y1,q[1]);}
        const double pad=std::max(v.front,v.cab_half_width)+2;
        region.index(x0-pad,y0-pad,x1+pad,y1+pad,set.cell_m);
    }
    const double front=v.front;
    const auto tractor=outline(front,-v.cab_rear,v.cab_half_width,set.outline_spacing_m);
    const auto grown=outline(front,-v.cab_rear,v.cab_half_width,set.outline_spacing_m,set.tractor_margin_m);
    const auto trailer=outline(v.trailer_front,-v.trailer_rear,v.trailer_half_width,set.outline_spacing_m);
    // Distances outside the region, so running maxima from 0.
    const auto measure=[&](const std::vector<Xy>& points,double x,double y,double ca,double sa,double& max) {
        for(const auto& q:points) max=std::max(max,region.distance(x+ca*q[0]-sa*q[1],y+sa*q[0]+ca*q[1],max));
    };
    // Standing vehicles near the paths, as oriented boxes (centre, unit heading, half length and width).
    struct Box {uint64_t id;double cx,cy,ux,uy,hl,hw;};
    std::vector<Box> boxes;
    {
        double x0=kInf,y0=kInf,x1=-kInf,y1=-kInf;
        for(const auto& p:paths) for(const auto& q:p.p) {x0=std::min(x0,q[0]);y0=std::min(y0,q[1]);x1=std::max(x1,q[0]);y1=std::max(y1,q[1]);}
        const double pad=v.trailer_rear+v.hitch+5;
        for(const auto& o:constraints.obstacles) {
            const double r=std::hypot(o.length,o.width)/2;
            if(o.x+r<x0-pad || o.x-r>x1+pad || o.y+r<y0-pad || o.y-r>y1+pad) continue;
            boxes.push_back({o.id,o.x,o.y,std::cos(o.yaw),std::sin(o.yaw),o.length/2,o.width/2});
        }
    }
    const auto overlaps=[](const Box& a,const Box& b) {
        const double dx=b.cx-a.cx,dy=b.cy-a.cy;
        const std::array<std::array<double,2>,4> axes{{{a.ux,a.uy},{-a.uy,a.ux},{b.ux,b.uy},{-b.uy,b.ux}}};
        for(const auto& n:axes) {
            const double ra=a.hl*std::abs(a.ux*n[0]+a.uy*n[1])+a.hw*std::abs(-a.uy*n[0]+a.ux*n[1]);
            const double rb=b.hl*std::abs(b.ux*n[0]+b.uy*n[1])+b.hw*std::abs(-b.uy*n[0]+b.ux*n[1]);
            if(std::abs(dx*n[0]+dy*n[1])>ra+rb) return false;
        }
        return true;
    };
    const bool wait_in=std::isfinite(constraints.wait_s) && constraints.wait_s>=eval_from && constraints.wait_s<=eval_to;
    for(size_t c=0;c<grid.size();++c) {
        const auto& path=paths[c];
        Candidate cand;cand.shift_m=grid[c].first;cand.delay_m=grid[c].second;cand.s_from=path.s_from;cand.s_to=path.s_to;
        double grown_max=0,trailer_max=0;bool waited=false;
        roll(path,v,set,eval_from,eval_to,[&](size_t i,double x,double y,double ca,double sa,double hx,double hy,double cb,double sb) {
            measure(grown,x,y,ca,sa,grown_max);measure(trailer,hx,hy,cb,sb,trailer_max);
            if(!boxes.empty() && !cand.touches) {
                const double tl=(front+v.cab_rear)/2+set.tractor_margin_m,tw=v.cab_half_width+set.tractor_margin_m,tc=(front-v.cab_rear)/2;
                const Box t{0,x+ca*tc,y+sa*tc,ca,sa,tl,tw};
                const double rl=(v.trailer_front+v.trailer_rear)/2,rc=(v.trailer_front-v.trailer_rear)/2;
                const Box r{0,hx+cb*rc,hy+sb*rc,cb,sb,rl,v.trailer_half_width};
                for(const auto& b:boxes) if(overlaps(t,b) || overlaps(r,b)) {cand.touches=b.id;cand.touch_s=path.lane_s[i];break;}
            }
            if(wait_in && !waited && path.lane_s[i]>=constraints.wait_s) {
                waited=true;
                const auto excess=[&](const Xy& q,double behind) {
                    const auto hit=project(track,q,{track.index(path.lane_s[i]-behind)});
                    cand.wait_out_m=std::max(cand.wait_out_m,std::abs(hit.offset)-lane_width/2);
                };
                for(const auto& q:tractor) excess({x+ca*q[0]-sa*q[1],y+sa*q[0]+ca*q[1]},-q[0]);
                for(const auto& q:trailer) excess({hx+cb*q[0]-sb*q[1],hy+sb*q[0]+cb*q[1]},v.hitch-q[0]);
            }
        });
        cand.tractor_out_m=grown_max;cand.trailer_out_m=trailer_max;
        cand.tractor_inside=grown_max<=0;
        double last=kInf;
        for(size_t i=0;i<path.p.size();++i) {
            if(path.lane_s[i]<eval_from || path.lane_s[i]>eval_to) continue;
            const double k=path.curvature[i],wheel=std::atan(v.wheelbase*k);
            if(std::isfinite(last)) cand.steering_rad+=std::abs(wheel-last);
            last=wheel;
            if(std::abs(k)>1e-9 && path.lane_s[i]>=path.s_from && path.lane_s[i]<=path.s_to) cand.min_radius_m=std::min(cand.min_radius_m,1/std::abs(k));
        }
        out.candidates.push_back(cand);
    }
    // Choice: valid tractors, least trailer excursion, then least steering; else least tractor excursion.
    const auto& cs=out.candidates;
    const auto pick=[&](auto&& eligible,auto&& primary) {
        double best=kInf;
        for(const auto& c:cs) if(eligible(c)) best=std::min(best,primary(c));
        size_t chosen=cs.size();
        for(size_t i=0;i<cs.size();++i) {
            if(!eligible(cs[i]) || primary(cs[i])>best+set.tie_m) continue;
            if(chosen==cs.size() || cs[i].steering_rad<cs[chosen].steering_rad-1e-12) chosen=i;
        }
        return chosen;
    };
    // Stage 1 first (without constraints and min_radius_m every candidate stays): no standing
    // vehicle touched (none such: all, blocked), then the radius (none: the largest radius), then the wait.
    std::vector<char> ok(cs.size(),1);
    const auto any_ok=[&](auto&& f) {for(size_t i=0;i<cs.size();++i) if(ok[i] && f(cs[i])) return true;return false;};
    const auto keep=[&](auto&& f) {for(size_t i=0;i<cs.size();++i) ok[i]=ok[i] && f(cs[i]);};
    if(!boxes.empty()) {
        if(any_ok([](const Candidate& c){return !c.touches;})) keep([](const Candidate& c){return !c.touches;});
        else out.blocked=true;
    }
    if(set.min_radius_m>0) {
        if(any_ok([&](const Candidate& c){return c.min_radius_m>=set.min_radius_m;})) keep([&](const Candidate& c){return c.min_radius_m>=set.min_radius_m;});
        else {
            double r_max=-kInf;for(size_t i=0;i<cs.size();++i) if(ok[i]) r_max=std::max(r_max,cs[i].min_radius_m);
            keep([&](const Candidate& c){return c.min_radius_m>=r_max-1e-9;});
            out.radius_ok=false;
        }
    }
    if(wait_in) {
        double lane_as_is=kInf;
        for(size_t c=0;c<grid.size();++c) if(grid[c].first==0 && grid[c].second==0) lane_as_is=cs[c].wait_out_m;
        const auto waits=[&](const Candidate& c){return c.wait_out_m<=set.own_lane_tolerance_m || c.wait_out_m<=lane_as_is+set.tie_m;};
        if(any_ok(waits)) keep(waits);
        else out.wait_ok=false;
        if(!any_ok([&](const Candidate& c){return c.wait_out_m<=set.own_lane_tolerance_m;})) out.wait_ok=false;
    }
    out.clear=any_ok([](const Candidate& c){return c.tractor_inside;});
    if(out.clear) out.chosen=pick([&](const Candidate& c){return ok[size_t(&c-cs.data())] && c.tractor_inside;},[](const Candidate& c){return c.trailer_out_m;});
    else {
        // Least tractor excursion; within the tie the least trailer excursion (then steering).
        double t_min=kInf;for(size_t i=0;i<cs.size();++i) if(ok[i]) t_min=std::min(t_min,cs[i].tractor_out_m);
        out.chosen=pick([&](const Candidate& c){return ok[size_t(&c-cs.data())] && c.tractor_out_m<=t_min+set.tie_m;},[](const Candidate& c){return c.trailer_out_m;});
    }
    for(size_t i=0;i<cs.size();++i) {
        out.candidates[i].eligible=ok[i];
        out.candidates[i].radius_ok=set.min_radius_m<=0 || cs[i].min_radius_m>=set.min_radius_m;
    }
    // Every candidate's path where it differs from the lane, its tractor without the margin, and where
    // the bodies leave the own band (the caller may choose another candidate: choose()).
    for(size_t c=0;c<grid.size();++c) {
        const auto& path=paths[c];auto& cand=out.candidates[c];
        double body_max=0;
        roll(path,v,set,eval_from,eval_to,[&](size_t,double x,double y,double ca,double sa,double,double,double,double) {measure(tractor,x,y,ca,sa,body_max);});
        cand.tractor_body_out_m=body_max;
        size_t i0=0,i1=path.p.size();
        while(i0<path.p.size() && path.lane_s[i0]<path.s_from) ++i0;
        while(i1>i0 && path.lane_s[i1-1]>path.s_to) --i1;
        cand.path.assign(path.p.begin()+std::ptrdiff_t(i0),path.p.begin()+std::ptrdiff_t(i1));
        if(i1>i0) cand.length_delta_m=path.arc[i1-1]-path.arc[i0]-(path.lane_s[i1-1]-path.lane_s[i0]);
    }
    const double half=lane_width/2,bin=.5,bins_from=eval_from-25;
    Settings own_set=set;own_set.body_every_m=set.own_lane_every_m;
    Settings coarse_set=set;coarse_set.body_every_m=2*set.own_lane_every_m;
    const auto own=[&](const Path& p,OwnLaneExcess& excess,std::vector<OwnLaneSpan>* spans,const Settings& stations) {
        const size_t nb=size_t(std::ceil((eval_to+15-bins_from)/bin))+1;
        struct Bin {double excess=-kInf;bool tractor=false,trailer=false;};
        std::vector<Bin> left(nb),right(nb);
        std::vector<size_t> hint_t(tractor.size(),SIZE_MAX),hint_r(trailer.size(),SIZE_MAX);
        roll(p,v,stations,eval_from,eval_to,[&](size_t i,double x,double y,double ca,double sa,double hx,double hy,double cb,double sb) {
            // Seeds: where the point was, and the lane where the point would be on a straight lane.
            const auto add=[&](const Xy& q,double behind,size_t& hint,bool is_trailer) {
                const auto seed=track.index(p.lane_s[i]-behind);
                const auto hit=project(track,q,{hint==SIZE_MAX?seed:hint,seed});hint=hit.k;
                const double e=std::abs(hit.offset)-half;
                auto& slot=hit.offset>=0?(is_trailer?excess.trailer_left:excess.tractor_left):(is_trailer?excess.trailer_right:excess.tractor_right);
                slot=std::max(slot,e);
                if(e<=set.own_lane_tolerance_m) return;
                const auto b=size_t(std::clamp((hit.s-bins_from)/bin,0.0,double(nb-1)));
                auto& cell=(hit.offset>=0?left:right)[b];
                cell.excess=std::max(cell.excess,e);(is_trailer?cell.trailer:cell.tractor)=true;
            };
            for(size_t k=0;k<tractor.size();++k) add({x+ca*tractor[k][0]-sa*tractor[k][1],y+sa*tractor[k][0]+ca*tractor[k][1]},-tractor[k][0],hint_t[k],false);
            for(size_t k=0;k<trailer.size();++k) add({hx+cb*trailer[k][0]-sb*trailer[k][1],hy+sb*trailer[k][0]+cb*trailer[k][1]},v.hitch-trailer[k][0],hint_r[k],true);
        });
        if(!spans) return;
        // Bins out of the band closer than span_gap_m (the outlines are checked every own_lane_every_m) join.
        const auto gap=size_t(std::ceil(set.span_gap_m/bin));
        for(const int side:{1,-1}) {
            const auto& bins=side>0?left:right;
            for(size_t b=0;b<nb;) {
                if(!std::isfinite(bins[b].excess)) {++b;continue;}
                OwnLaneSpan span;span.side=side;span.s=bins_from+double(b)*bin;
                size_t e=b;
                for(size_t k=b;k<nb && k<=e+gap;++k) {
                    if(!std::isfinite(bins[k].excess)) continue;
                    e=k;span.excess_m=std::max(span.excess_m,bins[k].excess);span.tractor|=bins[k].tractor;span.trailer|=bins[k].trailer;
                }
                span.s_end=bins_from+double(e+1)*bin;
                spans->push_back(span);
                b=e+1;
            }
        }
        std::sort(spans->begin(),spans->end(),[](const OwnLaneSpan& a,const OwnLaneSpan& b){return a.s<b.s;});
    };
    // The chosen and the lane as is at own_lane_every_m, the other candidates without a delay at twice
    // that (their excess on an arc is the same at every station), delayed ones only when chosen.
    const size_t lane_index=out.lane_as_is();
    for(size_t c=0;c<grid.size();++c) {
        const bool full=c==out.chosen || c==lane_index;
        if(!full && grid[c].second>0) continue;
        own(paths[c],out.candidates[c].own,&out.candidates[c].outside,full?own_set:coarse_set);
    }
    out.baseline_own_lane=out.candidates[lane_index].own;
    choose(out,out.chosen);
    return out;
}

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

} // namespace junction_path
