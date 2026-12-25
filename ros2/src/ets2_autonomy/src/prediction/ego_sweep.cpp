#include "prediction/ego_sweep.hpp"

namespace prediction {

SceneSpace scene_space(const nlohmann::json& scene) {
    SceneSpace out;
    if(!scene.is_object() || !scene.contains("lines") || !scene.at("lines").is_array()) return out;
    for(const auto& line:scene.at("lines")) {
        if(!line.is_object() || !line.contains("points") || !line.at("points").is_array()) continue;
        const auto kind=line.value("kind",std::string());
        std::vector<std::vector<Xy>>* to=kind=="centre"?&out.centre:kind=="lane"?&out.lane:kind=="junction"?&out.junction:nullptr;
        if(!to) continue;
        std::vector<Xy> points;
        for(const auto& p:line.at("points")) {
            if(!p.is_array() || p.size()<2 || !p.at(0).is_number() || !p.at(1).is_number()) continue;
            const Xy q{p.at(0).get<double>(),p.at(1).get<double>()};
            if(std::isfinite(q[0]) && std::isfinite(q[1]) && (points.empty() || q!=points.back())) points.push_back(q);
        }
        if(points.size()<2) continue;
        to->push_back(std::move(points));
        if(to==&out.junction) {
            LineTag tag;
            if(line.contains("prefab") && line.at("prefab").is_string()) {
                try {tag.prefab=std::stoull(line.at("prefab").get<std::string>(),nullptr,16);} catch(...) {tag.prefab=0;}
            }
            if(line.contains("curve") && line.at("curve").is_number_integer()) tag.curve=line.at("curve").get<int>();
            out.junction_tags.push_back(tag);
        }
    }
    return out;
}

EgoSweep ego_sweep(const LanePath& lane,const junction_geometry::Vehicle& vehicle,double hitch_now,
                          const SceneSpace* scene,double from_s,double to_s,double step_m,const SweepOptions& options) {
    namespace jd=junction_geometry::detail;
    const double own_width=lane.width;
    EgoSweep out;
    out.path_id=std::uint64_t(lane.path_id);out.revision=lane.revision;
    out.step_m=step_m>0?step_m:.5;out.tractor_margin_m=options.tractor_margin_m;
    out.front_m=std::isfinite(options.front_m)?options.front_m:vehicle.front;
    out.rear_m=options.trailer?vehicle.hitch+vehicle.trailer_rear:vehicle.cab_rear;
    out.own_half_m=own_width/2;
    if(lane.points.size()<2 || !(own_width>0) || !std::isfinite(from_s) || !std::isfinite(to_s) || to_s<=from_s) return out;
    const auto provider=[&](double s) {return lane.start_s+s;};
    const auto& set=options.path;
    // The followed path from from_s: points every 0.25 m of lane.
    std::vector<Xy> xy;std::vector<double> arc;
    const double h=.25,pre=set.fit_half_m+set.curvature_window_m;
    const double roll_s=std::isfinite(options.roll_from_s)?std::min(from_s,options.roll_from_s):from_s;
    // LanePath::at continues past the end; before the start straight back along the first segment.
    const auto& p0=lane.points[0];const auto& p1=lane.points[1];
    const double l01=std::max(1e-9,p1.s-p0.s),ux=(p1.x-p0.x)/l01,uy=(p1.y-p0.y)/l01;
    for(double s=roll_s-pre;s<=to_s+pre+1e-9;s+=h) {
        if(s<0) xy.push_back({p0.x+ux*s,p0.y+uy*s});
        else if(options.offset) {
            const auto q=lane.local(s);const double o=options.offset(s);
            xy.push_back({q.x-std::sin(q.heading)*o,q.y+std::cos(q.heading)*o});
        } else {const auto p=lane.at(s);xy.push_back({p.x,p.y});}
        arc.push_back(s);
    }
    std::vector<double> heading,curvature;
    jd::headings(xy,arc,set.fit_half_m,set.curvature_window_m,heading,curvature);
    jd::Path p;
    for(std::size_t i=0;i<xy.size();++i) {
        if(arc[i]<roll_s-1e-9 || arc[i]>to_s+1e-9) continue;
        p.p.push_back(xy[i]);p.lane_s.push_back(arc[i]);p.heading.push_back(heading[i]);p.curvature.push_back(curvature[i]);
        p.arc.push_back(p.arc.empty()?0:p.arc.back()+std::hypot(xy[i][0]-p.p[p.p.size()-2][0],xy[i][1]-p.p[p.p.size()-2][1]));
    }
    if(p.p.size()<2) return out;
    // The own lane's centre from 30 m behind the rig, or own_from_s, to 30 m past the range.
    const double whole=std::min(0.0,from_s-30),own_to=to_s+30;
    // A cut keeps the uncut line's samples (nearest_track's first pass takes every 8th).
    const double pass=8*set.step_m,origin=std::floor(whole/set.step_m)*set.step_m;
    const double own_from=std::max(whole,origin+std::floor((std::min(from_s-out.rear_m-30,options.own_from_s)-origin)/pass)*pass);
    out.own_cut=own_from>whole;
    const auto before=[](double v,const LanePath::Point& q){return v<q.s;};
    const auto first=std::upper_bound(lane.points.begin(),lane.points.end()-1,own_from,before);
    const auto last=std::upper_bound(first,lane.points.end(),own_to+set.step_m,before);
    std::vector<Xy> own_xy;
    const auto begin=first==lane.points.begin()?first:first-1;
    for(auto q=begin;q!=lane.points.end();++q) {
        if(own_xy.empty() || own_xy.back()!=Xy{q->x,q->y}) own_xy.push_back({q->x,q->y});
        if(q==last) break;
    }
    if(own_xy.size()<2) return out;
    const auto track=jd::sample(jd::Polyline(own_xy),own_from,own_to,set,begin->s);
    for(std::size_t k=0;k<track.p.size();k+=2) out.own.push_back({track.p[k][0],track.p[k][1],track.heading[k]});
    out.own_step_m=2*track.h;
    // The scene's lines near the range, in a grid.
    double bx0=INFINITY,by0=INFINITY,bx1=-INFINITY,by1=-INFINITY;
    for(const auto& q:track.p) {bx0=std::min(bx0,q[0]);by0=std::min(by0,q[1]);bx1=std::max(bx1,q[0]);by1=std::max(by1,q[1]);}
    const double pad=20;bx0-=pad;by0-=pad;bx1+=pad;by1+=pad;
    const bool known=scene && scene->known();
    const double aligned_cos=std::cos(SceneSpace::aligned_deg*std::numbers::pi/180);
    std::vector<detail::Seg> segs;
    const auto inside=[&](const Xy& q){return q[0]>=bx0 && q[0]<=bx1 && q[1]>=by0 && q[1]<=by1;};
    const auto nearest_track=[&](const Xy& q) {
        std::size_t best=0;double d=INFINITY;
        for(std::size_t k=0;k<track.p.size();k+=8) {const double e=std::hypot(q[0]-track.p[k][0],q[1]-track.p[k][1]);if(e<d) {d=e;best=k;}}
        return jd::project(track,q,best);
    };
    if(scene) {
        int id=0;
        const auto add=[&](const std::vector<Xy>& line,std::uint8_t kind,double half) {
            for(std::size_t i=1;i<line.size();++i) if(inside(line[i-1]) || inside(line[i]))
                segs.push_back({line[i-1][0],line[i-1][1],line[i][0],line[i][1],kind,half,id});
            ++id;
        };
        for(const auto& l:scene->centre) add(l,detail::CentreLine,0);
        for(const auto& l:scene->lane) add(l,detail::LaneLine,0);
        // The own lane's curves and the branches of its own entry are left out. A curve that comes into the own lane's
        // band from outside it and ends there merges into the own path: a conflict, however many of its points lie in
        // the band. A curve that stays on one side of the band and ends outside it going the own lane's way, or that
        // leads into such a curve, is a lane of the same direction beside the own one; the others cross the own lane.
        enum Kind : std::uint8_t {Own,Crossing,OneSide,Same};
        std::vector<Kind> kinds;
        for(const auto& l:scene->junction) {
            std::size_t inside_count=0,count=0;
            bool own_curve=false,left=false,right=false,aligned_last=false,in_first=false,in_last=false;
            for(std::size_t i=0;i<l.size();++i) {
                if(!inside(l[i])) continue;
                const auto hit=nearest_track(l[i]);
                const double dir=i+1<l.size()?std::atan2(l[i+1][1]-l[i][1],l[i+1][0]-l[i][0]):std::atan2(l[i][1]-l[i-1][1],l[i][0]-l[i-1][0]);
                const bool aligned=std::cos(dir-track.heading[hit.k])>aligned_cos;
                const bool in_band=std::abs(hit.offset)<=own_width/2;
                if(in_band && aligned) ++inside_count;
                if(i==0 && std::abs(hit.offset)<=1 && aligned) own_curve=true;
                if(!in_band) (hit.offset>0?left:right)=true;
                if(!count) in_first=in_band;
                aligned_last=aligned;in_last=in_band;
                ++count;
            }
            if(count && in_first && double(inside_count)>=.6*double(count)) own_curve=true;
            kinds.push_back(own_curve?Own:left && right?Crossing:aligned_last && !in_last?Same:OneSide);
        }
        const auto& lines=scene->junction;
        for(bool more=true;more;) {
            more=false;
            for(std::size_t a=0;a<lines.size();++a) {
                if(kinds[a]!=OneSide) continue;
                for(std::size_t b=0;b<lines.size();++b)
                    if(kinds[b]==Same && std::hypot(lines[a].back()[0]-lines[b].front()[0],lines[a].back()[1]-lines[b].front()[1])<.1) {kinds[a]=Same;more=true;break;}
            }
        }
        for(std::size_t a=0;a<lines.size();++a) {
            if(kinds[a]==Own) {++id;continue;}
            add(lines[a],kinds[a]==Same?detail::BesideCurve:detail::JunctionCurve,scene->junction_half_m);
        }
        for(const auto* side:scene->side_lanes) {
            if(!side || side->points.size()<2) continue;
            std::vector<Xy> line;for(const auto& q:side->points) line.push_back({q.x,q.y});
            add(line,detail::SideLane,side->width/2);
        }
    }
    const detail::LineGrid grid(std::move(segs),bx0,by0,bx1,by1);
    const double reach=scene?std::max(scene->reach_m,scene->junction_half_m):0;
    const auto classify=[&](const Xy& q,std::size_t k) {
        if(!known) return Space::Unknown;
        const Xy c=track.p[k];const double hc=track.heading[k];
        double centre=INFINITY,divider=INFINITY;bool beyond_centre=false,beyond_lane=false,same=false,junction=false,same_curve=false;
        grid.around(q[0],q[1],reach,[&](const detail::Seg& g) {
            double side_q=0;const double d=detail::seg_distance(g,q[0],q[1],&side_q);
            if(g.kind==detail::SideLane) {same|=d<=g.half;return;}
            if(g.kind==detail::JunctionCurve) {junction|=d<=g.half;return;}
            if(g.kind==detail::BesideCurve) {same_curve|=d<=g.half;return;}
            if(d>scene->reach_m) return;
            const double dir=std::atan2(g.by-g.ay,g.bx-g.ax);
            if(std::abs(std::cos(dir-hc))<.7) return;              // a line across the own lane says nothing
            double side_c=0;detail::seg_distance(g,c[0],c[1],&side_c);
            const bool beyond=side_q*side_c<0;
            if(g.kind==detail::CentreLine && d<centre) {centre=d;beyond_centre=beyond;}
            if(g.kind==detail::LaneLine && d<divider) {divider=d;beyond_lane=beyond;}
        });
        if(beyond_centre) return Space::Oncoming;
        if(same || beyond_lane) return Space::SameWay;
        if(junction) return Space::Junction;
        if(same_curve) return Space::SameWay;
        return Space::OffRoad;
    };
    // Rolled.
    const double front=vehicle.front,rear=-vehicle.cab_rear;
    const auto tractor_points=jd::outline(front,rear,vehicle.cab_half_width,set.outline_spacing_m);
    const auto trailer_points=jd::outline(vehicle.trailer_front,-vehicle.trailer_rear,vehicle.trailer_half_width,set.outline_spacing_m);
    std::vector<std::size_t> hint_t(tractor_points.size(),SIZE_MAX),hint_r(trailer_points.size(),SIZE_MAX);
    auto roll_set=set;roll_set.body_every_m=out.step_m;
    const double half=own_width/2;
    std::vector<bool> waits;       // per station: a place to wait before
    const auto world=[](double x,double y,double ca,double sa,const Xy& b){return Xy{x+ca*b[0]-sa*b[1],y+sa*b[0]+ca*b[1]};};
    jd::roll(p,vehicle,roll_set,from_s,to_s,[&](std::size_t i,double x,double y,double ca,double sa,double hx,double hy,double cb,double sb) {
        Station st;
        st.s=p.lane_s[i];st.path_s=provider(st.s);st.x=x;st.y=y;st.yaw=std::atan2(sa,ca);
        const double hw=vehicle.cab_half_width,tw=vehicle.trailer_half_width;
        st.tractor={world(x,y,ca,sa,{front,hw}),world(x,y,ca,sa,{front,-hw}),world(x,y,ca,sa,{rear,-hw}),world(x,y,ca,sa,{rear,hw})};
        if(options.trailer) {
            st.hitch=std::remainder(st.yaw-std::atan2(sb,cb),2*std::numbers::pi);
            const double tf=vehicle.trailer_front,tr=-vehicle.trailer_rear;
            st.trailer={world(hx,hy,cb,sb,{tf,tw}),world(hx,hy,cb,sb,{tf,-tw}),world(hx,hy,cb,sb,{tr,-tw}),world(hx,hy,cb,sb,{tr,tw})};
        } else for(auto& c:st.trailer) c={NAN,NAN};
        double counted=-INFINITY;Space counted_space=Space::Own;int counted_side=0;
        double worst=-INFINITY;int worst_side=0;
        const auto add=[&](const Xy& q,double behind,std::size_t& hint) {
            const auto seed=track.index(st.s-behind);
            const auto hit=jd::project(track,q,{hint==SIZE_MAX?seed:hint,seed});hint=hit.k;
            const double e=std::abs(hit.offset)-half;
            const int side=hit.offset>=0?1:-1;
            if(e>worst) {worst=e;worst_side=side;}
            if(e<=options.tolerance_m) return;
            const auto space=classify(q,hit.k);   // OffRoad, or someone else's
            if(others(space) && e>counted) {counted=e;counted_space=space;counted_side=side;}
        };
        for(std::size_t k=0;k<tractor_points.size();++k) add(world(x,y,ca,sa,tractor_points[k]),-tractor_points[k][0],hint_t[k]);
        if(options.trailer) for(std::size_t k=0;k<trailer_points.size();++k) add(world(hx,hy,cb,sb,trailer_points[k]),vehicle.hitch-trailer_points[k][0],hint_r[k]);
        st.out_m=float(worst);
        if(std::isfinite(counted)) {st.space=counted_space;st.side=std::int8_t(counted_side);}
        else if(worst>options.tolerance_m) {st.space=Space::OffRoad;st.side=std::int8_t(worst_side);}
        else {st.space=Space::Own;st.side=0;}
        bool yields=false;
        if(!others(st.space)) for(const auto& z:options.zones) if(st.s+out.front_m>z.from && st.s-out.rear_m<z.to) {st.zone=true;yields|=z.waits;}
        if(st.zone) st.space=Space::Junction;
        waits.push_back(others(st.space) && (!st.zone || yields));
        out.own_hint.push_back(std::uint32_t(jd::project(track,{x,y},track.index(st.s)).k/2));
        out.stations.push_back(st);
        if(std::isfinite(counted)) out.max_out_m=std::max(out.max_out_m,float(counted));
    },options.trailer?hitch_now:0.0);
    for(std::size_t i=0;i<out.stations.size();++i) {
        const auto& st=out.stations[i];
        if(!std::isfinite(out.leave_s)) {
            if(waits[i]) {out.leave_s=st.s;out.leave_space=st.space;}
            continue;
        }
        if(st.out_m<=options.tolerance_m && !st.zone) {out.back_s=st.s;break;}
    }
    if(std::isfinite(out.leave_s)) {
        out.wait_s=out.leave_s-options.wait_back_m;
        out.wait_line_s=provider(out.wait_s+out.front_m+options.stop_margin_m);
    }
    return out;
}

std::optional<Touch> first_touch(const EgoSweep& sweep,const std::vector<control::StandingVehicle>& vehicles,double margin_m) {
    const auto apart=[](const std::array<Xy,4>& a,const std::array<Xy,4>& b) {
        for(const auto* box:{&a,&b}) for(const int i:{0,1}) {
            const Xy n{(*box)[size_t(i+1)][0]-(*box)[size_t(i)][0],(*box)[size_t(i+1)][1]-(*box)[size_t(i)][1]};
            const auto range=[&](const std::array<Xy,4>& q) {
                double lo=INFINITY,hi=-INFINITY;
                for(const auto& p:q) {const double d=p[0]*n[0]+p[1]*n[1];lo=std::min(lo,d);hi=std::max(hi,d);}
                return std::pair(lo,hi);
            };
            const auto [a0,a1]=range(a);const auto [b0,b1]=range(b);
            if(a1<b0 || b1<a0) return true;
        }
        return false;
    };
    std::vector<std::array<Xy,4>> boxes;
    for(const auto& v:vehicles) {
        const double c=std::cos(v.yaw),s=std::sin(v.yaw),l=v.length/2+margin_m,w=v.width/2+margin_m;
        const auto corner=[&](double x,double y) {return Xy{v.x+c*x-s*y,v.y+s*x+c*y};};
        boxes.push_back({corner(l,w),corner(l,-w),corner(-l,-w),corner(-l,w)});
    }
    for(const auto& st:sweep.stations) if(others(st.space)) for(size_t i=0;i<boxes.size();++i)
        if(!apart(st.tractor,boxes[i]) || (std::isfinite(st.trailer[0][0]) && !apart(st.trailer,boxes[i]))) return Touch{vehicles[i].id,st.s};
    return std::nullopt;
}

} // namespace prediction
