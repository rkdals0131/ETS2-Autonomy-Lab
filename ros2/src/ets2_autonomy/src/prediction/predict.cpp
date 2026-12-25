#include "prediction/predict.hpp"
#include <functional>

namespace prediction::detail {

void onward(Route& r,double yaw,const std::vector<Xy>* road,double heading_deg,double reach_m) {
    const Xy from=r.p.back();
    if(road && road->size()>=2) {
        const auto& w=*road;
        double best=INFINITY,side=0;std::size_t seg=0;bool inside=false;
        for(std::size_t i=0;i+1<w.size();++i) {
            const double dx=w[i+1][0]-w[i][0],dy=w[i+1][1]-w[i][1],l2=dx*dx+dy*dy,ex=from[0]-w[i][0],ey=from[1]-w[i][1];
            if(!(l2>0)) continue;
            const double u=(ex*dx+ey*dy)/l2,t=std::clamp(u,0.0,1.0),fx=ex-t*dx,fy=ey-t*dy,d2=fx*fx+fy*fy;
            if(d2>=best) continue;
            best=d2;seg=i;side=(ey*dx-ex*dy)/std::sqrt(l2);
            inside=(i>0 || u>=0) && (i+2<w.size() || u<=1);
        }
        const auto dir=[&](std::size_t i){return std::atan2(w[i+1][1]-w[i][1],w[i+1][0]-w[i][0]);};
        const auto unit=[](double x,double y) {const double l=std::sqrt(x*x+y*y);return l>0?Xy{x/l,y/l}:Xy{0,0};};
        const auto way=[&](std::size_t i){return unit(w[i+1][0]-w[i][0],w[i+1][1]-w[i][1]);};
        const double along=inside?std::cos(dir(seg)-yaw):0,limit=std::cos(heading_deg*std::numbers::pi/180);
        if(std::abs(along)>=limit) {
            const int step=along>0?1:-1;
            for(std::ptrdiff_t i=std::ptrdiff_t(seg)+(step>0?1:0);i>=0 && i<std::ptrdiff_t(w.size()) && r.s.back()<reach_m;i+=step) {
                const auto k=std::size_t(i);
                const auto a=way(k?k-1:0),b=way(std::min(k,w.size()-2)),h=unit(a[0]+b[0],a[1]+b[1]);
                const Xy q{w[k][0]-h[1]*side,w[k][1]+h[0]*side};
                // Inside a bend tighter than the distance to the side the points would run backwards.
                if(step*((q[0]-r.p.back()[0])*h[0]+(q[1]-r.p.back()[1])*h[1])>0) r.add(q);
            }
            if(r.p.size()>1 && r.s.back()>=reach_m) return;
            const double h=dir(step>0?w.size()-2:0);
            yaw=step>0?h:h+std::numbers::pi;
        }
    }
    r.add({r.p.back()[0]+std::cos(yaw)*1000,r.p.back()[1]+std::sin(yaw)*1000});
}

std::vector<std::pair<Route,int>> branches(const Actor& a,const std::vector<std::vector<Xy>>& lines,const PredictSettings& s,const std::vector<Xy>* road) {
    std::vector<std::pair<Route,int>> out;
    const double cos_max=std::cos(s.line_heading_deg*std::numbers::pi/180);
    const double c=std::cos(a.yaw),sn=std::sin(a.yaw);
    for(std::size_t li=0;li<lines.size() && int(out.size())<s.max_branches;++li) {
        const auto& l=lines[li];
        if(l.size()<2) continue;
        // On it: the nearest point within line_match_m, the heading there within the angle.
        double best=INFINITY;std::size_t seg=0;double u=0;
        for(std::size_t i=0;i+1<l.size();++i) {
            const double dx=l[i+1][0]-l[i][0],dy=l[i+1][1]-l[i][1],l2=dx*dx+dy*dy;
            const double t=l2>0?std::clamp(((a.x-l[i][0])*dx+(a.y-l[i][1])*dy)/l2,0.0,1.0):0;
            const double d=std::hypot(a.x-l[i][0]-t*dx,a.y-l[i][1]-t*dy);
            if(d<best) {best=d;seg=i;u=t;}
        }
        const auto dir=[&](std::size_t i){return std::atan2(l[i+1][1]-l[i][1],l[i+1][0]-l[i][0]);};
        const bool at_start=seg==0 && u<=0,at_end=seg+2==l.size() && u>=1;
        if(best<=s.line_match_m && !at_start && !at_end && std::cos(dir(seg)-a.yaw)>=cos_max) {
            Route r;r.add({a.x,a.y});
            for(std::size_t i=seg+1;i<l.size();++i) r.add(l[i]);
            onward(r,dir(l.size()-2),road,s.line_heading_deg,reach_m(a,s));
            out.emplace_back(std::move(r),int(li));
            continue;
        }
        // Heading into it: its start ahead along the heading line.
        const double ex=l[0][0]-a.x,ey=l[0][1]-a.y,ahead=ex*c+ey*sn,lateral=std::abs(-ex*sn+ey*c);
        if(ahead>=0 && ahead<=s.line_ahead_m && lateral<=s.line_match_m && std::cos(dir(0)-a.yaw)>=cos_max) {
            Route r;r.add({a.x,a.y});
            for(const auto& q:l) r.add(q);
            onward(r,dir(l.size()-2),road,s.line_heading_deg,reach_m(a,s));
            out.emplace_back(std::move(r),int(li));
        }
    }
    return out;
}

std::pair<Route,int> plan_route(const Actor& a,const std::vector<PlannedPart>& plan,const std::vector<std::vector<Xy>>& lines,
                                const std::vector<LineTag>& tags,const PredictSettings& s,const std::vector<Xy>* road) {
    const std::size_t n=std::min(lines.size(),tags.size());
    const auto usable=[&](std::size_t i) {return i<n && lines[i].size()>=2;};
    const auto joined=[&](int i,int j) {return lines[std::size_t(i)].back()==lines[std::size_t(j)].front();};
    // The named curves found in the scene, in plan order, each with the plan's length of the segments since the last found.
    struct Step {int line=-1;double gap=0;};
    std::vector<Step> named;double gap=0;
    for(const auto& part:plan) {
        bool found=false;
        if(part.prefab) for(const int curve:part.curves) {
            for(std::size_t i=0;i<n;++i) if(usable(i) && tags[i].prefab==part.prefab && tags[i].curve==curve) {
                if(named.empty() || named.back().line!=int(i)) named.push_back({int(i),gap});
                gap=0;found=true;break;
            }
        }
        if(!found && std::isfinite(part.length)) gap+=part.length;
    }
    // The chain of a prefab's lines between two of its named curves that do not join.
    std::vector<Step> chain;
    for(const auto& step:named) {
        if(!chain.empty() && !joined(chain.back().line,step.line) && tags[std::size_t(chain.back().line)].prefab==tags[std::size_t(step.line)].prefab) {
            const int from=chain.back().line;const std::uint64_t prefab=tags[std::size_t(from)].prefab;
            std::map<int,int> prev{{from,-1}};std::vector<int> queue{from};bool reached=false;
            for(std::size_t h=0;h<queue.size() && !reached;++h) for(std::size_t i=0;i<n;++i) {
                if(!usable(i) || tags[i].prefab!=prefab || prev.count(int(i)) || !joined(queue[h],int(i))) continue;
                prev[int(i)]=queue[h];
                if(int(i)==step.line) {reached=true;break;}
                queue.push_back(int(i));
            }
            if(reached) {
                std::vector<int> between;
                for(int i=prev[step.line];i!=from;i=prev[i]) between.push_back(i);
                for(auto it=between.rbegin();it!=between.rend();++it) chain.push_back({*it,0});
                chain.push_back({step.line,0});
                continue;
            }
        }
        chain.push_back(step);
    }
    // Where the vehicle is on it (branches' rule), else the first line whose start is ahead of it.
    const double cos_max=std::cos(s.line_heading_deg*std::numbers::pi/180),c=std::cos(a.yaw),sn=std::sin(a.yaw);
    std::size_t start=chain.size(),seg=0;bool on=false;
    for(std::size_t k=0;k<chain.size() && !on;++k) {
        const auto& l=lines[std::size_t(chain[k].line)];
        double best=INFINITY;std::size_t at=0;double u=0;
        for(std::size_t i=0;i+1<l.size();++i) {
            const double dx=l[i+1][0]-l[i][0],dy=l[i+1][1]-l[i][1],l2=dx*dx+dy*dy;
            const double t=l2>0?std::clamp(((a.x-l[i][0])*dx+(a.y-l[i][1])*dy)/l2,0.0,1.0):0;
            const double d=std::hypot(a.x-l[i][0]-t*dx,a.y-l[i][1]-t*dy);
            if(d<best) {best=d;at=i;u=t;}
        }
        const bool at_start=at==0 && u<=0,at_end=at+2==l.size() && u>=1;
        const double heading=std::atan2(l[at+1][1]-l[at][1],l[at+1][0]-l[at][0]);
        if(best<=s.line_match_m && !at_start && !at_end && std::cos(heading-a.yaw)>=cos_max) {start=k;seg=at;on=true;}
    }
    for(std::size_t k=0;k<chain.size() && !on && start==chain.size();++k) {
        const auto& q=lines[std::size_t(chain[k].line)].front();
        const double ex=q[0]-a.x,ey=q[1]-a.y,ahead=ex*c+ey*sn,lateral=std::abs(-ex*sn+ey*c),d=std::hypot(ex,ey);
        if(ahead>=0 && (lateral<=s.line_match_m || ahead>=d*cos_max)) start=k;
    }
    if(start==chain.size()) return {Route{},-1};
    Route r;r.add({a.x,a.y});
    for(std::size_t k=start;k<chain.size();++k) {
        const auto& l=lines[std::size_t(chain[k].line)];
        std::size_t i=0;
        if(k==start && on) i=seg+1;
        else if(k>start && !joined(chain[k-1].line,chain[k].line)) {r.add(l[0],chain[k].gap);i=1;}
        for(;i<l.size();++i) r.add(l[i]);
    }
    const auto& last=lines[std::size_t(chain.back().line)];
    onward(r,std::atan2(last.back()[1]-last[last.size()-2][1],last.back()[0]-last[last.size()-2][0]),road,s.line_heading_deg,reach_m(a,s));
    return {std::move(r),chain[start].line};
}

} // namespace prediction::detail

namespace prediction {

Prediction predict(const std::vector<Actor>& actors,const PredictContext& c,const PredictSettings& s) {
    Prediction out;
    out.stamp_s=c.stamp_s;out.dt_s=s.dt_s>0?s.dt_s:.25;out.horizon_s=std::max(0.0,s.horizon_s);out.predictor=s.predictor;
    out.grow_along_m=s.grow_along_m;out.grow_side_m=s.grow_side_m;
    out.actors=actors;
    const int steps=int(std::floor(out.horizon_s/out.dt_s+1e-9));
    // The zone's circle.
    double zx=0,zy=0,zr=-1;
    if(c.zone && !c.zone->empty()) {
        double x0=INFINITY,y0=INFINITY,x1=-INFINITY,y1=-INFINITY;
        for(const auto& q:*c.zone) {x0=std::min(x0,q[0]);y0=std::min(y0,q[1]);x1=std::max(x1,q[0]);y1=std::max(y1,q[1]);}
        zx=(x0+x1)/2;zy=(y0+y1)/2;zr=std::hypot(x1-x0,y1-y0)/2;
    }
    const auto zone_distance=[&](const Actor& a) {
        double d=INFINITY;
        if(c.zone) for(const auto& q:*c.zone) d=std::min(d,std::hypot(q[0]-a.x,q[1]-a.y));
        return d;
    };
    const auto launch_s=[&](double t) {
        const double a=s.launch_mps2,vmax=s.launch_max_mps,tv=vmax/a;
        return t<=tv?.5*a*t*t:.5*a*tv*tv+vmax*(t-tv);
    };
    const auto front_of=[](const Actor& a) {return a.front?a.front:a.id;};
    const auto speed_of=[](const Actor& a) {return std::isfinite(a.speed)?std::max(0.0,a.speed):0.0;};
    const auto boxes=[&](const detail::Route& r,auto&& distance,const std::vector<double>* limit=nullptr,double room=0) {
        std::vector<BoxAt> b;b.reserve(std::size_t(steps)+1);
        double prior=0;
        for(int k=0;k<=steps;++k) {
            const double t=k*out.dt_s,free=distance(t);
            const double along=limit?std::min(free,room+(*limit)[std::size_t(k)]):free;
            const auto q=r.at(along);
            b.push_back({float(t),float(q[0]),float(q[1]),float(q[2]),k?std::max(0.,(along-prior)/out.dt_s):NAN});
            prior=along;
        }
        return b;
    };
    const auto unmapped=[&](const Actor& a) {detail::Route r;r.add({a.x,a.y});detail::onward(r,a.yaw,c.road,s.line_heading_deg,detail::reach_m(a,s));return r;};
    const auto launches=[&](const Actor& a) {
        return a.kind!=ParkedKind && !(a.stopped_s>s.launch_until_s) && (zr<0 || zone_distance(a)-a.length/2<=s.waiting_m);
    };
    // The room to the vehicle ahead on a path, bumper to bumper, and that vehicle.
    struct Ahead {const Actor* actor=nullptr;double room=INFINITY;};
    const double same_way=std::cos(s.line_heading_deg*std::numbers::pi/180);
    const auto ahead_on=[&](const Actor& a,const detail::Route& route) {
        Ahead out;
        for(const auto& b:actors) {
            if(b.id==a.id || front_of(b)==front_of(a) || b.kind==ParkedKind || std::abs(b.z-a.z)>4) continue;
            const auto q=route.nearest(b.x,b.y,std::max(a.width,b.width));
            const double room=q.s-(a.length+b.length)/2;
            if(q.s<=0 || !std::isfinite(q.d) || std::cos(b.yaw-q.yaw)<same_way || room>=out.room) continue;
            out={&b,std::max(0.0,room)};
        }
        return out;
    };
    // How far each vehicle gets by box k at most, along its way behind the ones ahead of it.
    std::map<std::uint64_t,std::vector<double>> farthest;
    const std::function<const std::vector<double>&(const Actor&)> reach_of=[&](const Actor& a) -> const std::vector<double>& {
        if(const auto it=farthest.find(a.id);it!=farthest.end()) return it->second;
        auto& own=farthest[a.id];   // entered first: a ring of vehicles ends here
        own.assign(std::size_t(steps)+1,INFINITY);
        if(const Actor* front=a.id==front_of(a)?nullptr:out.actor(front_of(a))) return own=reach_of(*front);
        const double v=speed_of(a);
        std::vector<double> free(own.size());
        for(int k=0;k<=steps;++k) {const double t=k*out.dt_s;free[std::size_t(k)]=v>=s.stopped_mps?v*t:launches(a)?launch_s(t):0;}
        const auto ahead=ahead_on(a,unmapped(a));
        if(ahead.actor) {
            const auto& limit=reach_of(*ahead.actor);
            for(std::size_t k=0;k<free.size();++k) free[k]=std::min(free[k],ahead.room+limit[k]);
        }
        return farthest[a.id]=std::move(free);
    };
    char why[112];
    for(const auto& a:actors) {
        // Another level.
        if(std::isfinite(a.z) && std::isfinite(a.height) && std::isfinite(c.ego_z)) {
            const double ahead=std::isfinite(c.ego_x) && std::isfinite(c.ego_yaw)?(a.x-c.ego_x)*std::cos(c.ego_yaw)+(a.y-c.ego_y)*std::sin(c.ego_yaw):0.0;
            if(std::abs(a.z-a.height/2-(c.ego_z+std::tan(std::isfinite(c.grade)?c.grade:0.0)*ahead))>4) continue;
        }
        const double speed=speed_of(a);
        const bool stopped=speed<s.stopped_mps;
        const bool parked=a.kind==ParkedKind;
        // Queued behind another standing vehicle (not of its own combination): no launch.
        const auto held=[&] {
            if(!(s.held_gap_m>0)) return false;
            const double c0=std::cos(a.yaw),s0=std::sin(a.yaw);
            for(const auto& b:actors) {
                if(b.id==a.id || b.front==a.id || (a.front && b.id==a.front) || (std::isfinite(b.speed) && b.speed>=s.stopped_mps)) continue;
                const double dx=b.x-a.x,dy=b.y-a.y,ahead=dx*c0+dy*s0,side=std::abs(-dx*s0+dy*c0);
                if(ahead>0 && ahead-a.length/2-b.length/2<=s.held_gap_m && side<=std::max(a.width,b.width)) return true;
            }
            return false;
        };
        const bool launch=stopped && launches(a) && !held();
        // Out of reach of the zone within the horizon.
        if(zr>=0) {
            const double reach=stopped?(launch?launch_s(out.horizon_s):0.0):speed*out.horizon_s;
            if(std::hypot(a.x-zx,a.y-zy)-std::hypot(a.length,a.width)/2-s.grow_along_m-reach>zr) continue;
        }
        if(stopped || parked) {
            Hypothesis h{a.id,Source::Standing,"",{}};
            if(parked) h.why="parked";
            else {std::snprintf(why,sizeof why,"standing %.1f s",a.stopped_s);h.why=why;}
            h.boxes=boxes(detail::straight(a.x,a.y,a.yaw),[](double){return 0.0;});
            out.hypotheses.push_back(std::move(h));
            if(!launch) continue;
        }
        const auto distance=[&](double t) {return stopped?launch_s(t):speed*t;};
        constexpr double tau=2.5/std::numbers::ln2;
        const double loss=!stopped && std::isfinite(a.accel) && a.accel<0?-a.accel*tau:0;
        const double stop=loss>speed?-tau*std::log1p(-speed/loss):INFINITY;
        const auto braking=[&](double t) {
            const double u=std::min(t,stop);
            return (speed-loss)*u-loss*tau*std::expm1(-u/tau);
        };
        std::vector<std::pair<detail::Route,int>> paths;
        const bool intent=s.predictor=="intent";
        bool planned=false;
        if(intent && c.lines && c.line_tags && c.planned && a.kind!=TrailerKind) {
            const auto it=c.planned->find(a.front?a.front:a.id);
            if(it!=c.planned->end()) {
                auto route=detail::plan_route(a,it->second,*c.lines,*c.line_tags,s,c.road);
                if(route.second>=0) {paths.push_back(std::move(route));planned=true;}
            }
        }
        if(!planned && (s.predictor=="line" || intent) && c.lines && a.kind!=TrailerKind) paths=detail::branches(a,*c.lines,s,c.road);
        const Source source=planned?Source::Intent:paths.empty()?Source::Velocity:Source::Line;
        if(paths.empty()) paths.emplace_back(unmapped(a),-1);
        for(const auto& [route,line]:paths) {
            const auto ahead=ahead_on(a,route);
            const auto* limit=ahead.actor?&reach_of(*ahead.actor):nullptr;
            const auto add=[&](std::string text,auto&& way) {
                Hypothesis h{a.id,source,std::move(text),{}};
                h.boxes=boxes(route,way,limit,ahead.room);
                out.hypotheses.push_back(std::move(h));
            };
            if(line<0) {
                add(stopped?"launch from standing":"heading",distance);
                if(loss>0) add("easing deceleration",braking);
                continue;
            }
            char tag[48]="";
            if(planned) {const auto& q=(*c.line_tags)[std::size_t(line)];std::snprintf(tag,sizeof tag," (prefab %llx curve %d)",(unsigned long long)q.prefab,q.curve);}
            std::snprintf(why,sizeof why,"%s%sline %d%s",planned?"intent: ":"",stopped?"launch along ":"",line,tag);
            add(why,distance);
            if(loss>0) {std::snprintf(why,sizeof why,"%seasing deceleration along line %d%s",planned?"intent: ":"",line,tag);add(why,braking);}
        }
    }
    return out;
}

} // namespace prediction
