#include "planning/yard_guard.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace planning {

YardSweep::YardSweep(const control::Trajectory& t,const control::RigModel& m,double cell_m,double margin_m):points_(t.points.size()),cell_(cell_m) {
    if(!points_) return;
    double lo_x=std::numeric_limits<double>::infinity(),hi_x=-lo_x,lo_y=lo_x,hi_y=-lo_x;
    const std::size_t n=(points_-1+kStride-1)/kStride+1;
    samples_.resize(n);
    for(std::size_t k=0;k<n;++k) {
        const auto& p=t.points[point(k)];
        auto& bodies=samples_[k];
        const auto add=[&](double x,double y,double yaw,double front,double rear,double half) {
            Body b{{x,y,yaw,front+margin_m,rear+margin_m,half+margin_m},0,0,0};
            const double mid=(b.box.ahead-b.box.behind)/2;
            b.cx=x+mid*std::cos(yaw);b.cy=y+mid*std::sin(yaw);b.radius=std::hypot((b.box.ahead+b.box.behind)/2,b.box.half);
            lo_x=std::min(lo_x,b.cx-b.radius);hi_x=std::max(hi_x,b.cx+b.radius);
            lo_y=std::min(lo_y,b.cy-b.radius);hi_y=std::max(hi_y,b.cy+b.radius);
            bodies.push_back(b);
        };
        add(p.x_m,p.y_m,p.yaw_rad,m.front_m,m.rear_m,m.half_width_m);
        if(!std::isfinite(p.hitch_rad)) continue;
        const auto state=control::state_from_base(p.x_m,p.y_m,p.yaw_rad,p.hitch_rad,m,p.following_hitches);
        control::visit_trailers(state,m,[&](std::size_t,const control::RigPose& pin,const control::TrailerLink& link) {
            add(pin.x,pin.y,pin.yaw,link.front_m,link.rear_m,link.half_width_m);
            if(link.chassis.half_width_m>0) add(pin.x,pin.y,pin.yaw,link.chassis.front_m,link.chassis.rear_m,link.chassis.half_width_m);
            return true;
        });
    }
    i0_=std::int64_t(std::floor(lo_x/cell_));j0_=std::int64_t(std::floor(lo_y/cell_));
    nx_=std::int64_t(std::floor(hi_x/cell_))-i0_+1;ny_=std::int64_t(std::floor(hi_y/cell_))-j0_+1;
    head_.assign(std::size_t(nx_*ny_),-1);
    for(std::size_t k=0;k<n;++k) for(const auto& b:samples_[k]) {
        // Each row's stretch of cell centres inside the body: |along| and |across| bound the row's x.
        const double c=std::cos(b.box.yaw),s=std::sin(b.box.yaw),length=(b.box.ahead+b.box.behind)/2;
        const auto ja=std::max<std::int64_t>(0,std::int64_t(std::floor((b.cy-b.radius)/cell_))-j0_);
        const auto jb=std::min(ny_-1,std::int64_t(std::floor((b.cy+b.radius)/cell_))-j0_);
        for(auto j=ja;j<=jb;++j) {
            const double dy=(double(j+j0_)+.5)*cell_-b.cy;
            double from=-b.radius,to=b.radius;
            const auto bound=[&](double slope,double offset,double limit) {
                if(std::abs(slope)<1e-9) {if(std::abs(offset)>limit) to=from-1;return;}
                const double u=(-limit-offset)/slope,v=(limit-offset)/slope;
                from=std::max(from,std::min(u,v));to=std::min(to,std::max(u,v));
            };
            bound(c,dy*s,length);bound(-s,dy*c,b.box.half);
            if(from>to) continue;
            const auto ia=std::max<std::int64_t>(0,std::int64_t(std::ceil((b.cx+from)/cell_-.5))-i0_);
            const auto ib=std::min(nx_-1,std::int64_t(std::floor((b.cx+to)/cell_-.5))-i0_);
            for(auto i=ia;i<=ib;++i) {
                auto& head=head_[std::size_t(j*nx_+i)];
                if(head>=0 && spans_[std::size_t(head)].last+1>=k) spans_[std::size_t(head)].last=std::uint32_t(k);
                else {spans_.push_back({std::uint32_t(k),std::uint32_t(k),head});head=std::int32_t(spans_.size()-1);}
            }
        }
    }
}

std::optional<YardContact> YardSweep::cells(std::span<const YardXy> centres,std::size_t from) const {
    if(!points_) return std::nullopt;
    const std::size_t now=sample(from);
    struct Hit {std::uint32_t sample;double x,y;};
    std::vector<Hit> hits;
    for(const auto& c:centres) {
        const auto i=std::int64_t(std::floor(c[0]/cell_))-i0_,j=std::int64_t(std::floor(c[1]/cell_))-j0_;
        if(i<0 || j<0 || i>=nx_ || j>=ny_) continue;
        std::uint32_t first=std::numeric_limits<std::uint32_t>::max();
        for(auto k=head_[std::size_t(j*nx_+i)];k>=0;k=spans_[std::size_t(k)].next)
            if(spans_[std::size_t(k)].first>now) first=std::min(first,spans_[std::size_t(k)].first);
        if(first!=std::numeric_limits<std::uint32_t>::max()) hits.push_back({first,c[0],c[1]});
    }
    std::sort(hits.begin(),hits.end(),[](const Hit& a,const Hit& b) {return a.sample<b.sample;});
    for(const auto& h:hits)
        if(std::any_of(hits.begin(),hits.end(),[&](const Hit& q) {return &q!=&h && std::hypot(q.x-h.x,q.y-h.y)<=.6;})) return YardContact{point(h.sample),h.x,h.y};
    return std::nullopt;
}

std::optional<YardContact> YardSweep::box(const YardBox& b,std::size_t from,std::size_t to) const {
    if(!points_) return std::nullopt;
    const double mid=(b.ahead-b.behind)/2,x=b.x+mid*std::cos(b.yaw),y=b.y+mid*std::sin(b.yaw),radius=std::hypot((b.ahead+b.behind)/2,b.half);
    const auto touches=[&](std::size_t k) {
        return std::any_of(samples_[k].begin(),samples_[k].end(),[&](const Body& q) {
            return std::hypot(q.cx-x,q.cy-y)<q.radius+radius && yard_box_overlap(q.box,b)>0;
        });
    };
    const std::size_t now=sample(from),last=std::min(sample(to),samples_.size()-1);
    if(now>=samples_.size() || touches(now)) return std::nullopt;
    for(std::size_t k=now+1;k<=last;++k) if(touches(k)) return YardContact{point(k),x,y};
    return std::nullopt;
}

} // namespace planning
