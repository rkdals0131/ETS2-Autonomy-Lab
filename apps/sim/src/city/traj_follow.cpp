#include "city/traj_follow.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace city {

void TrajFollow::set(std::vector<Point> points) {
    std::vector<Point> pts;std::vector<double> s,v,d;
    for(const auto& p:points) {
        if(!std::isfinite(p.t) || !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.v)) continue;
        if(!pts.empty() && p.t<=pts.back().t) continue;
        s.push_back(pts.empty()?0:s.back()+std::hypot(p.x-pts.back().x,p.y-pts.back().y));
        const double speed=std::max(0.0,p.v);
        d.push_back(pts.empty()?0:d.back()+.5*(pts.back().v+speed)*(p.t-pts.back().t));
        pts.push_back({p.t,p.x,p.y,speed});
        v.push_back(speed);
    }
    if(pts.size()<2) return;
    pts_=std::move(pts);s_=std::move(s);v_=std::move(v);d_=std::move(d);lane_s_.clear();lane_d_.clear();
}

double TrajFollow::travel(double t) const {
    if(pts_.size()<2 || t<=pts_.front().t) return 0;
    if(t>=pts_.back().t) return d_.back();
    const auto upper=std::upper_bound(pts_.begin(),pts_.end(),t,[](double v,const Point& p){return v<p.t;});
    const size_t i=size_t(upper-pts_.begin());
    return d_[i-1]+.5*(pts_[i-1].v+at_time(v_,t))*(t-pts_[i-1].t);
}

double TrajFollow::at_time(const std::vector<double>& values,double t) const {
    if(t<=pts_.front().t) return values.front();
    if(t>=pts_.back().t) return values.back();
    const auto upper=std::upper_bound(pts_.begin(),pts_.end(),t,[](double v,const Point& p){return v<p.t;});
    const size_t i=size_t(upper-pts_.begin());
    const double u=(t-pts_[i-1].t)/(pts_[i].t-pts_[i-1].t);
    return values[i-1]+u*(values[i]-values[i-1]);
}

double TrajFollow::start_accel(double t,double v_ref) const {
    double T=gains.preview_s;
    const double end=travel(t+T);
    for(size_t i=0;i<pts_.size();++i) if(pts_[i].t>t && pts_[i].t<t+T && end-travel(pts_[i].t)<gains.stand_m) {T=pts_[i].t-t;break;}
    return 2*(travel(t+T)-travel(t)-v_ref*T)/(T*T);
}

double TrajFollow::accel(double t,double x,double y,double v,double accel_max) {
    if(pts_.size()<2) return 0;
    double s_ego=0,best=std::numeric_limits<double>::infinity();
    for(size_t i=0;i+1<pts_.size();++i) {
        const double dx=pts_[i+1].x-pts_[i].x,dy=pts_[i+1].y-pts_[i].y,l2=dx*dx+dy*dy;
        const double u_max=i+2==pts_.size()?std::numeric_limits<double>::infinity():1.0;   // past the end along the last segment
        const double u=l2>1e-12?std::clamp(((x-pts_[i].x)*dx+(y-pts_[i].y)*dy)/l2,0.0,u_max):0.0;
        const double d=std::hypot(x-pts_[i].x-u*dx,y-pts_[i].y-u*dy);
        if(d<best) {best=d;s_ego=s_[i]+u*std::sqrt(l2);}
    }
    const auto& speeds=v_;
    const auto& g=gains;
    // Past the last point: stand at it.
    const bool past=t>pts_.back().t;
    const double v_ref=past?0:at_time(speeds,t),s_ref=at_time(s_,t);
    const double a_ff=past?0:v_ref<g.start_speed && v<g.start_speed?start_accel(t,v_ref):
                      (at_time(speeds,t+g.lag_s+.25)-at_time(speeds,t+g.lag_s-.25))/.5;
    double a=a_ff+g.speed*(v_ref-v)+g.position*(s_ref-s_ego);
    // The trajectory stands: its end within hold_travel_m of the truck.
    const double rest=past?0:s_.back()-s_ego;
    if(rest<g.hold_travel_m && v<g.hold_speed) a=std::min(a,-g.hold);
    a=std::clamp(a,-g.brake_max,accel_max);
    last={v_ref,s_ref-s_ego,a};
    return a;
}

void TrajFollow::project(const LanePath& lane) {
    lane_s_.clear();lane_d_.clear();
    if(pts_.empty() || lane.points.size()<2) return;
    const double from=std::max(0.0,lane.progress-30),to=lane.progress+400;
    for(const auto& p:pts_) {
        const auto q=lane.project(p.x,p.y,from,to);
        if(!std::isfinite(q.d)) continue;
        if(!lane_s_.empty() && q.s<lane_s_.back()+.5) continue;
        lane_s_.push_back(q.s);lane_d_.push_back(lane.offset(p.x,p.y,q.s));
    }
}

double TrajFollow::slope(double s) const {
    if(lane_s_.size()<2 || s<=lane_s_.front() || s>=lane_s_.back()) return 0;
    const auto upper=std::upper_bound(lane_s_.begin(),lane_s_.end(),s);
    const size_t i=size_t(upper-lane_s_.begin());
    return (lane_d_[i]-lane_d_[i-1])/(lane_s_[i]-lane_s_[i-1]);
}

std::optional<LaneMerge::Reference> TrajFollow::reference(double s) const {
    if(lane_s_.empty()) return std::nullopt;
    double d=lane_d_.front();
    if(s>=lane_s_.back()) d=lane_d_.back();
    else if(s>lane_s_.front()) {
        const auto upper=std::upper_bound(lane_s_.begin(),lane_s_.end(),s);
        const size_t i=size_t(upper-lane_s_.begin());
        d=lane_d_[i-1]+(s-lane_s_[i-1])/(lane_s_[i]-lane_s_[i-1])*(lane_d_[i]-lane_d_[i-1]);
    }
    const double k=slope(s),h=2.0;
    const double dk=(slope(s+h)-slope(s-h))/(2*h);
    return LaneMerge::Reference{d,std::atan(k),dk/std::pow(1+k*k,1.5)};
}

void DirectControl::set(double t0,double dt,std::vector<double> steer,std::vector<double> accel) {
    if(steer.size()<2 || accel.empty() || !(dt>0) || !std::isfinite(t0)) return;
    for(const double v:steer) if(!std::isfinite(v)) return;
    for(const double v:accel) if(!std::isfinite(v)) return;
    t0_=t0;dt_=dt;steer_=std::move(steer);accel_=std::move(accel);
}

DirectControl::Now DirectControl::at(double t) const {
    if(!ready()) return {};
    const double f=std::max(0.0,(t-t0_)/dt_);
    const size_t last=steer_.size()-1;
    Now out;
    if(f>=double(last)) {out.steer=steer_.back();out.rate=0;}
    else {
        const size_t i=size_t(f);
        out.rate=(steer_[i+1]-steer_[i])/dt_;
        out.steer=steer_[i]+(f-double(i))*(steer_[i+1]-steer_[i]);
    }
    out.accel=accel_[std::min(accel_.size()-1,size_t(f))];
    return out;
}

} // namespace city
