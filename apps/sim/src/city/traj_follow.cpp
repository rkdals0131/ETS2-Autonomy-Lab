#include "city/traj_follow.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace city {

void TrajFollow::set(std::vector<Point> points) {
    std::vector<Point> pts;std::vector<double> s,v,d;
    for(const auto& p:points) {
        if(!std::isfinite(p.t) || !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.v)) continue;
        if(!pts.empty() && p.t<=pts.back().t) continue;
        s.push_back(pts.empty()?0:s.back()+std::hypot(p.x-pts.back().x,p.y-pts.back().y));
        const double speed=std::max(0.0,p.v);
        d.push_back(pts.empty()?0:d.back()+.5*(pts.back().v+speed)*(p.t-pts.back().t));
        pts.push_back({p.t,p.x,p.y,speed,p.yaw});
        v.push_back(speed);
    }
    if(pts.size()<2) return;
    pts_=std::move(pts);s_=std::move(s);v_=std::move(v);d_=std::move(d);lane_.clear();
}

void TrajFollow::lateral(double t,double x,double y,double yaw,LccMpc::Input& in) const {
    const auto upper=std::upper_bound(pts_.begin(),pts_.end(),t,[](double v,const Point& p){return v<p.t;});
    size_t j=std::clamp(size_t(upper-pts_.begin()),size_t(1),pts_.size()-1);
    const auto& a=pts_[j-1];
    const auto& b=pts_[j];
    const double u=std::clamp((t-a.t)/(b.t-a.t),0.,1.);
    const auto wrap=[](double h){return std::remainder(h,2*std::numbers::pi);};
    const double h=a.yaw+u*wrap(b.yaw-a.yaw);
    in.heading_error_rad=wrap(yaw-h);
    in.lateral_error_m=(y-std::lerp(a.y,b.y,u))*std::cos(h)-(x-std::lerp(a.x,b.x,u))*std::sin(h);
    double s=std::lerp(s_[j-1],s_[j],u);
    for(auto& k:in.curvature_preview) {
        while(j<s_.size() && (s_[j]<=s || s_[j]<=s_[j-1])) ++j;
        k=j<s_.size()?wrap(pts_[j].yaw-pts_[j-1].yaw)/(s_[j]-s_[j-1]):0.;
        s+=LccMpc::preview_step_m;
    }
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

} // namespace city
