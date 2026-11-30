#include "road.hpp"
#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>

namespace sim {

Road::Road(const RoadSpec& spec):lanes_(spec.lanes),length_(spec.length_m) {
    if(lanes_<1 || lanes_>6) throw std::runtime_error("lanes must be 1 to 6");
    if(!(length_>=2000)) throw std::runtime_error("road length must be at least 2000 m");
    // Curvature profile: knots (s, kappa), linear in between (a clothoid where it changes).
    std::vector<std::array<double,2>> knots{{0,0}};
    std::mt19937_64 rng(spec.seed*0x9E3779B97F4A7C15ull+17);
    std::uniform_real_distribution<double> straight(400,1600),arc(200,800),radius(900,3000);
    double s=std::uniform_real_distribution<double>(600,1200)(rng);
    knots.push_back({s,0});
    int sign=std::bernoulli_distribution(.5)(rng)?1:-1;
    while(spec.curves && s<length_) {
        const double k=sign/radius(rng),clothoid=150,a=arc(rng);
        knots.push_back({s+=clothoid,k});
        knots.push_back({s+=a,k});
        knots.push_back({s+=clothoid,0});
        knots.push_back({s+=straight(rng),0});
        if(std::bernoulli_distribution(.7)(rng)) sign=-sign;
    }
    knots.push_back({std::max(s,length_)+1000,0});
    const auto kappa=[&](double at) {
        auto i=std::upper_bound(knots.begin(),knots.end(),at,[](double v,const std::array<double,2>& n){return v<n[0];});
        if(i==knots.end()) return 0.0;
        const auto& b=*i;const auto& a=*(i-1);
        return a[1]+(b[1]-a[1])*(at-a[0])/(b[0]-a[0]);
    };
    const auto n=size_t(length_/step_)+2;
    x_.resize(n);y_.resize(n);h_.resize(n);k_.resize(n);
    double x=0,y=0,h=0;
    for(size_t i=0;i<n;++i) {
        const double at=i*step_;
        x_[i]=x;y_[i]=y;h_[i]=h;k_[i]=kappa(at);
        const double mid=h+kappa(at+step_/2)*step_/2;
        x+=step_*std::cos(mid);y+=step_*std::sin(mid);h+=kappa(at+step_/2)*step_;
    }
}

Road::Pose Road::ref(double s) const {
    s=std::clamp(s,0.0,(x_.size()-1)*step_);
    const auto i=std::min(size_t(s/step_),x_.size()-2);
    const double t=s/step_-double(i);
    // Inside a 0.5 m step the line is an arc: heading linear, position by the chord's midpoint
    // heading (exact enough at these curvatures).
    const double h=h_[i]+t*(h_[i+1]-h_[i]),l=t*step_,mid=h_[i]+(h-h_[i])/2;
    return {x_[i]+l*std::cos(mid),y_[i]+l*std::sin(mid),h,k_[i]+t*(k_[i+1]-k_[i])};
}

std::array<double,2> Road::point(double s,double d) const {
    const auto p=ref(s);
    return {p.x-std::sin(p.heading)*d,p.y+std::cos(p.heading)*d};
}

std::array<double,2> Road::frenet(double x,double y,double s) const {
    double d=0;
    for(int it=0;it<4;++it) {
        const auto p=ref(s);
        const double dx=x-p.x,dy=y-p.y,c=std::cos(p.heading),n=std::sin(p.heading);
        const double along=dx*c+dy*n;d=-dx*n+dy*c;
        s+=along/std::max(.2,1-p.curvature*d);
        if(std::abs(along)<1e-6) break;
    }
    return {s,d};
}

LanePath Road::window(int lane,double s0,double s1) const {
    const double first=std::max(0.0,std::floor(s0/lane_point_step)*lane_point_step),last=std::min(s1,length_);
    std::vector<std::array<double,2>> xy;
    xy.reserve(size_t((last-first)/lane_point_step)+2);
    for(double s=first;s<=last+1e-9;s+=lane_point_step) xy.push_back(point(s,center(lane)));
    LanePath path(xy,lane_width);
    path.start_s=first;
    return path;
}

} // namespace sim
