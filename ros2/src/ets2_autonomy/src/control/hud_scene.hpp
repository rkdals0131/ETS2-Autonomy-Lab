#pragma once
// The provider's map around the truck (<path_file>.scene, map_lane_provider Scene) for
// Foxglove's scene/markings, scene/junctions and scene/signals: LINE_LIST point pairs per
// kind and the traffic lights, ROS world coordinates. The file covers a wide radius and is
// rewritten every few metres; the hud draws the part within a smaller radius of the truck
// each frame, so the view stays whole around the truck between rewrites.
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace hud {
using Point3=std::array<double,3>;
struct Light {Point3 position;double height;std::optional<double> heading;};

// Road heights from the map's lines. Marks further from every line than reach_m, or on another level than
// expected (an overpass), have none.
class Ground {
public:
    void add(const Point3& a,const Point3& b) {
        const auto [x0,x1]=std::minmax(a[0],b[0]);const auto [y0,y1]=std::minmax(a[1],b[1]);
        const size_t id=segments_.size();
        segments_.push_back({a,b});
        for(long i=cell(x0-reach_m);i<=cell(x1+reach_m);++i) for(long j=cell(y0-reach_m);j<=cell(y1+reach_m);++j) cells_[{i,j}].push_back(id);
    }
    std::optional<double> at(double x,double y,double expected) const {
        const auto found=cells_.find({cell(x),cell(y)});
        if(found==cells_.end()) return {};
        double best=reach_m;std::optional<double> z;
        for(const auto id:found->second) {
            const auto& [a,b]=segments_[id];
            const double dx=b[0]-a[0],dy=b[1]-a[1],l2=dx*dx+dy*dy;
            const double u=l2>0?std::clamp(((x-a[0])*dx+(y-a[1])*dy)/l2,0.,1.):0;
            const double d=std::hypot(x-a[0]-u*dx,y-a[1]-u*dy),h=a[2]+u*(b[2]-a[2]);
            if(d<best && std::abs(h-expected)<level_m) {best=d;z=h;}
        }
        return z;
    }
    static constexpr double reach_m=8,level_m=3;
private:
    static long cell(double v) {return long(std::floor(v/10));}
    std::vector<std::pair<Point3,Point3>> segments_;
    std::map<std::pair<long,long>,std::vector<size_t>> cells_;
};

// The truck's position and the slope of its road (rise over run along yaw).
struct Stand {double x=0,y=0,z=0,yaw=0,slope=0;};

// The height at each point, walked outwards from the point nearest the truck so that each point's level
// follows from its neighbour's. Off the map the truck's own slope continues.
inline std::vector<double> heights(const Ground& ground,const std::vector<std::array<double,2>>& points,const Stand& truck) {
    std::vector<double> out(points.size());
    if(points.empty()) return out;
    size_t start=0;double nearest=std::numeric_limits<double>::infinity();
    for(size_t i=0;i<points.size();++i) {
        const double d=std::hypot(points[i][0]-truck.x,points[i][1]-truck.y);
        if(d<nearest) {nearest=d;start=i;}
    }
    const auto along=[&](const std::array<double,2>& p) {return (p[0]-truck.x)*std::cos(truck.yaw)+(p[1]-truck.y)*std::sin(truck.yaw);};
    const auto height=[&](size_t i,double before,double at) {
        const double expected=before+truck.slope*(along(points[i])-at);
        return ground.at(points[i][0],points[i][1],expected).value_or(expected);
    };
    out[start]=height(start,truck.z,0);
    for(size_t i=start+1;i<points.size();++i) out[i]=height(i,out[i-1],along(points[i-1]));
    for(size_t i=start;i-->0;) out[i]=height(i,out[i+1],along(points[i+1]));
    return out;
}

struct Scene {std::vector<Point3> lane,centre,edge,junction;std::vector<Light> lights;Ground ground;double x=0,y=0,radius=0;bool valid=false;};

inline Scene read_scene(const nlohmann::json& data) {
    Scene out;
    if(data.at("frame_id")!="world") throw std::runtime_error("Scene must use ROS world coordinates");
    out.x=data.at("center").at(0).get<double>();out.y=data.at("center").at(1).get<double>();out.radius=data.at("radius_m").get<double>();
    const auto point=[](double x,double y,double z) {return Point3{x,y,z+.05};};
    for(const auto& line:data.at("lines")) {
        std::vector<Point3> q;
        for(const auto& p:line.at("points")) q.push_back({p.at(0).get<double>(),p.at(1).get<double>(),p.at(2).get<double>()});
        if(q.size()<2 || !std::all_of(q.begin(),q.end(),[](const Point3& p) {return std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]);}))
            continue;
        for(size_t i=0;i+1<q.size();++i) out.ground.add(q[i],q[i+1]);
        const std::string kind=line.at("kind");
        if(kind=="lane") {
            // 3 m dashes and gaps from the line's arc length on the road (s0), so they stay put as the file rolls.
            double s=line.value("s0",0.0);
            for(size_t i=0;i+1<q.size();++i) {
                const auto& a=q[i];const auto& b=q[i+1];
                const double l=std::hypot(b[0]-a[0],b[1]-a[1]);
                for(double u=0;u<l;) {
                    const double phase=std::fmod(s+u,6.0),step=std::max(1e-3,std::min(l-u,phase<3?3-phase:6-phase));
                    if(phase<3) for(const double v:{u,u+step}) out.lane.push_back(point(a[0]+(b[0]-a[0])*v/l,a[1]+(b[1]-a[1])*v/l,a[2]+(b[2]-a[2])*v/l));
                    u+=step;
                }
                s+=l;
            }
            continue;
        }
        // The divider between the directions is a double line 0.25 m apart.
        for(const double offset:kind=="centre"?std::vector<double>{-.125,.125}:std::vector<double>{0})
            for(size_t i=0;i+1<q.size();++i) for(const auto k:{i,i+1}) {
                const double dx=q[i+1][0]-q[i][0],dy=q[i+1][1]-q[i][1],l=std::max(1e-6,std::hypot(dx,dy));
                (kind=="edge"?out.edge:kind=="centre"?out.centre:out.junction).push_back(point(q[k][0]-offset*dy/l,q[k][1]+offset*dx/l,q[k][2]));
            }
    }
    for(const auto& light:data.at("signals")) {
        const auto& p=light.at("position");
        const Point3 at{p.at(0).get<double>(),p.at(1).get<double>(),p.at(2).get<double>()};
        if(!std::isfinite(at[0]) || !std::isfinite(at[1]) || !std::isfinite(at[2])) continue;
        out.lights.push_back({at,light.value("height_m",0.0),
                              light.contains("heading") && light["heading"].is_number()?std::optional<double>(light["heading"].get<double>()):std::nullopt});
    }
    out.valid=true;
    return out;
}

// The point pairs with an end within radius of (x, y), ground plane.
inline std::vector<Point3> within(const std::vector<Point3>& pairs,double x,double y,double radius) {
    std::vector<Point3> out;
    const double r2=radius*radius;
    const auto in=[&](const Point3& p) {const double dx=p[0]-x,dy=p[1]-y;return dx*dx+dy*dy<=r2;};
    for(size_t i=0;i+1<pairs.size();i+=2)
        if(in(pairs[i]) || in(pairs[i+1])) {out.push_back(pairs[i]);out.push_back(pairs[i+1]);}
    return out;
}
} // namespace hud
