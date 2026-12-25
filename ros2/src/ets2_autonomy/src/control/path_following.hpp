#pragma once
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <fstream>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

inline bool is_no_lane_error(std::string_view what) {return what.starts_with("no lane");}

struct LanePath {
    struct Point {double x,y,s;};
    // d: distance to the polyline; offset: the same distance signed, left of the path positive.
    struct Projection {double s,d;size_t segment;double offset;};
    std::vector<Point> points;
    // Same-road samples under a trailer at a path reset. These do not
    // participate in path progress, extension, tracking or event distances.
    std::vector<std::array<double,2>> rear_points;
    std::vector<double> headings; // per segment, unwrapped
    double width=0,progress=0;
    bool tracked=false;
    // Rolling provider files (map_lane_provider --follow): arc length of points.front()
    // in the provider's path (start_s), its path_id and the revision loaded last.
    double start_s=0;
    long long path_id=0,revision=0;
    // The file's end_reason as loaded last (road_end, distance_limit, ...; "" without one): records only.
    std::string end_reason;
    std::string service_entry;
    bool service_stop=false;
    struct ServiceEdge {double from,to,left,right;};
    std::vector<ServiceEdge> service_edges;
    bool service_end() const {return service_stop || !service_entry.empty();}
    // The file's lane numbers and route needs as loaded last, for the planner (planning/world.hpp
    // route_side, route_misses): the lane's rank from the left and the lane count at the file's start
    // (lane_rank, lane_count; -1 without), where they change along the path ("lanes" events), and
    // where the route's exit is out of this lane's reach ("route_lane_mismatch" events: the ranks
    // that reach it, this lane's rank there, and the junction and its exit node: "" without). s: the
    // provider's path s, as start_s.
    struct LaneCount {double s;int rank,count;};
    struct RouteNeed {double s;std::vector<int> lanes_ok;int lane;double leave_s=NAN;std::string prefab,exit_node;};
    int lane_rank=-1,lane_count=-1;
    std::vector<LaneCount> lane_counts;
    // The lane's rank from the left and the count at provider path s.
    LaneCount lanes_at(double s) const {
        LaneCount out{0,lane_rank,lane_count};
        for(const auto& c:lane_counts) {if(c.s>s) break;out=c;}
        return out;
    }
    std::vector<RouteNeed> route_needs;
    // The provider has already chosen a truck arm on this path. Reserve
    // the approach to the fan-out for settling onto its centreline. A
    // required change upstream takes priority over this optional hold.
    struct Booth {double entry,arm;};
    std::vector<Booth> truck_booths;
    bool approaching_booth(double front_s) const {
        // 3 s indicating plus 4 s changing at 80 km/h, before the split.
        constexpr double approach_m=(3.+4.)*80./3.6;
        for(const auto& b:truck_booths) {
            if(!(front_s>=b.entry-approach_m && front_s<=b.arm)) continue;
            return std::none_of(route_needs.begin(),route_needs.end(),[&](const RouteNeed& r) {
                return r.s>=front_s && r.s<=b.arm;
            });
        }
        return false;
    }
    // Where this lane ends ahead ("lane_end" events, provider path s as start_s: where its path has
    // joined the lane it merges into) and the side of that lane (-1 left, 1 right, 0 none: it ends
    // without one).
    struct LaneEnd {double s;int merge;};
    std::vector<LaneEnd> lane_ends;
    // The road's lane speed class (motorway, expressway, local_road, ...; "" unknown) and whether it is in an
    // urban area (-1 unknown, 0 no, 1 yes) at the file's start (road_class, urban) and where they change
    // ("road" events, provider path s as start_s). road_at: the values at provider path s.
    struct Road {double s;std::string road_class;int urban=-1;};
    Road road_start{0,"",-1};
    std::vector<Road> roads;
    Road road_at(double s) const {
        Road out=road_start;
        for(const auto& r:roads) {if(r.s>s) break;out=r;}
        return out;
    }
    double provider_s(double s) const {return start_s+s;}
    double lane_s(double provider) const {return provider-start_s;}
    // What the file says about the lane besides its points, all in provider path s.
    void take_facts(const LanePath& o) {
        revision=o.revision;end_reason=o.end_reason;service_entry=o.service_entry;service_stop=o.service_stop;service_edges=o.service_edges;lane_rank=o.lane_rank;lane_count=o.lane_count;lane_counts=o.lane_counts;
        route_needs=o.route_needs;truck_booths=o.truck_booths;lane_ends=o.lane_ends;road_start=o.road_start;roads=o.roads;
    }
    // Ego search span past progress. A lateral lane change does not invalidate longitudinal progress.
    static constexpr double track_window_m=100;
    static constexpr double adjacent_reach=1.6; // lane widths, as in LaneChangeRequest
    // A cloverleaf's path passes its first metres again: a station more than track_window_m past the
    // nearest one so far has to be nearer by this to win, so the first pass is taken.
    static constexpr double revisit_margin_m=.5;
    // A newer revision continues this path from the point at the same provider arc length.
    static constexpr double splice_tolerance_m=.01;
    explicit LanePath(const std::string& file):LanePath(read(file),Data{}) {}
    // The lane of a provider file's parsed contents; throws as the file constructor does.
    static LanePath of_data(const nlohmann::json& data) {return LanePath(data,Data{});}
private:
    struct Data {};
    LanePath(const nlohmann::json& data,Data) {
        if(data.at("frame_id")!="world") throw std::runtime_error("Lane path must use ROS world coordinates");
        check_no_lane(data);
        width=data.at("lane_width_m").get<double>();
        if(!std::isfinite(width) || width<=0) throw std::runtime_error("Invalid lane width");
        start_s=data.value("start_s",0.0);path_id=data.value("path_id",0LL);revision=data.value("revision",0LL);
        end_reason=end_reason_of(data);lanes_of(data);
        load(coordinates(data));
        if(const auto it=data.find("rear_points");it!=data.end()) {
            if(!it->is_array()) throw std::runtime_error("Invalid rear lane points");
            for(const auto& p:*it) {
                const auto x=p.at(0).get<double>(),y=p.at(1).get<double>();
                if(!std::isfinite(x) || !std::isfinite(y)) throw std::runtime_error("Nonfinite rear lane point");
                rear_points.push_back({x,y});
            }
        }
    }
public:
    LanePath(const std::vector<std::array<double,2>>& xy,double lane_width):width(lane_width) {
        if(!std::isfinite(width) || width<=0) throw std::runtime_error("Invalid lane width");
        load(xy);
    }
    Projection project(double x,double y,double from=0,double to=std::numeric_limits<double>::infinity(),double yaw=NAN) const {
        Projection best{0,std::numeric_limits<double>::infinity(),0,0};
        Projection aligned=best;
        const bool directed=std::isfinite(yaw);
        const double c=directed?std::cos(yaw):0,s=directed?std::sin(yaw):0;
        // First segment whose end is at or past from, as the full scan's b.s<from skip.
        const auto first=std::lower_bound(points.begin(),points.end(),from,[](const Point& p,double s){return p.s<s;});
        for(size_t i=first==points.begin()?0:size_t(first-points.begin())-1;i+1<points.size() && points[i].s<=to;++i) {
            const auto& a=points[i];const auto& b=points[i+1];
            const auto dx=b.x-a.x,dy=b.y-a.y,length=b.s-a.s;
            const auto t=std::clamp(((x-a.x)*dx+(y-a.y)*dy)/(length*length),0.0,1.0);
            const auto distance=std::hypot(x-a.x-t*dx,y-a.y-t*dy);
            const auto nearer=[&](const Projection& p) {return distance+(a.s>p.s+track_window_m?revisit_margin_m:0)<p.d;};
            if(nearer(best)) {
                // Distance to the path itself, not to the segment's infinite line,
                // so points beyond either end are not reported as on-lane.
                best={a.s+t*length,distance,i,std::copysign(distance,dx*(y-a.y)-dy*(x-a.x))};
            }
            // On acquisition a crossing segment can be closer in XY than even the lane we are entering.
            // Prefer a nearby segment running along the truck over one running across or against it.
            if(directed && nearer(aligned) && dx*c+dy*s>std::abs(dx*s-dy*c))
                aligned={a.s+t*length,distance,i,std::copysign(distance,dx*(y-a.y)-dy*(x-a.x))};
        }
        return aligned.d<=adjacent_reach*width?aligned:best;
    }
    // The previous station is local to this file. Stay on that stretch even when the target lane is
    // over a lane width away. Reacquire on a file trim or a displacement beyond the search window.
    Projection ego_projection(double x,double y,double last_s,double back_m,double yaw=NAN) const {
        if(last_s>=0 && last_s<=points.back().s) {
            const auto last=at(last_s);
            if(std::hypot(x-last.x,y-last.y)<track_window_m)
                return project(x,y,std::max(0.0,last_s-back_m),last_s+track_window_m);
        }
        return project(x,y,0,INFINITY,yaw);
    }
    // Ego projection: monotonic progress, searched in a window ahead of it.
    Projection track(double x,double y,double yaw=NAN) {
        const auto p=ego_projection(x,y,tracked?progress:NAN,0,yaw);
        tracked=true;progress=std::max(progress,p.s);
        return p;
    }
    // Reversing: progress follows the truck back, at most back_m.
    void rewind(double x,double y,double back_m) {
        if(!tracked) return;
        const auto p=project(x,y,std::max(0.0,progress-back_m),progress);
        if(p.s<progress && p.d<=width) progress=p.s;
    }
    Point at(double s) const {
        // Continue the last segment past the end. A lookahead clamped to the end
        // point would shrink toward the vehicle and saturate steering there.
        s=std::max(s,0.0);
        const auto upper=std::upper_bound(points.begin(),points.end(),s,[](double s,const Point& p){return s<p.s;});
        const auto last=upper==points.end()?points.end()-1:upper;
        const auto& a=*(last-1);const auto& b=*last;const auto t=(s-a.s)/(b.s-a.s);
        return {a.x+t*(b.x-a.x),a.y+t*(b.y-a.y),s};
    }
    // The lane at s from a local least-squares quadratic through the points within
    // fit_half_m (tricube weights in arc length, so points enter and leave the fit
    // smoothly). The map lanes are float32 points 1.5 m apart (2-4 mm steps 30 km from
    // the origin): single segments turn by +-3 mrad, and steering on them shook the
    // truck at 3 Hz (2026-10-21). A quadratic follows arcs and clothoids without bias.
    // Past either end the lane continues straight along the end tangent.
    double fit_half_m=8;
    struct Local {double x,y,heading,curvature;};
    Local local(double s) const {
        const auto end=points.back().s,c=std::clamp(s,0.0,end);
        const auto& origin=at(c);
        double m[5]{},px[3]{},py[3]{};
        const auto first=std::lower_bound(points.begin(),points.end(),c-fit_half_m,[](const Point& p,double v){return p.s<v;});
        for(auto i=first;i!=points.end() && i->s<=c+fit_half_m;++i) {
            const auto t=i->s-c,u=std::abs(t)/fit_half_m,w=std::pow(1-u*u*u,3);
            double tk=w;
            for(int k=0;k<5;++k) {m[k]+=tk;if(k<3) {px[k]+=tk*(i->x-origin.x);py[k]+=tk*(i->y-origin.y);}tk*=t;}
        }
        // Normal equations [m0 m1 m2; m1 m2 m3; m2 m3 m4] q = p, by Cramer's rule.
        const auto det3=[](double a,double b,double c,double d,double e,double f,double g,double h,double k) {return a*(e*k-f*h)-b*(d*k-f*g)+c*(d*h-e*g);};
        const auto det=det3(m[0],m[1],m[2],m[1],m[2],m[3],m[2],m[3],m[4]);
        Local out{origin.x,origin.y,segment_heading(c),0};
        if(std::abs(det)>1e-9*std::pow(m[2],3)) {
            const auto solve=[&](const double* r) {
                return std::array{det3(r[0],m[1],m[2],r[1],m[2],m[3],r[2],m[3],m[4])/det,det3(m[0],r[0],m[2],m[1],r[1],m[3],m[2],r[2],m[4])/det,
                                  det3(m[0],m[1],r[0],m[1],m[2],r[1],m[2],m[3],r[2])/det};
            };
            const auto qx=solve(px),qy=solve(py);
            const auto speed=std::hypot(qx[1],qy[1]);
            if(speed>0) {
                out={origin.x+qx[0],origin.y+qy[0],out.heading+std::remainder(std::atan2(qy[1],qx[1])-out.heading,2*std::numbers::pi),
                     2*(qx[1]*qy[2]-qy[1]*qx[2])/(speed*speed*speed)};
            }
        }
        if(s!=c) {out.x+=(s-c)*std::cos(out.heading);out.y+=(s-c)*std::sin(out.heading);out.curvature=0;}
        return out;
    }
    // Tangent heading (unwrapped), smoothed as local().
    double heading(double s) const {return local(s).heading;}
    // Signed lateral offset (left positive) of (x, y) from the smoothed lane at s, its projection.
    double offset(double x,double y,double s) const {
        const auto l=local(s);
        return -(x-l.x)*std::sin(l.heading)+(y-l.y)*std::cos(l.heading);
    }
    // Segment headings at segment midpoints, interpolated linearly (no smoothing).
    double segment_heading(double s) const {
        const auto mid=[&](size_t i){return (points[i].s+points[i+1].s)/2;};
        const auto n=headings.size();
        if(s<=mid(0)) return headings.front();
        if(s>=mid(n-1)) return headings.back();
        const auto upper=std::upper_bound(points.begin()+1,points.end()-1,s,[](double s,const Point& p){return s<p.s;});
        auto i=size_t(upper-points.begin())-1; // segment containing s
        if(s<mid(i)) --i;
        const auto t=(s-mid(i))/(mid(i+1)-mid(i));
        return headings[i]+t*(headings[i+1]-headings[i]);
    }
    // Mean curvature over [s-w/2, s+w/2] of the smoothed heading; zero once past the end.
    double curvature(double s,double w) const {return (heading(s+w/2)-heading(s-w/2))/w;}
    double remaining() const {return points.back().s-progress;}
    // Pure pursuit curvature toward the lane point lookahead past progress.
    double pursuit(double x,double y,double yaw,double lookahead) const {
        const auto target=at(progress+lookahead);const auto dx=target.x-x,dy=target.y-y;
        const auto distance2=dx*dx+dy*dy;
        const auto lateral=-std::sin(yaw)*dx+std::cos(yaw)*dy;
        return distance2>0?2*lateral/distance2:0;
    }
    struct Target {double curvature,remaining,error;};
    Target follow(double x,double y,double yaw,double lookahead) {
        const auto p=track(x,y,yaw);
        return {pursuit(x,y,yaw,lookahead),remaining(),p.d};
    }
    // Appends points after the end. Existing points, their s and headings, progress and
    // the tracking window are unchanged; lookups up to fit_half_m before the old end
    // give the same values, only the extrapolation beyond it is replaced. A vehicle whose
    // lookahead and curvature window stay short of the old end sees no change. Returns the count added.
    size_t extend(const std::vector<std::array<double,2>>& xy) {
        const auto before=points.size();
        append(xy);
        return points.size()-before;
    }
    // Splices a newer revision of the provider file: its points from the one at this
    // path's last provider arc length on (start_s + s) are appended. Returns the count
    // added, 0 for the same revision. Throws when the file does not continue this path
    // (another path_id whatever its revision, an older revision of this path_id: a restarted
    // provider numbers from 1 again, a reset, or more than the provider trimmed ahead of the
    // vehicle); the caller then loads the file as a new LanePath.
    size_t extend(const std::string& file) {return extend_data(read(file));}
    size_t extend_data(const nlohmann::json& data) {
        check_no_lane(data);
        const auto next=data.value("revision",0LL);
        if(data.value("path_id",0LL)!=path_id) throw std::runtime_error("Lane file belongs to another path");
        if(next<revision) throw std::runtime_error("Lane file revision went back");
        if(next==revision) return 0;
        const auto end=start_s+points.back().s;
        const auto all=coordinates(data);
        double s=data.value("start_s",0.0);
        for(size_t i=0;i<all.size();++i) {
            if(i>0) s+=std::hypot(all[i][0]-all[i-1][0],all[i][1]-all[i-1][1]);
            if(s>end+splice_tolerance_m) break;
            if(std::abs(s-end)<=splice_tolerance_m && std::hypot(all[i][0]-points.back().x,all[i][1]-points.back().y)<=splice_tolerance_m) {
                const auto added=extend(std::vector<std::array<double,2>>(all.begin()+std::ptrdiff_t(i)+1,all.end()));
                revision=next;end_reason=end_reason_of(data);lanes_of(data);
                return added;
            }
        }
        throw std::runtime_error("Lane file revision does not continue this path");
    }
private:
    static nlohmann::json read(const std::string& file) {
        std::ifstream input(file);
        if(!input) throw std::runtime_error("Cannot open lane file "+file);
        nlohmann::json data;input>>data;
        if(data.at("frame_id")!="world") throw std::runtime_error("Lane path must use ROS world coordinates");
        return data;
    }
    static std::string end_reason_of(const nlohmann::json& data) {
        const auto it=data.find("end_reason");
        return it!=data.end() && it->is_string()?it->get<std::string>():std::string();
    }
    static void check_no_lane(const nlohmann::json& data) {
        const bool explicit_none=end_reason_of(data)=="no_lane" || (data.contains("no_lane") && data.at("no_lane").is_object());
        if(!explicit_none) return;
        std::string reason="off_lane";double dist=NAN;
        if(data.contains("no_lane") && data.at("no_lane").is_object()) {
            const auto& nl=data.at("no_lane");
            if(nl.contains("reason") && nl.at("reason").is_string() && !nl.at("reason").get<std::string>().empty()) reason=nl.at("reason").get<std::string>();
            if(nl.contains("distance_m") && nl.at("distance_m").is_number()) dist=nl.at("distance_m").get<double>();
        }
        if(std::isfinite(dist)) {
            char buf[48];std::snprintf(buf,sizeof buf,", %.1f m",dist);
            throw std::runtime_error("no lane: "+reason+buf);
        }
        throw std::runtime_error("no lane: "+reason);
    }
    void lanes_of(const nlohmann::json& data) {
        const auto integer=[](const nlohmann::json& o,const char* key) {return o.contains(key) && o.at(key).is_number_integer()?o.at(key).get<int>():-1;};
        lane_rank=integer(data,"lane_rank");lane_count=integer(data,"lane_count");
        service_entry.clear();service_edges.clear();service_stop=false;lane_counts.clear();route_needs.clear();lane_ends.clear();roads.clear();truck_booths.clear();
        const auto road_of=[](const nlohmann::json& o,double s) {
            Road r{s,o.contains("road_class") && o.at("road_class").is_string()?o.at("road_class").get<std::string>():"",-1};
            if(o.contains("urban") && o.at("urban").is_boolean()) r.urban=o.at("urban").get<bool>()?1:0;
            return r;
        };
        road_start=road_of(data,data.value("start_s",0.0));
        const auto events=data.find("events");
        if(events==data.end() || !events->is_array()) return;
        for(const auto& e:*events) {
            if(!e.is_object() || !e.contains("s") || !e.at("s").is_number() || !e.contains("type") || !e.at("type").is_string()) continue;
            const auto type=e.at("type").get<std::string>();const double s=e.at("s").get<double>();
            if(type=="service_edges" && e.contains("end_s") && e.at("end_s").is_number() &&
               e.contains("left_m") && e.at("left_m").is_number() && e.contains("right_m") && e.at("right_m").is_number()) {
                const ServiceEdge edge{s,e.at("end_s"),e.at("left_m"),e.at("right_m")};
                if(edge.to>s && edge.left>=0 && edge.right<=0) service_edges.push_back(edge);
            } else if(type=="service_stop" && end_reason=="route_end") service_stop=true;
            else if(type=="service_entry" && end_reason=="route_end" && e.contains("prefab") && e.at("prefab").is_string())
                service_entry=e.at("prefab").get<std::string>();
            else if(type=="lanes") {
                const int rank=integer(e,"rank"),count=integer(e,"count");
                if(rank>=0 && count>0) lane_counts.push_back({s,rank,count});
            } else if(type=="route_lane_mismatch") {
                const double leave_s=e.contains("leave_s") && e.at("leave_s").is_number()?e.at("leave_s").get<double>():s;
                const auto text=[&e](const char* key) {return e.contains(key) && e.at(key).is_string()?e.at(key).get<std::string>():std::string();};
                RouteNeed need{s,{},integer(e,"lane"),leave_s,text("prefab"),text("exit_node")};
                if(e.contains("lanes_ok") && e.at("lanes_ok").is_array())
                    for(const auto& k:e.at("lanes_ok")) if(k.is_number_integer()) need.lanes_ok.push_back(k.get<int>());
                route_needs.push_back(std::move(need));
            } else if(type=="lane_end") {
                const auto merge=e.contains("merge") && e.at("merge").is_string()?e.at("merge").get<std::string>():std::string();
                lane_ends.push_back({s,merge=="left"?-1:merge=="right"?1:0});
            } else if(type=="toll_gate" && e.contains("prefab") && e["prefab"].is_string() &&
                      e.contains("booths") && e["booths"].is_array()) {
                const int arm=integer(e,"semaphore");
                if(arm<0) continue;
                for(const auto& b:e["booths"]) {
                    if(integer(b,"semaphore")!=arm || !b.contains("taken") || b["taken"]!=true ||
                       !b.contains("usable") || b["usable"]!=true || !b.contains("trucks") || b["trucks"]!=true) continue;
                    for(const auto& j:*events) {
                        if(!j.contains("type") || j["type"]!="junction" || !j.contains("prefab") ||
                           j["prefab"]!=e["prefab"] || !j.contains("s") || !j["s"].is_number() ||
                           !j.contains("s_end") || !j["s_end"].is_number()) continue;
                        if(j["s"]<=s && j["s_end"]>=s) {
                            truck_booths.push_back({j.at("s").get<double>(),s});
                            break;
                        }
                    }
                    break;
                }
            } else if(type=="road") roads.push_back(road_of(e,s));
        }
        std::stable_sort(roads.begin(),roads.end(),[](const Road& a,const Road& b){return a.s<b.s;});
        std::stable_sort(lane_counts.begin(),lane_counts.end(),[](const LaneCount& a,const LaneCount& b){return a.s<b.s;});
        std::stable_sort(route_needs.begin(),route_needs.end(),[](const RouteNeed& a,const RouteNeed& b){return a.s<b.s;});
        std::stable_sort(lane_ends.begin(),lane_ends.end(),[](const LaneEnd& a,const LaneEnd& b){return a.s<b.s;});
    }
    static std::vector<std::array<double,2>> coordinates(const nlohmann::json& data) {
        std::vector<std::array<double,2>> out;
        for(const auto& p:data.at("points")) out.push_back({p.at(0).get<double>(),p.at(1).get<double>()});
        return out;
    }
    void load(const std::vector<std::array<double,2>>& xy) {
        append(xy);
        if(points.size()<2) throw std::runtime_error("Lane path needs two distinct points");
    }
    void append(const std::vector<std::array<double,2>>& xy) {
        for(const auto& [x,y]:xy) if(!std::isfinite(x) || !std::isfinite(y)) throw std::runtime_error("Nonfinite lane point");
        for(const auto& [x,y]:xy) {
            const auto distance=points.empty()?0:std::hypot(x-points.back().x,y-points.back().y);
            if(!points.empty() && distance==0) continue;
            points.push_back({x,y,points.empty()?0:points.back().s+distance});
            if(points.size()<2) continue;
            const auto& a=points[points.size()-2];
            const auto h=std::atan2(y-a.y,x-a.x);
            headings.push_back(headings.empty()?h:headings.back()+std::remainder(h-headings.back(),2*std::numbers::pi));
        }
    }
};
