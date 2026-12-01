#include "city/graph.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <numbers>
#include <set>
#include <sstream>
#include <stdexcept>

namespace city {

namespace {
std::string read_text(const std::string& path) {
    std::ifstream in(path,std::ios::binary);
    if(!in) throw std::runtime_error("Cannot open "+path);
    std::stringstream s;s<<in.rdbuf();return s.str();
}
double wrap(double a) {return std::remainder(a,2*std::numbers::pi);}
int64_t cell_key(int64_t cx,int64_t cy) {return (cx<<32)^(cy&0xffffffff);}
// Segment intersection: parameters t on ab and u on cd, when they cross.
bool cross(const LanePoint& a,const LanePoint& b,const LanePoint& c,const LanePoint& d,double& t,double& u) {
    const double rx=b.x-a.x,ry=b.y-a.y,sx=d.x-c.x,sy=d.y-c.y,den=rx*sy-ry*sx;
    if(std::abs(den)<1e-12) return false;
    t=((c.x-a.x)*sy-(c.y-a.y)*sx)/den;u=((c.x-a.x)*ry-(c.y-a.y)*rx)/den;
    return t>=0 && t<=1 && u>=0 && u<=1;
}
} // namespace

uint64_t parse_uid(const std::string& hex) {
    if(hex.empty() || hex.size()>16) return 0;
    uint64_t v=0;
    for(const char c:hex) {
        const int d=c>='0' && c<='9'?c-'0':c>='a' && c<='f'?c-'a'+10:c>='A' && c<='F'?c-'A'+10:-1;
        if(d<0) return 0;
        v=v<<4|uint64_t(d);
    }
    return v;
}
std::string uid_hex(uint64_t uid) {std::ostringstream s;s<<std::hex<<uid;return s.str();}

Graph Graph::load(const std::string& lane_graph,const std::string& junction_dump) {
    return from_json(read_text(lane_graph),junction_dump.empty()?std::string():read_text(junction_dump));
}

Graph Graph::from_json(const std::string& text,const std::string& dump_text) {
    const auto data=nlohmann::json::parse(text);
    if(data.value("format","")!="ets2-lane-graph") throw std::runtime_error("Not a lane graph file (format ets2-lane-graph)");
    Graph g;
    if(data.contains("route") && data.at("route").is_object()) {
        const auto& r=data.at("route");
        g.source=r.value("source","none");
        if(r.contains("start") && r.at("start").is_array() && r.at("start").size()>=2) g.route_start={r.at("start")[0].get<double>(),r.at("start")[1].get<double>()};
        if(r.contains("goal") && r.at("goal").is_array() && r.at("goal").size()>=2) g.route_goal={r.at("goal")[0].get<double>(),r.at("goal")[1].get<double>()};
    }
    const auto& lanes=data.at("lanes");
    g.lanes.reserve(lanes.size());
    for(const auto& l:lanes) {
        Lane lane;
        lane.id=l.at("id").get<std::string>();
        lane.junction=l.value("kind","road")=="junction";
        lane.item=parse_uid(l.value("item",""));
        lane.rank=l.value("rank",0);lane.group=l.value("lanes_in_group",1);
        lane.on_route=l.value("on_route",false);lane.route_item=l.value("route_item",false);
        lane.width=l.value("width_m",4.5);lane.speed_mps=l.value("speed_mps",0.0);
        lane.cls=l.value("class","");
        for(const auto& p:l.at("points")) {
            const double x=p.at(0).get<double>(),y=p.at(1).get<double>(),z=p.size()>2?p.at(2).get<double>():0.0;
            if(!lane.points.empty() && std::hypot(x-lane.points.back().x,y-lane.points.back().y)<1e-6) continue;
            const double s=lane.points.empty()?0:lane.points.back().s+std::hypot(x-lane.points.back().x,y-lane.points.back().y);
            lane.points.push_back({x,y,z,s});
        }
        if(lane.points.size()<2) throw std::runtime_error("Lane "+lane.id+" has fewer than two points");
        lane.length=lane.points.back().s;
        if(l.contains("semaphores") && l.at("semaphores").is_array())
            for(const auto& s:l.at("semaphores")) {
                Semaphore sem;
                sem.s=s.value("s",0.0);sem.prefab=parse_uid(s.value("prefab",""));sem.number=uint32_t(s.value("semaphore",0));
                sem.type=s.value("semaphore_type","");sem.barrier=s.value("type","")=="toll_gate";
                // A slot the semaphore profile does not have: the game spawns no semaphore (world.hpp).
                if(sem.type=="UseProfile") continue;
                lane.semaphores.push_back(sem);
            }
        if(l.contains("player_blocked") && l.at("player_blocked").is_object()) {
            const auto& b=l.at("player_blocked");
            lane.player_blocked_s=b.contains("s") && b.at("s").is_number()?b.at("s").get<double>():0.0;
            if(b.contains("scheme")) lane.player_blocked_scheme=b.at("scheme").is_string()?b.at("scheme").get<std::string>():b.at("scheme").dump();
        }
        const double h0=std::atan2(lane.points[1].y-lane.points[0].y,lane.points[1].x-lane.points[0].x);
        const auto& e=lane.points[lane.points.size()-2];const auto& f=lane.points.back();
        lane.turn_deg=wrap(std::atan2(f.y-e.y,f.x-e.x)-h0)*180/std::numbers::pi;
        g.index_[lane.id]=int(g.lanes.size());
        g.lanes.push_back(std::move(lane));
    }
    const auto ids=[&](const nlohmann::json& a) {
        std::vector<int> out;
        if(a.is_array()) for(const auto& v:a) {const int i=g.find(v.get<std::string>());if(i>=0) out.push_back(i);}
        return out;
    };
    for(size_t i=0;i<lanes.size();++i) {
        auto& lane=g.lanes[i];const auto& l=lanes[i];
        lane.next=ids(l.value("next",nlohmann::json::array()));lane.prev=ids(l.value("prev",nlohmann::json::array()));
        if(l.contains("left") && l.at("left").is_string()) lane.left=g.find(l.at("left").get<std::string>());
        if(l.contains("right") && l.at("right").is_string()) lane.right=g.find(l.at("right").get<std::string>());
    }
    g.entries=ids(data.value("entries",nlohmann::json::array()));
    g.exits=ids(data.value("exits",nlohmann::json::array()));
    g.finish(dump_text);
    return g;
}

void Graph::finish(const std::string& dump_text) {
    build_grid();
    conflicts_of.assign(lanes.size(),{});
    if(!dump_text.empty()) build_conflicts_from_dump(dump_text);
    // Then the geometry for every pair of lanes of a prefab the dump gave no conflict for (all pairs
    // without the dump): the descriptor's records do not cover every crossing of two C1 lanes.
    std::map<uint64_t,std::vector<int>> by_prefab;
    for(int i=0;i<int(lanes.size());++i) if(lanes[size_t(i)].junction) by_prefab[lanes[size_t(i)].item].push_back(i);
    for(const auto& [prefab,list]:by_prefab) build_conflicts_geometric(prefab,list);
    for(int c=0;c<int(conflicts.size());++c) {conflicts_of[size_t(conflicts[size_t(c)].a)].push_back(c);conflicts_of[size_t(conflicts[size_t(c)].b)].push_back(c);}
    build_priorities();
    build_signals();
}

void Graph::build_grid() {
    grid_.clear();
    for(int i=0;i<int(lanes.size());++i) {
        std::set<int64_t> cells;
        const auto& pts=lanes[size_t(i)].points;
        for(size_t k=0;k<pts.size();++k) {
            // Points are at most 5 m apart: the cells of the points and of the segment midpoints.
            const auto add=[&](double x,double y) {cells.insert(cell_key(int64_t(std::floor(x/cell_)),int64_t(std::floor(y/cell_))));};
            add(pts[k].x,pts[k].y);
            if(k+1<pts.size()) add((pts[k].x+pts[k+1].x)/2,(pts[k].y+pts[k+1].y)/2);
        }
        for(const auto c:cells) grid_[c].push_back(i);
    }
}

Pose Graph::at(int lane,double s) const {
    const auto& p=lanes[size_t(lane)].points;
    if(s<=0) {const double h=std::atan2(p[1].y-p[0].y,p[1].x-p[0].x);return {p[0].x+s*std::cos(h),p[0].y+s*std::sin(h),p[0].z,h};}
    if(s>=p.back().s) {
        const auto& a=p[p.size()-2];const auto& b=p.back();const double h=std::atan2(b.y-a.y,b.x-a.x),e=s-b.s;
        return {b.x+e*std::cos(h),b.y+e*std::sin(h),b.z,h};
    }
    const auto it=std::upper_bound(p.begin(),p.end(),s,[](double v,const LanePoint& q){return v<q.s;});
    const auto& b=*it;const auto& a=*(it-1);
    const double t=(s-a.s)/std::max(1e-9,b.s-a.s);
    return {a.x+t*(b.x-a.x),a.y+t*(b.y-a.y),a.z+t*(b.z-a.z),std::atan2(b.y-a.y,b.x-a.x)};
}

double Graph::heading(int lane,double s) const {
    // Over +-1.5 m (the points are float32 and 1.5 m apart on roads).
    const auto a=at(lane,s-1.5),b=at(lane,s+1.5);
    return std::atan2(b.y-a.y,b.x-a.x);
}

Graph::Hit Graph::project(int lane,double x,double y,double from,double to) const {
    const auto& p=lanes[size_t(lane)].points;
    Hit best;best.lane=lane;
    for(size_t i=0;i+1<p.size();++i) {
        if(p[i+1].s<from || p[i].s>to) continue;
        const auto& a=p[i];const auto& b=p[i+1];
        const double dx=b.x-a.x,dy=b.y-a.y,l2=dx*dx+dy*dy;
        const double t=l2>0?std::clamp(((x-a.x)*dx+(y-a.y)*dy)/l2,0.0,1.0):0;
        const double d=std::hypot(x-a.x-t*dx,y-a.y-t*dy);
        if(d<best.d) {best.d=d;best.s=a.s+t*(b.s-a.s);best.heading=std::atan2(dy,dx);}
    }
    return best;
}

std::vector<Graph::Hit> Graph::near(double x,double y,double radius) const {
    std::set<int> seen;std::vector<Hit> out;
    const int64_t r=int64_t(std::ceil(radius/cell_));
    const int64_t cx=int64_t(std::floor(x/cell_)),cy=int64_t(std::floor(y/cell_));
    for(int64_t i=cx-r;i<=cx+r;++i) for(int64_t j=cy-r;j<=cy+r;++j) {
        const auto it=grid_.find(cell_key(i,j));
        if(it==grid_.end()) continue;
        for(const int lane:it->second) {
            if(!seen.insert(lane).second) continue;
            const auto h=project(lane,x,y);
            if(h.d<=radius) out.push_back(h);
        }
    }
    std::sort(out.begin(),out.end(),[](const Hit& a,const Hit& b){return a.d<b.d;});
    return out;
}

int Graph::signal_index(uint64_t prefab,uint32_t number) const {
    for(int i=0;i<int(signals.size());++i) if(signals[size_t(i)].prefab==prefab && signals[size_t(i)].number==number) return i;
    return -1;
}

// The dump (map_lane_provider --dump-junction): per prefab its curves (PriorityModifier) and the
// intersection records in groups (the group size in bits 4-7 of the first record's flags, the kind
// in bits 16-18 of the first record's). The point of each record (at_if_parameter: the position as
// a fraction of the curve, docs/39) projected onto the C1 lane of that curve gives s there.
void Graph::build_conflicts_from_dump(const std::string& text) {
    const auto data=nlohmann::json::parse(text);
    std::map<std::pair<uint64_t,int>,int> curve_lane;
    for(int i=0;i<int(lanes.size());++i) if(lanes[size_t(i)].junction) curve_lane[{lanes[size_t(i)].item,lanes[size_t(i)].rank}]=i;
    for(const auto& p:data.value("prefabs",nlohmann::json::array())) {
        const uint64_t prefab=parse_uid(p.value("uid",""));
        bool any=false;
        for(const auto& c:p.value("curves",nlohmann::json::array())) {
            const auto it=curve_lane.find({prefab,c.value("curve",-1)});
            if(it==curve_lane.end()) continue;
            auto& lane=lanes[size_t(it->second)];
            lane.priority=c.value("priority_modifier",0)&0xff;lane.priority_known=true;any=true;
        }
        if(!any) continue;
        ++dump_prefabs;
        const auto& records=p.value("intersections",nlohmann::json::array());
        for(size_t i=0;i<records.size();) {
            const auto flags=std::stoul(records[i].value("flags","0x0"),nullptr,16);
            const size_t size=std::max<size_t>(1,(flags>>4)&0xf);
            const int kind=int((flags>>16)&7);
            if(kind==0 || kind==2 || kind==4) {
                struct Rec {int lane;double s;double radius;};
                std::vector<Rec> group;
                for(size_t k=i;k<i+size && k<records.size();++k) {
                    const auto& r=records[k];
                    const auto it=curve_lane.find({prefab,r.value("curve",-1)});
                    if(it==curve_lane.end()) continue;
                    // The point read as a fraction of the curve (at_if_parameter), else as metres along it
                    // (at_if_metres: up to 1.3 m off, docs/39; the dump leaves the fraction out for most
                    // cross and merge records).
                    const auto usable=[&](const char* key) {return r.contains(key) && r.at(key).is_array() && r.at(key).size()>=2 && r.at(key)[0].is_number() && r.at(key)[1].is_number();};
                    const char* key=usable("at_if_parameter")?"at_if_parameter":usable("at_if_metres")?"at_if_metres":nullptr;
                    if(!key) continue;
                    const auto& pt=r.at(key);
                    const auto hit=project(it->second,pt[0].get<double>(),pt[1].get<double>());
                    if(hit.d>2.5) continue;
                    group.push_back({it->second,hit.s,r.value("radius",6.0)});
                }
                for(size_t a=0;a<group.size();++a) for(size_t b=a+1;b<group.size();++b) {
                    if(group[a].lane==group[b].lane) continue;
                    Conflict c;c.a=group[a].lane;c.b=group[b].lane;c.sa=group[a].s;c.sb=group[b].s;
                    c.radius=std::max(group[a].radius,group[b].radius);
                    c.kind=kind==0?Conflict::Cross:kind==2?Conflict::Merge:Conflict::CrossSameFlow;c.from_dump=true;
                    conflicts.push_back(c);++dump_records;
                }
            }
            i+=size;
        }
    }
}

// Without the dump: two lanes of the prefab that cross (away from a shared start) or end at the same
// point having started apart.
void Graph::build_conflicts_geometric(uint64_t,const std::vector<int>& list) {
    std::set<std::pair<int,int>> known;
    for(const auto& c:conflicts) known.insert(std::minmax(c.a,c.b));
    for(size_t i=0;i<list.size();++i) for(size_t j=i+1;j<list.size();++j) {
        if(known.count(std::minmax(list[i],list[j]))) continue;
        const auto& A=lanes[size_t(list[i])];const auto& B=lanes[size_t(list[j])];
        const bool same_start=std::hypot(A.points[0].x-B.points[0].x,A.points[0].y-B.points[0].y)<1.0;
        const bool same_end=std::hypot(A.points.back().x-B.points.back().x,A.points.back().y-B.points.back().y)<1.0;
        if(same_start && same_end) continue;
        // One continues the other (a chain): no conflict.
        if(std::find(A.next.begin(),A.next.end(),list[j])!=A.next.end() || std::find(B.next.begin(),B.next.end(),list[i])!=B.next.end()) continue;
        if(same_end) {
            Conflict c;c.a=list[i];c.b=list[j];c.sa=A.length;c.sb=B.length;c.radius=2*std::max(A.width,B.width);c.kind=Conflict::Merge;
            conflicts.push_back(c);++geometric_conflicts;continue;
        }
        for(size_t a=0;a+1<A.points.size();++a) {
            bool found=false;
            for(size_t b=0;b+1<B.points.size();++b) {
                double t,u;
                if(!cross(A.points[a],A.points[a+1],B.points[b],B.points[b+1],t,u)) continue;
                const double sa=A.points[a].s+t*(A.points[a+1].s-A.points[a].s),sb=B.points[b].s+u*(B.points[b+1].s-B.points[b].s);
                if(same_start && sa<3 && sb<3) continue;
                if(sa>A.length-1 && sb>B.length-1) continue;
                Conflict c;c.a=list[i];c.b=list[j];c.sa=sa;c.sb=sb;c.radius=2*std::max(A.width,B.width);c.kind=Conflict::Cross;
                conflicts.push_back(c);++geometric_conflicts;found=true;break;
            }
            if(found) break;
        }
    }
}

// Priorities: the dump's where known, else a guess from the turn. The priority a lane takes in a
// conflict: its own if non-zero, else the first non-zero along its chain in the prefab (the
// descriptor puts the value on the turning curves only; docs/39).
void Graph::build_priorities() {
    for(auto& lane:lanes) {
        if(!lane.junction || lane.priority_known) continue;
        const double t=lane.turn_deg;
        const int base=lane.route_item?12:6;
        lane.priority=std::abs(t)<30?base:t<0?base-1:base-2;
    }
    for(int i=0;i<int(lanes.size());++i) {
        auto& lane=lanes[size_t(i)];
        if(!lane.junction) continue;
        lane.effective_priority=lane.priority;
        if(lane.effective_priority) continue;
        // Forward first (the curves after the entry curve carry it), then backward.
        std::vector<int> frontier{i};std::set<int> seen{i};
        for(int depth=0;depth<6 && !lane.effective_priority && !frontier.empty();++depth) {
            std::vector<int> next;
            for(const int f:frontier) for(const int n:lanes[size_t(f)].next) {
                const auto& o=lanes[size_t(n)];
                if(!o.junction || o.item!=lane.item || !seen.insert(n).second) continue;
                if(o.priority) {lane.effective_priority=o.priority;break;}
                next.push_back(n);
            }
            frontier=next;
        }
        for(int p=i,depth=0;!lane.effective_priority && depth<6;++depth) {
            int up=-1;
            for(const int q:lanes[size_t(p)].prev) if(lanes[size_t(q)].junction && lanes[size_t(q)].item==lane.item) {up=q;break;}
            if(up<0) break;
            if(lanes[size_t(up)].priority) lane.effective_priority=lanes[size_t(up)].priority;
            p=up;
        }
    }
}

// Signals: every semaphore key on the lanes; each junction lane takes its own semaphore, else the one
// of its previous junction lane in the same prefab (the C1 file puts a chain's semaphore on its first
// curve only).
void Graph::build_signals() {
    for(int i=0;i<int(lanes.size());++i) {
        auto& lane=lanes[size_t(i)];
        for(const auto& s:lane.semaphores) {
            int k=signal_index(s.prefab,s.number);
            if(k<0) {
                const auto p=at(i,s.s);
                signals.push_back({s.prefab,s.number,s.type,s.barrier,p.x,p.y});
                k=int(signals.size())-1;
            }
            if(lane.signal<0) {lane.signal=k;lane.signal_lane=i;lane.signal_s=s.s;}
        }
    }
    // Inherit along chains (a few passes cover the longest chain in a prefab).
    for(int pass=0;pass<6;++pass)
        for(int i=0;i<int(lanes.size());++i) {
            auto& lane=lanes[size_t(i)];
            if(!lane.junction || lane.signal>=0) continue;
            for(const int p:lane.prev) {
                const auto& o=lanes[size_t(p)];
                if(o.junction && o.item==lane.item && o.signal>=0) {lane.signal=o.signal;lane.signal_lane=o.signal_lane;lane.signal_s=o.signal_s;break;}
            }
        }
}

} // namespace city
