/// 검증 수준: 구성요소 시험
/// @covers ../ros2/src/ets2_autonomy/src/control/turn_space.hpp
/// @covers ../ros2/src/ets2_autonomy/src/control/rig_path.hpp
/// @covers ../ros2/src/ets2_autonomy/src/control/junction_geometry.hpp
// The path through a junction turn (control/turn_space.hpp's edges, control/rig_path.hpp's path) on synthetic
// 90 deg turns and on real city turns (research/junction_turn: lanes/manifest.json, the lane files,
// lanes/dumps/<city>.json for the junction's navigation curves, out/turns.csv and out/results.csv for
// comparison). The bodies are measured by rolling a tractrix along the path (junction_geometry::detail::roll),
// which shares nothing with the path's solver. The real part is skipped when the git-ignored lanes/ folder is absent.
//
//   turn_path_test [research/junction_turn]
#include "control/junction_geometry.hpp"
#include "control/rig_path.hpp"
#include "control/turn_space.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

namespace jg=junction_geometry;
using jg::Xy;
namespace fs=std::filesystem;
constexpr double pi=std::numbers::pi;

static int failures=0;
static void check(bool ok,const std::string& what) {
    if(!ok) {std::cerr<<"FAIL "<<what<<"\n";++failures;}
}

// Straight `before` m along +x, a 90 deg arc of radius r to `side` (+1 left), straight `after` m;
// points every `spacing` m (as make_lanes.py's reference arcs), offset `lateral` m to the left.
struct Turn {std::vector<Xy> points;double s=0,s_end=0;};
static Turn arc_turn(double r,int side,double lateral=0,double before=60,double after=60,double spacing=1.5) {
    Turn t;
    const double arc=r*pi/2,total=before+arc+after;
    for(int k=0;k*spacing<=total+1e-9;++k) {
        const double s=k*spacing;
        double x,y,h;
        if(s<=before) {x=s;y=0;h=0;}
        else if(s<=before+arc) {const double th=(s-before)/r;x=before+r*std::sin(th);y=side*(r-r*std::cos(th));h=side*th;}
        else {x=before+r;y=side*(r+s-before-arc);h=side*pi/2;}
        t.points.push_back({x-lateral*std::sin(h),y+lateral*std::cos(h)});
    }
    t.s=before;t.s_end=before+arc;
    return t;
}

// The farthest the bodies get outside the junction's lanes and over the lane's edges, + in the turn's direction.
struct Bodies {double tractor=0,trailer=0,trailer_inner=-1e9,tractor_outer=-1e9,trailer_outer=-1e9;};
struct Driven {bool turn=false,wide=false;Bodies lane,path;double offset=0;int side=0;};

static Bodies roll(const std::vector<Xy>& path,const std::vector<Xy>& lane,double width,double from,double to,const std::vector<jg::Band>& bands,int side) {
    const jg::Settings set;const jg::Vehicle v;
    auto all=bands;all.push_back({lane,width/2});
    const jg::detail::Region region(all,8,set.seam_m);
    const auto track=jg::detail::sample(jg::detail::Polyline(lane),-20,jg::detail::Polyline(lane).s.back()+20,set);
    const auto t=jg::detail::sample(jg::detail::Polyline(path),from,to,set);
    const jg::detail::Path p{t.p,t.s,t.s,t.heading,t.curvature};
    const auto tractor=jg::detail::outline(v.front,-v.cab_rear,v.cab_half_width,.5),trailer=jg::detail::outline(v.trailer_front,-v.trailer_rear,v.trailer_half_width,.5);
    Bodies out;
    jg::detail::roll(p,v,set,from+15,to,[&](size_t i,double x,double y,double ca,double sa,double hx,double hy,double cb,double sb) {
        const auto inward=[&](const Xy& q) {
            return jg::detail::project(track,q,{track.index(p.lane_s[i]),track.index(p.lane_s[i]+4),track.index(p.lane_s[i]-8),track.index(p.lane_s[i]-14)}).offset*side;
        };
        for(const auto& q:tractor) {
            const Xy w{x+ca*q[0]-sa*q[1],y+sa*q[0]+ca*q[1]};
            out.tractor=std::max(out.tractor,region.distance(w[0],w[1]));out.tractor_outer=std::max(out.tractor_outer,-inward(w)-width/2);
        }
        for(const auto& q:trailer) {
            const Xy w{hx+cb*q[0]-sb*q[1],hy+sb*q[0]+cb*q[1]};
            const double in=inward(w);
            out.trailer=std::max(out.trailer,region.distance(w[0],w[1]));
            out.trailer_inner=std::max(out.trailer_inner,in-width/2);out.trailer_outer=std::max(out.trailer_outer,-in-width/2);
        }
    });
    return out;
}

// The path through the turn between lane distances s and s_end, as junction_turn plans it: in the lane's outer
// edge, or with beside_m of the next lane where that brings the bodies 0.3 m less over the edges.
static Driven drive(const std::vector<Xy>& xy,double width,double s,double s_end,const std::vector<jg::Band>& bands) {
    Driven out;
    LanePath lane(xy,width);lane.path_id=7;
    const auto space=control::TurnSpace::of(lane,s,s_end,bands);
    if(!space) return out;
    out.turn=true;out.side=-space->outer_side();
    control::RigPath::Input in;
    in.lane=&lane;in.trailer=true;in.speed=4;in.s=std::max(0.,space->from()-30);in.length_m=space->to()+20-in.s;
    control::RigPath paths[2];bool solved[2]{};
    for(const bool wide:{false,true}) {
        in.wanted=[&](double at) {
            const auto e=space->edges(at,wide);
            return e?control::RigPath::Wanted{{},.4,e->left,e->right,e->tractor_left,e->tractor_right,width/2,-width/2}:control::RigPath::Wanted{{},.4,width/2,-width/2};
        };
        solved[wide]=paths[wide].update(in);
    }
    check(solved[0] && solved[1],"a path through the turn");
    if(!solved[0] || !solved[1]) return out;
    out.wide=paths[1].over_m(space->from())<paths[0].over_m(space->from())-.3;
    std::vector<Xy> path;
    for(double at=in.s;at<=in.s+in.length_m;at+=.5) {
        const auto q=lane.local(at);const double o=paths[out.wide].offset_at(at,7,0).value_or(0);
        path.push_back({q.x-std::sin(q.heading)*o,q.y+std::cos(q.heading)*o});out.offset=std::max(out.offset,-o*out.side);
    }
    // Some of the study's lanes end just behind the turn.
    const double from=std::max(0.,space->from()-20),to=std::min(space->to()+18,lane.points.back().s-6);
    out.lane=roll(xy,xy,width,from,to,bands,out.side);out.path=roll(path,xy,width,from-in.s,to-in.s,bands,out.side);
    return out;
}
static void print(const std::string& name,const Driven& d) {
    std::printf("%-46s %s %4.2f m out | outside the junction's lanes: tractor %4.2f -> %4.2f, trailer %4.2f -> %4.2f | over the lane's outer edge: %5.2f, %5.2f\n",
                name.c_str(),d.wide?"wide":"own ",d.offset,d.lane.tractor,d.path.tractor,d.lane.trailer,d.path.trailer,d.path.tractor_outer,d.path.trailer_outer);
}

static void synthetic() {
    std::cout<<"== Synthetic 90 deg turns, R 10 m, 4.5 m lane (driven on the lane's middle -> on the path)\n";
    const auto left=arc_turn(10,1),outer=arc_turn(10,1,-4.5);
    const auto own=drive(left.points,4.5,left.s,left.s_end,{});
    print("own band only",own);
    check(own.turn && own.side==1 && !own.wide,"own band only: a left turn in the lane");
    // The trailer's middle on the circle its axle keeps: sqrt(10^2 + 0.513^2 - 7.937^2) = 6.10 m from the centre
    // in the end, 1.25 m less for its side and the lane's inner edge at 7.75 m: 2.90 m at most, 1.5-1.7 m after 90 deg.
    check(own.lane.trailer>1.4 && own.lane.trailer<2.9,"on the lane's middle the trailer leaves the band");
    check(own.path.trailer<own.lane.trailer-.3,"own band only: the path keeps the trailer farther in");
    check(own.path.tractor<.1,"own band only: the tractor stays in");
    const auto wide=drive(left.points,4.5,left.s,left.s_end,{{outer.points,2.25}});
    print("with the outer lane",wide);
    check(wide.wide && wide.path.trailer<own.path.trailer-.5 && wide.path.tractor<.05,"outer lane: with it the trailer cuts less");
    check(wide.path.tractor_outer<1.1 && wide.path.trailer_outer<1.1,"outer lane: at most 1 m of it");
    const auto right=arc_turn(10,-1),right_outer=arc_turn(10,-1,4.5);
    const auto mirror=drive(right.points,4.5,right.s,right.s_end,{{right_outer.points,2.25}});
    print("right turn mirrored",mirror);
    check(mirror.side==-1 && mirror.wide && std::abs(mirror.offset-wide.offset)<.02 && std::abs(mirror.path.trailer-wide.path.trailer)<.02,"the mirrored turn is driven the same");
    check(!drive({{0,0},{50,0},{100,0}},4.5,40,60,{}).turn,"straight lane: no turn");

    check(std::abs(jg::junction_speed_cap(8.5)*3.6-10.5)<.05,"cap at R 8.5 m: sqrt(1.0 R), 10.5 km/h");
    check(std::abs(jg::junction_speed_cap(4.0)*3.6-8)<1e-9,"cap at R 4 m: the 8 km/h floor");
    check(std::isinf(jg::junction_speed_cap(jg::kInf)),"no cap without a turn");
    check(std::abs(jg::min_radius(left.points,left.s,left.s_end)-10)<.6,"min_radius on the arc");

    // Scene file bands.
    const auto scene=nlohmann::json::parse(R"({"frame_id":"world","lines":[
        {"kind":"junction","s0":0,"points":[[0,0,0],[10,0,0]]},
        {"kind":"centre","s0":0,"points":[[0,2,0],[10,2,0]]},
        {"kind":"lane","s0":0,"points":[[0,-2,0],[10,-2,0]]},
        {"kind":"edge","s0":0,"points":[[0,5,0],[10,5,0]]},
        {"kind":"junction","s0":0,"points":[[500,0,0],[510,0,0]]}]})");
    const auto from_scene=jg::bands_from_scene(scene,4.5,{{5,0}},60);
    check(from_scene.size()==3,"scene: junction, centre and lane lines near the turn");
    check(from_scene.size()==3 && from_scene[0].half_width==2.25 && from_scene[1].half_width==4.5 && from_scene[2].half_width==4.5,"scene: half widths");
}

// ---------------------------------------------------------------- real turns

static nlohmann::json read_json(const fs::path& file) {
    std::ifstream in(file);
    if(!in) throw std::runtime_error("Cannot open "+file.string());
    nlohmann::json j;in>>j;return j;
}
static std::vector<std::vector<std::string>> read_csv(const fs::path& file) {
    std::vector<std::vector<std::string>> rows;
    std::ifstream in(file);std::string line;
    while(std::getline(in,line)) {
        std::vector<std::string> row;std::stringstream ss(line);std::string item;
        while(std::getline(ss,item,',')) row.push_back(item);
        rows.push_back(row);
    }
    return rows;
}
// Column values by case id (first column) for rows passing `keep`.
static std::map<std::string,std::map<std::string,double>> csv_by_case(const fs::path& file,const std::string& variant="") {
    std::map<std::string,std::map<std::string,double>> out;
    const auto rows=read_csv(file);
    if(rows.empty()) return out;
    const auto& head=rows[0];
    for(size_t r=1;r<rows.size();++r) {
        const auto& row=rows[r];
        if(row.size()!=head.size()) continue;
        if(!variant.empty() && row[1]!=variant) continue;
        for(size_t c=1;c<head.size();++c) {
            try {out[row[0]][head[c]]=std::stod(row[c]);} catch(...) {}
        }
    }
    return out;
}

// The junction's navigation curves from the provider dump (small-vehicle-only ones left out, as the
// scene file does). The dump has no roads: curves that start or end at a prefab node are continued
// straight for `road_m`, standing in for the road's lanes beyond the node (the scene's lane/centre lines).
static std::vector<jg::Band> prefab_bands(const nlohmann::json& dump,const std::string& uid,double half,double road_m=30) {
    std::vector<jg::Band> out;
    for(const auto& p:dump.at("prefabs")) {
        if(p.at("uid")!=uid) continue;
        for(const auto& c:p.at("curves")) {
            if(c.value("allowed_vehicles",std::string())=="SmallVehicles") continue;
            jg::Band band;band.half_width=half;
            for(const auto& q:c.at("points")) band.points.push_back({q.at(0).get<double>(),q.at(1).get<double>()});
            if(band.points.size()>=2) {
                const auto extend=[&](const Xy& a,const Xy& b) {   // from b away from a
                    const double dx=b[0]-a[0],dy=b[1]-a[1],d=std::hypot(dx,dy);
                    return Xy{b[0]+road_m*dx/d,b[1]+road_m*dy/d};
                };
                if(c.at("prev").empty()) band.points.insert(band.points.begin(),extend(band.points[1],band.points[0]));
                if(c.at("next").empty()) band.points.push_back(extend(band.points[band.points.size()-2],band.points.back()));
            }
            out.push_back(std::move(band));
        }
    }
    return out;
}

static double median(std::vector<double> v) {
    if(v.empty()) return NAN;
    std::sort(v.begin(),v.end());
    return v.size()%2?v[v.size()/2]:(v[v.size()/2-1]+v[v.size()/2])/2;
}

static void real_turns(const fs::path& dir) {
    const auto manifest_file=dir/"lanes"/"manifest.json";
    if(!fs::exists(manifest_file)) {std::cout<<"== Real turns: skipped ("<<manifest_file.string()<<" absent)\n";return;}
    const auto study=csv_by_case(dir/"out"/"results.csv","mpc_10");
    std::map<std::string,nlohmann::json> dumps;
    std::cout<<"== Real turns (region: the prefab's navigation curves +- half the lane width, node curves continued 30 m)\n";
    std::vector<double> against_study;
    Bodies lane,path;int turns=0;
    for(const auto& m:read_json(manifest_file)) {
        const std::string id=m.at("id");
        const double width=m.at("lane_width_m");
        const auto lane_json=read_json(dir/m.at("lane").get<std::string>());
        std::vector<Xy> xy;
        for(const auto& q:lane_json.at("points")) xy.push_back({q.at(0).get<double>(),q.at(1).get<double>()});
        std::vector<jg::Band> bands;
        if(m.at("country")!="REF") {
            const std::string city=m.at("city");
            if(!dumps.count(city)) dumps[city]=read_json(dir/"lanes"/"dumps"/(city+".json"));
            bands=prefab_bands(dumps[city],m.at("prefab").get<std::string>(),width/2);
            check(!bands.empty(),id+": prefab curves in the dump");
        }
        const auto d=drive(xy,width,m.at("s"),m.at("s_end"),bands);
        if(!d.turn) {std::printf("%-46s no turn under R 20 m\n",id.c_str());continue;}
        print(id,d);
        ++turns;
        lane.tractor+=d.lane.tractor;lane.trailer+=d.lane.trailer;path.tractor+=d.path.tractor;path.trailer+=d.path.trailer;
        check(std::max(d.path.tractor,d.path.trailer)<std::max(d.lane.tractor,d.lane.trailer)+.2,id+": the body farthest outside");
        if(const auto st=study.find(id);st!=study.end() && m.at("kind")!="roundabout") against_study.push_back(std::abs(d.lane.trailer_inner-st->second.at("trailer_inner_m")));
    }
    if(!turns) return;
    std::printf("  mean of %d turns outside the junction's lanes: tractor %.2f -> %.2f m, trailer %.2f -> %.2f m\n",turns,lane.tractor/turns,path.tractor/turns,lane.trailer/turns,path.trailer/turns);
    check(turns>=5,"at least 5 real turns");
    check(path.trailer<lane.trailer && path.tractor<=lane.tractor+.05*turns,"the path keeps the bodies in the junction's lanes better than the lane's middle");
    // The roll itself, on the lane's middle, against the study's closed loop at 10 km/h (its own plant and controller).
    std::printf("  on the lane's middle, the trailer over the inner edge against the study: median %.2f m off\n",median(against_study));
    check(median(against_study)<.25,"the roll within 0.25 m of the study (median)");
}

int main(int argc,char** argv) {
    try {
        synthetic();
        real_turns(argc>1?fs::path(argv[1]):fs::path("research/junction_turn"));
    } catch(const std::exception& e) {
        std::cerr<<"FAIL exception: "<<e.what()<<"\n";
        return 1;
    }
    if(failures) {std::cerr<<failures<<" check(s) failed\n";return 1;}
    std::cout<<"turn_path: all checks passed\n";
    return 0;
}
