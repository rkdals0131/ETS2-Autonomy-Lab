/// 검증 수준: 구성요소 시험
/// @covers ../ros2/src/ets2_autonomy/src/control/junction_path.hpp
// P2-4b: control/junction_path.hpp on synthetic 90 deg turns and on the P2-4a study's real city turns
// (research/junction_turn: lanes/manifest.json, the lane files, lanes/dumps/<city>.json for the junction's
// navigation curves, out/turns.csv and out/results.csv for comparison). The real part is skipped when
// the study's git-ignored lanes/ folder is absent.
//
//   junction_path_test [research/junction_turn]
#include "control/junction_path.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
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

namespace jp=junction_path;
using jp::Xy;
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

template<class F> static double median_ms(F&& f,int runs=7) {
    std::vector<double> ms;
    for(int i=0;i<runs;++i) {
        const auto t0=std::chrono::steady_clock::now();f();
        ms.push_back(std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count());
    }
    std::sort(ms.begin(),ms.end());
    return ms[ms.size()/2];
}

static void print_candidates(const jp::Plan& p) {
    std::printf("    shift delay | (a) tractor+margin  body | (b) trailer | (c) steering  R_min | valid\n");
    for(size_t i=0;i<p.candidates.size();++i) {
        const auto& c=p.candidates[i];
        std::printf("    %5.2f %5.1f | %18.2f %5.2f | %11.2f | %12.2f %6.1f | %s%s\n",c.shift_m,c.delay_m,c.tractor_out_m,c.tractor_body_out_m,c.trailer_out_m,
                    c.steering_rad,c.min_radius_m,c.tractor_inside?"yes":"no",i==p.chosen?"  <- chosen":"");
    }
}
static std::string spans_text(const jp::Plan& p) {
    std::string out;
    for(const auto& s:p.outside_own_lane) {
        char line[96];
        std::snprintf(line,sizeof line,"%s%s %.1f-%.1f %.2f%s%s",out.empty()?"":"; ",s.side>0?"L":"R",s.s,s.s_end,s.excess_m,s.tractor?" tractor":"",s.trailer?" trailer":"");
        out+=line;
    }
    return out.empty()?"-":out;
}

// The largest curvature change rate over arc length on a polyline between arc lengths from and to,
// measured as the plan measures paths (heading fit +-2 m, curvature over 3 m).
static double curvature_rate(const std::vector<Xy>& xy,double from,double to) {
    std::vector<double> arc(xy.size(),0),heading,curvature;
    for(size_t i=1;i<xy.size();++i) arc[i]=arc[i-1]+std::hypot(xy[i][0]-xy[i-1][0],xy[i][1]-xy[i-1][1]);
    jp::detail::headings(xy,arc,2,3,heading,curvature);
    double rate=0;
    for(size_t i=1;i<xy.size();++i) if(arc[i]>=from && arc[i]<=to && arc[i]>arc[i-1]) rate=std::max(rate,std::abs(curvature[i]-curvature[i-1])/(arc[i]-arc[i-1]));
    return rate;
}

static void synthetic() {
    std::cout<<"== Synthetic 90 deg turns, R 10 m, 4.5 m lane\n";
    const auto left=arc_turn(10,1);
    // Own band only: no candidate keeps the tractor in with its margin; the least-bad is the lane itself.
    const auto own=jp::plan(left.points,4.5,left.s,left.s_end,{});
    std::printf("  own band only: R %.2f, turn %.1f deg, clear %d, spans %s\n",own.lane_min_radius_m,own.turn_deg,own.clear?1:0,spans_text(own).c_str());
    print_candidates(own);
    check(own.turn && own.side==1,"left turn found");
    check(std::abs(own.turn_deg-90)<3,"turn angle 90");
    check(std::abs(own.lane_min_radius_m-10)<.6,"lane radius 10 m");
    check(own.candidates.size()==14,"7 shifts x 2 delays");
    check(!own.clear,"own band only: flagged (no tractor inside with its margin)");
    check(own.best().shift_m==0 && own.best().delay_m==0,"own band only: the least-bad is the lane");
    check(own.best().trailer_out_m>1.0,"own band only: the trailer leaves the band (P2-4a: 1.58 m at R 10)");
    const bool inner_trailer=std::any_of(own.outside_own_lane.begin(),own.outside_own_lane.end(),[](const jp::OwnLaneSpan& s){return s.side>0 && s.trailer && s.excess_m>1.0;});
    check(inner_trailer,"own band only: the trailer's span is on the inner (left) side");

    // With the outer lane (4.5 m to the right through the turn) the path may swing out into it.
    const auto outer=arc_turn(10,1,-4.5);
    const std::vector<jp::Band> bands{{outer.points,2.25}};
    const auto wide=jp::plan(left.points,4.5,left.s,left.s_end,bands);
    std::printf("  with the outer lane: clear %d, chosen shift %.2f delay %.1f, trailer %.2f -> %.2f m, path %+.2f m longer, spans %s\n",
                wide.clear?1:0,wide.best().shift_m,wide.best().delay_m,wide.candidates[0].trailer_out_m,wide.best().trailer_out_m,
                wide.length_delta_m,spans_text(wide).c_str());
    print_candidates(wide);
    check(wide.clear,"outer lane: a candidate keeps the tractor in");
    check(wide.candidates[0].shift_m==0 && wide.candidates[0].delay_m==0,"the first candidate is the lane");
    check(std::abs(wide.candidates[0].trailer_out_m-own.candidates[0].trailer_out_m)<1e-9,"the outer lane does not change the lane candidate's trailer");
    check(wide.best().tractor_inside,"outer lane: the chosen tractor keeps its margin");
    check(wide.best().shift_m>=.5 && wide.best().shift_m<=1.5,"outer lane: chosen shift 0.5-1.5 m");
    check(wide.best().trailer_out_m<=.05,"outer lane: the trailer stays in the region");
    const bool outer_tractor=std::any_of(wide.outside_own_lane.begin(),wide.outside_own_lane.end(),[](const jp::OwnLaneSpan& s){return s.side<0 && s.tractor;});
    check(outer_tractor,"outer lane: the tractor's span is on the outer (right) side");
    // Steering-rate bound on the ramp onto the shift (before the arc).
    const double ramp=std::max(8.0,std::cbrt(32*wide.best().shift_m/.03));
    const double rate=curvature_rate(wide.path,0,ramp-1);
    std::printf("  ramp onto the shift: %.1f m, largest curvature rate %.4f /m^2 (bound 0.03)\n",ramp,rate);
    check(rate<=.03*1.15,"ramp curvature rate within the steering-rate bound");
    // The spliced lane leaves and rejoins the lane at the path's ends (points every 0.25 m of lane).
    const auto spliced=jp::splice(left.points,wide);
    const jp::detail::Polyline lane(left.points);
    const auto off_lane=[&](const Xy& q) {
        double d=jp::kInf;
        for(size_t i=1;i<lane.p.size();++i) {
            const auto& a=lane.p[i-1];const auto& b=lane.p[i];
            const double dx=b[0]-a[0],dy=b[1]-a[1],t=std::clamp(((q[0]-a[0])*dx+(q[1]-a[1])*dy)/(dx*dx+dy*dy),0.0,1.0);
            d=std::min(d,std::hypot(q[0]-a[0]-t*dx,q[1]-a[1]-t*dy));
        }
        return d;
    };
    const auto a=lane.at(wide.best().s_from),b=lane.at(wide.best().s_to);
    check(off_lane(wide.path.front())<.01 && std::hypot(wide.path.front()[0]-a[0],wide.path.front()[1]-a[1])<.3,"path starts on the lane");
    check(off_lane(wide.path.back())<.01 && std::hypot(wide.path.back()[0]-b[0],wide.path.back()[1]-b[1])<.3,"path ends on the lane");
    check(spliced.size()>wide.path.size(),"spliced lane holds the path and the lane around it");

    // Only a 1 m strip beyond the outer edge (a hard shoulder): the tractor's margin bounds the shift,
    // and the trailer excursion is traded down only that far.
    const auto strip=arc_turn(10,1,-2.75);
    const auto narrow=jp::plan(left.points,4.5,left.s,left.s_end,{{strip.points,.5}});
    std::printf("  with a 1 m strip outside: clear %d, chosen shift %.2f delay %.1f, trailer %.2f -> %.2f m\n",narrow.clear?1:0,narrow.best().shift_m,
                narrow.best().delay_m,narrow.candidates[0].trailer_out_m,narrow.best().trailer_out_m);
    print_candidates(narrow);
    check(narrow.clear && narrow.best().shift_m>=.5 && narrow.best().shift_m<=1.0,"1 m strip: chosen shift 0.5-1 m");
    check(narrow.best().trailer_out_m<narrow.candidates[0].trailer_out_m-.4 && narrow.best().trailer_out_m>.2,"1 m strip: the trailer excursion drops but stays");
    const double ms=median_ms([&]{(void)jp::plan(left.points,4.5,left.s,left.s_end,bands);});
    std::printf("  one plan (14 candidates): %.2f ms (median of 7)\n",ms);
    check(ms<10,"one plan under 10 ms");

    // Mirror: a right turn with the outer lane on its left chooses the same.
    const auto right=arc_turn(10,-1),right_outer=arc_turn(10,-1,4.5);
    const auto mirror=jp::plan(right.points,4.5,right.s,right.s_end,{{right_outer.points,2.25}});
    std::printf("  right turn mirrored: side %d, shift %.2f delay %.1f, trailer %.3f (left %.3f)\n",mirror.side,mirror.best().shift_m,mirror.best().delay_m,mirror.best().trailer_out_m,wide.best().trailer_out_m);
    check(mirror.side==-1 && std::abs(mirror.turn_deg+90)<3,"right turn found");
    check(mirror.chosen==wide.chosen && std::abs(mirror.best().trailer_out_m-wide.best().trailer_out_m)<.01,"mirror chooses the same");

    // No turn on a straight lane.
    const std::vector<Xy> straight{{0,0},{50,0},{100,0}};
    check(!jp::plan(straight,4.5,40,60,{}).turn,"straight lane: no turn");

    // Speed cap (P2-4c): sqrt(1.0 R), floor 8 km/h.
    const double cap85=jp::junction_speed_cap(8.5)*3.6,cap4=jp::junction_speed_cap(4.0)*3.6;
    std::printf("  speed cap: R 8.5 m %.2f km/h, R 4 m %.2f km/h, own-band plan %.2f km/h (R %.2f), outer-lane plan %.2f km/h (R %.2f)\n",
                cap85,cap4,jp::junction_speed_cap(own)*3.6,own.best().min_radius_m,jp::junction_speed_cap(wide)*3.6,wide.best().min_radius_m);
    check(std::abs(cap85-10.5)<.05,"cap at R 8.5 m: 10.5 km/h");
    check(std::abs(cap4-8)<1e-9,"cap at R 4 m: the 8 km/h floor");
    check(std::isinf(jp::junction_speed_cap(jp::kInf)) && std::isinf(jp::junction_speed_cap(jp::plan(straight,4.5,40,60,{}))),"no cap without a turn");
    check(std::abs(jp::min_radius(left.points,left.s,left.s_end)-own.lane_min_radius_m)<.05,"min_radius as the plan measures");

    // Scene file bands.
    const auto scene=nlohmann::json::parse(R"({"frame_id":"world","lines":[
        {"kind":"junction","s0":0,"points":[[0,0,0],[10,0,0]]},
        {"kind":"centre","s0":0,"points":[[0,2,0],[10,2,0]]},
        {"kind":"lane","s0":0,"points":[[0,-2,0],[10,-2,0]]},
        {"kind":"edge","s0":0,"points":[[0,5,0],[10,5,0]]},
        {"kind":"junction","s0":0,"points":[[500,0,0],[510,0,0]]}]})");
    const auto from_scene=jp::bands_from_scene(scene,4.5,{{5,0}},60);
    check(from_scene.size()==3,"scene: junction, centre and lane lines near the turn");
    check(from_scene.size()==3 && from_scene[0].half_width==2.25 && from_scene[1].half_width==4.5 && from_scene[2].half_width==4.5,"scene: half widths");
}

// ---------------------------------------------------------------- real turns (P2-4a study)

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
static std::vector<jp::Band> prefab_bands(const nlohmann::json& dump,const std::string& uid,double half,double road_m=30) {
    std::vector<jp::Band> out;
    for(const auto& p:dump.at("prefabs")) {
        if(p.at("uid")!=uid) continue;
        for(const auto& c:p.at("curves")) {
            if(c.value("allowed_vehicles",std::string())=="SmallVehicles") continue;
            jp::Band band;band.half_width=half;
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
    const auto manifest=read_json(manifest_file);
    const auto turns=csv_by_case(dir/"out"/"turns.csv");
    const auto study=csv_by_case(dir/"out"/"results.csv","mpc_10");
    std::map<std::string,nlohmann::json> dumps;
    std::cout<<"== Real turns (P2-4a lanes; region: the prefab's navigation curves +- half the lane width, node curves continued 30 m)\n";
    std::printf("%-46s %-10s %4s %4s | %5s %5s | %5s %4s | %5s %5s | %5s %5s %5s | %5s %5s | %5s %5s | %5s\n",
                "turn","kind","deg","w","R","R_st","shift","dly","trl0","trl","(a)","body","clear","tin0","tin_s","tout0","tout_s","ms");
    std::vector<double> times,d_trailer,d_tractor,d_radius;
    int planned=0,cleared=0,inside=0;
    std::vector<std::pair<std::string,jp::Plan>> details;
    for(const auto& m:manifest) {
        const std::string id=m.at("id"),country=m.at("country");
        const double width=m.at("lane_width_m"),s=m.at("s"),s_end=m.at("s_end");
        const auto lane_json=read_json(dir/m.at("lane").get<std::string>());
        std::vector<Xy> lane;
        for(const auto& q:lane_json.at("points")) lane.push_back({q.at(0).get<double>(),q.at(1).get<double>()});
        std::vector<jp::Band> bands;
        if(country!="REF") {
            const std::string city=m.at("city");
            if(!dumps.count(city)) dumps[city]=read_json(dir/"lanes"/"dumps"/(city+".json"));
            bands=prefab_bands(dumps[city],m.at("prefab").get<std::string>(),width/2);
            check(!bands.empty(),id+": prefab curves in the dump");
        }
        jp::Plan p;
        const double ms=median_ms([&]{p=jp::plan(lane,width,s,s_end,bands);},5);
        const auto tu=turns.find(id);
        const double r_s=tu!=turns.end()?tu->second.at("r_min_raw_m"):NAN;
        if(std::isfinite(r_s) && r_s>=20) {   // no lane radius under 20 m: nothing to plan
            std::printf("%-46s no turn under R 20 m (study R %.1f)\n",id.c_str(),r_s);
            check(!p.turn,id+": no turn");
            continue;
        }
        check(p.turn,id+": turn found");
        if(!p.turn) continue;
        ++planned;times.push_back(ms);
        if(p.clear) ++cleared;
        if(p.clear && p.best().trailer_out_m<=0) ++inside;
        const auto& base=p.candidates[0];
        // Own band, zero shift: trailer over the inner edge, tractor over the outer edge (the turn's side).
        const auto& ob=p.baseline_own_lane;
        const double tin=p.side>0?ob.trailer_left:ob.trailer_right,tout=p.side>0?ob.tractor_right:ob.tractor_left;
        const auto st=study.find(id);
        const double tin_s=st!=study.end()?st->second.at("trailer_inner_m"):NAN,tout_s=st!=study.end()?st->second.at("tractor_outer_m"):NAN;
        const std::string kind=m.at("kind");
        const double deg=m.at("turn_deg");
        std::printf("%-46s %-10s %4.0f %4.1f | %5.1f %5.1f | %5.2f %4.1f | %5.2f %5.2f | %5.2f %5.2f %5s | %5.2f %5.2f | %5.2f %5.2f | %5.2f\n",
                    id.c_str(),kind.c_str(),deg,width,p.lane_min_radius_m,r_s,p.best().shift_m,p.best().delay_m,base.trailer_out_m,p.best().trailer_out_m,
                    p.best().tractor_out_m,p.best().tractor_body_out_m,p.clear?"yes":"NO",tin,tin_s,tout,tout_s,ms);
        if(kind!="roundabout" && std::isfinite(tin_s)) {d_trailer.push_back(tin-tin_s);d_tractor.push_back(tout-tout_s);}
        if(std::isfinite(r_s)) d_radius.push_back(p.lane_min_radius_m-r_s);
        if(id=="de_kassel_ger_r1_x_r1_t_narrow_02R" || id=="fr_lille_fr_r2_x_r1_t_enter_21R") details.emplace_back(id,p);
    }
    if(planned==0) return;
    const auto absmax=[](const std::vector<double>& v){double m=0;for(const double x:v) m=std::max(m,std::abs(x));return m;};
    std::vector<double> abs_trailer;for(const double x:d_trailer) abs_trailer.push_back(std::abs(x));
    std::printf("  columns: R/R_st lane min radius here / study (turns.csv r_min_raw_m); shift/dly chosen; trl0/trl trailer outside the region,"
                " zero shift / chosen; (a) chosen tractor + 0.35 m margin outside the region (0: clear), body the same without the margin;"
                " tin0/tin_s trailer over the own band's inner edge, zero shift here / study MPC 10 km/h (results.csv mpc_10); tout0/tout_s"
                " tractor over the outer edge, same; ms one plan (median of 5)\n");
    std::printf("  %d turns planned, %d clear (tractor in with margin), %d with the trailer fully inside the region\n",planned,cleared,inside);
    std::printf("  plan time median %.2f ms, max %.2f ms\n",median(times),*std::max_element(times.begin(),times.end()));
    std::printf("  zero shift vs study (T/X turns, %zu): trailer inner median %+.2f m (|max| %.2f), tractor outer median %+.2f m (|max| %.2f); radius median %+.2f m (|max| %.2f)\n",
                d_trailer.size(),median(d_trailer),absmax(d_trailer),median(d_tractor),absmax(d_tractor),median(d_radius),absmax(d_radius));
    check(planned>=5,"at least 5 real turns planned");
    check(median(times)<10,"real turns: median plan time under 10 ms");
    check(median(abs_trailer)<.25,"real turns: zero-shift trailer inner excursion within 0.25 m of the study (median)");
    for(const auto& [id,p]:details) {
        const auto& o=p.own_lane;const auto& b=p.baseline_own_lane;
        std::printf("  %s: side %+d, speed cap %.1f km/h (R %.1f), own band left/right: tractor %.2f/%.2f trailer %.2f/%.2f (zero shift: %.2f/%.2f %.2f/%.2f)\n"
                    "    outside the own band: %s\n",id.c_str(),p.side,jp::junction_speed_cap(p)*3.6,p.best().min_radius_m,o.tractor_left,o.tractor_right,
                    o.trailer_left,o.trailer_right,b.tractor_left,b.tractor_right,b.trailer_left,b.trailer_right,spans_text(p).c_str());
        print_candidates(p);
    }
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
    std::cout<<"junction_path: all checks passed\n";
    return 0;
}
