/// 검증 수준: 구성요소 시험
/// @covers ../ros2/src/ets2_autonomy/src/control/rig_model.hpp
/// @covers ../ros2/src/ets2_autonomy/src/control/trajectory.hpp
/// @covers ../ros2/src/ets2_autonomy/src/planning/yard_map.hpp
/// @covers ../ros2/src/ets2_autonomy/src/planning/yard_planner.hpp
// Coupling plans of the yard planner (planning/yard_planner.hpp) on synthetic yards shaped after two
// recorded couplings, with expected values from hand geometry and the game's coupling window.
//
//   Yard "han": han_expo Hannover (game 1.62.3.3 yard file), a 115 m x 55 m rectangle, the yard road along
//   its north side 40 m from the south edge, the strip beyond 50.4 m blocked, a building at the east end,
//   three Load spots side by side with the trailers' noses north and one more at the west end.
//   Yard "rot": sellplan Rotterdam turned so the trailer's nose points north: a neighbouring trailer 5 m to
//   its left and 5.35 m further back, a building behind the trailers' rear ends.
//
// Game facts: the game couples with the fifth wheel within 1.0 m of the kingpin horizontally and an
// articulation within 108 deg (research/job_target/README.md); it coupled at 0.55 m and refused at 1.1 m.
//
//   yard_couple_test [--grid part] [--compare]
//       --grid part: 16 of the start grid's 72 starts.
//       --compare: also plans every case with the first closed-loop goal accepted (no checks on it).
#include "control/rig_model.hpp"
#include "control/trajectory.hpp"
#include "planning/yard_map.hpp"
#include "planning/yard_planner.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <limits>
#include <memory>
#include <numbers>
#include <string>
#include <tuple>
#include <vector>

namespace {

constexpr double pi=std::numbers::pi;
constexpr double deg=pi/180;

int failures=0;
void check(bool ok,const std::string& what) {
    std::cout<<(ok?"ok   ":"FAIL ")<<what<<"\n";
    if(!ok) ++failures;
}

planning::YardPolygon rect(double x0,double y0,double x1,double y1) {return {{x0,y0},{x1,y0},{x1,y1},{x0,y1}};}

planning::YardSpot load_spot(int index,double x,double y,double yaw) {
    planning::YardSpot s;s.index=index;s.depot=planning::YardDepot::Load;s.x=x;s.y=y;s.yaw=yaw;
    return s;
}

planning::YardMap han_map() {
    planning::YardMap m;m.company="han_expo";m.city="hannover";
    m.outlines.push_back(rect(0,0,115,55));
    m.obstacles.push_back(rect(0,50.4,115,55));
    m.obstacles.push_back(rect(91.3,7.9,104.6,22.0));
    m.yard_roads.push_back({{0,40},{115,40}});
    m.entrances.push_back({0,40,0});
    m.entrances.push_back({115,40,pi});
    m.spots={load_spot(0,67.3,5.5,pi/2),load_spot(1,78.2,5.5,pi/2),load_spot(2,84.5,5.5,pi/2),load_spot(3,4.6,29.7,0)};
    return m;
}

planning::YardMap rot_map() {
    planning::YardMap m;m.company="sellplan";m.city="rotterdam";
    m.outlines.push_back(rect(0,0,90,75));
    m.obstacles.push_back(rect(10,0,80,9.5));
    m.yard_roads.push_back({{70,75},{70,20}});
    m.entrances.push_back({70,75,-pi/2});
    m.spots={load_spot(0,40,10,pi/2),load_spot(1,35,4.65,pi/2)};
    return m;
}

struct Yard {
    planning::YardMap map;
    std::shared_ptr<planning::YardWorld> world;
    planning::YardGoal goal;
    double kx=0,ky=0,kyaw=0;   // the kingpin
};

Yard make_yard(planning::YardMap map,const control::RigModel& model) {
    Yard y;y.map=std::move(map);
    const auto grid=planning::build_yard_grid(y.map);
    const auto& spot=y.map.spots[0];
    y.world=std::make_shared<planning::YardWorld>(planning::build_yard_world(grid,y.map,spot,true,model.trailer_rear_m));
    y.kx=spot.x+model.trailer_rear_m*std::cos(spot.yaw);y.ky=spot.y+model.trailer_rear_m*std::sin(spot.yaw);y.kyaw=spot.yaw;
    y.goal={planning::YardMode::Couple,y.kx,y.ky,y.kyaw};
    return y;
}

// base_link `ahead` m before the kingpin along the trailer, `left` m to its left, heading `rel` from the trailer's.
planning::YardStart start_at(const Yard& y,double ahead,double left,double rel) {
    const double ux=std::cos(y.kyaw),uy=std::sin(y.kyaw);
    return {y.kx+ahead*ux-left*uy,y.ky+ahead*uy+left*ux,control::wrap_angle(y.kyaw+rel),0,0};
}

struct Metrics {
    double length=0,forward=0,reverse=0,turn=0,max_reverse_turn=0;int switches=0;
    double max_reverse_run_turn=0;   // reversing summed across forward moves shorter than 5 m
    double fifth_wheel_to_kingpin=0,articulation=0;
};

Metrics metrics(const planning::YardPlan& p,const Yard& y,const control::RigModel& m) {
    Metrics r;
    const auto segs=control::segments(p.trajectory);
    r.switches=int(segs.size())-1;
    double run=0;
    for(const auto& seg:segs) {
        const double len=seg.back().s_m-seg.front().s_m;
        double turn=0;
        for(std::size_t k=1;k<seg.size();++k) turn+=std::abs(control::wrap_angle(seg[k].yaw_rad-seg[k-1].yaw_rad));
        r.length+=len;r.turn+=turn;
        if(seg.front().direction<0) {r.reverse+=len;r.max_reverse_turn=std::max(r.max_reverse_turn,turn);run+=turn;r.max_reverse_run_turn=std::max(r.max_reverse_run_turn,run);}
        else {r.forward+=len;if(len>=5-.01) run=0;}
    }
    const auto& e=p.trajectory.points.back();
    const double b=m.fifth_wheel_behind_base_m();
    r.fifth_wheel_to_kingpin=std::hypot(e.x_m-b*std::cos(e.yaw_rad)-y.kx,e.y_m-b*std::sin(e.yaw_rad)-y.ky);
    r.articulation=std::abs(control::wrap_angle(e.yaw_rad-y.kyaw));
    return r;
}

std::string describe(const planning::YardPlan& p,const Metrics& q) {
    char text[300];
    if(!p.ok) {std::snprintf(text,sizeof text,"no plan: %s (%.0f ms)",p.why.c_str(),p.ms);return text;}
    std::snprintf(text,sizeof text,"%.1f m (forward %.1f, reverse %.1f), %d change(s) of direction, heading change %.0f deg (reverse segment up to %.0f, "
                  "across short forward moves %.0f), end %.2f m / %.1f deg, %.0f ms stage %d",
                  q.length,q.forward,q.reverse,q.switches,q.turn/deg,q.max_reverse_turn/deg,q.max_reverse_run_turn/deg,q.fifth_wheel_to_kingpin,q.articulation/deg,p.ms,p.stage);
    return text;
}

// The end inside the game's coupling window (T4) and the plan within the fine stage's time (T5).
void window_and_time(const std::string& name,const planning::YardPlan& p,const Metrics& q,const planning::YardPlannerSettings& s) {
    check(q.fifth_wheel_to_kingpin<=1.0 && q.articulation<=108*deg,name+": end inside the game's coupling window (fifth wheel to kingpin <= 1.0 m, articulation <= 108 deg)");
    check(p.ms<=s.fine_time_s*1000,name+": planned within fine_time_s ("+std::to_string(int(p.ms))+" ms)");
}

struct GridResult {int n=0,planned=0,over=0,outside=0;};

// Starts with the kingpin 12/22(/30) m ahead, 12(/25/40) m to either side, the tractor along the trailer,
// across it either way or facing it; those in collision left out.
GridResult grid(const planning::YardPlanner& planner,const Yard& y,const control::RigModel& model,bool full,bool print_over) {
    std::vector<double> aheads{12,22},lefts{-12,12};
    if(full) {aheads={12,22,30};lefts={-40,-25,-12,12,25,40};}
    GridResult g;int over270=0,switches=0;double reverse=0,turn=0,worst_ms=0,worst_rev_turn=0;
    for(const double a:aheads) for(const double l:lefts) for(const double h:{-90.0,90.0,0.0,180.0}) {
        const auto st=start_at(y,a,l,h*deg);
        if(planning::YardPlanner::penetration(control::state_from_base(st.x_m,st.y_m,st.yaw_rad,0,model),model,false,*y.world)>0) continue;
        ++g.n;
        const auto p=planner.plan(st);
        worst_ms=std::max(worst_ms,p.ms);
        if(p.ms>500 && print_over) std::cout<<"  start ("<<a<<", "<<l<<", "<<h<<"): "<<describe(p,metrics(p,y,model))<<" expansions "<<p.expansions<<"\n";
        if(!p.ok) {std::cout<<"  start ("<<a<<", "<<l<<", "<<h<<"): "<<p.why<<"\n";continue;}
        ++g.planned;
        const auto q=metrics(p,y,model);
        reverse+=q.reverse;turn+=q.turn;switches+=q.switches;worst_rev_turn=std::max(worst_rev_turn,q.max_reverse_run_turn);
        if(q.max_reverse_run_turn>180*deg) {++g.over;if(print_over) std::cout<<"  start ("<<a<<", "<<l<<", "<<h<<"): "<<describe(p,q)<<"\n";}
        if(q.turn>270*deg) ++over270;
        if(q.fifth_wheel_to_kingpin>1.0 || q.articulation>108*deg) ++g.outside;
    }
    const double k=g.planned?1.0/g.planned:0.0;
    std::printf("grid (%s): %d free starts, %d planned; mean reverse %.1f m, mean heading change %.0f deg, mean changes of direction %.2f, %d over 270 deg; "
                "worst reverse %.0f deg; slowest plan %.0f ms\n",full?"full":"part",g.n,g.planned,reverse*k,turn*k/deg,switches*k,over270,worst_rev_turn/deg,worst_ms);
    return g;
}

}  // namespace

int main(int argc,char** argv) {
    bool full=true,compare=false;
    for(int i=1;i<argc;++i) {
        const std::string a=argv[i];
        if(a=="--grid" && i+1<argc) full=std::string(argv[++i])!="part";
        else if(a=="--compare") compare=true;
        else {std::cerr<<"usage: yard_couple_test [--grid part] [--compare]\n";return 2;}
    }
    const control::RigModel model;
    const planning::YardPlannerSettings settings;
    const auto han=make_yard(han_map(),model),rot=make_yard(rot_map(),model);
    planning::YardPlanner han_planner(model,settings),rot_planner(model,settings);
    han_planner.prepare(han.world,han.goal);rot_planner.prepare(rot.world,rot.goal);
    check(han_planner.goal_depth()==0 && rot_planner.goal_depth()==0,"both kingpins can be stood under");

    // T1: the logged han_expo start, on the yard road 60 m west of the kingpin and 22.2 m north of it,
    // facing east. By hand: forward 60 m + one turning radius (5.14 m) east, then reverse a quarter turn
    // of that radius and straight in: reverse 21.7 - 5.14 + pi 5.14 / 2 = 24.6 m, 89.7 m in all, one
    // change of direction, a net heading change of 94 deg.
    {
        const auto st=start_at(han,22.17,59.95,-pi/2-.069);
        const auto p=han_planner.plan(st,false,1);
        const auto q=metrics(p,han,model);
        std::cout<<"T1 han, start on the road facing east: "<<describe(p,q)<<"\n";
        check(p.ok,"T1: planned");
        if(p.ok) {
            check(q.switches<=1,"T1: at most one change of direction");
            check(q.turn<=200*deg,"T1: heading change <= 200 deg (net 94 deg and an S-curve's slack)");
            check(q.reverse<=30,"T1: reverse <= 30 m (by hand 24.6 m)");
            check(q.length<=95,"T1: length <= 95 m (by hand 89.7 m)");
            window_and_time("T1",p,q,settings);
        }
    }
    // T2: the tractor parallel to the trailer, 12 m ahead of the kingpin and 12 m to its right (the
    // neighbouring trailers' side).
    {
        const auto st=start_at(han,12,-12,0);
        const auto p=han_planner.plan(st,false,2);
        const auto q=metrics(p,han,model);
        std::cout<<"T2 han, parallel 12 m ahead, 12 m aside: "<<describe(p,q)<<"\n";
        check(p.ok,"T2: planned");
        if(p.ok) {
            check(q.max_reverse_run_turn<=180*deg,"T2: no reverse turns over 180 deg (nor reverses joined by forward moves under 5 m)");
            check(q.turn<=200*deg,"T2: heading change <= 200 deg");
            window_and_time("T2",p,q,settings);
        }
    }
    // T3: the logged Rotterdam start, 34.5 m ahead, 3.8 m to the right, turned 24 deg right of the trailer:
    // one reverse of about the distance.
    {
        const auto st=start_at(rot,34.5,-3.8,-24*deg);
        const auto p=rot_planner.plan(st,false,3);
        const auto q=metrics(p,rot,model);
        std::cout<<"T3 rot, 34.5 m ahead, 3.8 m right, -24 deg: "<<describe(p,q)<<"\n";
        check(p.ok,"T3: planned");
        if(p.ok) {
            check(q.switches==0 && q.forward==0,"T3: one reverse, no change of direction");
            check(q.length<=36,"T3: length <= 36 m");
            window_and_time("T3",p,q,settings);
        }
    }
    // Every reverse segment over a grid of starts turns at most 180 deg: with changes of direction allowed,
    // any heading is reached by turning at most 180 deg one way or the other. Time limits out of reach,
    // so that the plans do not depend on the machine's load.
    planning::YardPlannerSettings untimed=settings;
    untimed.fine_time_s=untimed.time_limit_s=600;untimed.goal_extra_s=600;
    {
        planning::YardPlanner planner(model,untimed);planner.prepare(han.world,han.goal);
        const auto g=grid(planner,han,model,full,true);
        check(g.n>0 && g.planned==g.n,"grid: every free start planned");
        check(g.over==0,"grid: no reverse turns over 180 deg (nor reverses joined by forward moves under 5 m)");
        check(g.outside==0,"grid: every end inside the coupling window");
    }
    if(compare) {
        std::cout<<"compare, the grid with the default time limits:\n";
        grid(han_planner,han,model,full,true);
        planning::YardPlannerSettings first=untimed;
        first.cheapest_goal_couple=false;first.reverse_turn_max_couple_rad=std::numeric_limits<double>::infinity();
        planning::YardPlanner han_first(model,first),rot_first(model,first);
        han_first.prepare(han.world,han.goal);rot_first.prepare(rot.world,rot.goal);
        std::cout<<"compare, the first closed-loop goal accepted:\n";
        for(const auto& [name,y,pl,st]:{std::tuple{"T1",&han,&han_first,start_at(han,22.17,59.95,-pi/2-.069)},std::tuple{"T2",&han,&han_first,start_at(han,12,-12,0)},
                                        std::tuple{"T3",&rot,&rot_first,start_at(rot,34.5,-3.8,-24*deg)}}) {
            const auto p=pl->plan(st);
            std::cout<<"  "<<name<<": "<<describe(p,metrics(p,*y,model))<<"\n";
        }
        grid(han_first,han,model,full,false);
    }
    std::cout<<(failures?"FAILED ":"passed ")<<failures<<" failure(s)\n";
    return failures?1:0;
}
