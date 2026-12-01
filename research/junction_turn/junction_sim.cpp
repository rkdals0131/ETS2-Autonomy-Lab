// P2-4a: the lateral controllers of drive_speed on real junction turns at low speed, closed loop
// on a kinematic tractor-semitrailer (README.md). Read-only use of the repo's control headers
// (ros2/src/ets2_autonomy/src/control) and the generated LCC MPC.
//
// Plant (as lateral_sim_test.cpp's corner_sim, the LCC README plant):
//   60 Hz game frames, 50 Hz controller, a command acts 3 game frames after the state it used;
//   relative steering d(applied)/dt = a(v)*u - 0.974*c(v)*applied (measured table, VirtualEps::plant),
//   |applied| <= 0.94 (assumed), wheel angle 0.70*applied;
//   kinematic bicycle about the rear point, yaw rate v*tan(delta)/L(v), L = wheelbase + dL(v) and the
//   rear point's sideslip slip(v) (trailer table); kinematic trailer hitched 0.478 m behind the rear
//   point with its effective axle 7.851 m behind the hitch (LCC fit).
// Metrics against the provider's raw lane polyline (the lane band = centreline +- width/2).
#include "control/curve_speed.hpp"
#include "control/lateral_controller.hpp"
#include "control/lcc_mpc.hpp"
#include "control/virtual_eps.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <numbers>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using Points=std::vector<std::array<double,2>>;
constexpr double game_dt=1.0/60,control_dt=.02,angle_per_unit=.70,centering_scale=.974;
constexpr double pi=std::numbers::pi;
// The plant: P2-4a's (default) or the 2026-12-01 measurement (--plant measured, docs/29 "trailer low
// speed turning and reversing", turn-20261201-182135): no delay, applied steering to 1.0, the rate a(v)
// 0.74 / 0.63 / 0.60 / 0.61 at 0 / 5 / 10 / 15 km/h (above 20 km/h the VirtualEps table), the tractor's
// effective wheelbase 3.126 + 0.276 delta^2 (delta the wheel angle, rad), the fifth wheel 0.513 m behind
// the rear point and the trailer's effective axle 7.937 m behind it (its last axle 1.304 m further).
struct Plant {int delay_frames=3;double applied_max=.94;bool measured=false;};
Plant plant_settings;
double steering_rate(double speed) {
    const auto table=VirtualEps::plant(speed).rate;
    if(!plant_settings.measured) return table;
    constexpr std::array<double,5> kmh{0,5,10,15,20};
    const std::array<double,5> a{.74,.63,.60,.61,VirtualEps::plant(20/3.6).rate};
    const auto k=std::abs(speed)*3.6;
    if(k>=kmh.back()) return table;
    int i=0;while(k>kmh[i+1]) ++i;
    return a[i]+(k-kmh[i])/(kmh[i+1]-kmh[i])*(a[i+1]-a[i]);
}

// Trailer-connected yaw corrections (lateral_sim_test.cpp trailer_yaw, LCC README): effective
// wheelbase shift and rear-point sideslip per km/h; below 25 km/h interpolated to 0 at standstill.
constexpr std::array<double,7> yaw_kmh{0,25,50,60,80,90,100};
constexpr std::array<double,7> trailer_dL{0,-.050,-.082,-.097,-.119,-.132,-.141},trailer_slip{0,.042,.065,.070,.084,.086,.090};
double table(const std::array<double,7>& y,double kmh) {
    if(kmh>=yaw_kmh.back()) return y.back();
    int i=0;while(kmh>yaw_kmh[i+1]) ++i;
    return y[i]+(kmh-yaw_kmh[i])/(yaw_kmh[i+1]-yaw_kmh[i])*(y[i+1]-y[i]);
}

// Distances along the vehicle, m, from the kinematic rear point (forward +).
struct Geometry {
    double wheelbase=3.158;          // steering axle to the rear point: tag raised, the drive axle (docs/31)
    double front_overhang=1.5;       // steering axle to the front bumper (parameters.hpp front_overhang_m, estimate)
    double cab_half_width=1.25;      // 2.5 m cab (estimate)
    double cab_rear=2.0;             // rear point to the tractor's frame end, m behind (estimate: tag axle 1.295 m + 0.7 m)
    double hitch=.478;               // fifth wheel behind the rear point (LCC fit; configuration 0.508)
    double trailer_axle=7.851;       // hitch to the trailer's effective axle (LCC fit; configuration 7.923)
    double trailer_last_axle=9.155;  // hitch to its last axle: effective + (4.161 - 2.857) configuration
    double trailer_front=1.73,trailer_rear=11.87; // kingpin to the 13.6 m body's front and rear (assumed)
    double trailer_half_width=1.275; // 2.55 m
    double wheelbase_k=0;            // measured: + k delta^2
    static Geometry measured() {
        Geometry g;g.wheelbase=3.126;g.wheelbase_k=.276;g.hitch=.513;g.trailer_axle=7.937;g.trailer_last_axle=7.937+1.304;return g;
    }
    static Geometry tag_down() {
        // Tag axle lowered: the rear point moves 40 % of 1.295 m back (kinematic_axles.hpp), so the
        // wheelbase is 3.68 m and the hitch sits 0.04 m ahead of the rear point.
        Geometry g;g.wheelbase=3.68;g.hitch=.478-.518;g.cab_rear=2.0-.518;return g;
    }
};

struct Case {
    std::string id,country,city,kind,descriptor;
    double width=4.5,s=0,s_end=0,turn_deg=0;
    Points points;   // cropped (and if needed extended) raw lane
    double prepend=0,append=0; // straight approach / exit added to the provider lane, m
};

struct Variant {
    std::string name,controller="mpc"; // mpc | pp
    double kmh=10;bool rule=false;     // fixed speed, or the curve speed rule (ACC with LCC)
    double shift_m=0;                  // outward shift of the followed path in the turn (mitigation)
    double fit_half_m=8,window_m=6;    // LanePath smoothing and curvature window (node defaults)
    double lookahead_m=6,lookahead_time_s=.7; // pp feedback distance d = lookahead_m + time*v
    bool tag_down=false;
    double speed_cap_kmh=0;            // rule speed capped at this (0: none)
    // drive_speed's junction cap on the rule (control/junction_speed.hpp's shape): in the span
    // max(floor, sqrt(a R)), R the lane's unblended minimum radius over it, a ramp of 0.45 m/s^2 before.
    double junction_lateral_mps2=0;    // 0: none; negative: by radius (P1-13)
    double junction_floor_kmh=8;
};

struct Result {
    double v_min=1e9,v_max=0,v_entry=0;   // km/h, rear point inside the junction span
    double e_max=0,e_in=0,e_out=0,e_rms=0; // rear point vs the raw lane: |max|, toward the turn centre, away, RMS in the span
    // Shares of time with the rear point in the span +-10 m: applied steering at the plant limit 0.94,
    // at or above 0.89 (the MPC's wheel angle constraint 0.63 rad = applied 0.9, soft), input |u| at the MPC input limit 0.95 (VirtualEps cuts at 1).
    double sat_angle=0,sat_mpc=0,sat_input=0,max_applied=0;
    double hitch_max_deg=0;
    double wheel_rate_max=0,input_variation=0; // wheel angle rate rad/s; mean |change of the input u| per second, in the span
    double trailer_axle_in=0;          // last trailer axle centre, max toward the turn centre, m
    double trailer_inner=-9,trailer_outer=-9,tractor_inner=-9,tractor_outer=-9; // max (distance to centreline - width/2) on that side, m
    int mpc_ticks=0,fallback_ticks=0;bool lost=false;
};

nlohmann::json read_json(const std::filesystem::path& file) {
    std::ifstream in(file);if(!in) throw std::runtime_error("Cannot open "+file.string());
    nlohmann::json j;in>>j;return j;
}

// The lane from approach_m before the junction to exit_m after it; straight pieces along the end
// tangents are added where the provider lane starts closer than min_approach_m before the junction or
// ends closer than min_exit_m after it.
Case load_case(const nlohmann::json& m,const std::filesystem::path& base,double approach_m=80,double exit_m=70,double min_approach_m=50,double min_exit_m=55) {
    Case c;
    c.id=m.at("id");c.country=m.at("country");c.city=m.at("city");c.kind=m.at("kind");c.descriptor=m.at("descriptor");
    c.width=m.at("lane_width_m");c.turn_deg=m.at("turn_deg");
    const LanePath lane((base/m.at("lane").get<std::string>()).string());
    const double s=m.at("s"),s_end=m.at("s_end");
    const auto from=std::max(0.0,s-approach_m),to=std::min(lane.points.back().s,s_end+exit_m);
    for(const auto& p:lane.points) if(p.s>=from-1e-9 && p.s<=to+1e-9) c.points.push_back({p.x,p.y});
    const auto approach=s-from;
    if(approach<min_approach_m) {
        c.prepend=std::ceil((min_approach_m-approach)/1.5)*1.5;
        const auto a=c.points[0],b=c.points[2];
        const auto h=std::atan2(b[1]-a[1],b[0]-a[0]);
        Points before;
        for(double d=c.prepend;d>1e-9;d-=1.5) before.push_back({a[0]-d*std::cos(h),a[1]-d*std::sin(h)});
        c.points.insert(c.points.begin(),before.begin(),before.end());
    }
    const auto exit=to-s_end;
    if(exit<min_exit_m) {
        c.append=std::ceil((min_exit_m-exit)/1.5)*1.5;
        const auto a=c.points[c.points.size()-3],b=c.points.back();
        const auto h=std::atan2(b[1]-a[1],b[0]-a[0]);
        for(double d=1.5;d<=c.append+1e-9;d+=1.5) c.points.push_back({b[0]+d*std::cos(h),b[1]+d*std::sin(h)});
    }
    c.s=s-from+c.prepend;c.s_end=s_end-from+c.prepend;
    return c;
}

// Per-lane values on a 0.5 m grid: raw curvature (fit 2 m, window 3 m), the curvature the controller
// previews (fit 8 m, window 6 m), and a backward-looking mean that says which side is inside.
struct LaneTables {
    double step=.5;std::vector<double> raw,smooth,side;
    double r_min_raw=1e9,r_min_ctrl=1e9,smoothing_cut=0;
};
LaneTables lane_tables(const Case& c) {
    LanePath fine(c.points,c.width);fine.fit_half_m=2;
    const LanePath ctrl(c.points,c.width);
    LaneTables t;const auto end=ctrl.points.back().s;
    for(double s=0;s<=end;s+=t.step) {t.raw.push_back(fine.curvature(s,3));t.smooth.push_back(ctrl.curvature(s,6));}
    const auto n=t.raw.size();t.side.resize(n);
    for(size_t i=0;i<n;++i) {
        const auto lo=i>=40?i-40:0,hi=std::min(n-1,i+10);   // [s-20, s+5]
        double sum=0;for(auto k=lo;k<=hi;++k) sum+=t.raw[k];
        t.side[i]=sum/double(hi-lo+1);
    }
    for(size_t i=0;i<n;++i) {
        const auto s=double(i)*t.step;
        if(s<c.s-5 || s>c.s_end+5) continue;
        if(std::abs(t.raw[i])>1e-6) t.r_min_raw=std::min(t.r_min_raw,1/std::abs(t.raw[i]));
        if(std::abs(t.smooth[i])>1e-6) t.r_min_ctrl=std::min(t.r_min_ctrl,1/std::abs(t.smooth[i]));
        const auto l=ctrl.local(s);
        t.smoothing_cut=std::max(t.smoothing_cut,fine.project(l.x,l.y,s-15,s+15).d);
    }
    return t;
}
double at(const std::vector<double>& v,double step,double s) {
    const auto i=std::clamp<long long>(std::llround(s/step),0,(long long)v.size()-1);
    return v[size_t(i)];
}
// +1: left is the inside of the turn at s, -1: right, 0: straight.
int inside(const LaneTables& t,const Case& c,double s) {
    const auto k=at(t.side,t.step,s);
    if(std::abs(k)>1/200.0) return k>0?1:-1;
    return std::abs(c.turn_deg)>20?(c.turn_deg>0?1:-1):0;
}

// The followed path shifted outward by up to shift_m: -shift*clamp(15 m * mean curvature over +-8 m).
Points shifted(const Case& c,const LaneTables& t,double shift_m) {
    if(shift_m==0) return c.points;
    const LanePath lane(c.points,c.width);
    Points out;
    for(const auto& p:lane.points) {
        double sum=0;int n=0;
        for(double d=-8;d<=8;d+=t.step) {sum+=at(t.raw,t.step,p.s+d);++n;}
        const auto k=sum/n,offset=-shift_m*std::clamp(15*k,-1.0,1.0);
        const auto h=lane.heading(p.s);
        out.push_back({p.x-offset*std::sin(h),p.y+offset*std::cos(h)});
    }
    return out;
}


Result simulate(const Case& c,const LaneTables& t,const Variant& v,std::ofstream* trace) {
    const auto g=v.tag_down?Geometry::tag_down():plant_settings.measured?Geometry::measured():Geometry{};
    const auto delay_frames=plant_settings.delay_frames;const auto applied_max=plant_settings.applied_max;
    const LanePath truth(c.points,c.width);
    LanePath lane(shifted(c,t,v.shift_m),c.width);lane.fit_half_m=v.fit_half_m;
    LanePath tracker=truth;  // the rear point's progress on the raw lane
    const auto end=truth.points.back().s;
    const auto v_cap=50/3.6;
    // junction_lateral_mps2 < 0: by radius, 1.0 m/s^2 to 8 m, 2.0 from 12 m, linear between (P1-13's rule).
    const auto lateral=v.junction_lateral_mps2<0?std::clamp(1+(t.r_min_raw-8)/4,1.0,2.0):v.junction_lateral_mps2;
    const auto junction_cap=v.junction_lateral_mps2!=0?std::max(v.junction_floor_kmh/3.6,std::sqrt(lateral*t.r_min_raw)):1e9;
    auto rule=[&](double s) {
        auto limit=std::min(v_cap,curve_speed(lane,s,2,.45));
        if(v.speed_cap_kmh>0) limit=std::min(limit,v.speed_cap_kmh/3.6);
        if(s<c.s) limit=std::min(limit,std::sqrt(junction_cap*junction_cap+2*.45*(c.s-s)));
        else if(s<=c.s_end) limit=std::min(limit,junction_cap);
        return limit;
    };
    double speed=v.rule?rule(0):v.kmh/3.6;
    const auto start=truth.at(0);
    double x=start.x,y=start.y,yaw=truth.heading(0),hitch=0,s_ref=0,next_control=.003;
    const auto controller_wheelbase=v.tag_down?3.68:3.158;  // drive_speed's (kinematic_axles.hpp), whatever the plant
    const auto L0=g.wheelbase+table(trailer_dL,speed*3.6);
    double applied=std::clamp(std::atan(L0*truth.curvature(3,6))/angle_per_unit,-.9,.9);
    const auto p0=VirtualEps::plant(speed);
    double command=centering_scale*p0.centering*applied/steering_rate(speed);
    std::vector<double> pipeline(size_t(delay_frames),command);
    std::unique_ptr<LccMpc> mpc=v.controller=="mpc"?std::make_unique<LccMpc>():nullptr;
    VirtualEps eps;
    LateralController::Settings settings;settings.lookahead_m=v.lookahead_m;settings.lookahead_time_s=v.lookahead_time_s;settings.curvature_window_m=v.window_m;
    Result r;double sum2=0;int samples=0,span_frames=0,angle_frames=0,mpc_frames=0,span_ticks=0,input_ticks=0;double last_command=0,variation=0;
    const auto max_frames=int(600/game_dt);
    for(int n=0;n<max_frames;++n) {
        const auto time=n*game_dt;
        for(;next_control<=time;next_control+=control_dt) {
            const auto goal=LateralController::update(lane,x,y,yaw,speed,controller_wheelbase,settings);
            double angle=goal.wheel_angle,rate=goal.wheel_rate;
            if(mpc) {
                LccMpc::Input in;in.enable=true;in.speed_mps=speed;in.lateral_error_m=goal.offset;in.heading_error_rad=goal.heading_error;
                for(int i=0;i<LccMpc::preview_points;++i) in.curvature_preview[i]=lane.curvature(goal.s+i*LccMpc::preview_step_m,v.window_m);
                in.wheel_angle_rad=angle_per_unit*applied;in.wheelbase_m=controller_wheelbase;
                in.trailer_connected=true;in.hitch_angle_rad=hitch;
                const auto& out=mpc->update(in);
                if(out.status!=LccMpc::BadInput) {angle=out.wheel_angle_rad;rate=out.wheel_rate_rad_s;}
                if(out.status==LccMpc::Mpc) ++r.mpc_ticks;else ++r.fallback_ticks;
            }
            command=eps.command(std::clamp(angle/angle_per_unit,-1.0,1.0),rate/angle_per_unit,applied,speed,control_dt,{});
            if(s_ref>=c.s-10 && s_ref<=c.s_end+10) {++span_ticks;if(std::abs(command)>=.945) ++input_ticks;variation+=std::abs(command-last_command);}
            last_command=command;
            if(v.rule) speed=std::min(rule(goal.s),speed+.5*control_dt);
        }
        // Plant: the command latched delay_frames frames ago acts over this frame (none: this one).
        double active=command;
        if(delay_frames>0) {active=pipeline.front();pipeline.erase(pipeline.begin());pipeline.push_back(command);}
        const auto kmh=speed*3.6;const auto p=VirtualEps::plant(speed);
        const auto before=applied;
        applied=std::clamp(applied+game_dt*(steering_rate(speed)*active-centering_scale*p.centering*applied),-applied_max,applied_max);
        const auto delta=angle_per_unit*applied;
        const auto L=g.wheelbase+g.wheelbase_k*delta*delta+table(trailer_dL,kmh),slip=table(trailer_slip,kmh);
        const auto yaw_rate=speed*std::tan(delta)/L,side_speed=-slip*yaw_rate,mid=yaw+yaw_rate*game_dt/2;
        x+=(speed*std::cos(mid)-side_speed*std::sin(mid))*game_dt;y+=(speed*std::sin(mid)+side_speed*std::cos(mid))*game_dt;yaw+=yaw_rate*game_dt;
        hitch+=(yaw_rate-(speed*std::sin(hitch)+(side_speed-g.hitch*yaw_rate)*std::cos(hitch))/g.trailer_axle)*game_dt;
        // Metrics against the raw lane.
        const auto pr=tracker.track(x,y);s_ref=pr.s;
        if(pr.d>8) {r.lost=true;break;}
        const auto in_side=inside(t,c,pr.s);
        const bool span=s_ref>=c.s-10 && s_ref<=c.s_end+10;
        if(span) {
            ++span_frames;if(std::abs(applied)>=applied_max-1e-9) ++angle_frames;if(std::abs(applied)>=.89) ++mpc_frames;
            r.max_applied=std::max(r.max_applied,std::abs(applied));
            r.wheel_rate_max=std::max(r.wheel_rate_max,angle_per_unit*std::abs(applied-before)/game_dt);
            r.e_max=std::max(r.e_max,std::abs(pr.offset));
            if(in_side) {const auto inward=pr.offset*in_side;r.e_in=std::max(r.e_in,inward);r.e_out=std::max(r.e_out,-inward);}
            r.v_min=std::min(r.v_min,kmh);r.v_max=std::max(r.v_max,kmh);
            if(r.v_entry==0 && s_ref>=c.s) r.v_entry=kmh;
        }
        if(s_ref>=c.s && s_ref<=c.s_end) {sum2+=pr.offset*pr.offset;++samples;}
        if(s_ref>=c.s-20 && n%3==0) {
            r.hitch_max_deg=std::max(r.hitch_max_deg,std::abs(hitch)*180/pi);
            const auto ch=std::cos(yaw),sh=std::sin(yaw),psi_t=yaw-hitch,ct=std::cos(psi_t),st=std::sin(psi_t);
            const auto hx=x-g.hitch*ch,hy=y-g.hitch*sh;
            // Signed distance from the raw lane near the rear point; record the excess over the half width by side.
            const auto check=[&](double px,double py,double& inner,double& outer,double* inward_out=nullptr) {
                const auto q=truth.project(px,py,std::max(0.0,s_ref-45),s_ref+20);
                const auto side=inside(t,c,q.s);
                const auto excess=q.d-c.width/2;
                if(inward_out && side) *inward_out=std::max(*inward_out,q.offset*side);
                if(side==0) {outer=std::max(outer,excess);return;}
                if(q.offset*side>0) inner=std::max(inner,excess);else outer=std::max(outer,excess);
            };
            double dummy=-9;
            // Trailer body sides every 0.5 m, and its last axle centre.
            for(double d=-g.trailer_front;d<=g.trailer_rear+1e-9;d+=.5) for(const double sgn:{-1.0,1.0})
                check(hx-d*ct-sgn*g.trailer_half_width*st,hy-d*st+sgn*g.trailer_half_width*ct,r.trailer_inner,r.trailer_outer);
            check(hx-g.trailer_last_axle*ct,hy-g.trailer_last_axle*st,dummy,dummy,&r.trailer_axle_in);
            // Tractor body sides from the front bumper to its rear end.
            for(double d=g.wheelbase+g.front_overhang;d>=-g.cab_rear-1e-9;d-=.5) for(const double sgn:{-1.0,1.0})
                check(x+d*ch-sgn*g.cab_half_width*sh,y+d*sh+sgn*g.cab_half_width*ch,r.tractor_inner,r.tractor_outer);
            if(trace && n%6==0) {
                const auto corner=[&](double d,double sgn,bool trailer) {
                    if(trailer) return std::array<double,2>{hx-d*ct-sgn*g.trailer_half_width*st,hy-d*st+sgn*g.trailer_half_width*ct};
                    return std::array<double,2>{x+d*ch-sgn*g.cab_half_width*sh,y+d*sh+sgn*g.cab_half_width*ch};
                };
                const auto fl=corner(g.wheelbase+g.front_overhang,1,false),fr=corner(g.wheelbase+g.front_overhang,-1,false);
                const auto rl=corner(g.trailer_rear,1,true),rr=corner(g.trailer_rear,-1,true);
                const auto ax=hx-g.trailer_last_axle*ct,ay=hy-g.trailer_last_axle*st;
                *trace<<time<<','<<s_ref<<','<<speed*3.6<<','<<x<<','<<y<<','<<yaw<<','<<applied<<','<<command<<','<<hitch<<','<<pr.offset
                      <<','<<fl[0]<<','<<fl[1]<<','<<fr[0]<<','<<fr[1]<<','<<rl[0]<<','<<rl[1]<<','<<rr[0]<<','<<rr[1]<<','<<ax<<','<<ay<<'\n';
            }
        }
        if(s_ref>=std::min(c.s_end+45,end-3)) break;
    }
    r.e_rms=samples?std::sqrt(sum2/samples):0;
    r.sat_angle=span_frames?double(angle_frames)/span_frames:0;r.sat_mpc=span_frames?double(mpc_frames)/span_frames:0;r.sat_input=span_ticks?double(input_ticks)/span_ticks:0;
    r.input_variation=span_ticks?variation/(span_ticks*control_dt):0;
    if(r.v_min>1e8) r.v_min=0;
    return r;
}

std::vector<Variant> default_variants() {
    std::vector<Variant> out;
    for(const double kmh:{8.0,10.0,12.0,15.0}) {Variant v;v.name="mpc_"+std::to_string(int(kmh));v.kmh=kmh;out.push_back(v);}
    {Variant v;v.name="mpc_rule";v.rule=true;out.push_back(v);}
    {Variant v;v.name="pp_10";v.controller="pp";out.push_back(v);}
    {Variant v;v.name="pp_short_10";v.controller="pp";v.lookahead_m=3;v.lookahead_time_s=.35;out.push_back(v);}
    {Variant v;v.name="mpc_fit4_10";v.fit_half_m=4;v.window_m=3;out.push_back(v);}
    {Variant v;v.name="mpc_fit4_rule";v.fit_half_m=4;v.window_m=3;v.rule=true;out.push_back(v);}
    {Variant v;v.name="mpc_tagdown_10";v.tag_down=true;out.push_back(v);}
    for(const double shift:{.5,1.0,1.5}) {
        char name[32];std::snprintf(name,sizeof name,"mpc_shift%.1f_10",shift);
        Variant v;v.name=name;v.shift_m=shift;out.push_back(v);
    }
    {Variant v;v.name="mpc_rule_cap12";v.rule=true;v.speed_cap_kmh=12;out.push_back(v);}
    // P1-13: faster fixed speeds and the curve rule with drive_speed's junction cap at several lateral
    // accelerations (run with --variants; not in the default set of P2-4a's table).
    return out;
}
std::vector<Variant> extra_variants() {
    std::vector<Variant> out;
    for(const double kmh:{18.0,20.0,25.0}) {Variant v;v.name="mpc_"+std::to_string(int(kmh));v.kmh=kmh;out.push_back(v);}
    for(const double a:{1.0,1.5,2.0,2.5,3.0}) {
        char name[32];std::snprintf(name,sizeof name,"mpc_jcap%.1f",a);
        Variant v;v.name=name;v.rule=true;v.junction_lateral_mps2=a;out.push_back(v);
    }
    {Variant v;v.name="mpc_jcapR";v.rule=true;v.junction_lateral_mps2=-1;out.push_back(v);}
    return out;
}

std::vector<std::string> split(const std::string& s) {
    std::vector<std::string> out;std::stringstream ss(s);std::string item;
    while(std::getline(ss,item,',')) if(!item.empty()) out.push_back(item);
    return out;
}
} // namespace

int main(int argc,char** argv) {
    std::string manifest_file,out_file="results.csv",turns_file,trace_dir;
    std::vector<std::string> only_cases,only_variants,trace_runs;
    int shard=0,shards=1;
    for(int i=1;i<argc;++i) {
        const std::string a=argv[i];const auto next=[&]{if(i+1>=argc) throw std::runtime_error("Missing value for "+a);return std::string(argv[++i]);};
        if(a=="--manifest") manifest_file=next();
        else if(a=="--out") out_file=next();
        else if(a=="--turns") turns_file=next();
        else if(a=="--cases") only_cases=split(next());
        else if(a=="--variants") only_variants=split(next());
        else if(a=="--trace-dir") trace_dir=next();
        else if(a=="--trace") trace_runs=split(next());   // case:variant pairs
        else if(a=="--shard") {const auto v=next();shard=std::stoi(v.substr(0,v.find('/')));shards=std::stoi(v.substr(v.find('/')+1));}
        else if(a=="--plant") {
            const auto v=next();
            if(v=="measured") plant_settings={0,1.0,true};
            else if(v!="p2-4a") {std::cerr<<"--plant p2-4a | measured\n";return 2;}
        }
        else {std::cerr<<"Unknown option "<<a<<"\n";return 2;}
    }
    if(manifest_file.empty()) {std::cerr<<"junction_sim --manifest lanes/manifest.json [--out results.csv] [--turns turns.csv] [--cases a,b] [--variants a,b] [--shard k/n] [--plant p2-4a|measured] [--trace-dir d --trace case:variant,...]\n";return 2;}
    const std::filesystem::path manifest_path(manifest_file);
    const auto manifest=read_json(manifest_path);
    auto variants=default_variants();
    if(!only_variants.empty()) for(auto& v:extra_variants()) variants.push_back(v);
    if(!only_variants.empty()) std::erase_if(variants,[&](const Variant& v){return std::find(only_variants.begin(),only_variants.end(),v.name)==only_variants.end();});
    std::ofstream out(out_file);
    out<<"case,variant,controller,kmh,rule,shift_m,v_entry_kmh,v_min_kmh,v_max_kmh,e_max_m,e_in_m,e_out_m,e_rms_m,sat_angle,sat_mpc,sat_input,max_applied,hitch_max_deg,wheel_rate_max,input_variation,"
         "trailer_axle_in_m,trailer_inner_m,trailer_outer_m,tractor_inner_m,tractor_outer_m,mpc_ticks,fallback_ticks,lost\n";
    std::ofstream turns;
    if(!turns_file.empty()) {turns.open(turns_file);turns<<"case,country,city,kind,descriptor,turn_deg,width_m,span_m,r_min_raw_m,r_min_ctrl_m,smoothing_cut_m,prepend_m,append_m\n";}
    int index=-1;
    for(const auto& m:manifest) {
        const std::string id=m.at("id");
        if(!only_cases.empty() && std::find(only_cases.begin(),only_cases.end(),id)==only_cases.end()) continue;
        if(++index%shards!=shard) continue;
        const auto c=load_case(m,manifest_path.parent_path().parent_path());
        const auto t=lane_tables(c);
        if(turns) {
            char line[512];
            std::snprintf(line,sizeof line,"%s,%s,%s,%s,%s,%.1f,%.1f,%.1f,%.2f,%.2f,%.3f,%.1f,%.1f\n",id.c_str(),c.country.c_str(),c.city.c_str(),c.kind.c_str(),c.descriptor.c_str(),
                          c.turn_deg,c.width,c.s_end-c.s,t.r_min_raw,t.r_min_ctrl,t.smoothing_cut,c.prepend,c.append);
            turns<<line;
        }
        for(const auto& v:variants) {
            std::unique_ptr<std::ofstream> trace;
            if(!trace_dir.empty() && std::find(trace_runs.begin(),trace_runs.end(),id+":"+v.name)!=trace_runs.end()) {
                std::filesystem::create_directories(trace_dir);
                trace=std::make_unique<std::ofstream>((std::filesystem::path(trace_dir)/(id+"__"+v.name+".csv")).string());
                *trace<<"t,s,kmh,x,y,yaw,applied,command,hitch,offset,front_left_x,front_left_y,front_right_x,front_right_y,rear_left_x,rear_left_y,rear_right_x,rear_right_y,axle_x,axle_y\n";
            }
            const auto r=simulate(c,t,v,trace.get());
            char line[1024];
            std::snprintf(line,sizeof line,"%s,%s,%s,%.1f,%d,%.1f,%.1f,%.1f,%.1f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.1f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%d,%d\n",
                          id.c_str(),v.name.c_str(),v.controller.c_str(),v.rule?0.0:v.kmh,v.rule?1:0,v.shift_m,r.v_entry,r.v_min,r.v_max,r.e_max,r.e_in,r.e_out,r.e_rms,
                          r.sat_angle,r.sat_mpc,r.sat_input,r.max_applied,r.hitch_max_deg,r.wheel_rate_max,r.input_variation,r.trailer_axle_in,r.trailer_inner,r.trailer_outer,r.tractor_inner,r.tractor_outer,
                          r.mpc_ticks,r.fallback_ticks,r.lost?1:0);
            out<<line;out.flush();
        }
        std::cerr<<id<<" done\n";
    }
    return 0;
}
