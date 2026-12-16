/// 검증 수준: 구성요소 시험
/// @covers ../ros2/src/ets2_autonomy/src/control/rig_model.hpp
/// @covers ../ros2/src/ets2_autonomy/src/control/trajectory.hpp
/// @covers ../ros2/src/ets2_autonomy/src/control/yard_follow.hpp
// S34: control/trajectory.hpp (C5, docs/42): segments, validate and project on synthetic trajectories;
// control/rig_model.hpp against the 2026-12-01 turn measurements (docs/29); control/yard_follow.hpp's
// crawl speed loop on a pedal plant without creep.
//
//   trajectory_test
#include "control/rig_model.hpp"
#include "control/trajectory.hpp"
#include "control/yard_follow.hpp"
#include <cmath>
#include <iostream>
#include <numbers>
#include <string>
#include <vector>

namespace {

int failures=0;
void check(bool ok,const std::string& what) {
    if(!ok) {std::cerr<<"FAIL "<<what<<"\n";++failures;}
}
constexpr double pi=std::numbers::pi;
constexpr double deg=pi/180;

// Forward 10 m along +x (points every 0.5 m), then the same place reversing 5 m back toward -x... as a
// yard plan writes it: the cusp point repeated with the new direction.
control::Trajectory two_segments() {
    control::Trajectory t;
    t.source=control::TrajectorySource::YardPark;t.plan_id=3;t.stop_at_end=true;
    t.goal_kind=control::TrajectoryGoal::TrailerSpot;t.goal_x_m=5;t.goal_y_m=0;t.goal_yaw_rad=0;
    t.tol_long_m=1.2;t.tol_lat_m=1.2;t.tol_yaw_rad=10*deg;t.hitch_offset_m=.513;t.trailer_wheelbase_m=7.937;
    double s=0;
    for(int k=0;k<=20;++k) {
        control::TrajectoryPoint p;
        p.x_m=k*.5;p.s_m=s;p.direction=1;p.v_mps=k==20?0:1.0;p.hitch_rad=0;p.steer_wheel_rad=0;
        t.points.push_back(p);
        s+=.5;
    }
    s-=.5;
    for(int k=0;k<=10;++k) {
        control::TrajectoryPoint p;
        p.x_m=10-k*.5;p.s_m=s;p.direction=-1;p.v_mps=k==10?0:.8;p.hitch_rad=0;p.steer_wheel_rad=k==0?.1:0;
        t.points.push_back(p);
        s+=.5;
    }
    return t;
}

void trajectory_tests() {
    const auto t=two_segments();
    check(control::validate(t).empty(),"two segments valid: "+control::validate(t));
    const auto segs=control::segments(t);
    check(segs.size()==2,"two segments");
    if(segs.size()==2) {
        check(segs[0].size()==21 && segs[1].size()==11,"segment sizes 21 and 11");
        check(segs[1].front().direction==-1 && segs[1].front().x_m==10,"second segment starts at the cusp, reversing");
    }
    check(control::validate(control::Trajectory{}).empty(),"an empty trajectory (cancel) is valid");
    check(control::segments(control::Trajectory{}).empty(),"no segments without points");

    const auto bad=[&](auto change,const char* what) {
        auto u=two_segments();change(u);
        const auto text=control::validate(u);
        check(!text.empty(),std::string("validate catches: ")+what);
    };
    bad([](control::Trajectory& u) {u.points[20].v_mps=.3;},"segment end not stopping");
    bad([](control::Trajectory& u) {u.points.back().v_mps=.3;},"trajectory end not stopping (stop_at_end)");
    bad([](control::Trajectory& u) {u.points[21].x_m+=.05;u.points[21].s_m+=.05;},"cusp 5 cm apart");
    bad([](control::Trajectory& u) {u.points[5].x_m+=1.2;},"points over 1 m apart");
    bad([](control::Trajectory& u) {u.points[3].y_m=std::nan("");},"nonfinite position");
    bad([](control::Trajectory& u) {u.points[3].direction=0;},"direction 0");
    bad([](control::Trajectory& u) {u.points[6].s_m=u.points[5].s_m;},"repeated s inside a segment");
    bad([](control::Trajectory& u) {u.points[4].v_mps=-1;},"negative speed");
    bad([](control::Trajectory& u) {u.points[4].yaw_rad=4;},"yaw outside (-pi, pi]");
    bad([](control::Trajectory& u) {u.source=control::TrajectorySource::Learned;},"learned trajectory reversing");
    bad([](control::Trajectory& u) {u.tol_lat_m=std::nan("");},"goal without tolerance");
    bad([](control::Trajectory& u) {u.points[2].t_s=.1;},"t_s on some points only");
    {
        auto u=two_segments();u.stop_at_end=false;u.points.back().v_mps=.3;
        check(control::validate(u).empty(),"last point may move when stop_at_end is false");
    }
    {   // A timed learned trajectory: forward, 0.1 s steps, then one step of 0.6 s.
        control::Trajectory u;u.source=control::TrajectorySource::Learned;u.stop_at_end=false;
        for(int k=0;k<50;++k) {control::TrajectoryPoint p;p.t_s=k*.1;p.s_m=k*.8;p.x_m=k*.8;p.v_mps=8;u.points.push_back(p);}
        check(control::validate(u).empty(),"timed learned trajectory valid: "+control::validate(u));
        u.points[30].t_s+=.45;
        for(std::size_t k=31;k<u.points.size();++k) u.points[k].t_s+=.45;
        check(!control::validate(u).empty(),"time step over 0.5 s caught");
    }

    // Projection.
    const auto& s0=segs[0];
    auto p=control::project(s0,5.3,.4);
    check(p.has_value(),"projection exists");
    if(p) {
        check(std::abs(p->s_m-5.3)<1e-9 && std::abs(p->lateral_m-.4)<1e-9 && std::abs(p->distance_m-.4)<1e-9,"projection s 5.3, lateral +0.4");
        check(p->index==10 && std::abs(p->fraction-.6)<1e-9,"projection piece 10 at 0.6");
        check(std::abs(p->remaining_m-4.7)<1e-9 && p->beyond_m==0,"remaining 4.7 m, not beyond");
        check(std::abs(p->v_mps-1)<1e-12,"interpolated speed");
    }
    p=control::project(s0,11.0,-.2);
    check(p && std::abs(p->beyond_m-1.0)<1e-9 && p->remaining_m==0 && std::abs(p->lateral_m+.2)<1e-9,"past the end by 1 m");
    p=control::project(s0,-.5,0);
    check(p && std::abs(p->beyond_m+.5)<1e-9,"before the start by 0.5 m");
    // Reverse segment: lateral stays relative to the nose (yaw 0): +y is left.
    p=control::project(segs[1],7.2,.3);
    check(p && std::abs(p->lateral_m-.3)<1e-9 && std::abs(p->remaining_m-2.2)<1e-9,"reverse segment: lateral left of the nose, remaining 2.2 m");
    p=control::project(segs[1],4.0,0);
    check(p && std::abs(p->beyond_m-1.0)<1e-9,"reverse segment: past its end (toward -x) by 1 m");
    // Window: only pieces 0-4 searched.
    p=control::project(s0,8,0,0,4);
    check(p && p->index==3 && std::abs(p->fraction-1)<1e-9 && std::abs(p->distance_m-6)<1e-9,"windowed search stays in its pieces");
    check(!control::project(std::span<const control::TrajectoryPoint>{},0,0),"no projection on an empty span");
    // Yaw interpolation across +-pi.
    {
        std::vector<control::TrajectoryPoint> w(2);
        w[0].x_m=0;w[0].yaw_rad=pi-.1;w[1].x_m=1;w[1].yaw_rad=-pi+.1;w[1].s_m=1;
        const auto q=control::project(w,.5,0);
        check(q && std::abs(std::abs(q->yaw_rad)-pi)<1e-9,"yaw interpolated the shorter way across pi");
    }
    check(std::abs(control::wrap_angle(-pi)-pi)<1e-12 && std::abs(control::wrap_angle(3*pi/2)+pi/2)<1e-12,"wrap_angle to (-pi, pi]");
}

void rig_tests() {
    const control::RigModel m;
    // L1(delta) inverse.
    for(const double d:{-.6,-.3,-.05,0.0,.1,.4,.69}) check(std::abs(m.front_for_curvature(m.curvature(d))-d)<1e-9,"front_for_curvature inverts curvature at "+std::to_string(d));
    check(std::abs(m.wheelbase(m.front_max())-3.2605)<1e-3,"full lock wheelbase 3.26 m (docs/29)");
    check(std::abs(m.front_for_curvature(10)-m.front_max())<1e-12,"curvature beyond lock clamps");
    // Steady forward turns of turn-20261201-182135 (docs/29): front angle -> measured hitch.
    struct Turn {double delta,hitch_deg,kappa;};
    for(const auto& t:{Turn{.33247,63.071,.109501},Turn{-.15869,-25.314,-.051097}}) {
        check(std::abs(m.curvature(t.delta)-t.kappa)<.0015,"tractor curvature at delta "+std::to_string(t.delta));
        const double h=control::steady_hitch(t.delta,m)/deg;
        check(std::abs(h-t.hitch_deg)<.5,"steady hitch "+std::to_string(h)+" vs measured "+std::to_string(t.hitch_deg));
    }
    // The simulated rig settles to the same hitch.
    {
        control::RigState s;
        for(int k=0;k<3000;++k) control::rig_step(s,1,.33247,.1,m,true);
        check(std::abs(s.hitch/deg-63.071)<.5,"kinematic forward turn settles at the measured hitch: "+std::to_string(s.hitch/deg));
    }
    // Variants: tag lowered (turn-20261201-191541, 5 km/h eff 0.476: 45.6 deg) and the first trailer axle raised (-192307: 70.3 deg).
    check(std::abs(control::steady_hitch(.33244,control::RigModel::tag_axle_lowered())/deg-45.594)<1.0,"tag lowered steady hitch");
    check(std::abs(control::steady_hitch(.3323,control::RigModel::trailer_first_axle_raised())/deg-70.281)<1.5,"first trailer axle raised steady hitch (the L1 fit's 0.5 % curvature error is 1.2 deg there)");
    // L2 from the configuration (docs/29 config: kingpin z -5.066, axles 1.542 / 2.857 / 4.161).
    const std::vector<double> axles{1.5416+5.0658,2.8574+5.0658,4.1614+5.0658};
    const bool all[3]={true,true,true},first_up[3]={false,true,true};
    check(std::abs(control::trailer_wheelbase_from_axles(axles,all)-7.919)<.002,"L2 all axles 7.919");
    check(std::abs(control::trailer_wheelbase_from_axles(axles,first_up)-8.575)<.002,"L2 first axle raised 8.575");
    // Steady turn table: the trailer's curvature reproduced.
    for(const double k2:{-.06,-.02,.03,.07}) {
        const auto [b,a]=control::steady_turn(k2,m);
        control::RigState s{0,0,0,b};
        const auto p0=control::trailer_axle_pose(s,m);
        double len=0;auto prev=p0;
        for(int k=0;k<20;++k) {control::rig_step(s,1,a,.1,m,true);const auto q=control::trailer_axle_pose(s,m);len+=std::hypot(q.x-prev.x,q.y-prev.y);prev=q;}
        check(std::abs(control::wrap_angle(prev.yaw-p0.yaw)/len-k2)<2e-3 && std::abs(s.hitch-b)<1e-3,"steady_turn holds curvature "+std::to_string(k2));
    }
    // Base point and P: tag lowered, base_link 0.592 m ahead of P.
    {
        const auto t=control::RigModel::tag_axle_lowered();
        const auto st=control::state_from_base(10,5,pi/2,.2,t);
        const auto b=control::base_pose(st,t);
        check(std::abs(st.y-(5-.592))<1e-9 && std::abs(b.x-10)<1e-9 && std::abs(b.y-5)<1e-9,"base_link <-> P round trip");
        check(std::abs(t.fifth_wheel_behind_base_m()-.488)<1e-9,"tag lowered fifth wheel 0.49 m behind base_link");
        const double kp=.12;
        check(std::abs(t.p_curvature(t.base_curvature(kp))-kp)<1e-12,"base/P curvature round trip");
    }
    // Gains: the reverse trailer loop is stabilising (discrete closed loop of the linear model per 0.05 m).
    {
        const auto g=control::rig_gains(m);
        check(g.trailer_reverse.k[2]<0 || g.trailer_reverse.k[2]>0,"gains computed");
        const double L1=m.wheelbase_m,c=m.hitch_offset_m,L2=m.trailer_wheelbase_m,ds=.05;
        double z[3]={.5,.05,.1};
        for(int it=0;it<4000;++it) {   // 200 m reversing
            const double u=-(g.trailer_reverse.k[0]*z[0]+g.trailer_reverse.k[1]*z[1]+g.trailer_reverse.k[2]*z[2]);
            const double d=-1;
            const double dz0=d*z[1],dz1=d/L2*z[2]+(-d*c/(L1*L2))*u,dz2=-d/L2*z[2]+d*(1/L1+c/(L1*L2))*u;
            z[0]+=dz0*ds;z[1]+=dz1*ds;z[2]+=dz2*ds;
        }
        check(std::abs(z[0])<1e-3 && std::abs(z[2])<1e-3,"reverse LQR settles the linear trailer model");
    }
}

void b_double_park_tests() {
    // SDK and JobTarget at Bremen, 2026-12-13 02:16:35.110, 02:16:49.751 and 02:16:59.788 KST.
    control::RigModel model;
    model.hitch_offset_m=.508343;
    model.trailer_wheelbase_m=5.066028+(0.809825+2.125570+3.429585)/3;
    model.following_trailers.push_back({3.447366-(0.809825+2.125570+3.429585)/3,
                                       5.065781+(1.541647+2.857392+4.161407)/3,1.588,12.111,1.25});
    model.park_ref_behind_kingpin_m=5.065781+7.0439;
    control::Trajectory t;
    t.model=model;
    t.goal_kind=control::TrajectoryGoal::TrailerSpot;
    t.goal_x_m=-5664.6406;t.goal_y_m=14428.3359;t.goal_yaw_rad=-2.665551;
    t.tol_long_m=t.tol_lat_m=1.2;t.tol_yaw_rad=10*deg;
    t.points.emplace_back();
    t.points.back().hitch_rad=0;
    control::YardFollower follower(model);
    check(follower.set(t).empty(),"B-double parking trajectory");
    const auto& reverse=follower.gains().trailer_reverse;
    check(std::all_of(reverse.k.begin(),reverse.k.begin()+reverse.n,[](double k) {return std::isfinite(k);}),
          "B-double reverse steering has finite feedback gains");
    struct Frame {double x,y,yaw,first,second,rear_x,rear_y;bool parked;};
    for(const auto& f:{
        Frame{-5675.974306,14422.468524,-2.668961,-.007596,.069570,-5656.8676,14431.4669,false},
        Frame{-5675.876892,14422.517523,-2.668494,-.007452,.070941,-5656.7664,14431.5069,false},
        Frame{-5682.675927,14419.062546,-2.673466,-.005648,.022331,-5663.7503,14428.4600,true}
    }) {
        const auto s=control::state_from_base(f.x,f.y,f.yaw,f.first,model,{f.second});
        const auto p=control::park_point_pose(s,model);
        check(std::hypot(p.x-f.rear_x,p.y-f.rear_y)<.03,"B-double model locates the recorded last trailer check point");
        std::array<double,3> error;
        check(follower.goal_errors(s,std::nullopt,error)==f.parked,"B-double completion at the last trailer check point");
    }
}

// Pedal plant: no creep, 3.4 m/s^2 per unit above 0.02 after 0.5 s from standstill, brake table, coast 0.02.
void crawl_tests() {
    control::CrawlSpeed crawl;
    double v=0,th_eff=0,engage=0,t=0;
    std::vector<double> th_q(6,0),br_q(5,0);
    const auto plant=[&](const control::Pedals& p,double dt) {
        th_q.push_back(p.throttle);const double u=th_q.front();th_q.erase(th_q.begin());
        br_q.push_back(p.brake);const double b=br_q.front();br_q.erase(br_q.begin());
        th_eff+=(u-th_eff)*dt/.2;
        if(v<1e-4) engage=th_eff>.02?engage+dt:0;
        const double drive=(v>1e-4 || engage>.35)?std::max(0.0,(th_eff-.02)*3.4):0.0;
        const double bt[5][2]={{0,0},{.1,.85},{.2,2.2},{.3,3.2},{1,9}};
        double brake=0;for(int i=1;i<5;++i) if(b<=bt[i][0]) {brake=bt[i-1][1]+(bt[i][1]-bt[i-1][1])*(b-bt[i-1][0])/(bt[i][0]-bt[i-1][0]);break;}
        const double resist=brake+.02;
        if(v<1e-4) {v=drive>resist?(drive-resist)*dt:0.0;}
        else v=std::max(0.0,v+(drive-resist)*dt);
    };
    double moved_at=-1,err_sum=0;int n=0;double v_max=0;
    for(;t<20;t+=1.0/60) {
        const double target=t<12?1.0:0.0;
        const auto p=crawl.update(target,0,v,1.0/60);
        plant(p,1.0/60);
        if(moved_at<0 && v>.01) moved_at=t;
        if(t>6 && t<12) {err_sum+=std::abs(v-1.0);++n;}
        v_max=std::max(v_max,v);
    }
    check(moved_at>.3 && moved_at<1.2,"crawl starts moving after the pedal delay: "+std::to_string(moved_at));
    check(n>0 && err_sum/n<.03,"crawl holds 1 m/s within 3 cm/s on average: "+std::to_string(n?err_sum/n:-1));
    check(v_max<1.25,"crawl overshoot under 0.25 m/s: "+std::to_string(v_max));
    check(v<1e-6,"crawl stops with the brake");
    check(std::abs(crawl.brake_for(2.2)-.2)<1e-12 && std::abs(crawl.brake_for(.425)-.05)<1e-12,"brake table inverse");
}

} // namespace

int main() {
    trajectory_tests();
    rig_tests();
    b_double_park_tests();
    crawl_tests();
    if(failures) {std::cerr<<failures<<" check(s) failed\n";return 1;}
    std::cout<<"trajectory: all checks passed\n";
    return 0;
}
