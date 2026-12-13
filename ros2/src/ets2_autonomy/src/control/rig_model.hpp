#pragma once
// Kinematic model and bodies of the tractor-semitrailer, shared by the yard planner (planning/yard_planner.hpp),
// the yard path follower (control/yard_follow.hpp), the junction paths (junction_path::Vehicle), the
// occupancy and the HUD (perception::rig_boxes). No ROS.
//
// Measured on the reference rig (game 1.62.3.3: Scania S
// 6x2 with the tag axle raised, empty scs.box 3-axle trailer, all trailer axles down; apps/sysid
// analyze_turn.py, turn-20261201-182135):
//   - tractor: a kinematic bicycle about its rear no-slip point P with an effective wheelbase that grows
//     with the front angle, L1(delta) = 3.126 + 0.276 delta^2 m (11 turns, 8 mm residual); P lies within
//     2 cm of the drive axle (base_link) with the tag axle raised;
//   - c = 0.513 m from P back to the fifth wheel (transient fit; configuration 0.509 behind the drive axle);
//   - L2 = 7.937 m from the kingpin to the trailer's no-slip point (transient fit; the configuration's
//     middle of the grounded axles 7.919);
//   - steering: applied unit 1.0 at full lock, delta 0.698 rad per unit (the kinematic front angle the
//     L1(delta) fit uses; the SDK wheel angle is 0.707 per unit), no delay;
//   the model explains forward steady turns and reverse transients within 0.5 deg of hitch angle.
// Variants of the same day (short runs): tag axle lowered (P 0.59 m further back, L1 3.747 + 0.070 delta^2,
// c -0.10, L2 7.949) and the trailer's first axle raised (L1 3.142 + 0.323 delta^2, c 0.50, L2 8.58).
// L2 equals the kingpin-to-middle distance of the grounded trailer axles, so a node can set it from
// /ets2/vehicle/configuration and the lift states (trailer_wheelbase_from_axles).
//
// Kinematics per metre of travel of P in direction d (+1 forward, -1 reverse), hitch angle
// beta = tractor yaw - trailer yaw (docs/42):
//   yaw' = d tan(delta) / L1(delta),  beta' = yaw' (1 + c cos(beta) / L2) - d sin(beta) / L2.
// Path follower gains: discrete LQR on the error model linearised about straight motion (per metre,
// step 0.05 m): with a trailer [lateral of the trailer's no-slip point, trailer yaw, hitch angle], without
// one [lateral of P, tractor yaw]; input the front angle (Ljungqvist et al. 2019; research/yard_parking).
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

namespace control {

// The reference box trailer's model (game 1.62.3.3, base_vehicle.scs /vehicle/trailer_owned/scs_box), metres
// along the trailer from its model origin (the SDK trailer placement):
//   - kingpin: chassis ch_3.pmd locator "hook" 5.0658 m ahead (the SDK hook.position);
//   - body front: the 13.6 m body's collision box (dry_van_136.pmc: 13.66 x 2.5 x 2.85 m, centre 0.176 m
//     behind the origin) ends 6.654 m ahead; the visual shell's corners end 6.636 m ahead, its air and
//     electric couplings (|y| < 0.35 m) 6.840 m; the reefer unit (f_body tk_a_360, no collision model, 1.6-4.0 m
//     above the origin) 7.065 m;
//   - parking check point: 7.045 m behind (a save's static analysis, research/job_target); the collision
//     box ends 7.006 m behind, the rear doors 7.053 m.
inline constexpr double kBoxTrailerKingpinAheadOfOriginM=5.066;
inline constexpr double kBoxTrailerFrontAheadOfOriginM=6.654;
inline constexpr double kBoxTrailerCheckPointBehindOriginM=7.045;

inline constexpr std::size_t kMaxRigTrailers=10;
using FollowingHitches=std::array<double,kMaxRigTrailers-1>;

struct TrailerBox {
    double front_m=0,rear_m=0,half_width_m=0;
    bool operator==(const TrailerBox&) const=default;
};

struct BoxTrailerShape {
    TrailerBox body,chassis;   // about the SDK origin
    std::optional<double> next_hook_behind_origin_m;
};

inline std::optional<BoxTrailerShape> scs_box_trailer_shape(std::string_view id,std::string_view chain_type) {
    if(!id.starts_with("scs_box.")) return std::nullopt;
    // base_vehicle.scs scs_box: dry_van_78_bd.pmc, ch_{2,3}_b_double.pmc, and the s_hook locator.
    if(chain_type=="b_double") return BoxTrailerShape{{3.91585,3.90415,1.25},{6.61279,4.21338,.70},3.447366};
    if(id=="scs_box.insulated") return BoxTrailerShape{{6.65385,7.00615,1.25},{},std::nullopt};
    return std::nullopt;
}

struct TrailerLink {
    double hitch_offset_m=0;   // from the preceding axle to this kingpin, behind +
    double wheelbase_m=0;     // from this kingpin to this axle
    double front_m=0,rear_m=0,half_width_m=0;   // about this kingpin
    TrailerBox chassis{};
    bool operator==(const TrailerLink&) const=default;
};

struct RigModel {
    // Tractor.
    double wheelbase_m=3.126;              // L1 at delta 0
    double wheelbase_per_rad2=.276;        // L1(delta) = wheelbase_m + wheelbase_per_rad2 * delta^2
    double rear_point_behind_base_m=0;     // P behind base_link (tag raised: within 2 cm; lowered: 0.59)
    double hitch_offset_m=.513;            // c: P to the fifth wheel, behind + (tag lowered: -0.10, ahead of P)
    double front_per_unit=.698;            // front angle delta per applied steering unit
    double applied_max=1.0;                // applied steering at full lock
    // Trailer.
    double trailer_wheelbase_m=7.937;      // L2: kingpin to the trailer's no-slip point
    // Bodies, m: tractor about base_link (estimates as research/yard_parking), trailer about the kingpin.
    double front_m=4.658,rear_m=2.0,half_width_m=1.25;
    double cab_back_m=2.36;                // cab back ahead of base_link (coupling: only the cab meets the raised trailer nose)
    // trailer_rear_m: kingpin to the trailer's rear end = to the game's parking check point (below), one
    // value for the body, the coupling goal (a trailer on a Load spot has its check point on the spot
    // point: research/job_target 4) and the parking goal. trailer_front_m: kingpin to the body's collision
    // box front (1.588 m; EU 96/53/EC allows 2.04 m from the kingpin to any front point, the corners here
    // 2.04 m at the 2.55 m width). The box is 13.70 m.
    double trailer_front_m=kBoxTrailerFrontAheadOfOriginM-kBoxTrailerKingpinAheadOfOriginM;
    double trailer_rear_m=kBoxTrailerKingpinAheadOfOriginM+kBoxTrailerCheckPointBehindOriginM,trailer_half_width_m=1.275;
    // Kingpin to the game's parking reference point (the check point is the last trailer's local
    // (0, 0, bbox max z)): the same as trailer_rear_m.
    double park_ref_behind_kingpin_m=kBoxTrailerKingpinAheadOfOriginM+kBoxTrailerCheckPointBehindOriginM;
    TrailerBox trailer_chassis;
    std::vector<TrailerLink> following_trailers;

    double front_max() const {return applied_max*front_per_unit;}
    double wheelbase(double delta) const {return wheelbase_m+wheelbase_per_rad2*delta*delta;}
    // Curvature of P's path for a front angle (left +, either direction of travel).
    double curvature(double delta) const {return std::tan(delta)/wheelbase(delta);}
    // Front angle for a curvature of P's path, clamped to +-front_max (curvature() rises monotonically).
    double front_for_curvature(double kappa) const {
        const double hi=front_max();
        if(!std::isfinite(kappa)) return 0;
        if(kappa>=curvature(hi)) return hi;
        if(kappa<=curvature(-hi)) return -hi;
        double d=std::atan(wheelbase_m*kappa);
        for(int i=0;i<30;++i) {   // Newton on tan(d) - kappa L1(d)
            const double f=std::tan(d)-kappa*wheelbase(d),df=1/(std::cos(d)*std::cos(d))-2*kappa*wheelbase_per_rad2*d;
            const double step=f/df;d=std::clamp(d-step,-hi,hi);
            if(std::abs(step)<1e-12) break;
        }
        return d;
    }
    // base_link travels on a circle sqrt(R^2 + offset^2) when P is on one of radius R.
    double base_curvature(double kappa_p) const {
        const double o=rear_point_behind_base_m;
        return o==0?kappa_p:kappa_p/std::sqrt(1+o*o*kappa_p*kappa_p);
    }
    double p_curvature(double kappa_base) const {
        const double o=rear_point_behind_base_m,q=1-o*o*kappa_base*kappa_base;
        return o==0?kappa_base:(q>1e-9?kappa_base/std::sqrt(q):(kappa_base>0?1e3:-1e3));
    }
    double fifth_wheel_behind_base_m() const {return rear_point_behind_base_m+hitch_offset_m;}
    std::size_t trailer_count() const {return 1+following_trailers.size();}
    TrailerLink trailer_link(std::size_t i) const {
        return i==0?TrailerLink{hitch_offset_m,trailer_wheelbase_m,trailer_front_m,trailer_rear_m,trailer_half_width_m,trailer_chassis}:following_trailers[i-1];
    }
    double last_kingpin_behind_base_m() const {
        double back=fifth_wheel_behind_base_m();
        for(std::size_t i=1;i<trailer_count();++i) back+=trailer_link(i-1).wheelbase_m+trailer_link(i).hitch_offset_m;
        return back;
    }
    double trailer_rear_behind_base_m() const {return last_kingpin_behind_base_m()+trailer_link(trailer_count()-1).rear_m;}
    double park_ref_behind_base_m() const {return last_kingpin_behind_base_m()+park_ref_behind_kingpin_m;}

    bool operator==(const RigModel&) const=default;

    // Measured variants (docs/29, 2026-12-01).
    static RigModel tag_axle_lowered() {
        RigModel m;m.wheelbase_m=3.747;m.wheelbase_per_rad2=.070;m.rear_point_behind_base_m=.592;m.hitch_offset_m=-.104;m.trailer_wheelbase_m=7.949;
        return m;
    }
    static RigModel trailer_first_axle_raised() {
        RigModel m;m.wheelbase_m=3.142;m.wheelbase_per_rad2=.323;m.hitch_offset_m=.500;m.trailer_wheelbase_m=8.58;
        return m;
    }
    // The LCC's fit (research/junction_turn model table: wheelbase from the configuration, hitch and trailer
    // axle fitted at lane-keeping speeds) that research/yard_parking used before the measurement.
    static RigModel research_s24() {
        RigModel m;m.wheelbase_m=3.158;m.wheelbase_per_rad2=0;m.hitch_offset_m=.478;m.trailer_wheelbase_m=7.851;m.front_per_unit=.70;m.applied_max=.94;
        return m;
    }
};

// The measured model of the reference tractor for its tag axle's state.
inline RigModel rig_model_for_tag_axle(bool tag_axle_down) {return tag_axle_down?RigModel::tag_axle_lowered():RigModel{};}
inline const char* tag_axle_text(const RigModel& m) {
    return m.rear_point_behind_base_m==RigModel::tag_axle_lowered().rear_point_behind_base_m?"lowered":m.rear_point_behind_base_m==0?"raised":"other";
}

// The largest hitch angle at which the yard maneuver reverses (control/maneuver.hpp); the yard planner
// keeps every reversing state of a plan within it (planning/yard_planner.hpp).
inline constexpr double kReverseHitchLimitRad=60*std::numbers::pi/180;

// L2 from the configuration: the mean of the grounded trailer axles' distances behind the kingpin
// (docs/29: 7.919 m with all three down, 8.575 m with the first raised; the fits 7.937 and 8.58).
inline double trailer_wheelbase_from_axles(std::span<const double> axle_behind_kingpin_m,std::span<const bool> grounded) {
    if(axle_behind_kingpin_m.size()!=grounded.size()) throw std::invalid_argument("trailer_wheelbase_from_axles: sizes differ");
    double sum=0;int n=0;
    for(std::size_t i=0;i<grounded.size();++i) if(grounded[i]) {sum+=axle_behind_kingpin_m[i];++n;}
    if(n==0) throw std::invalid_argument("trailer_wheelbase_from_axles: no grounded axle");
    return sum/n;
}

struct RigPose {double x=0,y=0,yaw=0;};
struct RigState {
    double x=0,y=0,yaw=0,hitch=0;
    FollowingHitches following_hitches{};
    double articulation(std::size_t i) const {return i==0?hitch:following_hitches[i-1];}
    double max_articulation(const RigModel& m) const {
        double angle=std::abs(hitch);
        for(std::size_t i=1;i<m.trailer_count();++i) angle=std::max(angle,std::abs(articulation(i)));
        return angle;
    }
};

inline RigPose base_pose(const RigState& s,const RigModel& m) {
    const double o=m.rear_point_behind_base_m;
    return {s.x+o*std::cos(s.yaw),s.y+o*std::sin(s.yaw),s.yaw};
}
inline RigState state_from_base(double x,double y,double yaw,double hitch,const RigModel& m,const FollowingHitches& following={}) {
    const double o=m.rear_point_behind_base_m;
    return {x-o*std::cos(yaw),y-o*std::sin(yaw),yaw,hitch,following};
}
// The fifth wheel (the kingpin when coupled) with the trailer's yaw.
inline RigPose kingpin_pose(const RigState& s,const RigModel& m) {
    return {s.x-m.hitch_offset_m*std::cos(s.yaw),s.y-m.hitch_offset_m*std::sin(s.yaw),s.yaw-s.hitch};
}
inline RigPose behind(const RigPose& p,double metres) {
    return {p.x-metres*std::cos(p.yaw),p.y-metres*std::sin(p.yaw),p.yaw};
}

template<class Visitor>
inline RigPose visit_trailers(const RigState& s,const RigModel& m,Visitor&& visit) {
    auto axle=RigPose{s.x,s.y,s.yaw};
    for(std::size_t i=0;i<m.trailer_count();++i) {
        const auto link=m.trailer_link(i);
        auto pin=behind(axle,link.hitch_offset_m);
        pin.yaw-=s.articulation(i);
        if(!visit(i,pin,link)) break;
        axle=behind(pin,link.wheelbase_m);
    }
    return axle;
}

inline RigPose trailer_axle_pose(const RigState& s,const RigModel& m) {
    return visit_trailers(s,m,[](std::size_t,const RigPose&,const TrailerLink&) {return true;});
}

// ETS2 samples the parking check point on the last trailer.
inline RigPose park_point_pose(const RigState& s,const RigModel& m) {
    return behind(trailer_axle_pose(s,m),m.park_ref_behind_kingpin_m-m.trailer_link(m.trailer_count()-1).wheelbase_m);
}

inline double trailer_yaw_error(const RigState& s,const RigModel& m,double target_yaw) {
    double yaw=s.yaw,worst=0;
    for(std::size_t i=0;i<m.trailer_count();++i) {
        yaw-=s.articulation(i);
        const double error=std::remainder(yaw-target_yaw,2*std::numbers::pi);
        if(std::abs(error)>std::abs(worst)) worst=error;
    }
    return worst;
}

inline double articulation_error(const RigState& actual,const RigState& reference,std::size_t index) {
    return std::remainder(actual.articulation(index)-reference.articulation(index),2*std::numbers::pi);
}

inline double max_articulation_error(const RigState& actual,const RigState& reference,const RigModel& model) {
    double worst=0;
    for(std::size_t i=0;i<model.trailer_count();++i) {
        const double e=articulation_error(actual,reference,i);
        if(std::abs(e)>std::abs(worst)) worst=e;
    }
    return worst;
}

// d/ds of (x, y, yaw, hitch) per metre of P's travel in direction d.
inline std::array<double,4> rig_derivative(const RigState& s,int d,double delta,const RigModel& m,bool trailer) {
    const double w=d*m.curvature(delta);
    const double h=trailer?w*(1+m.hitch_offset_m*std::cos(s.hitch)/m.trailer_wheelbase_m)-d*std::sin(s.hitch)/m.trailer_wheelbase_m:0.0;
    return {d*std::cos(s.yaw),d*std::sin(s.yaw),w,h};
}
// One midpoint step of ds metres (as research/yard_parking).
inline void rig_step(RigState& s,int d,double delta,double ds,const RigModel& m,bool trailer) {
    if(trailer && !m.following_trailers.empty()) {
        const auto rate=[&](const RigState& state) {
            RigState result{d*std::cos(state.yaw),d*std::sin(state.yaw),d*m.curvature(delta),0};
            double speed=d,yaw_rate=result.yaw;
            for(std::size_t i=0;i<m.trailer_count();++i) {
                const auto link=m.trailer_link(i);
                const double beta=state.articulation(i),c=std::cos(beta),sn=std::sin(beta);
                const double next_rate=(speed*sn-link.hitch_offset_m*yaw_rate*c)/link.wheelbase_m;
                (i==0?result.hitch:result.following_hitches[i-1])=yaw_rate-next_rate;
                speed=speed*c+link.hitch_offset_m*yaw_rate*sn;
                yaw_rate=next_rate;
            }
            return result;
        };
        const auto advance=[&](RigState& state,const RigState& v,double step) {
            constexpr double turn=2*std::numbers::pi;
            state.x+=v.x*step;state.y+=v.y*step;
            state.yaw=std::remainder(state.yaw+v.yaw*step,turn);
            state.hitch=std::remainder(state.hitch+v.hitch*step,turn);
            for(std::size_t i=0;i<m.following_trailers.size();++i)
                state.following_hitches[i]=std::remainder(state.following_hitches[i]+v.following_hitches[i]*step,turn);
        };
        auto mid=s;
        advance(mid,rate(s),ds/2);
        advance(s,rate(mid),ds);
        return;
    }
    const auto k1=rig_derivative(s,d,delta,m,trailer);
    const RigState mid{s.x+k1[0]*ds/2,s.y+k1[1]*ds/2,s.yaw+k1[2]*ds/2,s.hitch+k1[3]*ds/2};
    const auto k2=rig_derivative(mid,d,delta,m,trailer);
    s.x+=k2[0]*ds;s.y+=k2[1]*ds;
    s.yaw=std::remainder(s.yaw+k2[2]*ds,2*std::numbers::pi);
    s.hitch=std::remainder(s.hitch+k2[3]*ds,2*std::numbers::pi);
}

// Steady turn: hitch angle and front angle that keep the trailer's no-slip point on a circle of
// curvature k2 (signed, in the sense of the trailer's yaw). Tractor curvature k1 = sin b / (L2 + c cos b),
// trailer curvature k2 = k1 / (cos b + c k1 sin b); solved for b by bisection.
inline std::pair<double,double> steady_turn(double k2,const RigModel& m) {
    if(std::abs(k2)<1e-9) return {0,0};
    const double c=m.hitch_offset_m,L2=m.trailer_wheelbase_m;
    const auto curv=[&](double b) {const double k1=std::sin(b)/(L2+c*std::cos(b));return k1/(std::cos(b)+c*k1*std::sin(b));};
    double lo=-1.4,hi=1.4;
    for(int i=0;i<60;++i) {const double mid=(lo+hi)/2;(curv(mid)<k2?lo:hi)=mid;}
    const double b=(lo+hi)/2;
    return {b,m.front_for_curvature(std::sin(b)/(L2+c*std::cos(b)))};
}
// Hitch angle of a steady forward turn at a fixed front angle (beta' = 0): sin b = k1 (L2 + c cos b).
inline double steady_hitch(double delta,const RigModel& m) {
    const double k1=m.curvature(delta),c=m.hitch_offset_m,L2=m.trailer_wheelbase_m;
    double lo=-std::numbers::pi/2,hi=std::numbers::pi/2;   // sin b - k1 (L2 + c cos b) rises on (-pi/2, pi/2) for |c k1| < 1
    for(int i=0;i<80;++i) {const double mid=(lo+hi)/2;(std::sin(mid)-k1*(L2+c*std::cos(mid))<0?lo:hi)=mid;}
    return (lo+hi)/2;
}

inline std::pair<RigState,double> steady_chain(double curvature,const RigModel& m) {
    RigState s;
    if(m.following_trailers.empty()) {
        const auto [b,d]=steady_turn(curvature,m);
        s.hitch=b;
        return {s,d};
    }
    for(std::size_t i=m.trailer_count();i-->0;) {
        const auto link=m.trailer_link(i);
        const double kl=curvature*link.wheelbase_m;
        const double b=std::atan(kl)+std::asin(std::clamp(curvature*link.hitch_offset_m/std::hypot(1,kl),-1.0,1.0));
        (i==0?s.hitch:s.following_hitches[i-1])=b;
        curvature=std::sin(b)/(link.wheelbase_m+link.hitch_offset_m*std::cos(b));
    }
    return {s,m.front_for_curvature(curvature)};
}

// ---- path follower gains
struct LqrGain {
    std::array<double,kMaxRigTrailers+2> k{};
    int n=3;
    double feedback(double lat,double yaw,const RigState& actual,const RigState& reference={}) const {
        double u=k[0]*lat+k[1]*yaw;
        for(int i=2;i<n;++i) u+=k[std::size_t(i)]*articulation_error(actual,reference,std::size_t(i-2));
        return u;
    }
};
struct RigGains {LqrGain trailer_forward,trailer_reverse,tractor_forward,tractor_reverse;};
struct RigGainWeights {
    // Bryson weights (research/yard_parking): trailer 0.25 m, 4 deg trailer yaw, 8 deg hitch; tractor
    // alone 0.15 m, 4 deg; front angle 0.35 rad.
    double trailer_lateral_m=.25,trailer_yaw_rad=4*std::numbers::pi/180,trailer_hitch_rad=8*std::numbers::pi/180;
    double tractor_lateral_m=.15,tractor_yaw_rad=4*std::numbers::pi/180;
    double front_rad=.35;
    double step_m=.05;
};

namespace rig_detail {
template<std::size_t N>
inline LqrGain lqr(int n,const std::array<std::array<double,N>,N>& A,const std::array<double,N>& B,const std::array<double,N>& Q,double R,double ds) {
    std::array<std::array<double,N>,N> Ad{},P{};std::array<double,N> Bd{};
    const auto un=std::size_t(n);
    for(std::size_t i=0;i<un;++i) {for(std::size_t j=0;j<un;++j) Ad[i][j]=(i==j?1.0:0.0)+A[i][j]*ds;Bd[i]=B[i]*ds;P[i][i]=Q[i];}
    LqrGain g;g.n=n;
    for(int it=0;it<200000;++it) {
        std::array<double,N> PB{};for(std::size_t i=0;i<un;++i) for(std::size_t j=0;j<un;++j) PB[i]+=P[i][j]*Bd[j];
        double s=R;for(std::size_t i=0;i<un;++i) s+=Bd[i]*PB[i];
        std::array<double,N> BPA{};for(std::size_t j=0;j<un;++j) for(std::size_t i=0;i<un;++i) BPA[j]+=PB[i]*Ad[i][j];
        std::array<double,N> K{};for(std::size_t j=0;j<un;++j) K[j]=BPA[j]/s;
        std::array<std::array<double,N>,N> PA{},Pn{};
        for(std::size_t i=0;i<un;++i) for(std::size_t j=0;j<un;++j) for(std::size_t k=0;k<un;++k) PA[i][j]+=P[i][k]*Ad[k][j];
        double change=0;
        for(std::size_t i=0;i<un;++i) for(std::size_t j=i;j<un;++j) {
            double v=(i==j)?Q[i]:0;
            for(std::size_t k=0;k<un;++k) v+=Ad[k][i]*PA[k][j];
            v-=BPA[i]*K[j];
            Pn[i][j]=Pn[j][i]=v;change=std::max(change,std::abs(v-P[i][j]));
        }
        P=Pn;std::copy(K.begin(),K.end(),g.k.begin());
        if(change<1e-9*std::max(1.0,std::abs(P[0][0]))) break;
    }
    return g;
}
} // namespace rig_detail

// Error models per metre of P's travel in direction d, linearised about straight motion with L1 at delta 0:
//   trailer z = [lateral of the trailer's no-slip point, trailer yaw, hitch], tractor z = [lateral of P, yaw].
// The control law is delta = delta_ff - k . z.
inline RigGains rig_gains(const RigModel& m,const RigGainWeights& w={}) {
    RigGains g;
    const double L1=m.wheelbase_m,c=m.hitch_offset_m,L2=m.trailer_wheelbase_m;
    const std::array<double,3> Qt{1/(w.trailer_lateral_m*w.trailer_lateral_m),1/(w.trailer_yaw_rad*w.trailer_yaw_rad),1/(w.trailer_hitch_rad*w.trailer_hitch_rad)};
    const std::array<double,3> Qb{1/(w.tractor_lateral_m*w.tractor_lateral_m),1/(w.tractor_yaw_rad*w.tractor_yaw_rad),0};
    const double R=1/(w.front_rad*w.front_rad);
    for(const int d:{1,-1}) {
        auto& trailer_gain=d>0?g.trailer_forward:g.trailer_reverse;
        if(m.following_trailers.empty()) {
            std::array<std::array<double,3>,3> A{};std::array<double,3> B{};
            A[0][1]=d;A[1][2]=d/L2;A[2][2]=-d/L2;
            B[1]=-d*c/(L1*L2);B[2]=d*(1/L1+c/(L1*L2));
            trailer_gain=rig_detail::lqr(3,A,B,Qt,R,w.step_m);
        } else {
            constexpr auto N=kMaxRigTrailers+2;
            std::array<std::array<double,N>,N> A{};
            std::array<double,N> B{},Q{},yaw_rate{};
            A[0][1]=d;
            Q[0]=Qt[0];Q[1]=Qt[1];
            double yaw_input=d/L1;
            for(std::size_t i=0;i<m.trailer_count();++i) {
                const auto link=m.trailer_link(i);
                const double ratio=link.hitch_offset_m/link.wheelbase_m;
                const auto row=i+2;
                for(std::size_t j=2;j<row;++j) {
                    A[row][j]=(1+ratio)*yaw_rate[j];
                    yaw_rate[j]*=-ratio;
                }
                yaw_rate[row]=d/link.wheelbase_m;
                A[row][row]=-yaw_rate[row];
                B[row]=(1+ratio)*yaw_input;
                yaw_input*=-ratio;
                Q[row]=Qt[2];
            }
            A[1]=yaw_rate;B[1]=yaw_input;
            trailer_gain=rig_detail::lqr(int(m.trailer_count()+2),A,B,Q,R,w.step_m);
        }
        std::array<std::array<double,3>,3> Ab{};std::array<double,3> Bb{};
        Ab[0][1]=d;Bb[1]=d/L1;
        (d>0?g.tractor_forward:g.tractor_reverse)=rig_detail::lqr(2,Ab,Bb,Qb,R,w.step_m);
    }
    return g;
}

} // namespace control
