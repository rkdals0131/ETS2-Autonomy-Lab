#pragma once
#include "control/acc_mpc.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <numbers>

namespace sim {
// 관측은 20 ms 격자에서 일어난다. 명령 시각보다 이른 프레임에는 적용하지 않는다.
template<class T> struct CommandDelay {
    std::deque<T> pending;
    void reset(double seconds,double dt) {
        pending.assign(size_t(std::ceil(seconds/dt)),T{});
    }
    T apply(T value) {
        if(pending.empty()) return value;
        pending.push_back(value);
        const T first=pending.front();pending.pop_front();
        return first;
    }
};

struct Pedals {
    double throttle=0,brake=0;
    int retarder=0;
    bool engine_brake=false;
};

// 두 MCAP에서 SDK 전방 가속도는 60 Hz 10프레임의 속도 차분이다.
// 물리 적분과 저크 측정에는 순간 가속도를 보존하고 관측만 같은 시간 폭으로 평균한다.
struct SdkAcceleration {
    static constexpr double duration=10./60;
    struct Interval {double dt,dv;};
    std::deque<Interval> intervals;
    double seconds=0,change=0;
    void push(double dv,double dt) {
        intervals.push_back({dt,dv});seconds+=dt;change+=dv;
        while(seconds>duration) {
            auto& i=intervals.front();
            const double remove=std::min(seconds-duration,i.dt);
            const double part=i.dv*remove/i.dt;
            seconds-=remove;change-=part;i.dt-=remove;i.dv-=part;
            if(i.dt==0) intervals.pop_front();
        }
    }
    double value() const {return seconds>0?change/seconds:0;}
};

// Scania S 6x2, G33CM-R. docs/vehicle/31_plant_parameters.md, ACC_Controller.cpp의
// 토크·제동 표, acc/results/auto_shift_fit.json. 클러치와 변속 문턱은 근사값이다.
struct Powertrain {
    static constexpr double gravity=9.81,final_drive=2.59/.506;
    // SDK 2~13단이 표시 1~12단이다. 크롤러와 OD는 자동 선택하지 않는다.
    static constexpr double ratios[]{0,20.81,16.16,12.57,9.76,7.56,5.87,4.55,3.53,2.77,2.15,1.66,1.29,1.0,.78};
    static double shaft_rpm(double v,int gear) {return v*ratios[gear]*final_drive*30/std::numbers::pi;}
    template<size_t N>
    static double table(double x,const double (&xs)[N],const double (&ys)[N]) {
        if(x<=xs[0]) return ys[0];
        for(size_t i=1;i<N;++i) if(x<=xs[i]) return std::lerp(ys[i-1],ys[i],(x-xs[i-1])/(xs[i]-xs[i-1]));
        return ys[N-1];
    }

    SdkAcceleration acceleration;
    double mass=20300,rpm=550,torque=0,shift_s=0,braking=0,retarding=0;
    bool trailer=true,lowered=false;
    int gear=0;
    Pedals applied;
    CommandDelay<Pedals> delay;

    void reset(double v,int initial,double kg,bool towing,bool tag_down,double delay_s,double dt) {
        *this=Powertrain{};
        trailer=towing;lowered=tag_down;mass=kg;
        gear=initial;
        if(!gear && v>0) {
            gear=4;
            while(gear<13 && shaft_rpm(v,gear)>1400) ++gear;
        }
        rpm=std::max(550.,shaft_rpm(v,gear));
        torque=-(215.1+.0512*rpm);
        delay.reset(delay_s,dt);
    }
    void feedback(AccMpc::Input& in,double grade) const {
        in.gear=gear;in.engine_rpm=rpm;in.pitch_rad=grade;in.mass_prior_kg=mass;
        in.actuation_valid=true;in.throttle_applied=applied.throttle;
        in.brake_applied=applied.brake;in.retarder_applied=applied.retarder;
    }

    void shift(double v,const Pedals& u,double dt) {
        shift_s=std::max(0.,shift_s-dt);
        if(v==0 && u.throttle==0) {gear=0;shift_s=0;return;}
        if(shift_s>0) return;
        if(!gear) {gear=4;shift_s=.15;return;}
        const double rev=shaft_rpm(v,gear);
        const bool motor=u.engine_brake || u.retarder==5;
        int next=gear;
        if(motor) {
            while(next>4 && shaft_rpm(v,next-1)<=2200 && shaft_rpm(v,next)>550) --next;
        } else if(rev>1450+300*u.throttle && gear<13) {
            ++next;
            if(next<13 && gear<=8 && shaft_rpm(v,next+1)>=900) ++next;
        } else if((gear>5 && rev<(u.throttle>0?800:720)) ||
                  (gear==5 && rev<427 && u.throttle>0)) {
            // 저속에서는 클러치가 미끄러져도 단을 유지한다. 427 rpm은 실주행 저속 구간의 관측 하한이다.
            --next;
            if(next>4 && shaft_rpm(v,next)<900) --next;
        }
        if(next!=gear) {shift_s=gear<=4 && next>gear?.55:.28;gear=next;}
    }

    double service(double v,double pedal) const {
        // 20.3 t 기준 추가 감속. 속도 축은 5.6~12 m/s 구간에서 선형 보간한다.
        static constexpr double b[]{0,.02,.05,.1,.2,.3,.4,.5,.75,1};
        static constexpr double low[]{0,.36,.85,1.7,3.25,3.95,4.25,5.45,7.2,8.5};
        static constexpr double high[]{0,.48,1.17,2.29,3.3,4.15,4.9,6,8.5,9.6};
        double decel;
        if(trailer) decel=std::lerp(table(pedal,b,low),table(pedal,b,high),std::clamp((v-5.6)/6.4,0.,1.))*20300/mass;
        else {
            // 단독 측정은 타력을 포함한 총 감속이므로 70→20 구간의 타력을 뺀다.
            static constexpr double p[]{0,.05,.1,.2,.3,.5,1};
            static constexpr double up[]{0,.75,1.35,2.37,3.57,5.10,8.67};
            static constexpr double down[]{0,1.09,2.02,4.03,5.38,6.49,8.63};
            decel=table(pedal,p,lowered?down:up)*11967/mass;
        }
        return decel*std::lerp(1.6,1.,std::clamp((v-2.53)/(5.6-2.53),0.,1.));
    }

    void advance(double& v,double& a,const Pedals& command,double pitch,double dt) {
        const auto u=delay.apply(command);
        shift(v,u,dt);
        const double rev=shaft_rpm(v,gear);
        rpm=std::max(550.,rev);
        const double previous_throttle=applied.throttle;
        applied=u;
        applied.throttle=shift_s>0?0:std::lerp(previous_throttle,u.throttle,1-std::exp(-dt/.035));
        constexpr double axis[]{300,440,1000,1300,1600,1900,2300,2500};
        constexpr double full[]{.1,.4,1,1,.82,.72,.4,.1};
        const double friction=215.1+.0512*rpm;
        const double demand=std::lerp(-friction,2700*table(rpm,axis,full),1-std::pow(1-applied.throttle,1.33));
        const double rise=std::lerp(1700.,3600.,std::clamp((rpm-800)/450,0.,1.));
        // 가속 페달 상승 응답과 토크 상승률 한계를 분리한다 (acc/results/actuator_lag.json).
        const double response=std::lerp(torque,demand,1-std::exp(-dt/.33));
        torque=std::min({demand,response,torque+dt*(torque>1800?2000:rise)});
        const double ratio=ratios[gear]*final_drive;
        const double resistance=(trailer?.0077:.0072)*mass*gravity+3*v*v;
        const bool coupled=gear && shift_s<=0;
        const bool locked=coupled && rev>550;
        double drive=coupled?.972*ratio*(locked?torque:std::max(0.,torque)):0.;
        // 정지 시 클러치는 열린다. 구르는 중에는 공회전 속도까지 제한된 힘으로 회전수를 회복한다.
        if(coupled && v>0 && rev<=550 && !u.brake) {
            const double idle_v=550/shaft_rpm(1,gear);
            drive=std::max(drive,resistance+std::min(14000.-resistance,mass*(idle_v-v)/.30));
        }
        constexpr double slopes[]{0,4.33,9.04,14.69,21.03,26.2};
        const double ret=slopes[u.retarder]*v*final_drive*final_drive/mass;
        retarding=std::lerp(retarding,ret,1-std::exp(-dt/.1));
        const bool motor=u.engine_brake || u.retarder==5;
        const double effective_mass=mass+(locked?4.6*ratio*ratio:0.);
        const double eb=motor && locked?std::max(0.,std::min(3000.,(rpm-550)*5.15)-friction)*ratio/effective_mass:0;
        // 5단의 엔진 제동은 페달과 완전히 더해지지 않는다 (docs/31).
        // 저속 제동 표는 타력 0.1 m/s²를 제외한 값이다. 20 km/h에서 표에 이미
        // 포함된 엔진 마찰을 다시 더하지 않도록 고속 표로 넘어갈 때까지 보정한다.
        const double low=std::clamp((12-v)/(12-5.6),0.,1.);
        const double drag=std::max(0.,-drive)/effective_mass;
        const double overlap=trailer?low*drag*std::min(u.brake/.1,1.):0.;
        const double service_target=std::max(0.,service(v,u.brake)-overlap);
        braking=std::lerp(braking,service_target,1-std::exp(-dt/.30));
        const double decel=std::max(eb,braking)+retarding;
        const double force=(drive-resistance)/effective_mass-decel-gravity*std::sin(pitch);
        const double next=std::max(0.,v+force*dt);
        acceleration.push(next-v,dt);
        a=(next-v)/dt;v=next;
    }
};
} // namespace sim
