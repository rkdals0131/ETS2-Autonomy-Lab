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
    static double ratio(int gear) {return gear==-1?16.23:ratios[gear];}
    static double shaft_rpm(double v,int gear) {return v*ratio(gear)*final_drive*30/std::numbers::pi;}
    template<size_t N>
    static double table(double x,const double (&xs)[N],const double (&ys)[N]) {
        if(x<=xs[0]) return ys[0];
        for(size_t i=1;i<N;++i) if(x<=xs[i]) return std::lerp(ys[i-1],ys[i],(x-xs[i-1])/(xs[i]-xs[i-1]));
        return ys[N-1];
    }

    SdkAcceleration acceleration;
    double mass=20300,rpm=550,torque=0,shift_s=0,braking=0,retarding=0,slip_s=0,release_s=0;
    bool trailer=true,lowered=false,launch=false,reverse=false;
    int gear=0,next_gear=0,launch_gear=4;
    Pedals applied;
    CommandDelay<Pedals> delay;

    // The SDK engine gear can be neutral while the display retains the selected
    // launch ratio. Never carry a cruising gear or reverse into a forward start.
    void select_launch_gear(int selected) {
        const int automatic=trailer?4:5;
        launch_gear=selected>=2 && selected<=automatic?selected:automatic;
    }
    void reset(double v,int initial,double kg,bool towing,bool tag_down,double delay_s,double dt) {
        *this=Powertrain{};
        trailer=towing;lowered=tag_down;mass=kg;
        select_launch_gear(initial);
        gear=initial;reverse=gear<0;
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
        if(next_gear && shift_s==0) {gear=next_gear;next_gear=0;}
        const double rev=shaft_rpm(v,gear);
        // 첫 기록에서 단독 5단은 브레이크 0.11에도 공회전이 유지되고 약 0.15에서
        // 중립으로 빠진다. 트레일러를 단 3단은 약 0.11에서 클러치가 열린다.
        if((v==0 && u.throttle==0) || (rev<650 && u.brake>=(trailer?.11:.14)) ||
           (release_s>0 && u.throttle==0)) {
            // On the Dec 17/21 starts the clutch released before the SDK
            // reported neutral (126-150 ms after the brake command).
            if(gear>0) {
                select_launch_gear(gear);
                release_s+=dt;
            }
            if(gear<=0 || release_s>=.12) {gear=0;release_s=0;}
            next_gear=0;shift_s=0;launch=false;
            return;
        }
        if(release_s>0) {
            // A short brake tap interrupted take-up before reaching neutral.
            release_s=0;shift_s=.18;launch=true;
        }
        if(shift_s>0) return;
        if(!gear) {
            if(u.throttle>0) {
                if(reverse) gear=-1;
                else next_gear=launch_gear;
                shift_s=.18;launch=true;
            }
            return;
        }
        if(reverse || launch) return;
        const bool motor=u.engine_brake || u.retarder==5;
        int next=gear;
        // 033429 감속 변속 직전 축 회전수는 SDK 7단 약 835, 9단 약 880, 11단 약 915 rpm이다.
        const double down=std::clamp(880.+20*(gear-9),800.,920.);
        if(motor) {
            while(next>4 && shaft_rpm(v,next-1)<=2200 && shaft_rpm(v,next)>550) --next;
        } else if(rev>1400+300*u.throttle && gear<13) {
            ++next;
            if(next<13 && gear<=8 && shaft_rpm(v,next+1)>=880) ++next;
        } else if((gear>5 && rev<down) ||
                  (gear==5 && rev<427 && u.throttle>0)) {
            // 저속에서는 클러치가 미끄러져도 단을 유지한다. 427 rpm은 실주행 저속 구간의 관측 하한이다.
            --next;
            // 두 단을 내려 바로 상향 변속 문턱을 넘는 경우 한 단만 낮춘다.
            if(next>5 && gear<=9 && shaft_rpm(v,next-1)<1400+300*u.throttle) --next;
        }
        if(next!=gear) {
            // 일반 자동 변속에서 클러치가 열리고 기어 표시가 바뀌기까지 0.43~0.48초다.
            if(motor) {gear=next;shift_s=.28;}
            else {next_gear=next;shift_s=.45;}
        }
    }

    double service(double v,double pedal) const {
        // 20.3 t 기준 추가 감속. 속도 축은 5.6~12 m/s 구간에서 선형 보간한다.
        static constexpr double b[]{0,.02,.05,.1,.2,.3,.4,.5,.75,1};
        static constexpr double low[]{0,.36,.85,1.7,3.25,3.95,4.25,5.45,7.2,8.5};
        static constexpr double high[]{0,.48,1.17,2.29,3.3,4.15,4.9,6,8.5,9.6};
        // 단독 측정은 타력을 포함한 총 감속이므로 70→20 구간의 타력을 뺀다.
        static constexpr double p[]{0,.05,.1,.2,.3,.5,1};
        static constexpr double up[]{0,.75,1.35,2.37,3.57,5.10,8.67};
        static constexpr double down[]{0,1.09,2.02,4.03,5.38,6.49,8.63};
        constexpr double tractor=11967,empty=20300;
        double force=table(pedal,p,lowered?down:up)*tractor;
        if(trailer) {
            // 빈 트레일러는 페달 0.2 부근부터 바퀴가 잠겨 힘이 늘지 않는다. 실은 무게만큼
            // 접지력이 커지면 같은 잠김 비율에 이르는 페달과 힘이 함께 커진다.
            const double load=std::max(1.,(mass-tractor)/(empty-tractor)),share=pedal/load;
            const double both=std::lerp(table(share,b,low),table(share,b,high),std::clamp((v-5.6)/6.4,0.,1.))*empty;
            force+=load*std::max(0.,both-table(share,p,up)*tractor);
        }
        const double decel=force/mass;
        // 1.6배는 9 km/h 이하의 바퀴 토크 측정값이다. 미세 제동에서는 바퀴 토크와
        // 차체 감속도가 비례하지 않아 기본 감속 표를 유지한다.
        const double low_speed=std::clamp(1.-(v-2.53)/(5.6-2.53),0.,1.);
        return decel*(1.+.6*low_speed*std::clamp((pedal-.05)/.1,0.,1.));
    }

    void advance(double& v,double& a,const Pedals& command,double pitch,double dt) {
        const auto u=delay.apply(command);
        shift(v,u,dt);
        const double rev=shaft_rpm(v,gear);
        // 출발 중에는 엔진이 먼저 회전하고 클러치는 천천히 맞물린다.
        if(rev>=rpm || (rev>=500 && u.throttle==0)) launch=false;
        const double free_rpm=550+900*std::min(.5,u.throttle);
        if(launch && !reverse && shift_s>0) rpm=550;
        else if(launch) rpm=std::lerp(rpm,free_rpm,1-std::exp(-dt/.15));
        // 공회전 목표는 550 rpm이다. 제동 부하로 실제 엔진 회전수가 내려가는 폭은 별도로 추정하지 않는다.
        else if(next_gear) rpm=std::max(550.,std::lerp(rev,shaft_rpm(v,next_gear),1.-shift_s/.45));
        else rpm=std::max(550.,rev);
        const double previous_throttle=applied.throttle;
        applied=u;
        // 변속이 끝나기 전 회전수를 맞추는 동안 엔진 토크는 이미 회복하기 시작한다.
        const bool cut=shift_s>(next_gear && !launch?.15:0.);
        applied.throttle=cut?0:std::lerp(previous_throttle,u.throttle,1-std::exp(-dt/.035));
        constexpr double axis[]{300,440,1000,1300,1600,1900,2300,2500};
        constexpr double full[]{.1,.4,1,1,.82,.72,.4,.1};
        const double friction=215.1+.0512*rpm;
        const double gas=applied.throttle;
        // Full-pedal launch with a slipping clutch peaked at 2977-2979 Nm
        // on both Dec 17 and Dec 21. Keep the measured locked-gear curve.
        const double maximum=(launch && !reverse?2980.:2700.)*table(rpm,axis,full);
        // 033429 저속 정속 구간에서는 794 rpm, 스로틀 0.043에서 약 +30 Nm다.
        // 1,000 rpm 아래의 작은 입력에 보조 토크가 붙고 부하가 커지면 전부하 표로 수렴한다.
        const double assist=14*std::max(0.,1000-rpm)*std::min(gas,.1)*std::clamp((.4-gas)/.3,0.,1.);
        const double demand=std::min(maximum,std::lerp(-friction,maximum,1-std::pow(1-gas,1.33))+assist);
        const double rise=std::lerp(1700.,3600.,std::clamp((rpm-800)/450,0.,1.));
        // 가속 페달 상승 응답과 토크 상승률 한계를 분리한다 (acc/results/actuator_lag.json).
        const double response=std::lerp(torque,demand,1-std::exp(-dt/.12));
        // With the clutch slipping at launch, engine torque responds to
        // the filtered pedal before torque reaches the wheels. A locked
        // driveline's rise limit here would delay clutch take-up twice.
        torque=launch && !reverse && !cut ? demand :
            std::min({demand,response,torque+dt*(torque>1800?2000:rise)});
        const double ratio=Powertrain::ratio(next_gear && !cut?next_gear:gear)*final_drive;
        const double resistance=(trailer?.0077:.0072)*mass*gravity+3*v*v;
        const bool coupled=gear && !cut && release_s==0;
        const bool locked=coupled && !launch;
        slip_s=coupled && launch?slip_s+dt:0.;
        double drive=0;
        if(locked) {
            // 회전수가 공회전보다 낮아지면 조속기가 토크를 올린다. 제동에서도 같은 식을 쓴다.
            // 5단 1.38 m/s에서 축 환산 약 510 rpm, 엔진 토크 약 600 Nm를 관측했다.
            const double idle=std::clamp(15*(550.-rev)+resistance/(.972*ratio),-friction,800.*std::clamp(rev/480.,.5,1.));
            drive=.972*ratio*std::max(torque,idle);
        } else if(coupled) {
            // 두 기록에서 클러치가 열려 있는 저속 출발의 구동력은, 전진 시 완전히
            // 연결했을 때의 약 0.3~0.6배다. R1은 높은 감속비로 더 적게 전달한다.
            // In both recorded launches almost no wheel torque is available
            // for the first 0.1 s after engine torque returns. The clutch
            // starts to transmit over the next 0.3 s.
            const double fill=reverse?.5:std::clamp((slip_s-.10)/.30,0.,1.);
            const double transfer=std::lerp(.30,.55,std::clamp(rev/rpm,0.,1.))*fill;
            // R1 launches against the idle governor. Without this torque the
            // slipping clutch can stall forever at small positive pedal inputs.
            const double idle=reverse && gas>0 ? std::clamp(15*(550.-rev),0.,800.) : 0.;
            drive=.972*ratio*std::max(idle,torque)*transfer;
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
        if(v==0 && launch && u.brake==0 && !reverse) braking=0;
        braking=std::lerp(braking,service_target,1-std::exp(-dt/.30));
        const double decel=std::max(eb,braking)+retarding;
        const double force=(drive-resistance)/effective_mass-decel-gravity*std::sin(pitch);
        const double next=std::max(0.,v+force*dt);
        acceleration.push(next-v,dt);
        a=(next-v)/dt;v=next;
    }
};
} // namespace sim
