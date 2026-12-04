#pragma once
// The measured truck plant of the yard tests (yard_parking_test S34, yard_session_test S38), one game
// frame at a time:
//   SteerPlant  the applied steering's rate per stick unit and its centering per signed speed
//               (turn-20261201-182135: reverse 3 km/h, standstill, 5, 10, 15 km/h; VirtualEps's 20 km/h
//               beyond), or VirtualEps's measured plant (the S24 variant, centering x 0.974).
//   PedalPlant  throttle and brake of turn-20261201-194657 without creep: dead times, the throttle's lag,
//               the automatic's engagement time from a standstill, coasting; extra resistance for what a
//               test adds (the parking brake).
#include "control/virtual_eps.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <deque>
#include <utility>
#include <vector>

namespace rig_plant {

inline double table_at(const std::vector<std::array<double,2>>& t,double x) {
    if(x<=t.front()[0]) return t.front()[1];
    for(std::size_t i=1;i<t.size();++i) if(x<=t[i][0]) return t[i-1][1]+(t[i][1]-t[i-1][1])*(x-t[i-1][0])/(t[i][0]-t[i-1][0]);
    return t.back()[1];
}

struct SteerPlant {
    std::vector<std::array<double,3>> table;   // signed speed m/s, rate a /s, centering c /s
    bool virtual_eps=false;
    static SteerPlant measured() {
        SteerPlant p;
        p.table={{-3/3.6,.7331,.215},{0,.7367,.4853},{5/3.6,.6252,.2495},{10/3.6,.6031,.4809},{15/3.6,.6095,.7493},{20/3.6,.570,.939}};
        return p;
    }
    std::pair<double,double> at(double v) const {
        if(virtual_eps) {const auto p=VirtualEps::plant(v);return {p.rate,p.centering};}
        if(v<=table.front()[0]) return {table.front()[1],table.front()[2]};
        for(std::size_t i=1;i<table.size();++i) if(v<=table[i][0]) {
            const double f=(v-table[i-1][0])/(table[i][0]-table[i-1][0]);
            return {table[i-1][1]+f*(table[i][1]-table[i-1][1]),table[i-1][2]+f*(table[i][2]-table[i-1][2])};
        }
        return {table.back()[1],table.back()[2]};
    }
    // The applied value after one frame of the stick command.
    double step(double applied,double command,double v,double dt,double applied_max) const {
        const auto [a,c]=at(v);
        const double centering=virtual_eps?.974*c:c;
        return std::clamp(applied+dt*(a*command-centering*applied),-applied_max,applied_max);
    }
};

struct PedalSettings {
    std::vector<std::array<double,2>> throttle_table{{0,0},{.02,0},{.05,.018},{.1,.32},{.15,.47},{.2,.64},{.3,.90},{1.0,2.7}};
    std::vector<std::array<double,2>> brake_table{{0,0},{.1,.85},{.2,2.2},{.3,3.2},{1.0,9.0}};
    double coast=.0185,engage_s=.35,throttle_dead_s=.1,throttle_tau_s=.2,brake_dead_s=.08;
};

class PedalPlant {
public:
    explicit PedalPlant(const PedalSettings& settings={},double frame_hz=60)
        :s_(settings),th_q_(std::size_t(std::lround(settings.throttle_dead_s*frame_hz)),0.0),br_q_(std::size_t(std::lround(settings.brake_dead_s*frame_hz)),0.0) {}
    // One frame: v (signed m/s) under the pedals, the gear's sign (0 neutral) and extra resistance
    // (m/s^2). Returns the frame's mean speed.
    double step(double& v,double dt,double throttle,double brake,int gear,double extra_resist=0) {
        double u=throttle,b=brake;
        if(!th_q_.empty()) {th_q_.push_back(u);u=th_q_.front();th_q_.pop_front();}
        if(!br_q_.empty()) {br_q_.push_back(b);b=br_q_.front();br_q_.pop_front();}
        th_eff_+=(u-th_eff_)*dt/s_.throttle_tau_s;
        const bool still=std::abs(v)<1e-4;
        if(still) engage_=(th_eff_>.02 && gear!=0)?engage_+dt:0.0;
        const double drive=(gear!=0 && (!still || engage_>=s_.engage_s))?gear*table_at(s_.throttle_table,th_eff_):0.0;
        const double resist=table_at(s_.brake_table,b)+s_.coast+extra_resist;
        const double v0=v;
        if(still) v=std::abs(drive)>resist?(drive-(drive>0?resist:-resist))*dt:0.0;
        else {
            const double sg=v>0?1.0:-1.0;
            v+=(drive-sg*resist)*dt;
            if(v*sg<0 && std::abs(drive)<resist) v=0;
        }
        return (v0+v)/2;
    }
private:
    PedalSettings s_;
    std::deque<double> th_q_,br_q_;
    double th_eff_=0,engage_=0;
};

} // namespace rig_plant
