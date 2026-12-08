#pragma once
// A policy's own controls (the MPPI child's "controls"): the steering in applied units at t0 + i dt
// (linear between, its slope the rate) and an acceleration request per step of dt. Past the last step
// the last steering and request stay. sim_city --direct-control and drive_speed's mppi_drive apply them
// the same way: the steering through VirtualEps, the request clamped by direct_accel.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

class DirectControl {
public:
    struct Now {double steer=0,rate=0,accel=0;};
    // Fewer than two steering points, no request, a dt that is not positive or a value that is not
    // finite: the previous controls stay, and set returns false.
    bool set(double t0,double dt,std::vector<double> steer,std::vector<double> accel) {
        if(steer.size()<2 || accel.empty() || !(dt>0) || !std::isfinite(dt) || !std::isfinite(t0)) return false;
        for(const double v:steer) if(!std::isfinite(v)) return false;
        for(const double v:accel) if(!std::isfinite(v)) return false;
        t0_=t0;dt_=dt;steer_=std::move(steer);accel_=std::move(accel);
        return true;
    }
    bool ready() const {return steer_.size()>=2 && !accel_.empty();}
    void clear() {steer_.clear();accel_.clear();}
    Now at(double t) const {
        if(!ready()) return {};
        const double f=std::max(0.0,(t-t0_)/dt_);
        const size_t last=steer_.size()-1;
        Now out;
        if(f>=double(last)) {out.steer=steer_.back();out.rate=0;}
        else {
            const size_t i=size_t(f);
            out.rate=(steer_[i+1]-steer_[i])/dt_;
            out.steer=steer_[i]+(f-double(i))*(steer_[i+1]-steer_[i]);
        }
        out.accel=accel_[std::min(accel_.size()-1,size_t(f))];
        return out;
    }
private:
    double t0_=0,dt_=.1;
    std::vector<double> steer_,accel_;
};

// The plant's full brake (8.1 m/s^2 per unit of brake on 20.3 t), the request's floor.
inline constexpr double direct_brake_max_mps2=8.1;

// The steering target in applied units and the acceleration request within the plant's full brake and the
// driving style's acceleration ceiling.
inline double direct_steer(const DirectControl::Now& now) {return std::clamp(now.steer,-1.0,1.0);}
inline double direct_accel(const DirectControl::Now& now,double brake_max_mps2,double accel_max_mps2) {
    return std::clamp(now.accel,-brake_max_mps2,accel_max_mps2);
}
