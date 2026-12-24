#pragma once
// A policy's own controls (the neural policy child's "controls"): the steering in applied units at t0 + i dt
// (linear between, its slope the rate) and an acceleration request per step of dt. Past the last step
// the last steering and request stay. The steering goes through VirtualEps, the request clamped by
// direct_accel. Both direct adapters use smooth_at(), held
// at a standstill (DirectHold) and joined across answers and handovers (SteerJoin).
#include "control/virtual_eps.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

// The fastest applied steering rate measured in the game, units/s.
inline constexpr double applied_steer_rate_max=.83;

// Cubic Hermite basis on s in [0, 1]: value and slope at 0 (p0, m0) and at 1 (p1, m1).
namespace hermite {
inline double value(double s,double p0,double m0,double p1,double m1) {
    const double s2=s*s,s3=s2*s;
    return (2*s3-3*s2+1)*p0+(s3-2*s2+s)*m0+(-2*s3+3*s2)*p1+(s3-s2)*m1;
}
inline double slope(double s,double p0,double m0,double p1,double m1) {
    const double s2=s*s;
    return (6*s2-6*s)*p0+(3*s2-4*s+1)*m0+(-6*s2+6*s)*p1+(3*s2-2*s)*m1;
}
} // namespace hermite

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
    // The same steps joined by cubics whose slope at a step is the slope between its neighbours (from the
    // first to the second at the first, 0 at the last), so the rate is continuous; the request as at().
    Now smooth_at(double t) const {
        if(!ready()) return {};
        const double f=std::max(0.0,(t-t0_)/dt_);
        const size_t last=steer_.size()-1;
        Now out;
        out.accel=accel_[std::min(accel_.size()-1,size_t(f))];
        if(f>=double(last)) {out.steer=steer_.back();return out;}
        const size_t i=size_t(f);
        const auto tangent=[&](size_t k) {
            if(k==last) return 0.0;
            const size_t a=k==0?0:k-1;
            return (steer_[k+1]-steer_[a])/double(k+1-a);
        };
        const double s=f-double(i),m0=tangent(i),m1=tangent(i+1);
        out.steer=hermite::value(s,steer_[i],m0,steer_[i+1],m1);
        out.rate=hermite::slope(s,steer_[i],m0,steer_[i+1],m1)/dt_;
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

// A policy's steering at a standstill: while the truck stands (below standing_mps) and the request does not
// start it (at most 0, the request the ACC holds the brake for), the steering stays at the applied steering of
// the first such frame.
class DirectHold {
public:
    // The steering held, or nullopt when the policy's own steering applies.
    std::optional<double> update(double speed,double accel_request,double applied,double standing_mps) {
        if(std::abs(speed)<standing_mps && !(accel_request>0) && std::isfinite(applied)) {
            if(!held_) held_=applied;
        } else held_.reset();
        return held_;
    }
    void reset() {held_.reset();}
private:
    std::optional<double> held_;
};

// The steering commands of one control cycle, in rising precedence: LCC's, a policy's own controls (direct), a
// maneuver's (make room, zone detour). Only the highest one steps VirtualEps, and only once, since every
// VirtualEps::command call moves its rate-limited target.
enum class SteerSource {None,Lcc,Direct,Maneuver};

// LCC's and a policy's steering commands made continuous in value and rate where they jump: when the source
// changes between the two, or the caller says the command restarts (a new answer, the standstill hold taken or
// let go). From such a frame the command gets an offset that starts at the gap to where the last command was
// headed (its value plus its rate times dt, and its rate) and falls to 0 with zero slope as a cubic over
// blend_s, or longer when the offset alone would turn the wheels faster than applied_steer_rate_max. A
// maneuver's command, and any after it, passes unchanged.
class SteerJoin {
public:
    struct Settings {double blend_s=.2;};
    struct Out {double steer=0,rate=0;};
    Out update(SteerSource source,double desired,double rate,bool restart,double dt,const Settings& settings={}) {
        dt=std::isfinite(dt) && dt>0?dt:0.0;
        if(source!=SteerSource::Lcc && source!=SteerSource::Direct) {reset();return {desired,rate};}
        if(last_!=SteerSource::None && (restart || source!=last_)) {
            gap_=steer_+rate_*dt-desired;gap_rate_=rate_-rate;since_=0;
            span_=std::max(settings.blend_s,1.5*std::abs(gap_)/applied_steer_rate_max);
        } else since_+=dt;
        Out out{desired,rate};
        if(since_<span_) {
            const double s=since_/span_;
            out.steer+=hermite::value(s,gap_,span_*gap_rate_,0,0);
            out.rate+=hermite::slope(s,gap_,span_*gap_rate_,0,0)/span_;
        }
        out.steer=std::clamp(out.steer,-1.0,1.0);
        last_=source;steer_=out.steer;rate_=out.rate;
        return out;
    }
    void reset() {last_=SteerSource::None;since_=span_=0;}
    Out target() const {return {steer_,rate_};}
    bool joining() const {return since_<span_;}
private:
    SteerSource last_=SteerSource::None;
    double steer_=0,rate_=0,gap_=0,gap_rate_=0,since_=0,span_=0;
};

class SteerCycle {
public:
    void want(SteerSource source,double desired,double rate,bool restart=false) {
        if(source<source_) return;
        source_=source;desired_=desired;rate_=rate;restart_=restart;
    }
    SteerSource source() const {return source_;}
    // The steering input toward the chosen command; nullopt without a command or on a second call.
    [[nodiscard]] std::optional<double> step(VirtualEps& eps,double applied,double speed,double dt,const VirtualEps::Settings& settings) {
        if(source_==SteerSource::None || stepped_) return std::nullopt;
        stepped_=true;
        return eps.command(desired_,rate_,applied,speed,dt,settings);
    }
    // The same through join, which a cycle without a command resets.
    [[nodiscard]] std::optional<double> step(VirtualEps& eps,SteerJoin& join,double applied,double speed,double dt,const VirtualEps::Settings& settings) {
        if(stepped_) return std::nullopt;
        if(source_==SteerSource::None) {join.reset();return std::nullopt;}
        stepped_=true;
        const auto joined=join.update(source_,desired_,rate_,restart_,dt);
        return eps.command(joined.steer,joined.rate,applied,speed,dt,settings);
    }
private:
    SteerSource source_=SteerSource::None;
    double desired_=0,rate_=0;
    bool restart_=false,stepped_=false;
};
