#pragma once
// The command drive_speed sends each frame while the game state is late (200 ms to 1 s, a game
// hitch): the session stays armed, but nothing is controlled on old state. From the last
// command computed on current state:
// - Steering, if that command steered (LCC active): the input that holds the road wheels where
//   the last state had them. Relative steering (virtual_eps.hpp: d(applied)/dt = rate(v)*u -
//   centering(v)*applied) holds at u = centering*applied/rate, the inner loop's zero-rate input;
//   u = 0 would let the wheels self-centre like a released stick (it holds only at standstill),
//   and the last u would keep turning them on old data. Absolute steering: the last position
//   command. Not steering (LCC off, yielding or searching): the last command's 0.
// - Throttle: the last value for the first stale_throttle_hold_s of the hold, then 0, so the
//   truck does not keep pulling on old state; brake, retarder and engine brake keep their last
//   values. Turn signal press counts: the last (no new press).
// The caller gives it a new sequence and sent_steady_ns: it is computed anew each frame.
#include "virtual_eps.hpp"
#include <algorithm>
#include <cmath>

inline constexpr double stale_throttle_hold_s=.2;

// The ages (s) of the inputs of one control frame. The truck's own state may be late for up to 1 s; the
// ground truth of the pose and the other vehicles, which move on unseen, for up to 0.5 s (unseen_s).
struct InputAges {double drive=0,vehicle=0,pose=0,traffic=0;};
// How long the world moved on after an observation (s): age is on the wall clock, behind is the game time from it
// to the newest vehicle state. A game that stands still for a frame sends neither, and nothing moves in it.
inline double unseen_s(double age,double behind) {return std::isfinite(behind)?std::min(age,std::max(0.,behind)):age;}
enum class InputState {Current,Late,Lost};
inline constexpr double input_late_s=.2,vehicle_lost_s=1,ground_truth_lost_s=.5;
inline InputState input_state(const InputAges& age,bool ground_truth) {
    const double own=std::max(age.drive,age.vehicle),around=ground_truth?std::max(age.pose,age.traffic):0;
    if(own>vehicle_lost_s || around>ground_truth_lost_s) return InputState::Lost;
    return own>input_late_s || around>input_late_s?InputState::Late:InputState::Current;
}

// The steering input that holds the road wheels at applied (relative: the inner loop's zero-rate
// input; absolute: the position itself); 0 without a finite applied.
inline double wheel_hold_input(bool relative,double applied,double speed) {
    if(!std::isfinite(applied)) return 0;
    if(!relative) return std::clamp(applied,-1.0,1.0);
    const auto plant=VirtualEps::plant(speed);
    return std::clamp(plant.centering*applied/plant.rate,-1.0,1.0);
}

// held_s: since the state went late; applied, speed: the last state's applied steering and speed.
template<class Command>
Command stale_hold(Command last,double held_s,bool steered,bool relative,double applied,double speed) {
    using Value=decltype(last.steering);
    if(steered && relative) last.steering=Value(wheel_hold_input(true,applied,speed));
    if(!(held_s<=stale_throttle_hold_s)) last.throttle=0;
    return last;
}
