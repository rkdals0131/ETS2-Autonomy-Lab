#pragma once
// Cruise mode's engagement in drive_speed: the game's cruise control button (LB+RT) engages the
// assistance at the cruise speed, and while a session runs it is the driver's switch. No ROS here.
// - At arm the game's cruise control is still on: the session holds a light brake (at least
//   0.05, no throttle) until the game cancels it, as the driver's brake does (cancel pending).
//   The game must cancel within 3 s; the driver's throttle overrides the brake, so while it is
//   pressed (LB+RT reads as activity at value 0) the limit stays 1 s ahead. Otherwise the session
//   ends (the game keeps its speed).
// - A later press turns the game's cruise on again (on after it was seen off): with ACC running
//   it is "off" and the session ends once that cruise is cancelled again (the same brake pulse);
//   without ACC (ACC disabled, LCC alone) it engages ACC again (a new session).
// - The cruise speed unknown (NaN: paused, or no powertrain state for 1 s) is neither an off nor
//   an on edge; the caller does not call update() then.
// - Autopilot mode (autopilot.hpp, P1-15) engages on the pad's LB+RT, which the game also takes as its
//   cruise control button while the truck moves: the session may start before the game's cruise comes
//   on. A cruise that comes on before own_until (1 s after the arm) is the engaging press's own: it is
//   cancelled the same way, without ending the session. Cruise mode: own_until is the arm (none).
#include <algorithm>
#include <chrono>

struct CruiseButton {
    using Clock=std::chrono::steady_clock;
    bool cancel_pending;        // the game's cruise is on and the session brakes until it cancels
    bool toggle_off=false;      // a press during the session: off once cancelled
    bool seen_off=false;        // the game's cruise was off since the last press
    Clock::time_point cancel_until,own_until;
    CruiseButton(bool cruise_engage,Clock::time_point started,Clock::time_point own=Clock::time_point::min())
        :cancel_pending(cruise_engage),cancel_until(started+std::chrono::seconds(3)),own_until(std::max(own,started)) {}

    enum class Event {None,Off,Reengage,NotCancelled};
    // cruise: the game's cruise speed (0 off, not NaN); acc: ACC enabled this frame; throttle: the
    // driver's throttle.
    Event update(double cruise,bool acc,double throttle,Clock::time_point now) {
        using namespace std::chrono_literals;
        if(cruise<=0) {
            seen_off=true;
            if(cancel_pending) {cancel_pending=false;if(toggle_off) return Event::Off;}
        } else if(!cancel_pending && seen_off) {
            if(!acc) return Event::Reengage;
            cancel_pending=true;toggle_off=now>=own_until;cancel_until=now+3s;seen_off=false;
        }
        if(cancel_pending && cruise>0) {
            if(throttle>0) cancel_until=std::max(cancel_until,now+1s);
            else if(now>cancel_until) return Event::NotCancelled;
        }
        return Event::None;
    }
    // The brake pulse that cancels the game's cruise (cruise: as update's, NaN unknown: none).
    bool brakes(bool acc,double cruise) const {return cancel_pending && acc && cruise>0;}
};
