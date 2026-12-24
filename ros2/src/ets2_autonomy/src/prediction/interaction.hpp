#pragma once
// Showing the truck's intent and reading the other's (docs/43 contract C9-4, section on interaction). No ROS.
//
// Interaction follows one wait (one conflict): the vehicle the wait is for (its combination's front:
// "the other"), how long the truck has stood at the wait and the other has stood, and the creeps. The
// truck's waiting time and the creeps are the turn's: another vehicle to wait for keeps them.
//   Waiting     the decision is Wait (or Blocked). The truck stands at the wait (within at_line_m, below
//               standing_ego_mps) from ego_waiting_since. The wait does not move on while the truck waits
//               (plan_speed), unless the truck went past it.
//   Creeping    started when (all): the truck has stood at the wait creep_after_s (4 s), the other below
//               moving_mps for standing_s (2 s) within near_m (15 m) of the space, no standing vehicle
//               within ahead_clear_m (10 m) ahead of it, no stop the truck keeps on its side
//               (InteractionInputs::must_stop), fewer than max_creeps creeps. The truck goes at creep_mps
//               (1 m/s) to creep_to_s (the wait + creep_max_m 3 m, for turns at most leave_s -
//               creep_leave_m 0.5 m; a truck standing with no room for that before the space, and no
//               cell counting but the other's, creeps creep_max_m on from where it stands, into the space:
//               shown there, its intent is what the other waits for). The other moving (faster than
//               moving_mps or accelerating more than moving_accel_mps2): the truck stops where it is,
//               Waiting, one creep counted.
//   Confirming  at the creep's end, standing: the other still standing after creep_confirm_s (1.5 s): it
//               yields (Going), else as above.
//   Going       the other yields: the caller's next prediction gives it one Standing hypothesis with
//               yields (PredictContext::yielding = yielded), which the decision skips (plan_speed decides
//               again at once with its hypotheses yielding, so no wait is given that step). The other moving
//               before the truck is in the space: the truck stops (Waiting, one creep counted); in the
//               space it goes on (the ACC and its emergency act). Another vehicle to wait for meanwhile
//               does not end what this one confirmed: only its own moving does.
//   Deadlock    max_creeps creeps broken off: the truck waits on (the driver can start it with the
//               accelerator, the HOLD rule). Both standing deadlock_s (6 s) at a Wait (not a Blocked: that
//               vehicle stands in the space) with the other near the space and nothing ahead of it is
//               recorded (deadlocks, one log line); the creep's own rule (4 s) has started a creep by then
//               wherever one can start.
// A wait released (the decision Go or Slow) holds release_s (0.5 s) more, then None. The truck's waiting time
// is the turn's wait's: a wait again within at_line_m of the released one, the truck still within at_line_m of
// it, goes on from when the truck began standing there (the vehicle waited for changes through a Go or Slow
// in between when one leaves and the next comes).
#include "prediction/st_plan.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace prediction {

struct InteractionInputs {
    double t=0,ego_speed=0,s_now=0;  // the truck; s_now on the EgoSweep
    bool must_stop=false;            // a stop the truck keeps on its side: no creep
    double creep_to_s=NAN;           // where a creep ends (EgoSweep s)
    // The other (filled by plan_speed from the prediction):
    double other_speed=NAN,other_accel=NAN,other_stopped_s=0;
    double other_space_m=INFINITY;   // its distance to the space (the sweep's stations in someone else's space)
    bool other_held=false;           // a standing vehicle within ahead_clear_m ahead of it (it waits for that one)
    bool other_seen=true;            // it is in the traffic
};

struct Interaction {
    enum Phase : std::uint8_t {None,Waiting,Creeping,Confirming,Going,Deadlock} phase=None;
    std::uint64_t other=0;       // the other (its combination's front)
    double since=NAN;            // when this phase began
    double ego_waiting_since=NAN,other_standing_since=NAN;
    int creeps=0;                // creeps in this turn
    std::string why;
    // Beyond docs/43:
    double wait_s=NAN;           // the wait the truck holds (EgoSweep s)
    double creep_to_s=NAN;       // the creep's end
    double clear_since=NAN;      // the decision released the wait at
    int deadlocks=0;             // times the deadlock rule held (both standing deadlock_s, or max_creeps)
    bool deadlock_noted=false;   // the both-standing rule counted for this other
    std::vector<std::uint64_t> yielded;   // the vehicles confirmed yielding, each until it moves
    std::string said;            // the last event logged (plan_speed's)

    static const char* phase_name(Phase p) {
        switch(p) {
        case None: return "none";case Waiting: return "waiting";case Creeping: return "creeping";case Confirming: return "confirming";
        case Going: return "going";default: return "deadlock";
        }
    }
    static bool moves(double speed,double accel,const InteractionSettings& s) {
        return (std::isfinite(speed) && speed>s.moving_mps) || (std::isfinite(accel) && accel>s.moving_accel_mps2);
    }
    // Before the prediction: moved(id) tells whether that vehicle moves or is gone.
    // While going, the one confirmed last is update()'s: its moving stops the truck.
    template<class F> void forget_moved(F&& moved) {std::erase_if(yielded,[&](std::uint64_t id) {return !(phase==Going && id==other) && moved(id);});}
    double waited(double t) const {return std::isfinite(ego_waiting_since)?t-ego_waiting_since:0.0;}
    double other_standing(double t) const {return std::isfinite(other_standing_since)?t-other_standing_since:0.0;}
    // A new wait starts here; the creeps and the vehicles that yield are the turn's and stay.
    void reset() {const int c=creeps;auto y=std::move(yielded);*this=Interaction{};creeps=c;yielded=std::move(y);}
    // A wait released: as reset, and the truck's standing at that wait stays, so that a wait again at the same
    // place while it still stands there goes on counting (update, None).
    void release() {const double w=wait_s,since_w=ego_waiting_since;reset();wait_s=w;ego_waiting_since=since_w;}

    void update(const SpeedDecision& last,const Prediction&,const InteractionInputs& in,const InteractionSettings& s);
};

namespace detail {
// The other's distance to the space and whether a standing vehicle stands just ahead of it.
void other_facts(const EgoSweep& w,const Prediction& p,std::uint64_t other,const InteractionSettings& s,InteractionInputs& in);
} // namespace detail

// The decision with the interaction (stage 4 with C9-4): decide(), then the Interaction's phase on top:
// Creeping and Confirming give Creep to creep_to_s at creep_mps, a released wait holds release_s.
// p: built with PredictContext::yielding = ia.yielded.
SpeedDecision plan_speed(const EgoSweep& w,const Prediction& p,const SpeedInputs& in,Interaction& ia,const SpeedSettings& set);

} // namespace prediction
