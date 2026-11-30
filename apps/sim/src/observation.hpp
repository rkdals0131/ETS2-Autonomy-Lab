#pragma once
// The policy's observation: a flat float vector from planning::World (what the planner node sees
// in the game) plus the planner's own state, so the same function can run in the planner node.
// PROVISIONAL: contract C2 (docs/35) fixes the final layout. The layout (README "Observation"):
//
//   ego, 17 values (index: meaning, scale)
//     0 speed /25 m/s           1 set speed /25 m/s       2 time gap /3 s
//     3 lane index /3 (0 = rightmost)                     4 lane count /4
//     5 left lane exists 0/1    6 right lane exists 0/1
//     7 executor change under way (-1 left, 0, 1 right)   8 executor request waiting (-1, 0, 1)
//     9-14 state machine one-hot: Idle, Signal, WaitGap, Execute, Done, Abort
//     15 state machine side (-1, 0, 1)                    16 offset from the followed lane /4.5 m (left +)
//   lead, 4 values
//     17 valid 0/1   18 gap bumper to bumper /100 m   19 (lead speed - speed) /10 m/s
//     20 1/TTC with the lead, clipped to [0, 2] (0: not closing)
//   vehicles: 3 lanes (followed, left, right) x (3 ahead nearest first, then 3 behind nearest
//   first) = 18 slots of 5 values, from index 21:
//     valid 0/1, centre arc length relative to the truck's reference point on that lane /100 m,
//     (its speed - speed) /10 m/s, box length /20 m, is a trailer (towed_by != 0) 0/1.
//   A semitrailer is two boxes and takes two slots (the trailer and the tractor). A lane that
//   does not exist, or an empty slot, is all zeros. A box belongs to the lane it is nearest to
//   (centre within half the lane plus half its width), within 200 m along it.
//
// Lane index, lane count and the time gap are not in World today (the planner node would have to
// add them); the state machine is the planner's (Context).
#include "planning/behavior.hpp"

namespace sim {

constexpr int obs_ego=17,obs_lead=4,obs_lanes=3,obs_ahead=3,obs_behind=3,obs_slot=5;
constexpr int obs_vehicles_at=obs_ego+obs_lead;
constexpr int obs_size=obs_vehicles_at+obs_lanes*(obs_ahead+obs_behind)*obs_slot;

struct ObservationExtras {int lane_index=0,lane_count=1;double time_gap_s=1.3;};

void observe(const planning::World& w,const planning::Context& c,const ObservationExtras& extras,float* out);

} // namespace sim
