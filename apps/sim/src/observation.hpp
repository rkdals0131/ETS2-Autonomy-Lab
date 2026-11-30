#pragma once
// The policy's observation, contract C2 (docs/38_policy_contract.md, contract_version 1): 118
// float32 values from planning::World (what the planner node sees in the game) and the planner's
// own Context, so the same function can run in the planner node. Absent values are 0; for a
// distance "none" is 1.
//
//   ego, 24 values (index: meaning, scale)
//     0 speed /25 m/s           1 set speed /25 m/s       2 time gap /3 s
//     3 lane index /3 (0 = rightmost)                     4 lanes in this direction /4
//     5 left lane exists 0/1    6 right lane exists 0/1
//     7 executor moving over (-1 left, 0, 1 right)        8 executor request waiting (-1, 0, 1)
//     9-14 state machine one-hot: Idle, Signal, WaitGap, Execute, Done, Abort
//     15 state machine side (-1, 0, 1)                    16 offset from the followed lane /4.5 m (left +)
//     17 speed limit /25 m/s (0 unknown)
//     18 set speed ceiling /25 m/s (the limit plus the tolerated excess; no limit: the cruise maximum)
//     19 side the route wants (-1, 0, 1), planning::route_side
//     20 distance to where the route wants that lane /1500 m, clipped to 1 (none: 1)
//     21 distance to the end of the followed lane /1000 m (none within 1000 m: 1)
//     22 a stop in force ahead 0/1 (Context::stop_in_force)
//     23 distance to that stop line /250 m, clipped to 1 (none: 1)
//   lead, 4 values (24-27)
//     valid 0/1, gap bumper to bumper /100 m, (lead speed - speed) /10 m/s, 1/TTC clipped to
//     [0, 2] (0: not closing)
//   vehicles: 3 lanes (followed, left, right) x (3 ahead nearest first, then 3 behind nearest
//   first) = 18 slots of 5 values, from index 28:
//     valid 0/1, centre arc length relative to the truck's reference point on that lane /100 m,
//     (its speed - speed) /10 m/s, box length /20 m, is a trailer (towed_by != 0) 0/1.
//   A semitrailer is two boxes and takes two slots. A box belongs to the lane it is nearest to
//   (centre within half the lane plus half its width), within 200 m along it. A lane that does
//   not exist, or an empty slot, is all zeros.
//
// Lane index, lane count, the time gap, the speed limit and ceiling and the lane's end are not in
// World; the caller passes them (ObservationExtras). docs/38 plans one shared implementation
// (planning/policy_io.hpp, P3-5); until then this one follows the table.
#include "planning/behavior.hpp"
#include <cmath>

namespace sim {

constexpr int obs_ego=24,obs_lead=4,obs_lanes=3,obs_ahead=3,obs_behind=3,obs_slot=5;
constexpr int obs_lead_at=obs_ego,obs_vehicles_at=obs_ego+obs_lead;
constexpr int obs_size=obs_vehicles_at+obs_lanes*(obs_ahead+obs_behind)*obs_slot;
static_assert(obs_size==118,"contract C2: 118 values");

struct ObservationExtras {
    int lane_index=0,lane_count=1;double time_gap_s=1.3;
    double speed_limit_mps=0;         // 0: unknown
    double set_speed_ceiling_mps=0;
    double lane_end_m=INFINITY;       // along the followed lane from the truck
    double route_range_m=1500;
};

void observe(const planning::World& w,const planning::Context& c,const ObservationExtras& extras,float* out);

} // namespace sim
