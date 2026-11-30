#pragma once
// The policy's observation and mask, contract C2 (docs/38_policy_contract.md): the planner's own
// implementation (ros2/src/ets2_autonomy/src/planning/policy_io.hpp), the one the planner node
// runs in the game. The simulator only fills planning::World, planning::Context and the
// ObservationExtras; these names keep the simulator's code and tests short.
#include "planning/policy_io.hpp"

namespace sim {

using planning::policy::obs_size;
using planning::policy::obs_lead_at;
using planning::policy::obs_vehicles_at;
using planning::policy::ObservationExtras;
using planning::policy::observe;

// The actions (0 keep, 1 change_left, 2 change_right, 3 speed_up, 4 speed_down, 5 gap_shorter,
// 6 gap_longer) as sim::Keep, sim::ChangeLeft, ..., sim::ActionCount.
using planning::policy::Action;
using enum planning::policy::Action;

} // namespace sim
