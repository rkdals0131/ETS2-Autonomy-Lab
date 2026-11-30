"""The policy's inputs and outputs on the Python side, in one place: contract C2,
docs/38_policy_contract.md (contract_version 1). Change that document first, then this file.

The observation, the mask and the action numbers are the planner's
(ros2/src/ets2_autonomy/src/planning/policy_io.hpp), which the simulator calls too: one
implementation for the game and the simulator. The ONNX names, shapes, opset and
metadata below are what export_onnx.py writes and what the planner's inference (P3-5) reads.
"""

CONTRACT = "ets2-tactical-policy"
CONTRACT_VERSION = 1
DECISION_PERIOD_S = 1.0

# Observation: float32, 118 values. Absent values are 0; for a distance "none" is 1.
OBS_SIZE = 118
OBS_EGO = 24                  # 0-23: speed, set speed, time gap, lanes, executor, state machine, offset,
#                               speed limit, ceiling, route side and distance, lane end, stop and distance
OBS_LEAD = 4                  # 24-27: lead valid, gap, relative speed, 1/TTC
OBS_LANES = 3                 # followed, left, right
OBS_SLOTS_PER_LANE = 6        # 3 ahead (nearest first), 3 behind (nearest first)
OBS_SLOT = 5                  # valid, relative arc length, relative speed, length, is trailer
OBS_LEAD_AT = OBS_EGO
OBS_VEHICLES_AT = OBS_EGO + OBS_LEAD
assert OBS_VEHICLES_AT + OBS_LANES * OBS_SLOTS_PER_LANE * OBS_SLOT == OBS_SIZE

# Names of the ego and lead values (index = position), for reports.
OBS_NAMES = ("speed", "set_speed", "time_gap", "lane_index", "lane_count", "left_lane", "right_lane",
             "executor_moving", "executor_request", "fsm_idle", "fsm_signal", "fsm_waitgap", "fsm_execute",
             "fsm_done", "fsm_abort", "fsm_side", "lane_offset", "speed_limit", "set_speed_ceiling",
             "route_side", "route_distance", "lane_end_distance", "stop_ahead", "stop_distance",
             "lead_valid", "lead_gap", "lead_relative_speed", "lead_inverse_ttc")
assert len(OBS_NAMES) == OBS_VEHICLES_AT

# Actions. change_left / change_right mean "the side wanted now" (held until the next decision);
# keep and 3-6 withdraw the wish (a change not yet moving over is cancelled).
ACTIONS = ("keep", "change_left", "change_right", "speed_up", "speed_down", "gap_shorter", "gap_longer")
ACTION_COUNT = len(ACTIONS)
KEEP, CHANGE_LEFT, CHANGE_RIGHT = 0, 1, 2
LANE_ACTIONS = (KEEP, CHANGE_LEFT, CHANGE_RIGHT)

# Action sets: "all", or "lane" (3-6 always masked; the first model for the game).
ACTION_SETS = ("all", "lane")


def apply_action_set(mask, action_set):
    """mask [..., 7] (numpy bool or float): 3-6 off for "lane"; a copy."""
    if action_set not in ACTION_SETS:
        raise ValueError(f"action_set must be one of {ACTION_SETS}")
    mask = mask.copy()
    if action_set == "lane":
        mask[..., len(LANE_ACTIONS):] = 0
    return mask


# ONNX model: inputs obs float32 [N, 118] and mask float32 [N, 7] (1 = allowed); output logits
# float32 [N, 7] with masked actions at MASKED_LOGIT. The action is argmax(logits).
ONNX_OBS = "obs"
ONNX_MASK = "mask"
ONNX_LOGITS = "logits"
MASKED_LOGIT = -1.0e9
ONNX_OPSET = 17


def onnx_metadata(action_set):
    """metadata_props of the exported model (docs/38), all strings."""
    if action_set not in ACTION_SETS:
        raise ValueError(f"action_set must be one of {ACTION_SETS}")
    return {"contract": CONTRACT, "contract_version": str(CONTRACT_VERSION), "obs_size": str(OBS_SIZE),
            "actions": ",".join(ACTIONS), "action_set": action_set, "decision_period_s": f"{DECISION_PERIOD_S:.1f}"}
