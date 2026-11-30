"""The policy's inputs and outputs in one place (PROVISIONAL: contract C2 in docs/35 fixes them).

The observation layout is the simulator's (apps/sim/src/observation.hpp); the action numbers are
apps/sim/src/sim.hpp's Action enum. The ONNX names, shapes and the masked logit value below are
what export_onnx.py writes and what the planner's inference (P3-5) would read.
"""

# Observation (apps/sim/src/observation.hpp).
OBS_SIZE = 111
OBS_EGO = 17                  # 0-16: speed, set speed, time gap, lane index/count, sides, executor, state machine, offset
OBS_LEAD = 4                  # 17-20: lead valid, gap, relative speed, 1/TTC
OBS_LANES = 3                 # followed, left, right
OBS_SLOTS_PER_LANE = 6        # 3 ahead (nearest first), 3 behind (nearest first)
OBS_SLOT = 5                  # valid, relative arc length, relative speed, length, is trailer
OBS_VEHICLES_AT = OBS_EGO + OBS_LEAD
assert OBS_VEHICLES_AT + OBS_LANES * OBS_SLOTS_PER_LANE * OBS_SLOT == OBS_SIZE

# Actions (apps/sim/src/sim.hpp).
ACTIONS = ("keep", "change_left", "change_right", "speed_up", "speed_down", "gap_shorter", "gap_longer")
ACTION_COUNT = len(ACTIONS)
KEEP, CHANGE_LEFT, CHANGE_RIGHT = 0, 1, 2

# ONNX model: inputs obs float32 [N, 111] and mask float32 [N, 7] (1 = allowed); output logits
# float32 [N, 7] with masked actions at MASKED_LOGIT. The action is argmax(logits).
ONNX_OBS = "obs"
ONNX_MASK = "mask"
ONNX_LOGITS = "logits"
MASKED_LOGIT = -1.0e9
ONNX_OPSET = 17
