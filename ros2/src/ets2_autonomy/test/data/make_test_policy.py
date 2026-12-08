"""Two tiny contract C2 model files for policy_test.cpp (docs/38 "모델 파일 (ONNX)"), written next
to this script:

- test-policy.onnx: the right metadata; logits = obs @ W + b where the action is allowed, -1e9
  where not (mask <= 0.5). W[i][j] = ((7 * i + 3 * j) % 11 - 5) / 10, b[j] = j / 100: a fixed
  linear function the test recomputes, so the expected logits and argmax are known.
- test-policy-wrong-version.onnx: the same graph with contract_version 2 (the planner refuses it).

Run with a Python that has onnx and numpy (apps/learn/.venv-cuda/Scripts/python); the files are
committed, so the build does not need it.
"""
from pathlib import Path

import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper

OBS_SIZE, ACTIONS = 118, 7
HERE = Path(__file__).resolve().parent


def weights():
    w = np.array([[((7 * i + 3 * j) % 11 - 5) / 10 for j in range(ACTIONS)] for i in range(OBS_SIZE)], dtype=np.float32)
    b = np.array([j / 100 for j in range(ACTIONS)], dtype=np.float32)
    return w, b


def model(contract_version):
    w, b = weights()
    graph = helper.make_graph(
        [helper.make_node("MatMul", ["obs", "W"], ["raw0"]),
         helper.make_node("Add", ["raw0", "b"], ["raw"]),
         helper.make_node("Greater", ["mask", "half"], ["allowed"]),
         helper.make_node("Where", ["allowed", "raw", "masked"], ["logits"])],
        "test_policy",
        [helper.make_tensor_value_info("obs", TensorProto.FLOAT, ["N", OBS_SIZE]),
         helper.make_tensor_value_info("mask", TensorProto.FLOAT, ["N", ACTIONS])],
        [helper.make_tensor_value_info("logits", TensorProto.FLOAT, ["N", ACTIONS])],
        [numpy_helper.from_array(w, "W"), numpy_helper.from_array(b, "b"),
         numpy_helper.from_array(np.array(0.5, dtype=np.float32), "half"),
         numpy_helper.from_array(np.array(-1.0e9, dtype=np.float32), "masked")])
    m = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 17)], producer_name="make_test_policy")
    m.ir_version = 8
    helper.set_model_props(m, {"contract": "ets2-tactical-policy", "contract_version": str(contract_version),
                               "obs_size": str(OBS_SIZE),
                               "actions": "keep,change_left,change_right,speed_up,speed_down,gap_shorter,gap_longer",
                               "action_set": "all", "decision_period_s": "1.0"})
    onnx.checker.check_model(m)
    return m


if __name__ == "__main__":
    for name, version in (("test-policy.onnx", 1), ("test-policy-wrong-version.onnx", 2)):
        onnx.save(model(version), HERE / name)
        print(HERE / name, (HERE / name).stat().st_size, "bytes")
