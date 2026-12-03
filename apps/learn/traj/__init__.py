"""Stage B of docs/40: a learned planner that imitates the rule stack's trajectory.

Scene samples (contract C7, docs/42: samples.jsonl v1 and v2 of apps/sim's sim_city) become padded
tensors with masks (scene.py), a vector scene encoder with trajectory heads learns the ego's next
seconds (nets.py), metrics per horizon and situation compare it with two simple baselines
(metrics.py), and train.py fits, evaluates, exports to ONNX, times the export and writes the
report. Run from apps/learn:

    .venv-cuda/Scripts/python -m traj --help

Stage A (model.py, bc.py, sweep.py) is untouched; this package only borrows model._Block (the
attention layer written out for the ONNX export) and devices.py.
"""
