"""ONNX export of a per-vehicle trajectory forecaster run (bev/agent_net.py) with a parity gate.

    .venv-cuda/Scripts/python -m bev.train_agents export --run runs/bev/agents/k6r [--out onnx]

export_run writes <run>/<out>/<run name>.onnx only when onnxruntime (CPU) matches torch (CPU, float32)
on real held-out samples: every --parity-every-th sample of the run's validation recordings, one
scene per call, plus one batch of PARITY_BATCH scenes (the batch axis is dynamic). Over the valid
agent slots (a_mask) the largest absolute trajectory difference must be at most --tol-traj metres,
the largest mode probability difference at most --tol-prob, and every output finite. A failed
export stays as <run name>.failed.onnx; the exit code is 1. Then onnxruntime CPU latency per scene
(one scene per call, sequential) with 1 and 4 intra-op threads. parity.json holds both.

The ONNX inputs are bev/agent_net.INPUTS with the fixed slot counts of bev/agents.tensorize
(A_MAX agents, M_MAX map tokens, MAP_POINTS points per token): float32 features and poses, bool
masks. Outputs: traj [N, A_MAX, K, STEPS, 2] in the ego frame, logits [N, A_MAX, K]. Metadata
carries the shapes, the frame and the checkpoint.
"""
import json
import pathlib
import time
import warnings

import numpy as np

from bev import agents as AG

OPSET = 17
OUTPUTS = ("traj", "logits")
PARITY_BATCH = 7
TOL_TRAJ_M = 1e-3
TOL_PROB = 1e-4


def feeds(data, idx):
    """The model inputs of the samples idx as float32 / bool arrays (stored float16 arrays widened)."""
    from bev.agent_net import INPUTS
    out = {}
    for k in INPUTS:
        x = np.ascontiguousarray(data[k][idx])
        out[k] = x.astype(np.float32) if x.dtype.kind == "f" else x
    return out


def metadata(net, checkpoint):
    from bev.agent_net import INPUTS
    return {"contract": "ets2-agents-draft", "inputs": ",".join(INPUTS), "outputs": ",".join(OUTPUTS),
            "frame": "ego base_link at t, x forward, y left (C7)", "a_max": str(AG.A_MAX), "m_max": str(AG.M_MAX),
            "map_points": str(AG.MAP_POINTS), "agent_f": str(AG.AGENT_F), "map_pt_f": str(AG.MAP_PT_F),
            "map_attr_f": str(AG.MAP_ATTR_F), "steps": str(net.steps), "step_s": f"{AG.STEP_S:g}", "modes": str(net.k),
            "neighbours": str(net.neighbours), "arch": json.dumps(net.arch), "checkpoint": str(checkpoint)}


def export(net, path, example, meta):
    """ONNX (opset OPSET, TorchScript exporter) with a dynamic batch axis and metadata."""
    import onnx
    import torch
    from bev.agent_net import INPUTS
    path = pathlib.Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    axes = {k: {0: "N"} for k in INPUTS + OUTPUTS}
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        torch.onnx.export(net, tuple(torch.from_numpy(v) for v in example.values()), str(path), input_names=list(INPUTS),
                          output_names=list(OUTPUTS), dynamic_axes=axes, opset_version=OPSET, dynamo=False)
    model = onnx.load(str(path))
    del model.metadata_props[:]
    for k, v in meta.items():
        e = model.metadata_props.add()
        e.key, e.value = k, v
    onnx.save(model, str(path))
    return path


def _softmax(x):
    e = np.exp(x - x.max(-1, keepdims=True))
    return e / e.sum(-1, keepdims=True)


def parity(net, path, data, idx, tol_traj=TOL_TRAJ_M, tol_prob=TOL_PROB):
    """onnxruntime against torch (CPU, float32) on the samples idx one scene per call and on a batch
    of PARITY_BATCH of them; differences over the valid agent slots only."""
    import onnxruntime as ort
    import torch
    session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
    names_ok = [i.name for i in session.get_inputs()] == list(feeds(data, [0])) and \
        [o.name for o in session.get_outputs()] == list(OUTPUTS)
    worst_t = worst_p = worst_l = 0.0
    finite = True
    per_sample = []
    groups = [[int(i)] for i in idx] + [[int(i) for i in idx[:PARITY_BATCH]]]
    for sel in groups:
        f = feeds(data, sel)
        traj, logits = session.run(list(OUTPUTS), f)
        with torch.no_grad():
            tt, tl = (t.numpy() for t in net(*[torch.from_numpy(v) for v in f.values()]))
        valid = f["a_mask"]
        finite &= bool(np.isfinite(traj[valid]).all() and np.isfinite(logits[valid]).all())
        dt = float(np.abs(traj - tt)[valid].max()) if valid.any() else 0.0
        dp = float(np.abs(_softmax(logits) - _softmax(tl))[valid].max()) if valid.any() else 0.0
        dl = float(np.abs(logits - tl)[valid].max()) if valid.any() else 0.0
        worst_t, worst_p, worst_l = max(worst_t, dt), max(worst_p, dp), max(worst_l, dl)
        if len(sel) == 1:
            per_sample.append(dt)
    ok = bool(names_ok and finite and worst_t <= tol_traj and worst_p <= tol_prob)
    return {"ok": ok, "samples": len(idx), "batch": PARITY_BATCH, "valid_slots": int(data["a_mask"][idx].sum()),
            "max_abs_traj_m": worst_t, "median_sample_max_traj_m": float(np.median(per_sample)), "max_abs_prob": worst_p,
            "max_abs_logits": worst_l, "finite": finite, "names_ok": names_ok, "tol_traj_m": tol_traj, "tol_prob": tol_prob}


def latency(path, data, idx, threads, calls=300, warmup=30):
    """onnxruntime CPU, `threads` intra-op threads, sequential, one scene per call, cycling over idx (ms)."""
    import onnxruntime as ort
    so = ort.SessionOptions()
    so.intra_op_num_threads = threads
    so.inter_op_num_threads = 1
    so.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
    session = ort.InferenceSession(str(path), so, providers=["CPUExecutionProvider"])
    scenes = [feeds(data, [int(i)]) for i in idx]
    for k in range(warmup):
        session.run(None, scenes[k % len(scenes)])
    times = np.empty(calls)
    for k in range(calls):
        t = time.perf_counter_ns()
        session.run(None, scenes[k % len(scenes)])
        times[k] = (time.perf_counter_ns() - t) / 1e6
    return {"threads": threads, "calls": calls, "scenes": len(scenes), "median_ms": float(np.median(times)),
            "p99_ms": float(np.percentile(times, 99)), "min_ms": float(times.min()), "max_ms": float(times.max())}


def export_run(run, checkpoint="best.pt", out="onnx", every=20, tol_traj=TOL_TRAJ_M, tol_prob=TOL_PROB,
               latency_scenes=32, calls=300, log=print):
    """See the module text. Returns (parity.json content, exit code)."""
    import torch
    from bev.train_agents import load_model, load_tensors
    run = pathlib.Path(run)
    torch.set_num_threads(4)
    net, state = load_model(run / checkpoint, torch.device("cpu"))
    cfg = state["config"]
    data = load_tensors(cfg["tensors"], cfg["val_names"], every=every)
    n = len(data["index"])
    idx = np.arange(n)
    out_dir = run / out
    out_dir.mkdir(parents=True, exist_ok=True)
    final = out_dir / f"{run.name}.onnx"
    failed = out_dir / f"{run.name}.failed.onnx"
    path = export(net, out_dir / f"{run.name}.export.onnx", feeds(data, [0]), metadata(net, run / checkpoint))
    par = parity(net, path, data, idx, tol_traj, tol_prob)
    path.replace(final if par["ok"] else failed)
    log(f"parity {'PASS' if par['ok'] else 'FAIL'} on {par['samples']} held-out samples ({par['valid_slots']} valid slots) "
        f"and a batch of {par['batch']}: traj {par['max_abs_traj_m']:.1e} m (tolerance {tol_traj:g}), mode probability "
        f"{par['max_abs_prob']:.1e} (tolerance {tol_prob:g}), finite {par['finite']}, names {par['names_ok']}")
    result = {"checkpoint": str(run / checkpoint), "onnx": str(final if par["ok"] else failed), "opset": OPSET,
              "val_names": cfg["val_names"], "every": every, "parity": par, "onnx_mb": (final if par["ok"] else failed).stat().st_size / 1e6}
    if par["ok"]:
        pick = np.linspace(0, n - 1, min(latency_scenes, n)).round().astype(int)
        result["latency"] = [latency(final, data, pick, t, calls) for t in (1, 4)]
        for lat in result["latency"]:
            log(f"onnxruntime CPU {lat['threads']} thread(s): median {lat['median_ms']:.1f} ms, p99 {lat['p99_ms']:.1f} ms per scene "
                f"({lat['calls']} calls over {lat['scenes']} scenes)")
    (out_dir / "parity.json").write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8", newline="\n")
    log(f"wrote {result['onnx']} ({result['onnx_mb']:.1f} MB) and {out_dir / 'parity.json'}")
    return result, 0 if par["ok"] else 1
