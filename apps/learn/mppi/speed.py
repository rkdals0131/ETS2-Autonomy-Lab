"""Road MPPI on recorded scenes: answers and solve times, and the comparison of two such runs.

python -m mppi.speed slice --src <run>/policy_scenes.jsonl.gz:<first>:<count> ... --out scenes.jsonl.gz
python -m mppi.speed replay --scenes scenes.jsonl.gz --out answers.jsonl.gz [--device cuda] [--seed 0] [--repeat 1] [--sync]
python -m mppi.speed compare <a.jsonl.gz> <b.jsonl.gz> [--steer-tol 1e-3] [--accel-tol 1e-2]

slice keeps runs of consecutive scenes (each tagged with its source); replay starts a fresh planner at every
source, as the child does per run, solves the scenes in order and writes per scene the answer, the
chosen branch, the branch costs, a hash of every branch's weighted mean inputs and of the plan at full
precision, and the solve's section times (planner.SectionClock: CUDA events, or with --sync a synchronization at
every section end); at the end a summary line (per-section p50/p95/p99 ms, the CUDA memory peak, the
replay's wall time and nvidia-smi's device memory before CUDA starts and after the last solve). compare counts scenes with equal answers and with equal hashes, the branch and
lever agreement, and the largest control differences.
"""
from __future__ import annotations

import argparse
import gzip
import hashlib
import json
import subprocess
import sys
import time

import numpy as np
import torch

from . import gpu_guard
from . import planner as P


def _lines(path):
    with gzip.open(path, "rt", encoding="utf-8") as f:
        for line in f:
            if line.strip():
                yield line


def slice_main(a) -> int:
    with gzip.open(a.out, "wt", encoding="utf-8", newline="\n") as out:
        for spec in a.src:
            path, first, count = spec.rsplit(":", 2)
            first, count = int(first), int(count)
            for i, line in enumerate(_lines(path)):
                if i < first:
                    continue
                if i >= first + count:
                    break
                scene = json.loads(line)["scene"]
                out.write(json.dumps({"src": f"{path}:{first}", "i": i, "scene": scene}, separators=(",", ":")) + "\n")
    return 0


def _exact(planner) -> str:
    h = hashlib.sha1()
    for key in sorted(planner.mem.means):
        h.update(repr(key).encode())
        h.update(np.ascontiguousarray(planner.mem.means[key][2], dtype=np.float32).tobytes())
    h.update(np.ascontiguousarray(planner.mem.plan[2], dtype=np.float32).tobytes())
    return h.hexdigest()


def device_used_mib():
    """nvidia-smi's memory in use on the device (MiB), None without nvidia-smi."""
    try:
        out = subprocess.run(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"],
                             capture_output=True, text=True, timeout=10).stdout
        return float(out.split()[0])
    except (OSError, ValueError, IndexError, subprocess.SubprocessError):
        return None


def replay_main(a) -> int:
    if a.device.startswith("cuda"):
        gpu_guard.refuse_while_game_runs("python -m mppi.speed replay --device cuda")
    smi_before = device_used_mib()
    t_start = time.perf_counter()
    torch.set_num_threads(1)
    cfg = P.Config(samples=a.samples)
    for kv in filter(None, a.set.split(",")):
        k, v = kv.split("=")
        setattr(cfg, k, type(getattr(cfg, k))(v))
    rows = [json.loads(line) for line in _lines(a.scenes)]
    ms = {}
    first_ms, warm_s = [], []
    with gzip.open(a.out, "wt", encoding="utf-8", newline="\n") as out:
        for rep in range(a.repeat):
            planner, src = None, None
            for r in rows:
                if r["src"] != src:
                    src = r["src"]
                    planner = P.RoadMppi(cfg, device=a.device, seed=a.seed)
                    planner.sync_sections = a.sync
                    if a.warm:
                        warm_s.append(planner.warm())
                    fresh = True
                t0 = time.perf_counter()
                try:
                    ans = planner.solve(r["scene"])
                except Exception as e:  # noqa: BLE001 - the child answers an empty trajectory and goes on
                    if rep == a.repeat - 1:
                        out.write(json.dumps({"src": src, "i": r["i"], "answer": {"traj": []}, "error": repr(e), "branch": None,
                                              "branches": None, "terms": None, "exact": None, "ms": {}}) + "\n")
                    continue
                wall = (time.perf_counter() - t0) * 1e3
                last = planner.last
                sec = dict(last["ms"])
                sec["wall"] = wall
                if fresh:
                    first_ms.append(wall)
                    fresh = False
                elif rep == a.repeat - 1 or a.repeat == 1:
                    for k, v in sec.items():
                        ms.setdefault(k, []).append(v)
                if rep == a.repeat - 1:
                    out.write(json.dumps({"src": src, "i": r["i"], "answer": ans, "branch": last["branch"], "branches": last["branches"],
                                          "terms": last["terms"], "exact": _exact(planner), "ms": {k: round(v, 3) for k, v in sec.items()}},
                                         separators=(",", ":")) + "\n")
    summary = {"solves": len(ms.get("total", [])), "replay_s": round(time.perf_counter() - t_start, 1), "first_ms": [round(x, 1) for x in first_ms[:8]],
               "warm_s": [round(x, 2) for x in warm_s[:8]],
               "ms": {k: {q: round(float(np.percentile(v, p)), 2) for q, p in (("p50", 50), ("p95", 95), ("p99", 99))} | {"max": round(float(max(v)), 2)}
                      for k, v in ms.items()}}
    if a.device.startswith("cuda"):
        summary["cuda_allocated_mib"] = round(torch.cuda.max_memory_allocated() / 2 ** 20, 1)
        summary["cuda_reserved_mib"] = round(torch.cuda.max_memory_reserved() / 2 ** 20, 1)
        summary["smi_used_mib"] = {"before": smi_before, "after": device_used_mib()}
    print(json.dumps(summary, indent=1))
    if a.summary:
        with open(a.summary, "w", encoding="utf-8", newline="\n") as f:
            json.dump(summary, f, indent=1)
    return 0


def compare_main(a) -> int:
    ra = [json.loads(line) for line in _lines(a.a)]
    rb = [json.loads(line) for line in _lines(a.b)]
    if len(ra) != len(rb):
        print(f"different scene counts: {len(ra)} and {len(rb)}")
        return 1
    n = len(ra)
    same_answer = same_exact = same_branch = same_lever = same_costs = 0
    steer_d, accel_d, traj_d = [], [], []
    differ = []
    for x, y in zip(ra, rb):
        ax, ay = x["answer"], y["answer"]
        same_answer += ax == ay
        same_exact += x["exact"] == y["exact"]
        same_branch += x["branch"] == y["branch"]
        same_lever += ax.get("lever") == ay.get("lever")
        same_costs += x["branches"] == y["branches"]
        cx, cy = ax.get("controls") or {}, ay.get("controls") or {}
        if cx and cy:
            steer_d.append(float(np.abs(np.subtract(cx["steer"], cy["steer"])).max()))
            accel_d.append(float(np.abs(np.subtract(cx["accel"], cy["accel"])).max()))
        if x.get("error") or y.get("error"):
            if x.get("error") != y.get("error"):
                differ.append({"src": x["src"], "i": x["i"], "error": [x.get("error"), y.get("error")]})
            continue
        tx, ty = np.asarray(ax["traj"]), np.asarray(ay["traj"])
        if tx.shape == ty.shape and len(tx):
            traj_d.append(float(np.hypot(tx[:, 1] - ty[:, 1], tx[:, 2] - ty[:, 2]).max()))
        if x["branch"] != y["branch"] or (steer_d and (steer_d[-1] > a.steer_tol or accel_d[-1] > a.accel_tol)):
            differ.append({"src": x["src"], "i": x["i"], "branch": [x["branch"], y["branch"]], "steer": steer_d[-1] if steer_d else None,
                           "accel": accel_d[-1] if accel_d else None})
    q = lambda v: {"p50": round(float(np.percentile(v, 50)), 6), "p99": round(float(np.percentile(v, 99)), 6), "max": round(float(max(v)), 6)} if v else None  # noqa: E731
    out = {"scenes": n, "same_answer": same_answer, "same_exact": same_exact, "same_branch": same_branch, "same_lever": same_lever,
           "same_branch_costs": same_costs, "branch_share": round(same_branch / n, 4), "lever_share": round(same_lever / n, 4),
           "steer_abs_diff": q(steer_d), "accel_abs_diff": q(accel_d), "traj_xy_diff_m": q(traj_d), "beyond_tolerance": differ[:20],
           "beyond_tolerance_count": len(differ)}
    print(json.dumps(out, indent=1))
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m mppi.speed")
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("slice")
    s.add_argument("--src", nargs="+", required=True)
    s.add_argument("--out", required=True)
    r = sub.add_parser("replay")
    r.add_argument("--scenes", required=True)
    r.add_argument("--out", required=True)
    r.add_argument("--summary")
    r.add_argument("--device", default="cuda")
    r.add_argument("--samples", type=int, default=2048)
    r.add_argument("--seed", type=int, default=0)
    r.add_argument("--repeat", type=int, default=1)
    r.add_argument("--set", default="")
    r.add_argument("--sync", action="store_true")
    r.add_argument("--warm", action="store_true")
    c = sub.add_parser("compare")
    c.add_argument("a")
    c.add_argument("b")
    c.add_argument("--steer-tol", type=float, default=1e-3)
    c.add_argument("--accel-tol", type=float, default=1e-2)
    a = ap.parse_args(argv)
    return {"slice": slice_main, "replay": replay_main, "compare": compare_main}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
