"""python -m mppi toll [--samples N] [--device cpu|cuda] [--threads N] [--json out.json]
python -m mppi budget [--next-to-game] [--phase-s 60] [--cycles 3]
python -m mppi budget-report <folder>
python -m mppi shadow-budget [--phase-s 60] [--cycles 3]
python -m mppi warm [--device cuda] [--samples 2048]
python -m mppi road-toll [--route open blocked] [--trailer 1 0] [--device cuda] [--samples 2048] [--seeds 0]
python -m mppi road-static REPLAY --at HH:MM:SS [--stationary] [--distance 60] [--seconds 25]

toll drives the synthetic toll checkpoint in closed loop and prints pass/fail through the left booth,
the smallest distance of the rig's rectangles to any box and ms per MPPI iteration. budget and
budget-report measure a 10 Hz GPU MPPI beside the game (budget.py); shadow-budget the planner's own MPPI
child, paused and resumed (shadow_budget.py). warm solves the road MPPI's warm-up scenes once so that
the compile cache (fused.CACHE_DIR) holds every graph before a game session. road-toll drives the road
MPPI through the synthetic toll checkpoint with the near grid (road_toll.py), every route x trailer x seed.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

import torch

from . import budget as B
from . import gpu_guard
from . import mppi as M
from . import rig as R
from . import scene as S
from . import shadow_budget as SB


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m mppi")
    sub = ap.add_subparsers(dest="cmd", required=True)
    t = sub.add_parser("toll", help="closed loop through the synthetic toll checkpoint")
    t.add_argument("--samples", type=int, default=2048)
    t.add_argument("--iterations", type=int, default=1)
    t.add_argument("--device", default="cpu")
    t.add_argument("--threads", type=int, default=4)
    t.add_argument("--model", choices=("raised", "lowered"), default="raised")
    t.add_argument("--seed", type=int, default=0)
    t.add_argument("--json")
    w = sub.add_parser("warm", help="fill the road MPPI's compile cache")
    w.add_argument("--device", default="cuda")
    w.add_argument("--samples", type=int, default=2048)
    r = sub.add_parser("road-toll", help="the road MPPI through the synthetic toll checkpoint with the near grid")
    r.add_argument("--route", nargs="+", choices=("open", "blocked"), default=["open", "blocked"])
    r.add_argument("--trailer", nargs="+", type=int, choices=(0, 1), default=[1, 0])
    r.add_argument("--device", default="cuda")
    r.add_argument("--samples", type=int, default=2048)
    r.add_argument("--seeds", nargs="+", type=int, default=[0])
    r.add_argument("--json")
    g = sub.add_parser("road-static", help="drive from a replay pose with its fixed near grid and no live traffic rules")
    g.add_argument("replay")
    g.add_argument("--at", required=True, help="Korean recording time, HH:MM:SS[.sss]")
    g.add_argument("--stationary", action="store_true", help="also retain stopped vehicles at their recorded positions")
    g.add_argument("--distance", type=float, default=60)
    g.add_argument("--seconds", type=float, default=25)
    g.add_argument("--device", default="cuda")
    g.add_argument("--samples", type=int, default=2048)
    g.add_argument("--seeds", nargs="+", type=int, default=[0])
    B.add_parsers(sub)
    SB.add_parser(sub)
    a = ap.parse_args(argv)
    if a.cmd == "warm":
        return warm(a)
    if a.cmd == "road-toll":
        return road_toll(a)
    if a.cmd == "road-static":
        from . import road_static
        if a.device.startswith("cuda"):
            gpu_guard.refuse_while_game_runs("python -m mppi road-static --device cuda")
        torch.set_num_threads(2)
        scene, poses = road_static.load(a.replay, a.at, a.seconds)
        reference = road_static.recorded(scene, poses, a.distance)
        for seed in a.seeds:
            row = road_static.drive(scene, a.device, a.samples, seed, a.distance, a.seconds, a.stationary)
            print(json.dumps({"at": a.at, "recorded": reference, **row}, allow_nan=False), flush=True)
        return 0
    if a.cmd == "shadow-budget":
        return SB.run(a)
    if a.cmd == "budget":
        return B.run(a)
    if a.cmd == "budget-report":
        return B.report_main(a)
    if a.device.startswith("cuda"):
        gpu_guard.refuse_while_game_runs("python -m mppi toll --device cuda")
    torch.set_num_threads(a.threads)
    sc = S.toll_checkpoint()
    m = R.RigModel.named(a.model)
    cfg = M.Config(samples=a.samples)
    span = S.booth_free_span(sc)
    r = M.drive(sc, m, cfg, device=a.device, iterations=a.iterations, seed=a.seed)
    passed = r.done and r.booth_ok and r.min_clearance_m > 0
    out = {
        "samples": a.samples, "iterations": a.iterations, "device": a.device, "threads": a.threads, "model": a.model, "seed": a.seed,
        "booth_free_span_m": [round(span[0], 3), round(span[1], 3)],
        "done": r.done, "time_s": round(r.steps * cfg.dt, 1), "through_left_booth": r.booth_ok,
        "booth_worst_lateral_m": round(r.booth_worst_lateral_m, 3), "booth_tolerance_m": round(sc.booth_tolerance, 3),
        "min_clearance_m": round(r.min_clearance_m, 3), "closest": r.closest,
        "max_hitch_deg": round(math.degrees(r.max_hitch_rad), 1), "ms_per_iteration": round(r.ms_per_iteration, 2),
        "pass": passed,
    }
    print(json.dumps(out, indent=1))
    if a.json:
        with open(a.json, "w", encoding="utf-8") as f:
            json.dump(out, f, indent=1)
    return 0 if passed else 1


def road_toll(a) -> int:
    from . import road_toll as RT
    if a.device.startswith("cuda"):
        gpu_guard.refuse_while_game_runs("python -m mppi road-toll --device cuda")
    torch.set_num_threads(1)
    out = []
    for route in a.route:
        for trailer in a.trailer:
            for seed in a.seeds:
                r = RT.drive(route, bool(trailer), a.device, a.samples, seed)
                print(json.dumps(r), flush=True)
                out.append(r)
    if a.json:
        with open(a.json, "w", encoding="utf-8") as f:
            json.dump(out, f, indent=1)
    return 0 if all(r["pass"] for r in out) else 1


def warm(a) -> int:
    from . import planner as P
    if a.device.startswith("cuda"):
        gpu_guard.refuse_while_game_runs("python -m mppi warm")
    t0 = time.perf_counter()
    mp = P.RoadMppi(P.Config(samples=a.samples), device=a.device)
    t1 = time.perf_counter()
    warm_s = mp.warm()
    print(json.dumps({"device": a.device, "cache_dir": os.environ.get("TORCHINDUCTOR_CACHE_DIR"), "start_s": round(t1 - t0, 2),
                      "warm_s": round(warm_s, 2)}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
