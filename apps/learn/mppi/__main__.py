"""python -m mppi toll [--samples N] [--device cpu|cuda] [--threads N] [--json out.json]
python -m mppi budget [--next-to-game] [--phase-s 60] [--cycles 3]
python -m mppi budget-report <folder>
python -m mppi shadow-budget [--phase-s 60] [--cycles 3]

toll drives the synthetic toll checkpoint in closed loop and prints pass/fail through the left booth,
the smallest distance of the rig's rectangles to any box and ms per MPPI iteration. budget and
budget-report measure a 10 Hz GPU MPPI beside the game (budget.py); shadow-budget the planner's own MPPI
child, paused and resumed (shadow_budget.py).
"""
from __future__ import annotations

import argparse
import json
import math
import sys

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
    B.add_parsers(sub)
    SB.add_parser(sub)
    a = ap.parse_args(argv)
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


if __name__ == "__main__":
    sys.exit(main())
