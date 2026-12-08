"""ms per MPPI iteration on the toll checkpoint: eager, a captured CUDA graph, torch.compile(mode="reduce-overhead").

From apps/learn, with the game closed (it refuses to start while eurotrucks2.exe runs):
    .venv-cuda\\Scripts\\python -m mppi.time_gpu --json runs/mppi_time.json
A CPU dry run that touches no GPU (allowed while the game runs):
    .venv-cuda\\Scripts\\python -m mppi.time_gpu --device cpu --samples 256 --iters 3 --modes eager
Also times the SDF of the scene's 0.25 m grid on the device.
"""
from __future__ import annotations

import argparse
import json
import statistics
import sys
import time

import torch

from . import gpu_guard
from . import mppi as M
from . import rig as R
from . import scene as S
from . import sdf as D


def _setup(sc: S.Scene, samples: int, device: str):
    m = R.RigModel()
    cfg = M.Config(samples=samples)
    p = M.Problem.from_scene(sc, m, cfg, device=device)
    ctl = M.Mppi(p, cfg)
    xy = sc.lane.world(545.0, 5.0)
    ctl.s0.copy_(torch.tensor([xy[0], xy[1], sc.lane.heading + 0.05, 0.03]))
    ctl.delta0.fill_(0.02)
    ctl.speed0.fill_(2.5)
    return ctl


def _sync(device: str) -> None:
    if device.startswith("cuda"):
        torch.cuda.synchronize()


def _time(fn, device: str, warmup: int, iters: int) -> list:
    for _ in range(warmup):
        fn()
    _sync(device)
    out = []
    for _ in range(iters):
        t = time.perf_counter()
        fn()
        _sync(device)
        out.append((time.perf_counter() - t) * 1000)
    return out


def time_mode(sc: S.Scene, samples: int, device: str, mode: str, warmup: int, iters: int) -> dict:
    ctl = _setup(sc, samples, device)
    t0 = time.perf_counter()
    if mode == "eager":
        fn = ctl.iterate_
    elif mode == "graph":
        stream = torch.cuda.Stream()
        stream.wait_stream(torch.cuda.current_stream())
        with torch.cuda.stream(stream):
            for _ in range(3):
                ctl.iterate_()
        torch.cuda.current_stream().wait_stream(stream)
        graph = torch.cuda.CUDAGraph()
        with torch.cuda.graph(graph):
            ctl.iterate_()
        fn = graph.replay
    elif mode == "compile":
        step = torch.compile(ctl.iterate, mode="reduce-overhead", fullgraph=False)

        def fn():
            U, smin = step(ctl.s0, ctl.delta0, ctl.speed0, ctl.U)
            ctl.U.copy_(U)
            ctl.last_min_cost.copy_(smin)
    else:
        raise ValueError(mode)
    ms = _time(fn, device, warmup, iters)
    return {"samples": samples, "mode": mode, "device": device, "median_ms": round(statistics.median(ms), 3),
            "p90_ms": round(sorted(ms)[int(0.9 * (len(ms) - 1))], 3), "min_ms": round(min(ms), 3),
            "setup_s": round(time.perf_counter() - t0 - sum(ms) / 1000, 1), "finite": bool(torch.isfinite(ctl.U).all())}


def time_sdf(sc: S.Scene, device: str, iters: int) -> dict:
    occ = torch.as_tensor(sc.occupancy, device=device)
    ms = _time(lambda: D.Sdf.from_occupancy(occ, sc.grid_x0, sc.grid_y0, sc.cell), device, 3, iters)
    return {"sdf_grid": [sc.grid_ny, sc.grid_nx], "device": device, "sdf_median_ms": round(statistics.median(ms), 3)}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m mppi.time_gpu")
    ap.add_argument("--device", default="cuda")
    ap.add_argument("--samples", default="2048,4096")
    ap.add_argument("--modes", default="eager,graph,compile")
    ap.add_argument("--warmup", type=int, default=20)
    ap.add_argument("--iters", type=int, default=200)
    ap.add_argument("--threads", type=int, default=4)
    ap.add_argument("--json")
    a = ap.parse_args(argv)
    if a.device.startswith("cuda"):
        gpu_guard.refuse_while_game_runs("mppi.time_gpu")
        if not torch.cuda.is_available():
            raise SystemExit("mppi.time_gpu: CUDA is not available")
    torch.set_num_threads(a.threads)
    sc = S.toll_checkpoint()
    rows = [time_sdf(sc, a.device, max(3, min(a.iters, 50)))]
    print(json.dumps(rows[0]), flush=True)
    for n in (int(x) for x in a.samples.split(",")):
        for mode in a.modes.split(","):
            if mode != "eager" and not a.device.startswith("cuda"):
                continue
            try:
                row = time_mode(sc, n, a.device, mode, a.warmup, a.iters)
            except Exception as e:  # report and go on with the other modes
                row = {"samples": n, "mode": mode, "device": a.device, "error": f"{type(e).__name__}: {e}"[:300]}
            rows.append(row)
            print(json.dumps(row), flush=True)
    if a.device.startswith("cuda"):
        rows.append({"gpu": torch.cuda.get_device_name(), "torch": torch.__version__,
                     "max_memory_mb": round(torch.cuda.max_memory_allocated() / 2 ** 20, 1)})
        print(json.dumps(rows[-1]))
    if a.json:
        with open(a.json, "w", encoding="utf-8") as f:
            json.dump(rows, f, indent=1)
    ok = [r for r in rows if r.get("samples") == 2048 and "median_ms" in r and a.device.startswith("cuda")]
    if ok:
        best = min(ok, key=lambda r: r["median_ms"])
        print(f"gate 3 (2048 samples x 80 steps <= 5 ms): best {best['mode']} {best['median_ms']} ms -> {'pass' if best['median_ms'] <= 5 else 'fail'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
