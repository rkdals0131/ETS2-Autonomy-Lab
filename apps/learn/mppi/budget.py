"""GPU budget of an always-on MPPI beside the running game.

python -m mppi budget: a 10 Hz MPPI loop (samples split over branch seeds, SDF rebuilt every cycle,
time-indexed checks against a few dozen predicted vehicles) in fixed OFF and ON phases, PresentMon
on the game, nvidia-smi at 1 Hz. Writes budget.csv, run.json and presentmon.csv into one folder.

python -m mppi budget-report <folder>: fps, 1 % low and frame time p99 per phase from the PresentMon
log, solve times and VRAM from budget.csv, and the proposed pass criterion.
"""
from __future__ import annotations

import csv
import ctypes
import json
import math
import os
import statistics
import subprocess
import threading
import time
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path

import numpy as np
import torch

from . import gpu_guard
from . import mppi as M
from . import rig as R
from . import scene as S
from . import sdf as D

LEARN = Path(__file__).resolve().parents[1]
ROOT = Path(__file__).resolve().parents[3]
SESSION = "ot_mppi_budget"
COLUMNS = ("kind", "phase", "qpc", "wall", "cycle", "late_ms", "wall_ms", "sdf_gpu_ms", "solve_gpu_ms", "branch",
           "reserved_mib", "allocated_mib", "cuda_used_mib", "smi_used_mib", "smi_util_pct")
MIB = 2 ** 20

CRITERION = {
    "process_vram_mib_max": 1024,
    "device_used_mib_max": 7782,
    "wall_ms_p99_max": 50.0,
    "deadline_misses_max": 0,
    "fps_loss_pct_max": 5.0,
    "frame_p99_rise_pct_max": 10.0,
}


def qpc() -> int:
    if os.name != "nt":
        return time.perf_counter_ns()
    v = ctypes.c_int64()
    ctypes.windll.kernel32.QueryPerformanceCounter(ctypes.byref(v))
    return v.value


def qpc_frequency() -> int:
    if os.name != "nt":
        return 10 ** 9
    v = ctypes.c_int64()
    ctypes.windll.kernel32.QueryPerformanceFrequency(ctypes.byref(v))
    return v.value


@dataclass
class Config:
    samples: int = 2048
    horizon: int = 80
    dt: float = 0.1
    branches: int = 9
    vehicles: int = 32
    vehicle_circles: int = 2
    vehicle_radius: float = 1.5
    vehicle_chunk: int = 4
    vehicle_margin_m: float = 1.0
    coarse_tractor: int = 3
    coarse_trailer: int = 6
    sigma_rate: float = 0.15
    sigma_accel: float = 1.0
    speed_max: float = 15.0
    temperature: float = 0.05
    hitch_max: float = 0.6
    clearance_soft_m: float = 0.5
    w_hit: float = 1000.0
    w_clear: float = 10.0
    w_vehicle_hit: float = 1000.0
    w_vehicle_clear: float = 20.0
    w_lateral: float = 2.0
    w_heading: float = 2.0
    w_rate: float = 2.0
    w_speed: float = 0.5
    w_accel: float = 0.2
    w_hitch: float = 100.0
    w_progress: float = 5.0
    switch_margin: float = 0.1
    tractor_circles: int = 10
    trailer_circles: int = 20
    sdf_max_m: float = 6.0


def vehicle_cost(rig: torch.Tensor, reach: torch.Tensor, veh: torch.Tensor, margin: float, w_hit: float, w_clear: float) -> torch.Tensor:
    """[K, T] penetration and soft clearance of rig circles [K, T, n, 2] to vehicle circles [T, V, 2]."""
    d = torch.linalg.vector_norm(rig[:, :, :, None, :] - veh[None, :, None, :, :], dim=-1)
    gap = d - reach
    return w_hit * torch.relu(-gap).sum((-1, -2)) + w_clear * (torch.relu(margin - gap) ** 2).sum((-1, -2))


def branch_seeds(n: int) -> list:
    """(lateral target m, speed reference m/s) for current, left and right lane x go, yield, stop."""
    seeds = [(lat, v) for lat in (0.0, 3.5, -3.5) for v in (10.0, 4.0, 0.0)]
    return [seeds[i % len(seeds)] for i in range(n)]


def branch_index(samples: int, branches: int) -> torch.Tensor:
    """Branch of each sample: contiguous blocks whose sizes differ by at most one."""
    return torch.arange(samples) * branches // samples


def branch_update(U: torch.Tensor, idx: torch.Tensor, u: torch.Tensor, base: torch.Tensor, cost: torch.Tensor,
                  scale: float) -> tuple[torch.Tensor, torch.Tensor]:
    """Per branch b: U_b + sum_k w_k (u_k - base_k) over its samples, w = softmax(-cost / scale) within the
    branch; also each branch's lowest cost."""
    b = U.shape[0]
    bmin = torch.full((b,), float("inf"), dtype=cost.dtype, device=cost.device).scatter_reduce(0, idx, cost, "amin")
    w = torch.exp(-(cost - bmin[idx]) / scale)
    wsum = torch.zeros(b, dtype=cost.dtype, device=cost.device).index_add(0, idx, w)
    w = w / wsum[idx]
    step = torch.zeros_like(U).index_add(0, idx, w[:, None, None] * (u - base))
    return U + step, bmin


class Vehicles:
    """Synthetic traffic along the lane: constant-velocity predictions as circle centres [T, V * c, 2]."""

    def __init__(self, sc: S.Scene, cfg: Config, seed: int = 0):
        rng = np.random.default_rng(seed)
        self.lane, self.cfg = sc.lane, cfg
        self.s_lo, self.s_hi = sc.start_s - 60.0, sc.start_s + 240.0
        n = cfg.vehicles
        self.s = rng.uniform(self.s_lo, self.s_hi, n)
        self.lat = rng.choice([-7.0, -3.5, 0.0, 3.5, 7.0], n)
        self.v = rng.uniform(3.0, 25.0, n)
        self.length = rng.choice([4.6, 4.6, 4.6, 16.5], n)

    def advance(self) -> None:
        span = self.s_hi - self.s_lo
        self.s = self.s_lo + np.mod(self.s + self.v * self.cfg.dt - self.s_lo, span)

    def predict(self) -> np.ndarray:
        cfg = self.cfg
        c = cfg.vehicle_circles
        t = np.arange(1, cfg.horizon + 1) * cfg.dt
        along = (np.arange(c) + 0.5) / c - 0.5
        s = self.s[:, None, None] + self.v[:, None, None] * t[None, None, :] + (along[None, :] * self.length[:, None])[..., None]
        lat = np.broadcast_to(self.lat[:, None, None], s.shape)
        xy = self.lane.world(s, lat)                                  # [V, c, T, 2]
        return np.ascontiguousarray(xy.reshape(-1, cfg.horizon, 2).transpose(1, 0, 2), dtype=np.float32)


class BranchMppi:
    """One MPPI iteration over all branches; every tensor the captured graph reads stays at a fixed address."""

    def __init__(self, sc: S.Scene, m: R.RigModel, cfg: Config, device: str, seed: int = 0, fused: bool = False):
        self.sc, self.m, self.cfg, self.device = sc, m, cfg, device
        self.fused = fused
        self.vehicle_cost = torch.compile(vehicle_cost, dynamic=False) if fused else vehicle_cost
        f = dict(dtype=torch.float32, device=device)
        self.occ_host = torch.from_numpy(np.ascontiguousarray(sc.occupancy))
        if device.startswith("cuda"):
            self.occ_host = self.occ_host.pin_memory()
        self.occ = torch.empty(self.occ_host.shape, dtype=torch.bool, device=device)
        self.field = torch.empty(self.occ_host.shape, **f)
        self.sdf = D.Sdf(self.field, sc.grid_x0, sc.grid_y0, sc.cell)
        self.sdf_graph = None
        self.rebuild_sdf()

        cover = D.rig_cover(m, cfg.tractor_circles, cfg.trailer_circles)
        self.off_tractor = torch.tensor(cover.tractor.offsets, **f) + m.rear_point_behind_base_m
        self.off_trailer = torch.tensor(cover.trailer.offsets, **f)
        self.radii = D.circle_radii(m, cover, True, **f)
        self.half_widths = torch.tensor([cover.tractor.half_width] * cfg.tractor_circles + [cover.trailer.half_width] * cfg.trailer_circles, **f)
        coarse = D.rig_cover(m, cfg.coarse_tractor, cfg.coarse_trailer)
        self.coarse_tractor = torch.tensor(coarse.tractor.offsets, **f) + m.rear_point_behind_base_m
        self.coarse_trailer = torch.tensor(coarse.trailer.offsets, **f)
        self.coarse_radii = D.circle_radii(m, coarse, True, **f)

        h = sc.lane.heading
        self.lane_o = torch.tensor([sc.lane.ox, sc.lane.oy], **f)
        self.lane_t = torch.tensor([math.cos(h), math.sin(h)], **f)
        seeds = branch_seeds(cfg.branches)
        self.target_lat = torch.tensor([s[0] for s in seeds], **f)
        self.speed_ref = torch.tensor([s[1] for s in seeds], **f)
        self.idx = branch_index(cfg.samples, cfg.branches).to(device)
        keep = torch.ones(cfg.samples, **f)
        keep[torch.searchsorted(self.idx, torch.arange(cfg.branches, device=device))] = 0.0
        self.keep = keep
        self.sigma = torch.tensor([cfg.sigma_rate, cfg.sigma_accel * cfg.dt], **f)
        self.lo = torch.tensor([-M.STEER_RATE_MAX_RAD_S, 0.0], **f)
        self.hi = torch.tensor([M.STEER_RATE_MAX_RAD_S, cfg.speed_max], **f)

        self.s0 = torch.zeros(4, **f)
        self.delta0 = torch.zeros((), **f)
        self.speed0 = torch.zeros((), **f)
        self.U = torch.zeros(cfg.branches, cfg.horizon, 2, **f)
        self.U[:, :, 1] = self.speed_ref[:, None]
        self.branch_cost = torch.zeros(cfg.branches, **f)
        nv = cfg.vehicles * cfg.vehicle_circles
        self.veh = torch.zeros(cfg.horizon, nv, 2, **f)
        self.veh_host = torch.zeros(cfg.horizon, nv, 2)
        if device.startswith("cuda"):
            self.veh_host = self.veh_host.pin_memory()
        torch.manual_seed(seed)
        self.graph = None

    def _sdf_(self) -> None:
        """D.Sdf.from_occupancy without its host-side emptiness checks, so that a graph can hold it."""
        cell, far = self.sc.cell, self.cfg.sdf_max_m
        cells = int(math.ceil(far / cell)) + 1
        outside = torch.sqrt(D.edt_sq(self.occ, cells)) * cell - cell / 2
        inside = torch.sqrt(D.edt_sq(~self.occ, cells)) * cell - cell / 2
        self.field.copy_(torch.where(self.occ, -inside, outside).clamp(-far, far))

    def rebuild_sdf(self) -> None:
        self.occ.copy_(self.occ_host, non_blocking=True)
        if self.sdf_graph is not None:
            self.sdf_graph.replay()
        else:
            self._sdf_()

    def set_inputs(self, s0: torch.Tensor, delta0: float, speed0: float, vehicles: np.ndarray) -> None:
        self.s0.copy_(s0.to(torch.float32))
        self.delta0.fill_(delta0)
        self.speed0.fill_(speed0)
        self.veh_host.copy_(torch.from_numpy(vehicles))
        self.veh.copy_(self.veh_host, non_blocking=True)

    def _lateral(self, x: torch.Tensor, y: torch.Tensor) -> torch.Tensor:
        dx, dy = x - self.lane_o[0], y - self.lane_o[1]
        return -dx * self.lane_t[1] + dy * self.lane_t[0]

    def _costs(self, states: torch.Tensor, delta: torch.Tensor, speed: torch.Tensor) -> torch.Tensor:
        cfg, m = self.cfg, self.m
        x, y, yaw, hitch = states.unbind(-1)
        c, s = torch.cos(yaw), torch.sin(yaw)
        ty = yaw - hitch
        tc, ts = torch.cos(ty), torch.sin(ty)
        kx, ky = x - m.hitch_offset_m * c, y - m.hitch_offset_m * s

        def centres(ut: torch.Tensor, ul: torch.Tensor) -> torch.Tensor:
            cx = torch.cat((x[..., None] + ut * c[..., None], kx[..., None] + ul * tc[..., None]), -1)
            cy = torch.cat((y[..., None] + ut * s[..., None], ky[..., None] + ul * ts[..., None]), -1)
            return torch.stack((cx, cy), -1)

        dist = self.sdf.lookup(centres(self.off_tractor, self.off_trailer))
        depth = torch.relu(self.radii - dist)
        ds = speed * cfg.dt
        cost = cfg.w_hit * ((depth > 0).to(dist.dtype).sum(-1) + 10 * depth.sum(-1))
        cost = cost + cfg.w_clear * (torch.relu(cfg.clearance_soft_m - (dist - self.half_widths)) ** 2).sum(-1) * ds

        rig = centres(self.coarse_tractor, self.coarse_trailer)
        reach = self.coarse_radii[:, None] + cfg.vehicle_radius
        chunk = self.veh.shape[1] if self.fused else cfg.vehicle_chunk
        for a in range(0, self.veh.shape[1], chunk):
            cost = cost + self.vehicle_cost(rig, reach, self.veh[:, a:a + chunk], cfg.vehicle_margin_m, cfg.w_vehicle_hit, cfg.w_vehicle_clear)

        lat = self._lateral(x, y) - self.target_lat[self.idx][:, None]
        ax, ay = kx - m.trailer_wheelbase_m * tc, ky - m.trailer_wheelbase_m * ts
        lat_tr = self._lateral(ax, ay) - self.target_lat[self.idx][:, None]
        head = R.wrap(yaw - self.sc.lane.heading)
        head_tr = R.wrap(ty - self.sc.lane.heading)
        cost = cost + cfg.w_lateral * (lat ** 2 + lat_tr ** 2) + cfg.w_heading * (head ** 2 + head_tr ** 2)
        prev = torch.cat((self.delta0.expand(delta.shape[0], 1), delta[:, :-1]), dim=1)
        cost = cost + cfg.w_rate * ((delta - prev) / cfg.dt) ** 2
        accel = (speed - torch.cat((self.speed0.expand(speed.shape[0], 1), speed[:, :-1]), dim=1)) / cfg.dt
        cost = cost + cfg.w_speed * (speed - self.speed_ref[self.idx][:, None]) ** 2 + cfg.w_accel * accel ** 2
        cost = cost - cfg.w_progress * ds * torch.cos(head)
        cost = cost + cfg.w_hitch * torch.relu(hitch.abs() - cfg.hitch_max) ** 2
        return cost.sum(1)

    def iterate_(self) -> None:
        cfg = self.cfg
        eps = torch.randn((cfg.samples, cfg.horizon, 2), dtype=self.U.dtype, device=self.U.device) * self.sigma
        eps = torch.stack((eps[..., 0], torch.cumsum(eps[..., 1], dim=1)), dim=-1) * self.keep[:, None, None]
        base = self.U[self.idx]
        u = torch.maximum(torch.minimum(base + eps, self.hi), self.lo)
        states, delta = M.rollout(self.s0, self.delta0, u[..., 0], u[..., 1], cfg.dt, self.m, True)
        cost = self._costs(states, delta, u[..., 1])
        U, bmin = branch_update(self.U, self.idx, u, base, cost, cfg.temperature * cfg.horizon)
        self.U.copy_(U)
        self.branch_cost.copy_(bmin)

    def capture(self, warmup: int = 3) -> None:
        stream = torch.cuda.Stream()
        stream.wait_stream(torch.cuda.current_stream())
        with torch.cuda.stream(stream):
            for _ in range(warmup):
                self._sdf_()
                self.iterate_()
        torch.cuda.current_stream().wait_stream(stream)
        self.sdf_graph = torch.cuda.CUDAGraph()
        with torch.cuda.graph(self.sdf_graph):
            self._sdf_()
        self.graph = torch.cuda.CUDAGraph()
        with torch.cuda.graph(self.graph):
            self.iterate_()

    def solve_(self) -> None:
        if self.graph is not None:
            self.graph.replay()
        else:
            self.iterate_()

    def shift_(self) -> None:
        self.U[:, :-1] = self.U[:, 1:].clone()


class CsvLog:
    """budget.csv rows from the loop and the nvidia-smi reader thread."""

    def __init__(self, path: Path):
        self.f = open(path, "w", encoding="utf-8", newline="")
        self.w = csv.DictWriter(self.f, COLUMNS, lineterminator="\n")
        self.w.writeheader()
        self.lock = threading.Lock()
        self.phase = ""

    def row(self, kind: str, **values) -> None:
        r = {"kind": kind, "phase": self.phase, "qpc": qpc(), "wall": datetime.now().isoformat(timespec="milliseconds"), **values}
        with self.lock:
            self.w.writerow(r)
            self.f.flush()

    def start_phase(self, name: str) -> None:
        self.phase = name
        self.row("phase")

    def close(self) -> None:
        self.f.close()


class SmiReader:
    """nvidia-smi's own 1 s loop (-lms), one line per sample."""

    def __init__(self, log: CsvLog):
        self.log = log
        self.proc = subprocess.Popen(["nvidia-smi", "--query-gpu=memory.used,utilization.gpu", "--format=csv,noheader,nounits",
                                      "-lms", "1000"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()

    def _read(self) -> None:
        for line in self.proc.stdout:
            parts = [p.strip() for p in line.split(",")]
            if len(parts) == 2 and all(p.isdigit() for p in parts):
                self.log.row("smi", smi_used_mib=int(parts[0]), smi_util_pct=int(parts[1]))

    def stop(self) -> None:
        self.proc.terminate()
        self.thread.join(timeout=5)


def find_presentmon() -> Path | None:
    found = sorted((ROOT / "research" / "tools").glob("PresentMon-*.exe"))
    return found[-1] if found else None


class PresentMon:
    """PresentMon 2.x with --qpc_time: TimeInQPC is the present's QueryPerformanceCounter tick."""

    def __init__(self, exe: Path, process: str, out: Path):
        self.exe = exe
        self.err = open(out.with_suffix(".log"), "w", encoding="utf-8", newline="\n")
        args = [str(exe), "--output_file", str(out), "--qpc_time", "--stop_existing_session", "--session_name", SESSION, "--no_console_stats"]
        if process:
            args[1:1] = ["--process_name", process]
        self.proc = subprocess.Popen(args, stdout=self.err, stderr=subprocess.STDOUT)

    def stop(self) -> None:
        subprocess.run([str(self.exe), "--terminate_existing_session", "--session_name", SESSION], capture_output=True)
        try:
            self.proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            self.proc.kill()
        self.err.close()


def _sleep_until(tick: int, freq: int) -> None:
    left = (tick - qpc()) / freq
    if left > 0:
        time.sleep(left)


def _memory() -> dict:
    free, total = torch.cuda.mem_get_info()
    return {"reserved_mib": round(torch.cuda.memory_reserved() / MIB, 1), "allocated_mib": round(torch.cuda.memory_allocated() / MIB, 1),
            "cuda_used_mib": round((total - free) / MIB, 1)}


def run(a) -> int:
    running = gpu_guard.refuse_while_game_runs("python -m mppi budget", next_to_game=a.next_to_game)
    if not torch.cuda.is_available():
        raise SystemExit("python -m mppi budget: CUDA is not available")
    out = Path(a.out) if a.out else LEARN / "runs" / "mppi_budget" / datetime.now().strftime("%Y%m%d-%H%M%S")
    out.mkdir(parents=True, exist_ok=False)
    pm_exe = Path(a.presentmon) if a.presentmon else find_presentmon()
    if not a.no_presentmon and (pm_exe is None or not pm_exe.exists()):
        raise SystemExit("PresentMon not found in research/tools; pass --presentmon <exe> or --no-presentmon")
    freq = qpc_frequency()
    cfg = Config(samples=a.samples, horizon=a.horizon, branches=a.branches, vehicles=a.vehicles, vehicle_chunk=a.vehicle_chunk)
    meta = {"started": datetime.now().isoformat(timespec="seconds"), "qpc_frequency": freq, "game_running": running,
            "fps_process": a.fps_process, "phase_s": a.phase_s, "cycles": a.cycles, "idle_s": a.idle_s, "mode": a.mode,
            "sdf_every": a.sdf_every, "config": asdict(cfg), "torch": torch.__version__, "gpu": torch.cuda.get_device_name(),
            "criterion": CRITERION}
    (out / "run.json").write_text(json.dumps(meta, indent=1) + "\n", encoding="utf-8", newline="\n")
    print(f"budget: {out}", flush=True)

    log = CsvLog(out / "budget.csv")
    smi = SmiReader(log)
    pm = None if a.no_presentmon else PresentMon(pm_exe, a.fps_process, out / "presentmon.csv")
    try:
        log.start_phase("idle")
        _sleep_until(qpc() + int(a.idle_s * freq), freq)

        log.start_phase("setup")
        t0 = time.perf_counter()
        torch.set_num_threads(a.threads)
        sc = S.toll_checkpoint()
        m = R.RigModel.named(a.model)
        traffic = Vehicles(sc, cfg, seed=a.seed)
        xy0 = sc.lane.world(sc.start_s, 0.0)
        s0 = R.state_from_base(float(xy0[0]), float(xy0[1]), sc.lane.heading, 0.0, m)
        fused = not a.no_compile
        try:
            ctl = BranchMppi(sc, m, cfg, "cuda", seed=a.seed, fused=fused)
            ctl.set_inputs(s0, 0.0, 2.0, traffic.predict())
            if a.mode == "graph":
                ctl.capture()
        except Exception as e:  # torch.compile needs Triton; without it the vehicle term runs unfused
            if not fused:
                raise
            print(f"torch.compile failed ({type(e).__name__}: {str(e)[:200]}); vehicle term unfused", flush=True)
            fused = False
            ctl = BranchMppi(sc, m, cfg, "cuda", seed=a.seed, fused=False)
            ctl.set_inputs(s0, 0.0, 2.0, traffic.predict())
            if a.mode == "graph":
                ctl.capture()
        meta["fused_vehicle_term"] = fused
        for _ in range(5):
            ctl.solve_()
        torch.cuda.synchronize()
        meta["setup_s"] = round(time.perf_counter() - t0, 2)
        print(f"setup {meta['setup_s']} s, {_memory()}", flush=True)
        ev = [torch.cuda.Event(enable_timing=True) for _ in range(3)]
        rng = np.random.default_rng(a.seed)

        cycle, chosen = 0, 0
        period = int(cfg.dt * freq)
        for c in range(1, a.cycles + 1):
            for phase in ("off", "on"):
                name = f"{phase}-{c}"
                log.start_phase(name)
                start = qpc()
                end = start + int(a.phase_s * freq)
                print(f"{name} {a.phase_s:.0f} s", flush=True)
                if phase == "off":
                    _sleep_until(end, freq)
                    continue
                k = 0
                while True:
                    due = start + k * period
                    if due >= end:
                        break
                    _sleep_until(due, freq)
                    t = qpc()
                    traffic.advance()
                    jitter = torch.as_tensor(rng.normal(0.0, [0.05, 0.05, 0.005, 0.005]))
                    ctl.set_inputs(s0 + jitter, 0.0, 2.0, traffic.predict())
                    ev[0].record()
                    if a.sdf_every and cycle % a.sdf_every == 0:
                        ctl.rebuild_sdf()
                    ev[1].record()
                    ctl.solve_()
                    ev[2].record()
                    costs = ctl.branch_cost.cpu()
                    ctl.U[chosen].cpu()
                    best = int(torch.argmin(costs))
                    if costs[best] < costs[chosen] - cfg.switch_margin * abs(float(costs[chosen])):
                        chosen = best
                    ctl.shift_()
                    done = qpc()
                    log.row("cycle", cycle=cycle, late_ms=round((t - due) * 1000 / freq, 3), wall_ms=round((done - t) * 1000 / freq, 3),
                            sdf_gpu_ms=round(ev[0].elapsed_time(ev[1]), 3), solve_gpu_ms=round(ev[1].elapsed_time(ev[2]), 3),
                            branch=chosen, **_memory())
                    cycle += 1
                    k = max(k + 1, (qpc() - start) // period + 1)
        log.start_phase("end")
        meta["max_reserved_mib"] = round(torch.cuda.max_memory_reserved() / MIB, 1)
        meta["max_allocated_mib"] = round(torch.cuda.max_memory_allocated() / MIB, 1)
    finally:
        if pm:
            pm.stop()
        smi.stop()
        log.close()
        (out / "run.json").write_text(json.dumps(meta, indent=1) + "\n", encoding="utf-8", newline="\n")
    write_report(out, a.settle_s)
    return 0


def pct(values: list, q: float) -> float:
    """Nearest-rank on the sorted values: index int(q (n - 1))."""
    v = sorted(values)
    return v[int(q * (len(v) - 1))]


def phases(rows: list) -> list:
    """[(name, start_qpc, end_qpc)] from the phase rows; a phase ends where the next one starts."""
    marks = [(r["phase"], int(r["qpc"])) for r in rows if r["kind"] == "phase"]
    return [(name, t, marks[i + 1][1]) for i, (name, t) in enumerate(marks[:-1])]


def frame_stats(ms: list, gpu_busy: list) -> dict:
    """fps = frames / summed frame time; 1 % low = 1000 / mean of the slowest max(1, n // 100) frame times."""
    if not ms:
        return {"frames": 0}
    slow = sorted(ms)[-max(1, len(ms) // 100):]
    return {"frames": len(ms), "fps": 1000 * len(ms) / sum(ms), "low1_fps": 1000 / statistics.fmean(slow),
            "frame_ms_p99": pct(ms, 0.99), "gpu_busy_ms_p50": statistics.median(gpu_busy) if gpu_busy else None}


def read_presentmon(path: Path, app: str) -> list:
    """[(TimeInQPC, MsBetweenPresents, MsGPUBusy or None)] of one application."""
    out = []
    with open(path, encoding="utf-8-sig", newline="") as f:
        for r in csv.DictReader(f):
            if app and r["Application"].lower() != app.lower():
                continue
            try:
                t, ms = int(r["TimeInQPC"]), float(r["MsBetweenPresents"])
            except (KeyError, ValueError):
                continue
            busy = r.get("MsGPUBusy")
            out.append((t, ms, float(busy) if busy not in (None, "", "NA") else None))
    return out


def split_frames(frames: list, spans: list, settle_ticks: int) -> dict:
    """Frame stats per phase, frames presented from settle_ticks after the phase start to its end."""
    out = {}
    for name, a, b in spans:
        sel = [f for f in frames if a + settle_ticks <= f[0] < b]
        out[name] = frame_stats([f[1] for f in sel], [f[2] for f in sel if f[2] is not None])
    return out


def _stats(values: list) -> dict | None:
    if not values:
        return None
    return {"n": len(values), "median": round(statistics.median(values), 3), "p99": round(pct(values, 0.99), 3), "max": round(max(values), 3)}


def report(out: Path, settle_s: float = 5.0, presentmon: Path | None = None, app: str | None = None) -> dict:
    meta = json.loads((out / "run.json").read_text(encoding="utf-8"))
    freq = meta["qpc_frequency"]
    with open(out / "budget.csv", encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    spans = phases(rows)
    cycles = [r for r in rows if r["kind"] == "cycle"]
    smi = [r for r in rows if r["kind"] == "smi"]

    def num(rs, key):
        return [float(r[key]) for r in rs if r.get(key) not in (None, "")]

    def smi_of(prefix):
        return [r for r in smi if r["phase"].startswith(prefix)]
    idle_used = num(smi_of("idle"), "smi_used_mib")
    on_used, off_used = num(smi_of("on"), "smi_used_mib"), num(smi_of("off"), "smi_used_mib")
    vram = {"smi_used_idle_mib": statistics.median(idle_used) if idle_used else None,
            "smi_used_off_mib": statistics.median(off_used) if off_used else None,
            "smi_used_on_max_mib": max(on_used) if on_used else None,
            "torch_reserved_max_mib": max(num(cycles, "reserved_mib"), default=None),
            "torch_allocated_max_mib": max(num(cycles, "allocated_mib"), default=None),
            "smi_util_idle_pct": statistics.median(num(smi_of("idle"), "smi_util_pct")) if idle_used else None,
            "smi_util_off_pct": statistics.median(num(smi_of("off"), "smi_util_pct")) if off_used else None,
            "smi_util_on_pct": statistics.median(num(smi_of("on"), "smi_util_pct")) if on_used else None}
    if vram["smi_used_idle_mib"] is not None and on_used:
        vram["process_mib"] = round(statistics.median(on_used) - vram["smi_used_idle_mib"], 1)
    late = num(cycles, "late_ms")
    wall = num(cycles, "wall_ms")
    solve = {"gpu_ms": _stats(num(cycles, "solve_gpu_ms")), "sdf_gpu_ms": _stats(num(cycles, "sdf_gpu_ms")), "wall_ms": _stats(wall),
             "late_ms": _stats(late),
             "deadline_misses": sum(1 for w, l in zip(wall, late) if w + l > 1000 * meta["config"]["dt"])}
    result = {"folder": str(out), "game_running": meta.get("game_running"), "setup_s": meta.get("setup_s"),
              "fused_vehicle_term": meta.get("fused_vehicle_term"), "solve": solve, "vram": vram,
              "max_reserved_mib": meta.get("max_reserved_mib"), "max_allocated_mib": meta.get("max_allocated_mib")}
    pm_path = presentmon or out / "presentmon.csv"
    if pm_path.exists():
        frames = read_presentmon(pm_path, meta.get("fps_process", "") if app is None else app)
        per = split_frames(frames, spans, int(settle_s * freq))
        result["fps"] = per
        pooled = {}
        for kind in ("off", "on"):
            sel = []
            for name, a, b in spans:
                if name.startswith(kind + "-"):
                    sel += [f for f in frames if a + int(settle_s * freq) <= f[0] < b]
            pooled[kind] = frame_stats([f[1] for f in sel], [f[2] for f in sel if f[2] is not None])
        result["fps_pooled"] = pooled
    result["verdict"] = verdict(result)
    return result


def verdict(r: dict) -> dict:
    c, out = CRITERION, {}
    v, s = r["vram"], r["solve"]
    if v.get("process_mib") is not None:
        out["process_vram"] = v["process_mib"] <= c["process_vram_mib_max"]
    if v.get("smi_used_on_max_mib") is not None:
        out["device_vram"] = v["smi_used_on_max_mib"] <= c["device_used_mib_max"]
    if s["wall_ms"]:
        out["wall_p99"] = s["wall_ms"]["p99"] <= c["wall_ms_p99_max"]
    out["deadlines"] = s["deadline_misses"] <= c["deadline_misses_max"]
    p = r.get("fps_pooled") or {}
    if p.get("off", {}).get("frames") and p.get("on", {}).get("frames"):
        out["fps_loss_pct"] = round(100 * (1 - p["on"]["fps"] / p["off"]["fps"]), 2)
        out["frame_p99_rise_pct"] = round(100 * (p["on"]["frame_ms_p99"] / p["off"]["frame_ms_p99"] - 1), 2)
        out["fps"] = out["fps_loss_pct"] <= c["fps_loss_pct_max"]
        out["frame_p99"] = out["frame_p99_rise_pct"] <= c["frame_p99_rise_pct_max"]
    checks = [k for k in ("process_vram", "device_vram", "wall_p99", "deadlines", "fps", "frame_p99") if k in out]
    out["pass"] = all(out[k] for k in checks) and len(checks) == 6
    out["missing"] = [k for k in ("process_vram", "device_vram", "wall_p99", "deadlines", "fps", "frame_p99") if k not in out]
    return out


def render(r: dict) -> str:
    def f(x, nd=1):
        return "n/a" if x is None else f"{x:.{nd}f}"
    lines = [f"folder {r['folder']}  game_running={r['game_running']}  setup {r['setup_s']} s"]
    s = r["solve"]
    for key in ("gpu_ms", "sdf_gpu_ms", "wall_ms", "late_ms"):
        st = s[key]
        if st:
            lines.append(f"{key:11} n {st['n']:5d}  median {st['median']:7.3f}  p99 {st['p99']:7.3f}  max {st['max']:7.3f}")
    lines.append(f"deadline misses (wall + late > dt): {s['deadline_misses']}")
    v = r["vram"]
    lines.append(f"VRAM (MiB): nvidia-smi idle {f(v['smi_used_idle_mib'])}, off {f(v['smi_used_off_mib'])}, on max {f(v['smi_used_on_max_mib'])}, "
                 f"process {f(v.get('process_mib'))}; torch reserved max {f(r['max_reserved_mib'])}, allocated max {f(r['max_allocated_mib'])}")
    lines.append(f"GPU utilisation (nvidia-smi median %): idle {f(v['smi_util_idle_pct'], 0)}, off {f(v['smi_util_off_pct'], 0)}, "
                 f"on {f(v['smi_util_on_pct'], 0)}; vehicle term fused: {r.get('fused_vehicle_term')}")
    if "fps" in r:
        lines.append(f"{'phase':8} {'frames':>7} {'fps':>7} {'1% low':>7} {'p99 ms':>7} {'GPU busy':>8}")
        for name, st in list(r["fps"].items()) + [("OFF all", r["fps_pooled"]["off"]), ("ON all", r["fps_pooled"]["on"])]:
            if st.get("frames"):
                lines.append(f"{name:8} {st['frames']:7d} {st['fps']:7.1f} {st['low1_fps']:7.1f} {st['frame_ms_p99']:7.2f} {f(st['gpu_busy_ms_p50'], 2):>8}")
            else:
                lines.append(f"{name:8} {0:7d}")
    else:
        lines.append("no presentmon.csv")
    lines.append(f"proposed criterion {json.dumps(CRITERION)}")
    lines.append(f"verdict {json.dumps(r['verdict'])}")
    return "\n".join(lines)


def write_report(out: Path, settle_s: float, presentmon: Path | None = None, app: str | None = None) -> dict:
    r = report(out, settle_s, presentmon, app)
    print(render(r))
    (out / "report.json").write_text(json.dumps(r, indent=1) + "\n", encoding="utf-8", newline="\n")
    return r


def report_main(a) -> int:
    write_report(Path(a.folder), a.settle_s, Path(a.presentmon_csv) if a.presentmon_csv else None, a.app)
    return 0


def add_parsers(sub) -> None:
    b = sub.add_parser("budget", help="10 Hz GPU MPPI beside the game in OFF/ON phases, with PresentMon and nvidia-smi")
    b.add_argument("--next-to-game", action="store_true", help="run while eurotrucks2.exe runs (the GPU guard refuses otherwise)")
    b.add_argument("--phase-s", type=float, default=60.0)
    b.add_argument("--cycles", type=int, default=3)
    b.add_argument("--idle-s", type=float, default=20.0, help="before the CUDA context exists: the device VRAM without this process")
    b.add_argument("--settle-s", type=float, default=5.0, help="frames this long after each phase start are left out")
    b.add_argument("--samples", type=int, default=2048)
    b.add_argument("--horizon", type=int, default=80)
    b.add_argument("--branches", type=int, default=9)
    b.add_argument("--vehicles", type=int, default=32)
    b.add_argument("--vehicle-chunk", type=int, default=4)
    b.add_argument("--sdf-every", type=int, default=1, help="rebuild the SDF every N cycles; 0 never")
    b.add_argument("--mode", choices=("graph", "eager"), default="graph")
    b.add_argument("--no-compile", action="store_true", help="vehicle term unfused (no torch.compile)")
    b.add_argument("--model", choices=("raised", "lowered"), default="raised")
    b.add_argument("--threads", type=int, default=2)
    b.add_argument("--seed", type=int, default=0)
    b.add_argument("--fps-process", default=gpu_guard.GAME_EXE)
    b.add_argument("--presentmon", help="PresentMon exe; default research/tools/PresentMon-*.exe")
    b.add_argument("--no-presentmon", action="store_true")
    b.add_argument("--out")
    r = sub.add_parser("budget-report", help="fps per phase from a budget folder's PresentMon log, solve times, VRAM")
    r.add_argument("folder")
    r.add_argument("--settle-s", type=float, default=5.0)
    r.add_argument("--presentmon-csv", help="a PresentMon CSV recorded separately with --qpc_time")
    r.add_argument("--app", help="application name in the PresentMon log; default the run's --fps-process")
