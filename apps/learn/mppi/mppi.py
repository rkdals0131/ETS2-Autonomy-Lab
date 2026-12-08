"""MPPI for the low-speed zone detour: forward rollouts of the rig, SDF collision and clearance costs.

Inputs per step: front-angle rate (rad/s) and speed (m/s). The rollout is control/rig_model.hpp's
midpoint rig_step for d = +1 rearranged for a batch: the front angle and therefore the yaw rate are
known for every step once the inputs are drawn, so yaw, x and y are running sums and only the hitch
angle needs a loop over the steps.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import numpy as np
import torch

from . import rig as R
from . import scene as S
from . import sdf as D

STEER_RATE_MAX_RAD_S = 0.58   # external: measured applied-steering rate 0.83 unit/s x 0.698 rad/unit


@dataclass
class Config:
    samples: int = 2048
    horizon: int = 80
    dt: float = 0.1
    sigma_rate: float = 0.15
    sigma_accel: float = 1.0          # speed noise: a random walk of this many m/s^2 per step
    speed_max: float = 3.0
    speed_ref: float = 2.0
    temperature: float = 0.05
    hitch_max: float = 0.6
    clearance_soft_m: float = 0.5
    w_hit: float = 1000.0
    w_clear: float = 10.0
    w_progress: float = 5.0
    w_lateral: float = 2.0
    w_lateral_trailer: float = 2.0
    w_heading: float = 2.0
    w_heading_trailer: float = 2.0
    w_rate: float = 2.0
    w_speed: float = 0.5
    w_accel: float = 0.2
    w_hitch: float = 100.0
    tractor_circles: int = 10
    trailer_circles: int = 20


@dataclass
class Problem:
    """Everything a rollout needs, as tensors on one device."""
    model: R.RigModel
    trailer: bool
    sdf: D.Sdf
    lane_o: torch.Tensor          # [2]
    lane_t: torch.Tensor          # [2] unit tangent
    lane_heading: float
    target_lateral: float
    shift_s: tuple                 # the lateral reference rises from 0 to target_lateral over this lane s range
    offsets_tractor: torch.Tensor  # [nt] circle offsets along the tractor from P
    offsets_trailer: torch.Tensor  # [nl] from the kingpin
    radii: torch.Tensor
    half_widths: torch.Tensor

    @staticmethod
    def from_scene(sc: S.Scene, m: R.RigModel, cfg: Config, trailer: bool = True, device="cpu", dtype=torch.float32) -> "Problem":
        occ = torch.as_tensor(sc.occupancy, device=device)
        sdf = D.Sdf.from_occupancy(occ, sc.grid_x0, sc.grid_y0, sc.cell).to(device, dtype)
        cover = D.rig_cover(m, cfg.tractor_circles, cfg.trailer_circles)
        h = sc.lane.heading
        opts = dict(dtype=dtype, device=device)
        return Problem(
            model=m, trailer=trailer, sdf=sdf,
            lane_o=torch.tensor([sc.lane.ox, sc.lane.oy], **opts), lane_t=torch.tensor([math.cos(h), math.sin(h)], **opts),
            lane_heading=h, target_lateral=sc.target_lateral, shift_s=sc.shift_s,
            offsets_tractor=torch.tensor(cover.tractor.offsets, **opts) + m.rear_point_behind_base_m,
            offsets_trailer=torch.tensor(cover.trailer.offsets, **opts),
            radii=D.circle_radii(m, cover, trailer, **opts),
            half_widths=torch.tensor([cover.tractor.half_width] * cfg.tractor_circles + ([cover.trailer.half_width] * cfg.trailer_circles if trailer else []), **opts))


def rollout(s0: torch.Tensor, delta0: torch.Tensor, rate: torch.Tensor, speed: torch.Tensor, dt: float, m: R.RigModel, trailer: bool):
    """States after each step [K, T, 4] and the front angle held during each step [K, T]."""
    fmax = m.front_max()
    delta = torch.clamp(delta0 + torch.cumsum(rate * dt, dim=1), -fmax, fmax)
    ds = speed * dt
    w = torch.tan(delta) / (m.wheelbase_m + m.wheelbase_per_rad2 * delta * delta)
    dyaw = w * ds
    yaw_after = s0[2] + torch.cumsum(dyaw, dim=1)
    yaw_mid = yaw_after - dyaw / 2
    x = s0[0] + torch.cumsum(torch.cos(yaw_mid) * ds, dim=1)
    y = s0[1] + torch.cumsum(torch.sin(yaw_mid) * ds, dim=1)
    if trailer:
        a, b = m.hitch_offset_m / m.trailer_wheelbase_m, 1.0 / m.trailer_wheelbase_m
        h = s0[3].expand(rate.shape[0])
        hs = []
        half = ds / 2
        for t in range(rate.shape[1]):
            wt = w[:, t]
            f1 = wt * (1 + a * torch.cos(h)) - b * torch.sin(h)
            hm = h + f1 * half[:, t]
            f2 = wt * (1 + a * torch.cos(hm)) - b * torch.sin(hm)
            h = h + f2 * ds[:, t]
            hs.append(h)
        hitch = torch.stack(hs, dim=1)
    else:
        hitch = torch.zeros_like(x)
    return torch.stack((x, y, yaw_after, hitch), dim=-1), delta


def lateral_error(p: Problem, x: torch.Tensor, y: torch.Tensor) -> torch.Tensor:
    """Lateral offset from the reference: 0 before shift_s, target_lateral after, a smoothstep between."""
    dx, dy = x - p.lane_o[0], y - p.lane_o[1]
    s = dx * p.lane_t[0] + dy * p.lane_t[1]
    lat = -dx * p.lane_t[1] + dy * p.lane_t[0]
    q = torch.clamp((s - p.shift_s[0]) / (p.shift_s[1] - p.shift_s[0]), 0, 1)
    return lat - p.target_lateral * q * q * (3 - 2 * q)


def step_costs(p: Problem, cfg: Config, states: torch.Tensor, delta: torch.Tensor, delta0: torch.Tensor, speed: torch.Tensor,
               speed0: torch.Tensor) -> dict:
    """Cost terms per sample and step [K, T]."""
    m = p.model
    x, y, yaw, hitch = states.unbind(-1)
    c, s = torch.cos(yaw), torch.sin(yaw)
    ty = yaw - hitch
    tc, ts = torch.cos(ty), torch.sin(ty)
    u = p.offsets_tractor
    cx = [x[..., None] + u * c[..., None]]
    cy = [y[..., None] + u * s[..., None]]
    kx, ky = x - m.hitch_offset_m * c, y - m.hitch_offset_m * s
    if p.trailer:
        v = p.offsets_trailer
        cx.append(kx[..., None] + v * tc[..., None])
        cy.append(ky[..., None] + v * ts[..., None])
    centres = torch.stack((torch.cat(cx, -1), torch.cat(cy, -1)), dim=-1)
    dist = p.sdf.lookup(centres)                                   # [K, T, n]
    depth = torch.relu(p.radii - dist)
    hit = cfg.w_hit * ((depth > 0).to(dist.dtype).sum(-1) + 10 * depth.sum(-1))
    ds = speed * cfg.dt
    clear = cfg.w_clear * (torch.relu(cfg.clearance_soft_m - (dist - p.half_widths)) ** 2).sum(-1) * ds
    lat = lateral_error(p, x, y)
    ax, ay = kx - m.trailer_wheelbase_m * tc, ky - m.trailer_wheelbase_m * ts
    lat_tr = lateral_error(p, ax, ay)
    head = R.wrap(yaw - p.lane_heading)
    head_tr = R.wrap(ty - p.lane_heading)
    prev = torch.cat((delta0.expand(delta.shape[0], 1), delta[:, :-1]), dim=1)
    rate_eff = (delta - prev) / cfg.dt
    accel = (speed - torch.cat((speed0.expand(speed.shape[0], 1), speed[:, :-1]), dim=1)) / cfg.dt
    return {
        "hit": hit,
        "clear": clear,
        "lane": cfg.w_lateral * lat ** 2 + cfg.w_lateral_trailer * lat_tr ** 2 + cfg.w_heading * head ** 2 + cfg.w_heading_trailer * head_tr ** 2,
        "steer": cfg.w_rate * rate_eff ** 2,
        "speed": cfg.w_speed * (speed - cfg.speed_ref) ** 2 + cfg.w_accel * accel ** 2,
        "progress": -cfg.w_progress * ds * torch.cos(head),
        "hitch": cfg.w_hitch * torch.relu(hitch.abs() - cfg.hitch_max) ** 2,
    }


class Mppi:
    """One MPPI iteration updates the nominal input sequence U [T, 2] (rate, speed) in place."""

    def __init__(self, p: Problem, cfg: Config, generator: torch.Generator | None = None):
        self.p, self.cfg = p, cfg
        dev, dt = p.sdf.field.device, p.sdf.field.dtype
        self.sigma = torch.tensor([cfg.sigma_rate, cfg.sigma_accel * cfg.dt], dtype=dt, device=dev)
        self.lo = torch.tensor([-STEER_RATE_MAX_RAD_S, 0.0], dtype=dt, device=dev)
        self.hi = torch.tensor([STEER_RATE_MAX_RAD_S, cfg.speed_max], dtype=dt, device=dev)
        self.generator = generator
        self.s0 = torch.zeros(4, dtype=dt, device=dev)
        self.delta0 = torch.zeros((), dtype=dt, device=dev)
        self.speed0 = torch.zeros((), dtype=dt, device=dev)
        self.U = torch.zeros(cfg.horizon, 2, dtype=dt, device=dev)
        self.U[:, 1] = cfg.speed_ref
        self.last_min_cost = torch.zeros((), dtype=dt, device=dev)

    def iterate(self, s0: torch.Tensor, delta0: torch.Tensor, speed0: torch.Tensor, U: torch.Tensor):
        """The updated sequence and the best sample's cost; no state is changed (for torch.compile)."""
        cfg = self.cfg
        eps = torch.randn((cfg.samples, cfg.horizon, 2), dtype=U.dtype, device=U.device, generator=self.generator) * self.sigma
        eps = torch.stack((eps[..., 0], torch.cumsum(eps[..., 1], dim=1)), dim=-1)
        eps = torch.cat((torch.zeros_like(eps[:1]), eps[1:]))
        u = torch.maximum(torch.minimum(U + eps, self.hi), self.lo)
        states, delta = rollout(s0, delta0, u[..., 0], u[..., 1], cfg.dt, self.p.model, self.p.trailer)
        cost = sum(step_costs(self.p, cfg, states, delta, delta0, u[..., 1], speed0).values()).sum(1)
        smin = cost.min()
        wgt = torch.softmax(-(cost - smin) / (cfg.temperature * cfg.horizon), dim=0)
        return U + (wgt[:, None, None] * (u - U)).sum(0), smin

    def iterate_(self) -> None:
        U, smin = self.iterate(self.s0, self.delta0, self.speed0, self.U)
        self.U.copy_(U)
        self.last_min_cost.copy_(smin)

    def shift_(self) -> None:
        self.U[:-1] = self.U[1:].clone()


@dataclass
class DriveResult:
    states: np.ndarray            # [N, 4] float64 plant states, every substep
    fronts: np.ndarray
    speeds: np.ndarray
    done: bool
    steps: int
    ms_per_iteration: float
    min_clearance_m: float
    closest: str
    booth_ok: bool
    booth_worst_lateral_m: float
    max_hitch_rad: float
    log: list = field(default_factory=list)


def drive(sc: S.Scene, m: R.RigModel, cfg: Config, device="cpu", iterations: int = 1, max_time_s: float = 60.0,
          seed: int = 0, trailer: bool = True, substeps: int = 5) -> DriveResult:
    """Closed loop on the plant (rig.rig_step in float64): MPPI every dt, its first input applied."""
    p = Problem.from_scene(sc, m, cfg, trailer=trailer, device=device)
    gen = torch.Generator(device=device).manual_seed(seed)
    ctl = Mppi(p, cfg, gen)
    xy0 = sc.lane.world(sc.start_s, 0.0)
    st = R.state_from_base(float(xy0[0]), float(xy0[1]), sc.lane.heading, 0.0, m)
    front, speed = 0.0, 0.0
    states, fronts, speeds = [st.numpy().copy()], [front], [speed]
    ms = []
    done = False
    steps = 0
    fmax = m.front_max()
    for steps in range(1, int(max_time_s / cfg.dt) + 1):
        ctl.s0.copy_(st.to(ctl.s0.dtype))
        ctl.delta0.fill_(front)
        ctl.speed0.fill_(speed)
        t0 = time.perf_counter()
        for _ in range(iterations):
            ctl.iterate_()
        u0 = ctl.U[0].clamp(ctl.lo, ctl.hi).tolist()
        ms.append((time.perf_counter() - t0) * 1000 / iterations)
        ctl.shift_()
        front = min(max(front + u0[0] * cfg.dt, -fmax), fmax)
        speed = u0[1]
        for _ in range(substeps):
            st = R.rig_step(st, 1, front, speed * cfg.dt / substeps, m, trailer)
            states.append(st.numpy().copy())
            fronts.append(front)
            speeds.append(speed)
        k = R.kingpin_pose(st, m).numpy()
        rear = k[:2] - m.trailer_rear_m * np.array([math.cos(k[2]), math.sin(k[2])]) if trailer else R.base_pose(st, m).numpy()[:2]
        if sc.lane.frame(rear)[0] > sc.end_s:
            done = True
            break
    arr = np.array(states)
    clear, closest = S.clearance(arr, m, sc, trailer)
    base = R.base_pose(torch.as_tensor(arr), m).numpy()
    lf = sc.lane.frame(base[:, :2])
    inside = (lf[:, 0] >= sc.booth_s[0]) & (lf[:, 0] <= sc.booth_s[1])
    worst = float(np.abs(lf[inside, 1] - sc.target_lateral).max()) if inside.any() else float("inf")
    return DriveResult(states=arr, fronts=np.array(fronts), speeds=np.array(speeds), done=done, steps=steps,
                       ms_per_iteration=float(np.median(ms[1:] if len(ms) > 1 else ms)), min_clearance_m=clear, closest=closest,
                       booth_ok=bool(inside.any()) and worst <= sc.booth_tolerance, booth_worst_lateral_m=worst,
                       max_hitch_rad=float(np.abs(arr[:, 3]).max()))
