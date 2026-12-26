"""학습과 오프라인 추론이 공유하는 차량 운동, 조향 추종과 제동 기준."""

from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass

import numpy as np
import torch

from traj import scorer as SC
from . import near as NR, rig as R, road as W

APPLIED_RATE_MAX = 0.83        # external: the fastest measured applied-steering rate, 1/s
WHEEL_PER_APPLIED = 0.707      # external: measured front wheel angle per applied steering (rad)
STEER_RATE_MAX = APPLIED_RATE_MAX * WHEEL_PER_APPLIED


@dataclass
class Config:
    horizon: int = 80
    dt: float = 0.1
    steer_delay_s: float = 0.1
    accel_lag_s: float = 0.4
    accel_min: float = -4.0
    accel_max: float = 1.2
    stop_margin_m: float = 2.0     # the front bumper stands this far before a stop line (as drive_speed)
    stop_decel: float = 1.5        # the stop and yield branches' reference speed: sqrt(2 stop_decel gap)
    lead_gap_m: float = 5.0        # the front bumper stands this far behind a standing lead (the ACC's standstill gap, bumper to bumper)
    lead_stopped_mps: float = 0.5  # a lead this slow stands (the ACC's stopped lead)


IDM_ACCEL = 1.0
STOP_GAIN = 1.5             # 1/s on the speed above the stopping profile
STAND_M, STAND_DECEL = 0.3, 1.5
PURSUIT_MIN_M, PURSUIT_S, PURSUIT_TAU_S = 10.0, 1.8, 0.3
PREVIEW_S = 2.0
TRACKER_STEPS = 2           # the tracker holds each input this many steps


def tracker_seed(cfg: Config, m: R.RigModel, pf: W.PathFrame, v0, a0, delta0, targets, lines, v_ref, native=None, requests=None):
    """Nominal inputs [B, T, 2] for B branches (numpy): pure pursuit to the lateral target (targets
    [B, N] per station), IDM's free road term toward v_ref [N] (from standstill too), and when faster than the speed
    PREVIEW_S ahead (at least PURSUIT_MIN_M; v_ref there, at least 0.5 m/s, and for a branch with a target in
    front-bumper s (lines [B], NaN none) beyond that point the lower of it and the stopping profile
    sqrt(2 stop_decel gap) there) at most the constant acceleration that reaches it by then. A branch with a
    target is no faster than that profile, braking STAND_DECEL within STAND_M of it. The inputs go through the rollout's delay, lag and limits. native: a native.Native
    computes the same in C++. A supplied acceleration plan replaces the longitudinal law while tracking."""
    if native is not None and requests is None:
        dt = TRACKER_STEPS * cfg.dt
        params = [cfg.horizon, TRACKER_STEPS, int(round(cfg.steer_delay_s / cfg.dt)), dt, dt / cfg.accel_lag_s, W.STATION_M,
                  PURSUIT_MIN_M, PURSUIT_S, PURSUIT_TAU_S, STEER_RATE_MAX, m.wheelbase_m, m.wheelbase_per_rad2, m.front_max(),
                  IDM_ACCEL, STOP_GAIN, STAND_M, STAND_DECEL, SC.EGO_FRONT_M, cfg.stop_decel, cfg.accel_min, cfg.accel_max, PREVIEW_S]
        return native.tracker_seed(params, pf, v0, a0, delta0, targets, lines, v_ref, cfg.horizon)
    b = len(targets)
    x, y, yaw = np.zeros(b), np.zeros(b), np.zeros(b)
    v = np.full(b, max(v0, 0.0))
    acc = np.full(b, a0)
    delta = np.full(b, delta0)
    out = np.zeros((b, cfg.horizon, 2))
    dt = TRACKER_STEPS * cfg.dt
    lag = dt / cfg.accel_lag_s
    hold = int(round(cfg.steer_delay_s / cfg.dt))
    n = len(pf.s)
    rows = np.arange(b)
    for t in range(0, cfg.horizon, TRACKER_STEPS):
        d2 = (pf.xy[None, :, 0] - x[:, None]) ** 2 + (pf.xy[None, :, 1] - y[:, None]) ** 2
        k = d2.argmin(1)
        h = pf.heading[k]
        s = pf.s[k] + np.cos(h) * (x - pf.xy[k, 0]) + np.sin(h) * (y - pf.xy[k, 1])
        look = np.maximum(PURSUIT_MIN_M, PURSUIT_S * v)
        kl = np.clip(np.round((s + look - pf.s[0]) / W.STATION_M).astype(int), 0, n - 1)
        hl = pf.heading[kl]
        px = pf.xy[kl, 0] - targets[rows, kl] * np.sin(hl)
        py = pf.xy[kl, 1] + targets[rows, kl] * np.cos(hl)
        dx, dy = px - x, py - y
        ly = -np.sin(yaw) * dx + np.cos(yaw) * dy
        want = np.arctan2(2 * m.wheelbase_m * ly, dx * dx + dy * dy)
        rate = np.clip((want - delta) / PURSUIT_TAU_S, -STEER_RATE_MAX, STEER_RATE_MAX) if t >= hold else np.zeros(b)
        if requests is not None:
            a_cmd = requests[:, t]
        else:
            ks = np.clip(np.round((s - pf.s[0]) / W.STATION_M).astype(int), 0, n - 1)
            a_cmd = IDM_ACCEL * (1 - (v / np.maximum(v_ref[ks], 0.5)) ** 4)
            gap = lines - (s + SC.EGO_FRONT_M)
            ahead = np.maximum(PURSUIT_MIN_M, PREVIEW_S * v)
            kp = np.clip(np.round((s + ahead - pf.s[0]) / W.STATION_M).astype(int), 0, n - 1)
            with np.errstate(invalid="ignore"):
                v_ahead = np.maximum(v_ref[kp], 0.5)
                v_ahead = np.where(gap > ahead, np.minimum(v_ahead, np.sqrt(2 * cfg.stop_decel * np.maximum(gap - ahead, 0.0))), v_ahead)
                a_cmd = np.where(v > v_ahead, np.minimum(a_cmd, (v_ahead ** 2 - v ** 2) / (2 * ahead)), a_cmd)
                v_stop = np.sqrt(2 * cfg.stop_decel * np.maximum(gap, 0.0))
                a_line = np.where(gap > STAND_M, np.minimum(a_cmd, STOP_GAIN * (v_stop - v)), -STAND_DECEL)
            a_cmd = np.where(np.isfinite(lines), a_line, a_cmd)
        a_cmd = np.clip(a_cmd, cfg.accel_min, cfg.accel_max)
        out[:, t:t + TRACKER_STEPS, 0], out[:, t:t + TRACKER_STEPS, 1] = rate[:, None], a_cmd[:, None]
        acc += (a_cmd - acc) * lag
        v = np.maximum(0.0, v + acc * dt)
        delta = np.clip(delta + rate * dt, -m.front_max(), m.front_max())
        w = np.tan(delta) / (m.wheelbase_m + m.wheelbase_per_rad2 * delta ** 2)
        ds = v * dt
        ym = yaw + w * ds / 2
        x += np.cos(ym) * ds
        y += np.sin(ym) * ds
        yaw += w * ds
    return out


def lag_matrix(cfg: Config, n: int, device=None) -> torch.Tensor:
    """[n, n] with a_applied = req @ M.T + a0 * beta^(t+1): the first-order lag
    a_t = a_(t-1) + (req_t - a_(t-1)) dt / accel_lag_s, beta = 1 - dt / accel_lag_s."""
    lag = cfg.dt / cfg.accel_lag_s
    t = torch.arange(n, device=device, dtype=torch.float32)
    e = t[:, None] - t[None, :]
    return torch.where(e >= 0, lag * (1 - lag) ** e.clamp(min=0), torch.zeros_like(e))


def rollout(cfg: Config, m: R.RigModel, s0: torch.Tensor, init: torch.Tensor, u: torch.Tensor, trailer: bool,
            lag_m: torch.Tensor | None = None, dimensions=None):
    """States [K, T, 4 or 5] after each step, speeds [K, T], applied accelerations [K, T] and front angles
    [K, T] for inputs u [K, T, 2] (rate, acceleration request); init = (front angle, speed,
    acceleration) now. The speed after the lag: v_t = max(0, v_(t-1) + a_t dt), in closed form
    v_t = S_t + max(v0, -min(0, S_1..S_t)) with S_t the summed a dt (the Lindley recursion)."""
    k_n, t_n = u.shape[:2]
    hold = int(round(cfg.steer_delay_s / cfg.dt))
    rate = u[..., 0].clamp(-STEER_RATE_MAX, STEER_RATE_MAX)
    if hold:
        rate = torch.cat((torch.zeros_like(rate[:, :hold]), rate[:, hold:]), 1)
    fmax = m.front_max()
    delta = torch.clamp(init[0] + torch.cumsum(rate * cfg.dt, 1), -fmax, fmax)
    lag = cfg.dt / cfg.accel_lag_s
    req = u[..., 1].clamp(cfg.accel_min, cfg.accel_max)
    lag_m = lag_matrix(cfg, t_n, u.device) if lag_m is None else lag_m
    decay = (1 - lag) ** torch.arange(1, t_n + 1, device=u.device, dtype=u.dtype)
    acc = req @ lag_m.T + init[2] * decay
    big_s = torch.cumsum(acc * cfg.dt, 1)
    low = torch.clamp(torch.cummin(big_s, 1).values, max=0.0)
    speed = big_s + torch.maximum(init[1].clamp(min=0.0), -low)
    c1, l1, wb, correction, c2, l2 = m.dimensions() if dimensions is None else dimensions
    w = torch.tan(delta) / (wb + correction * delta * delta)
    ds = speed * cfg.dt
    dyaw = w * ds
    yaw = s0[2] + torch.cumsum(dyaw, 1)
    mid = yaw - dyaw / 2
    x = s0[0] + torch.cumsum(torch.cos(mid) * ds, 1)
    y = s0[1] + torch.cumsum(torch.sin(mid) * ds, 1)
    if trailer and m.second_wheelbase_m:
        h, h2 = s0[3].expand(k_n), s0[4].expand(k_n)
        if dimensions is not None and w.is_cuda and torch.is_inference_mode_enabled() and w.dtype == torch.float32:
            from .hitch_kernel import integrate
            angles = integrate(w, ds, h, h2, c1, l1, c2, l2)
            return torch.cat((torch.stack((x, y, yaw), -1), angles), -1), speed, acc, delta
        angles = []
        for t in range(t_n):
            wt, dst = w[:, t], ds[:, t]
            dh, dh2 = R.double_rates(wt, h, h2, c1, l1, c2, l2)
            dh, dh2 = R.double_rates(wt, h + dh * dst / 2, h2 + dh2 * dst / 2, c1, l1, c2, l2)
            h, h2 = h + dh * dst, h2 + dh2 * dst
            angles.append(torch.stack((h, h2), -1))
        return torch.cat((torch.stack((x, y, yaw), -1), torch.stack(angles, 1)), -1), speed, acc, delta
    if trailer:
        a_, b_ = c1 / l1, 1.0 / l1
        h = s0[3].expand(k_n)
        hs = []
        for t in range(t_n):
            wt, dst = w[:, t], ds[:, t]
            f1 = wt * (1 + a_ * torch.cos(h)) - b_ * torch.sin(h)
            hm = h + f1 * dst / 2
            f2 = wt * (1 + a_ * torch.cos(hm)) - b_ * torch.sin(hm)
            h = h + f2 * dst
            hs.append(h)
        hitch = torch.stack(hs, 1)
    else:
        hitch = torch.zeros_like(x)
    return torch.stack((x, y, yaw, hitch), -1), speed, acc, delta


class GraphedRollout:
    """Capture the hitch step loop once per topology. The lengths measured at attachment
    time are graph inputs, so a different wheelbase still uses the pre-warmed graph."""
    KEEP = 4

    def __init__(self, cfg: Config, device):
        self.cfg, self.device = cfg, torch.device(device)
        self.graphs = {}
        self.lag_m = lag_matrix(cfg, cfg.horizon, self.device)

    def __call__(self, m: R.RigModel, s0, init, u, trailer, rig):
        if self.device.type != "cuda":
            return rollout(self.cfg, m, s0, init, u, trailer, self.lag_m)
        key = (trailer, bool(m.second_wheelbase_m), m.front_max(), tuple(u.shape), u.dtype)
        if key not in self.graphs:
            if len(self.graphs) >= self.KEEP:
                self.graphs.pop(next(iter(self.graphs)))
            buf = (s0.clone(), init.clone(), u.clone(), rig.clone())
            dims = buf[3].unbind()
            side = torch.cuda.Stream()
            side.wait_stream(torch.cuda.current_stream())
            with torch.cuda.stream(side):
                for _ in range(2):
                    rollout(self.cfg, m, *buf[:3], trailer, self.lag_m, dims)
            torch.cuda.current_stream().wait_stream(side)
            graph = torch.cuda.CUDAGraph()
            with torch.cuda.graph(graph):
                out = rollout(self.cfg, m, *buf[:3], trailer, self.lag_m, dims)
            self.graphs[key] = (buf, graph, out)
        (b_s0, b_init, b_u, b_rig), graph, out = self.graphs[key]
        b_s0.copy_(s0)
        b_init.copy_(init)
        b_u.copy_(u)
        b_rig.copy_(rig)
        graph.replay()
        return out


def rig_model(ego):
    """Use the active tag axle and the actual hitch dimensions of both trailers."""
    trailer = ego.get("trailer") or {}
    tag = ego.get("tag_axle")
    base = R.RigModel.named(tag) if tag in ("raised", "lowered") else R.RigModel()
    if float(trailer.get("l2_m") or 0) <= 0:
        return dataclasses.replace(base, front_per_unit=WHEEL_PER_APPLIED)
    second = trailer.get("second") or {}
    return dataclasses.replace(base, front_per_unit=WHEEL_PER_APPLIED,
                               hitch_offset_m=float(trailer.get("c_m", base.hitch_offset_m)),
                               trailer_wheelbase_m=float(trailer["l2_m"]),
                               second_offset_m=float(second.get("c_m", 0.)),
                               second_wheelbase_m=float(second.get("l2_m", 0.)))


def warm_scenes():
    """Synthetic scenes that reach every graph a session solves with: with and without a trailer, each
    once on an empty road, once with a car ahead in the lane, a car crossing at a junction and a
    light turning red, and once with a near grid (a block across the lane 30 m ahead)."""
    route = [[float(x), 0.0] for x in range(-20, 252, 2)]
    lanes = [{"pts": [[float(x), 0.0] for x in range(-60, 152, 2)], "width_m": 3.5, "kind": "road", "rel": 0},
             {"pts": [[float(x), 3.5] for x in range(-60, 152, 2)], "width_m": 3.5, "kind": "road", "rel": -1},
             {"pts": [[float(x), -3.5] for x in range(150, -62, -2)], "width_m": 3.5, "kind": "road", "rel": None}]
    busy = {"objects": [[35.0, 0.0, 0.0, 6.0, 4.6, 1.9, 0.0, 0, 7], [60.0, -25.0, math.pi / 2, 5.0, 4.6, 1.9, 0.0, 0, 7]],
            "lights": [[70.0, 8, 3.0]], "junctions": [{"d_m": 55.0, "turn": "straight", "conflicts": [[60.0, 60.0, 0.0, 0, 1]]}]}
    block = np.zeros((160, 260), dtype=bool)
    block[76:84, 180:196] = True
    blocked = {"objects": [], "lights": [], "junctions": [], "near": NR.encode(block, -15.0, -20.0, 0.0)}
    out = []
    # A staggered box and its chassis exercise the distinct B-double cost graph with and without LiDAR.
    double = {"c_m": .508, "l2_m": 7.19, "length_m": 7.82, "front_m": -1.15, "rear_m": 8.97, "half_width_m": 1.25,
              "chassis": {"front_m": 1.55, "rear_m": 9.28, "half_width_m": .70},
              "second": {"c_m": 1.33, "l2_m": 7.92, "hitch": 0., "front_m": 1.59, "rear_m": 12.07, "half_width_m": 1.25}}
    for trailer in ({"c_m": 0.513, "l2_m": 7.937, "length_m": 13.6}, {}, double):
        for extra in ({"objects": [], "lights": [], "junctions": []}, busy, blocked):
            out.append({"t": 0.0, "pose": [0.0, 0.0, 0.0], "route": route, "lanes": lanes, "stop": {"reason": 0, "distance_m": -1.0},
                        "teacher": {"want_side": 0}, **extra,
                        "ego": {"v": 10.0, "a": 0.0, "steer": 0.0, "hitch": 0.0, "set_speed": 15.0, "speed_limit": -1.0, "trailer": trailer}})
    return out


def branch_states(scene, u):
    ego = scene["ego"]
    trailer = ego.get("trailer") or {}
    start = [0., 0., 0., float(ego.get("hitch", 0.))]
    if trailer.get("second"):
        start.append(float(trailer["second"]["hitch"]))
    init = [float(ego.get(k, 0.)) for k in ("steer", "v", "a")]
    return rollout(Config(), rig_model(ego), torch.tensor(start), torch.tensor(init),
                     torch.as_tensor(u, dtype=torch.float32), bool(trailer))
