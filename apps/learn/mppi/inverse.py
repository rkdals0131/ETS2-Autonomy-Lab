"""Feasible RoadMppi inputs from learned trajectory modes.

recover() turns each mode (x, y, yaw, v at times after now, in the planner's frame: the rear point at the origin
heading +x) into steering rate and acceleration requests per cfg.dt step that planner.rollout follows:

- acceleration: a bounded least-squares fit of the rollout's lagged speed and travel to the mode's speed and its
  progress along the path, with smooth requests; once the mode stands for good the request holds the truck;
- steering: Gauss-Newton on the rollout's path (steering delay, rate limit, the rig's curvature) against the mode's
  path at the same travelled distance: cross-track error, heading, and a light pull toward the front angle of the
  path's curvature, with smooth rates.

The mode's path heading trusts its chords where they are long and its yaw where they are short (low speed). Its first
second counts less. Past the mode's last time the matched seed's inputs are kept, the steering easing onto the seed's
front angle.
"""
from __future__ import annotations

from functools import lru_cache

import numpy as np

from mppi.planner import STEER_RATE_MAX

STAND_MPS, STAND_M, STAND_DECEL = 0.3, 0.5, 1.5
W_SPEED, W_TRAVEL, W_JERK, W_ACCEL = 1.0, 0.1, 2.0, 0.01
EARLY_S = 1.0
W_CROSS, W_HEADING, W_FRONT, W_RATE, W_RATE_STEP = 1.0, 1.0, 0.05, 0.2, 5.0
CHORD_TRUST_M = 2.0
CURVE_MIN_M = 1.0
EXTEND_M = 200.0
GN_ITERS = 2
TAIL_TAU_S = 0.5


def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


@lru_cache(maxsize=8)
def _mats(n, dt, lag_s, hold):
    """Lag matrix, dt-cumulative sum, request -> speed and -> travel maps, the lag's decay of the acceleration now,
    first-difference Gram matrix, rate -> front angle map (rates before hold do nothing)."""
    lag = dt / lag_s
    i = np.arange(n)
    e = i[:, None] - i[None, :]
    low = e >= 0
    lag_m = np.where(low, lag * (1 - lag) ** np.maximum(e, 0), 0.0)
    cum = dt * low
    g_v = cum @ lag_m
    g_s = cum @ g_v
    decay = (1 - lag) ** (i + 1)
    diff = np.diff(np.eye(n), axis=0)
    return lag_m, cum, g_v, g_s, decay, diff.T @ diff, cum * (i >= hold)[None, :]


def _bounded(h, rhs, lo, hi, fixed, value, iters=4):
    """Per row argmin 1/2 r'Hr - rhs'r with r in [lo, hi]: entries leaving the bounds are fixed there and the rest
    solved again; fixed entries hold value from the start."""
    n = rhs.shape[1]
    fix = fixed.copy()
    val = np.where(fix, value, 0.0)
    eye = np.eye(n)
    for _ in range(iters):
        free = ~fix
        hm = h * (free[:, :, None] & free[:, None, :]) + eye * fix[:, :, None]
        b = np.where(fix, val, rhs - np.einsum("kij,kj->ki", h, val))
        r = np.linalg.solve(hm, b[..., None])[..., 0]
        out = free & ((r < lo) | (r > hi))
        if not out.any():
            break
        val = np.where(out, np.clip(r, lo, hi), val)
        fix |= out
    return np.clip(r, lo, hi)


def _curvature(d, rig):
    """The rig's path curvature at front angle d and its derivative."""
    den = rig.wheelbase_m + rig.wheelbase_per_rad2 * d * d
    t = np.tan(d)
    return t / den, ((1 + t * t) * den - 2 * rig.wheelbase_per_rad2 * d * t) / (den * den)


def _front(kappa, rig):
    d = np.arctan(kappa * rig.wheelbase_m)
    for _ in range(3):
        d = np.arctan(kappa * (rig.wheelbase_m + rig.wheelbase_per_rad2 * d * d))
    return np.clip(d, -rig.front_max(), rig.front_max())


def _reference(modes):
    """Nodes from now (origin first, one straight extension last): positions [K, N, 2], heading [K, N], chord arc
    length [K, N], curvature per segment [K, N - 1] with its arc mid [K, N - 1]; progress along the heading at the
    mode's nodes [K, T + 1]."""
    k = len(modes)
    p = np.concatenate([np.zeros((k, 1, 2)), modes[:, :, :2]], 1)
    yaw = np.unwrap(np.concatenate([np.zeros((k, 1)), modes[:, :, 2]], 1), axis=1)
    seg = np.diff(p, axis=1)
    length = np.hypot(seg[..., 0], seg[..., 1])
    vec = np.zeros_like(p)
    vec[:, :-1] += seg
    vec[:, 1:] += seg
    trust = np.clip(np.hypot(vec[..., 0], vec[..., 1]) / (2 * CHORD_TRUST_M), 0.0, 1.0)
    head = yaw + trust * _wrap(np.arctan2(vec[..., 1], vec[..., 0]) - yaw)
    head[:, 0] = 0.0
    step = _wrap(np.diff(head, axis=1))
    head = np.concatenate([np.zeros((k, 1)), np.cumsum(step, 1)], 1)
    mid = head[:, :-1] + step / 2
    ahead = np.maximum(seg[..., 0] * np.cos(mid) + seg[..., 1] * np.sin(mid), 0.0)
    progress = np.concatenate([np.zeros((k, 1)), np.cumsum(ahead, 1)], 1)
    arc = np.concatenate([np.zeros((k, 1)), np.cumsum(length, 1)], 1)
    kappa = step / np.maximum(length, CURVE_MIN_M)
    arc_mid = (arc[:, 1:] + arc[:, :-1]) / 2
    end = p[:, -1] + EXTEND_M * np.stack((np.cos(head[:, -1]), np.sin(head[:, -1])), -1)
    p = np.concatenate([p, end[:, None]], 1)
    head = np.concatenate([head, head[:, -1:]], 1)
    kappa = np.concatenate([kappa, np.zeros((k, 1))], 1)
    arc_mid = np.concatenate([arc_mid, arc[:, -1:] + EXTEND_M / 2], 1)
    arc = np.concatenate([arc, arc[:, -1:] + EXTEND_M], 1)
    return p, head, arc, kappa, arc_mid, progress


def recover(modes, times, ego, rig, cfg, seeds):
    """Inputs [K, cfg.horizon, 2] (steering rate rad/s, acceleration request m/s^2) per cfg.dt step for modes
    [K, T, 4] (x, y, yaw, v at times [T] s after now); seeds [K, cfg.horizon, 2]: each mode's matched seed, kept past
    times[-1]."""
    modes = np.asarray(modes, dtype=np.float64)
    times = np.asarray(times, dtype=np.float64)
    out = np.array(seeds, dtype=np.float64)
    dt, horizon = cfg.dt, cfg.horizon
    n = min(horizon, int(times[-1] / dt + 1e-6))
    if n < 2:
        return out
    k = len(modes)
    v0, a0, d0 = max(float(ego.get("v", 0.0)), 0.0), float(ego.get("a", 0.0)), float(ego.get("steer", 0.0))
    hold = int(round(cfg.steer_delay_s / dt))
    lag_m, cum, g_v, g_s, decay, smooth, steer = _mats(n, dt, cfg.accel_lag_s, hold)
    tk = dt * np.arange(1, n + 1)
    p, head, arc, kappa, arc_mid, progress = _reference(modes)

    node_t = np.concatenate([[0.0], times])
    v_ref = np.stack([np.interp(tk, node_t, np.concatenate([[v0], modes[i, :, 3]])) for i in range(k)])
    v_ref = np.maximum(v_ref, 0.0)
    s_ref = np.stack([np.interp(tk, node_t, progress[i]) for i in range(k)])
    standing = (v_ref < STAND_MPS) & (s_ref[:, -1:] - s_ref < STAND_M)
    suffix = np.logical_and.accumulate(standing[:, ::-1], 1)[:, ::-1]
    after = suffix & np.concatenate([np.zeros((k, 1), bool), suffix[:, :-1]], 1)
    early = np.clip(tk / EARLY_S, 0.2, 1.0)
    wv = W_SPEED * early * ~after
    ws = W_TRAVEL * early * ~after
    v_free = v0 + cum @ (a0 * decay)
    s_free = cum @ v_free
    h = (np.einsum("ti,kt,tj->kij", g_v, wv, g_v, optimize=True) + np.einsum("ti,kt,tj->kij", g_s, ws, g_s, optimize=True)
         + W_JERK * smooth + W_ACCEL * np.eye(n))
    h[:, 0, 0] += W_JERK
    rhs = (wv * (v_ref - v_free)) @ g_v + (ws * (s_ref - s_free)) @ g_s
    rhs[:, 0] += W_JERK * a0
    accel = _bounded(h, rhs, cfg.accel_min, cfg.accel_max, after, max(cfg.accel_min, -STAND_DECEL))
    acc = accel @ lag_m.T + a0 * decay
    big_s = np.cumsum(acc * dt, 1)
    speed = big_s + np.maximum(v0, -np.minimum(np.minimum.accumulate(big_s, 1), 0.0))

    ds = speed * dt
    s = np.cumsum(ds, 1)
    px = np.stack([np.interp(s[i], arc[i], p[i, :, 0]) for i in range(k)])
    py = np.stack([np.interp(s[i], arc[i], p[i, :, 1]) for i in range(k)])
    yaw_ref = np.stack([np.interp(s[i], arc[i], head[i]) for i in range(k)])
    front_ref = _front(np.stack([np.interp(s[i], arc_mid[i], kappa[i]) for i in range(k)]), rig)
    nx, ny = -np.sin(yaw_ref), np.cos(yaw_ref)
    ramp = np.clip(s / max(3.0, v0 * EARLY_S), 0.05, 1.0)
    we, wh = W_CROSS * ramp, W_HEADING * ramp
    fmax, rmax = rig.front_max(), STEER_RATE_MAX
    held = np.zeros((k, n), bool)
    held[:, :hold] = True
    reg = W_RATE * np.eye(n) + W_RATE_STEP * smooth
    eye, tril = np.eye(n), np.tri(n)
    rate = np.clip(out[:, :n, 0], -rmax, rmax)
    rate[:, :hold] = 0.0
    for _ in range(GN_ITERS):
        raw = d0 + rate @ steer.T
        free = np.abs(raw) < fmax
        delta = np.clip(raw, -fmax, fmax)
        curv, slope = _curvature(delta, rig)
        dyaw = curv * ds
        yaw = np.cumsum(dyaw, 1)
        mid = yaw - dyaw / 2
        x, y = np.cumsum(np.cos(mid) * ds, 1), np.cumsum(np.sin(mid) * ds, 1)
        e = nx * (x - px) + ny * (y - py)
        hr = _wrap(yaw - yaw_ref)
        fr = delta - front_ref
        gd = slope * ds
        j_yaw = tril[None] * gd[:, None, :]
        j_mid = j_yaw - eye[None] * gd[:, None, :] / 2
        jx = np.cumsum(-(np.sin(mid) * ds)[..., None] * j_mid, 1)
        jy = np.cumsum((np.cos(mid) * ds)[..., None] * j_mid, 1)
        sk = steer[None] * free[..., None]
        je = (nx[..., None] * jx + ny[..., None] * jy) @ sk
        jh = j_yaw @ sk
        hjj = (je * we[..., None]).transpose(0, 2, 1) @ je + (jh * wh[..., None]).transpose(0, 2, 1) @ jh
        hjj += W_FRONT * sk.transpose(0, 2, 1) @ sk
        grad = (np.einsum("kti,kt->ki", je, we * e) + np.einsum("kti,kt->ki", jh, wh * hr)
                + W_FRONT * np.einsum("kti,kt->ki", sk, fr))
        rhs = np.einsum("kij,kj->ki", hjj, rate) - grad
        rate = _bounded(hjj + reg, rhs, -rmax, rmax, held, 0.0)

    seed_rate = np.clip(out[:, :, 0], -rmax, rmax)
    out[:, :n, 0], out[:, :n, 1] = rate, accel
    if n < horizon:
        seed_rate[:, :hold] = 0.0
        seed_raw = d0 + dt * np.cumsum(seed_rate, 1)
        raw = d0 + dt * rate.sum(1)
        for t in range(n, horizon):
            r = np.clip(seed_rate[:, t] + (seed_raw[:, t - 1] - raw) / TAIL_TAU_S, -rmax, rmax)
            out[:, t, 0] = r
            raw = raw + r * dt
        stands = after[:, -1]
        out[stands, n:, 1] = np.minimum(out[stands, n:, 1], max(cfg.accel_min, -STAND_DECEL))
    return out
