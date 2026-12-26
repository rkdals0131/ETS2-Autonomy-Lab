"""Pure pursuit for the coupled TrajectoryModel/PolicyModel decoder. One CUDA block follows one candidate."""
import torch
import triton
import triton.language as tl
from triton.language.extra.cuda import libdevice


@triton.jit
def _track(REF, SPEED, S, DENSE, INITIAL, RATE, K: tl.constexpr, N: tl.constexpr,
           WIDTH: tl.constexpr, T: tl.constexpr, DELAY: tl.constexpr, DT: tl.constexpr,
           LOOK: tl.constexpr, MIN_LOOK: tl.constexpr, TAU: tl.constexpr, MAX_RATE: tl.constexpr,
           LIMIT: tl.constexpr, WB: tl.constexpr, CORRECTION: tl.constexpr):
    i = tl.program_id(0)
    batch = i // K
    ref = REF + batch * N * WIDTH
    r = tl.arange(0, triton.next_power_of_2(N))
    rx = tl.load(ref + r * WIDTH, r < N, 0.)
    ry = tl.load(ref + r * WIDTH + 1, r < N, 0.)
    t = tl.arange(0, triton.next_power_of_2(T))
    station = tl.load(S + i * T + t, t < T, float('inf'))
    delta = tl.load(INITIAL + batch)
    x = 0.
    y = 0.
    yaw = 0.
    for j in range(0, T, 2):
        p = i * T + j
        speed = tl.load(SPEED + p)
        look = tl.maximum(speed * LOOK, MIN_LOOK)
        c, sn = tl.cos(yaw), tl.sin(yaw)
        ax, ay = x + look * c, y + look * sn
        dist = (ax - rx) * (ax - rx) + (ay - ry) * (ay - ry)
        near = tl.argmin(tl.where(r < N, dist, float('inf')), 0)
        at = ref + near * WIDTH
        px, py = tl.load(at), tl.load(at + 1)
        tx, ty = tl.load(at + 2), tl.load(at + 3)
        along = (ax - px) * tx + (ay - py) * ty
        ahead = tl.minimum(tl.sum((station < tl.load(S + p) + look).to(tl.int32), 0), T - 1)
        offset = tl.load(DENSE + i * (T + 1) + ahead + 1)
        dx = px + along * tx - x - ty * offset
        dy = py + along * ty - y + tx * offset
        goal = libdevice.atan2(2 * WB * (c * dy - sn * dx), tl.maximum(dx * dx + dy * dy, .01))
        rate = tl.clamp(tl.div_rn(goal - delta, tl.full((), TAU, tl.float32)), -MAX_RATE, MAX_RATE)
        rate = tl.where(j < DELAY, 0., rate)
        tl.store(RATE + p, rate)
        tl.store(RATE + p + 1, rate)
        delta = tl.clamp(delta + rate * (2 * DT), -LIMIT, LIMIT)
        ds = (speed + tl.load(SPEED + p + 1)) * DT
        turn = tl.div_rn(libdevice.tan(delta), WB + CORRECTION * delta * delta) * ds
        x += ds * tl.cos(yaw + turn * .5)
        y += ds * tl.sin(yaw + turn * .5)
        yaw += turn


def track(ref, speed, s, dense, initial, cfg, rig, look, min_look, tau, max_rate):
    n, steps = speed.shape
    out = torch.empty_like(s)
    _track[(n,)](ref.contiguous(), speed.contiguous(), s.contiguous(), dense.contiguous(),
                 initial.contiguous(), out, dense.size(1), ref.size(1), ref.size(2), steps,
                 round(cfg.steer_delay_s / cfg.dt), cfg.dt, look, min_look, tau, max_rate,
                 rig.front_max(), rig.wheelbase_m, rig.wheelbase_per_rad2, enable_fp_fusion=False)
    return out
