"""Road-general MPPI for one scene per call (README "도로 일반 MPPI").

Inputs per step: front angle rate (rad/s) and acceleration request (m/s^2). The rollout holds the front
angle for steer_delay_s, then integrates the rate within the measured applied-steering rate; the
acceleration follows the request with the plant's first-order lag accel_lag_s; the speed stays >= 0.
Poses: control/rig_model.hpp's midpoint rig_step (mppi.rollout's sums), the hitch stepped per step.

Branches: lateral (the route line, the lane beside it on the left, on the right: road.Stations) x
longitudinal (go; yield: stop the front YIELD_SHORT_M short of the first junction conflict point ahead
where a crossing hypothesis's time within YIELD_NEAR_M of it meets the truck's there, RoadMppi.yield_line; stop: stop the front stop_margin_m short of
the nearest line the planner stops for or that turns amber or red within the horizon, or lead_gap_m behind a standing
lead on the branch's lateral target, RoadMppi.lead_stop). The samples are noise around candidates from a list of
seed providers (a mixture of proposal distributions): NominalProvider gives every branch's last
weighted mean shifted to now, GeometricProvider every branch's tracker seed (pure pursuit to its
lateral target, IDM to the reference speed or to its line); each provider gets a share of the samples
by weight with at least its min_share (allocate). One cost function judges all samples; the branch with the
cheapest sample wins unless the branch kept from the last call is within the hysteresis margin; the
answer is the softmax-weighted mean of the winner's sample trajectories. The kept branch is found
again by its lateral target in the world (the route line moves to the target lane once the stack's
lane change starts) and by its longitudinal kind.
"""
from __future__ import annotations

import dataclasses
import math
import time
from dataclasses import dataclass, field

import numpy as np
import torch

from traj import scorer as SC

from . import fused as FU
from . import near as NR
from . import native as NV
from . import rig as R
from . import road as W

APPLIED_RATE_MAX = 0.83        # external: the fastest measured applied-steering rate, 1/s
WHEEL_PER_APPLIED = 0.707      # external: measured front wheel angle per applied steering (rad)
STEER_RATE_MAX = APPLIED_RATE_MAX * WHEEL_PER_APPLIED
LATERAL = ("lane", "left", "right")
LATERAL_SIDE = {"left": -1, "lane": 0, "right": 1}
LONGITUDINAL = ("go", "yield", "stop")
YIELD_SHORT_M = 3.0
YIELD_NEAR_M = 6.0
# The distance-time decision's values (prediction/st_plan.hpp SpeedSettings, InteractionSettings): a vehicle below the
# truck's priority that can stop for it at WAIT_MAX_DECEL or less does; a moving one (faster than MOVING_MPS, not
# accelerating more than MOVING_ACCEL) that could still stop at FIRST_YIELD_DECEL lets a truck there LAUNCH_DELAY_S
# before that go first.
WAIT_MAX_DECEL = 2.5
FIRST_YIELD_DECEL = 1.0
LAUNCH_DELAY_S = 0.75
MOVING_MPS, MOVING_ACCEL = 0.5, 0.3
KEEP_PROBE_M = 30.0
ROUTE_GAP_STATIONS = 3
ROUTE_DATA_MARGIN_M = 10.0     # the scene cuts lane points at a radius about the truck: lanes stop near its edge without ending
LANE_GONE_HOLD_S = 2.5         # lane_change_fsm.hpp's lane_gone_hold_s: a target lane missing for less than this still counts
BAND_ROUNDING_M = 0.01         # the (s, d) lookup's float32 bilinear rounding: a sample this close to the band's edge is in it


@dataclass
class Config:
    samples: int = 2048
    horizon: int = 80
    dt: float = 0.1
    steer_delay_s: float = 0.1
    accel_lag_s: float = 0.4
    accel_min: float = -4.0
    accel_max: float = 1.2
    brake_max: float = 8.1         # external: the truck's full brake (8.1 m/s^2 per unit of brake on 20.3 t), drive_speed's request floor
    sigma_rate: float = 0.02
    sigma_jerk: float = 1.5
    temperature: float = 1.0       # of the branch's noise cost (solve: its noisy samples' median cost above their proposal's noise-free sample)
    hysteresis_abs: float = 30.0
    hysteresis_rel: float = 0.1
    lateral_hold_s: float = 2.0
    out_step: int = 2
    stitch_m: float = 0.0          # start from the last answer's state now when the truck is this close to it (0: never)
    stitch_rad: float = 0.1
    # Costs, per step unless noted.
    w_lat: float = 2.0
    w_lat_trailer: float = 0.3
    w_heading: float = 4.0
    w_edge: float = 300.0
    w_speed: float = 0.3
    w_over_speed: float = 3.0
    ramp_accel: float = 1.0        # the speed reference rises from the speed now at most this fast (m/s^2)
    w_lat_acc: float = 30.0
    lat_acc_free: float = 3.5      # driving_style.hpp's highest curve lateral acceleration (brisk, solo): over v_ref's
    w_accel: float = 0.3
    w_jerk: float = 0.3
    w_rate: float = 20.0
    w_hit: float = 3000.0
    w_margin: float = 150.0
    w_headway: float = 20.0
    headway_m: float = 3.0
    headway_s: float = 1.2
    w_rear: float = 10.0
    rear_m: float = 2.0
    rear_s: float = 0.6
    stop_margin_m: float = 2.0     # the front bumper stands this far before a stop line (as drive_speed)
    stop_decel: float = 1.5        # the stop and yield branches' reference speed: sqrt(2 stop_decel gap)
    lead_gap_m: float = 5.0        # the front bumper stands this far behind a standing lead (the ACC's standstill gap, bumper to bumper)
    lead_stopped_mps: float = 0.5  # a lead this slow stands (the ACC's stopped lead)
    w_stop_over: float = 50.0      # per step, per m^2 of the front past a stop or yield branch's target
    w_line: float = 5000.0
    w_line_over: float = 200.0
    line_tolerance_m: float = 0.0
    red_after_s: float = 1.0       # a red window counts this long past its end
    w_amber: float = 800.0
    w_terminal: float = 300.0
    terminal_decel: float = 2.0
    w_change: float = 2.0
    w_route_miss: float = 5000.0   # once per sample: a branch away from the planner's wanted side never makes the route
    side_on_request: int = 1       # side branches only to the planner's wanted side once its lane change executes (0: every side lane)
    stand_mps: float = 0.3         # a stop or yield sample this slow stands: hypotheses arriving later do not hit it
    depart_m: float = W.STATION_M  # from below stand_mps, an answer planning less travel than this asks for no positive acceleration
    w_hitch: float = 100.0
    hitch_max: float = 0.9
    tractor_circles: int = 6
    trailer_circles: int = 10
    compiled: int = 1              # on CUDA: the step costs through torch.compile (fused.py) when the scene fits
    # The near grid (near.py): per step with a circle in an obstacle, per m of the circles' summed depth, per
    # m^2 of each circle's clearance short of near_margin_m.
    w_near_hit: float = 3000.0
    w_near_depth: float = 30000.0
    w_near_margin: float = 100.0
    near_margin_m: float = 0.3
    near_clear_m: float = 0.25     # a detour line keeps the widest body half width plus this from obstacles
    near_lead_m: float = 10.0      # the detour line is reached this far before the first blocked station
    near_ramp_m: float = 30.0
    native: int = 1                # the scene preparation in C++ (native.py) when its DLL is found


IDM_ACCEL = 1.0
STOP_GAIN = 1.5             # 1/s on the speed above the stopping profile
STAND_M, STAND_DECEL = 0.3, 1.5
PURSUIT_MIN_M, PURSUIT_S, PURSUIT_TAU_S = 10.0, 1.8, 0.3
TRACKER_STEPS = 2           # the tracker holds each input this many steps


def tracker_seed(cfg: Config, m: R.RigModel, pf: W.PathFrame, v0, a0, delta0, targets, lines, v_ref, native=None):
    """Nominal inputs [B, T, 2] for B branches (numpy): pure pursuit to the lateral target (targets
    [B, N] per station), IDM's free road term toward v_ref [N] (from standstill too), and for a branch
    with a target in front-bumper s (lines [B], NaN none) no faster than the stopping profile
    sqrt(2 stop_decel gap), braking STAND_DECEL within STAND_M of it. The inputs go through the rollout's
    delay, lag and limits. native: a native.Native computes the same in C++."""
    if native is not None:
        dt = TRACKER_STEPS * cfg.dt
        params = [cfg.horizon, TRACKER_STEPS, int(round(cfg.steer_delay_s / cfg.dt)), dt, dt / cfg.accel_lag_s, W.STATION_M,
                  PURSUIT_MIN_M, PURSUIT_S, PURSUIT_TAU_S, STEER_RATE_MAX, m.wheelbase_m, m.wheelbase_per_rad2, m.front_max(),
                  IDM_ACCEL, STOP_GAIN, STAND_M, STAND_DECEL, SC.EGO_FRONT_M, cfg.stop_decel, cfg.accel_min, cfg.accel_max, 0.0]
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
        ks = np.clip(np.round((s - pf.s[0]) / W.STATION_M).astype(int), 0, n - 1)
        a_cmd = IDM_ACCEL * (1 - (v / np.maximum(v_ref[ks], 0.5)) ** 4)
        gap = lines - (s + SC.EGO_FRONT_M)
        with np.errstate(invalid="ignore"):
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


def rollout(cfg: Config, m: R.RigModel, s0: torch.Tensor, init: torch.Tensor, u: torch.Tensor, trailer: bool, lag_m: torch.Tensor | None = None):
    """States [K, T, 4] after each step, speeds [K, T], applied accelerations [K, T] and front angles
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
    req = u[..., 1].clamp(-cfg.brake_max, cfg.accel_max)
    lag_m = lag_matrix(cfg, t_n, u.device) if lag_m is None else lag_m
    decay = (1 - lag) ** torch.arange(1, t_n + 1, device=u.device, dtype=u.dtype)
    acc = req @ lag_m.T + init[2] * decay
    big_s = torch.cumsum(acc * cfg.dt, 1)
    low = torch.clamp(torch.cummin(big_s, 1).values, max=0.0)
    speed = big_s + torch.maximum(init[1].clamp(min=0.0), -low)
    w = torch.tan(delta) / (m.wheelbase_m + m.wheelbase_per_rad2 * delta * delta)
    ds = speed * cfg.dt
    dyaw = w * ds
    yaw = s0[2] + torch.cumsum(dyaw, 1)
    mid = yaw - dyaw / 2
    x = s0[0] + torch.cumsum(torch.cos(mid) * ds, 1)
    y = s0[1] + torch.cumsum(torch.sin(mid) * ds, 1)
    if trailer:
        a_, b_ = m.hitch_offset_m / m.trailer_wheelbase_m, 1.0 / m.trailer_wheelbase_m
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
    """rollout() for a fixed sample count on CUDA, captured once per (model, trailer) as a CUDA graph:
    the step loop of the hitch is hundreds of small kernels. The last KEEP captures are kept."""
    KEEP = 4

    def __init__(self, cfg: Config, device):
        self.cfg, self.device = cfg, torch.device(device)
        self.graphs = {}
        self.lag_m = lag_matrix(cfg, cfg.horizon, self.device)

    def __call__(self, m: R.RigModel, s0, init, u, trailer):
        if self.device.type != "cuda":
            return rollout(self.cfg, m, s0, init, u, trailer, self.lag_m)
        key = (m, trailer, tuple(u.shape))
        if key not in self.graphs:
            if len(self.graphs) >= self.KEEP:
                self.graphs.pop(next(iter(self.graphs)))
            buf = (s0.clone(), init.clone(), u.clone())
            side = torch.cuda.Stream()
            side.wait_stream(torch.cuda.current_stream())
            with torch.cuda.stream(side):
                for _ in range(2):
                    rollout(self.cfg, m, *buf, trailer, self.lag_m)
            torch.cuda.current_stream().wait_stream(side)
            graph = torch.cuda.CUDAGraph()
            with torch.cuda.graph(graph):
                out = rollout(self.cfg, m, *buf, trailer, self.lag_m)
            self.graphs[key] = (buf, graph, out)
        (b_s0, b_init, b_u), graph, out = self.graphs[key]
        b_s0.copy_(s0)
        b_init.copy_(init)
        b_u.copy_(u)
        graph.replay()
        return out


# ---- Seed providers -------------------------------------------------------------------------------
@dataclass
class Proposal:
    """One candidate input sequence U [T, 2] (rate, acceleration request) of a provider, in a branch
    (index into the call's branch list; None: the engine assigns the lane branch nearest its end)."""
    u: np.ndarray
    branch: int | None


class SeedProvider:
    """A source of candidate sequences. provide() returns this call's proposals; an empty list gives the
    provider's samples to the others. min_share: the provider's least share of the samples."""
    label = "provider"
    weight = 1.0
    min_share = 0.0

    def provide(self, ctx) -> list:
        raise NotImplementedError


class NominalProvider(SeedProvider):
    """Every branch's last weighted mean, shifted to now (the previous solution)."""
    label = "nominal"

    def __init__(self, min_share=0.25):
        self.min_share = min_share

    def provide(self, ctx):
        out = []
        for i, b in enumerate(ctx["branches"]):
            prev = ctx["previous"].get((b.lateral, b.longitudinal))
            if prev is None or not 0 < ctx["now"] - prev[0] <= 1.0:
                continue
            shift = int(round((ctx["now"] - prev[0]) / ctx["cfg"].dt))
            out.append(Proposal(np.concatenate([prev[2][shift:], np.repeat(prev[2][-1:], shift, 0)]), i))
        return out


class GeometricProvider(SeedProvider):
    """The tracker seed of every branch (tracker_seed)."""
    label = "geometric"

    def __init__(self, min_share=0.25):
        self.min_share = min_share

    def provide(self, ctx):
        return [Proposal(u, i) for i, u in enumerate(ctx["seeds"])]


def allocate(k: int, providers, counts) -> list:
    """Samples per provider: shares by weight, at least each provider's min_share, none for a provider
    without proposals (counts[i] == 0); the integer split by largest remainder, the earlier provider first
    on ties."""
    live = [i for i, c in enumerate(counts) if c > 0]
    share = {i: 0.0 for i in range(len(providers))}
    fixed = {}
    while True:
        free = [i for i in live if i not in fixed]
        room = 1.0 - sum(fixed.values())
        wsum = sum(providers[i].weight for i in free)
        for i in free:
            share[i] = room * providers[i].weight / wsum if wsum > 0 else room / len(free)
        low = [i for i in free if share[i] < providers[i].min_share]
        if not low:
            break
        for i in low:
            fixed[i] = providers[i].min_share
            share[i] = providers[i].min_share
    if sum(share[i] for i in live) > 1.0 + 1e-9:
        total = sum(share[i] for i in live)
        share = {i: s / total for i, s in share.items()}
    raw = [k * share[i] for i in range(len(providers))]
    n = [int(math.floor(r + 1e-9)) for r in raw]
    order = sorted(live, key=lambda i: (-(raw[i] - n[i]), i))
    for i in order[:k - sum(n)]:
        n[i] += 1
    return n


def stitch(cfg: Config, plan, now, pose):
    """The last answer's state (x, y, yaw, front angle) at now in the ego frame of pose, when the answer is
    at most 1 s old and the truck within stitch_m and stitch_rad of it; else None. Starting there, the
    answer's first points lead the follower back onto the previous answer instead of restarting at the
    truck."""
    if plan is None:
        return None
    t_plan, p0, rows = plan
    f = (now - t_plan) / cfg.dt
    if not 0 < f <= min(len(rows) - 1, 1.0 / cfg.dt):
        return None
    i = min(int(f), len(rows) - 2)
    u = f - i
    x, y, d = (1 - u) * rows[i, [0, 1, 3]] + u * rows[i + 1, [0, 1, 3]]
    yaw = rows[i, 2] + u * math.remainder(rows[i + 1, 2] - rows[i, 2], 2 * math.pi)
    c0, s0 = math.cos(p0[2]), math.sin(p0[2])
    wx, wy = p0[0] + x * c0 - y * s0, p0[1] + x * s0 + y * c0
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = wx - pose[0], wy - pose[1]
    lx, ly = dx * c + dy * s, -dx * s + dy * c
    lyaw = math.remainder(p0[2] + yaw - pose[2], 2 * math.pi)
    if math.hypot(lx, ly) > cfg.stitch_m or abs(lyaw) > cfg.stitch_rad:
        return None
    return lx, ly, lyaw, float(d)


def choose(cfg: Config, best, kept, laterals, since_lateral_s) -> int:
    """The branch to answer with: the cheapest, unless the kept branch costs less than the cheapest plus
    max(hysteresis_abs, hysteresis_rel x its cost); a lateral switch within lateral_hold_s of the last
    one keeps the kept branch unless that one crosses a line (costs w_line or more)."""
    choice = int(np.argmin(best))
    if kept is None or kept == choice:
        return choice
    margin = max(cfg.hysteresis_abs, cfg.hysteresis_rel * abs(float(best[kept])))
    held = laterals[kept] != laterals[choice] and since_lateral_s < cfg.lateral_hold_s
    if best[choice] >= best[kept] - margin or (held and best[kept] < cfg.w_line):
        return kept
    return choice


@dataclass
class Branch:
    lateral: str
    longitudinal: str
    target: np.ndarray            # lateral target offset per station
    line: float | None            # front-bumper s the branch stops at
    side: int                     # -1 left, 0, 1 right (sim_city's lever)
    leaves_route: bool = False    # with no side wanted, keeping to this lateral misses the route (route_leaves)
    line_by: str = ""             # what set line: "stop:<line kind>", "yield", "near" or "lead"


def _close_gaps(on: np.ndarray, max_gap: int) -> np.ndarray:
    """on with every run of False of at most max_gap stations between two True stations set True."""
    k = np.arange(len(on))
    prev = np.maximum.accumulate(np.where(on, k, -1))
    nxt = np.minimum.accumulate(np.where(on, k, len(on))[::-1])[::-1]
    return on | ((prev >= 0) & (nxt < len(on)) & (nxt - prev - 1 <= max_gap))


def route_leaves(s: np.ndarray, own_on: np.ndarray, left_on: np.ndarray, right_on: np.ndarray, v0: float,
                 route_end: float = math.inf) -> dict:
    """Per lateral ("lane", "left", "right"): whether keeping to it misses the route when the planner wants no
    side. s: the stations' s; the flags: Stations.own_on, left_on, right_on; route_end: the given route line's
    s (PathFrame.length_given), past which the stations lie on its straight extension. A lane change takes
    L = max(50, 3 v0 + 20) m. A side lane misses when it is off the route over all of [10 m, L] while the own
    lane is on it somewhere there, or when its on-route run from the truck ends within 2 L (over and back) where the own lane carries the
    route on. The own lane misses when its on-route run from the truck ends within 2 L where a side lane
    carries the route on. Runs go on over gaps of up to ROUTE_GAP_STATIONS stations; an end within
    ROUTE_DATA_MARGIN_M of the last station with lane data on the route, or past route_end, does not count."""
    change = max(50.0, 3.0 * v0 + 20.0)
    span = (s >= 10.0) & (s <= change)
    on = {"lane": _close_gaps(own_on, ROUTE_GAP_STATIONS), "left": _close_gaps(left_on, ROUTE_GAP_STATIONS),
          "right": _close_gaps(right_on, ROUTE_GAP_STATIONS)}
    seen = np.flatnonzero(on["lane"] | on["left"] | on["right"])
    reach = min(2.0 * change, float(s[seen[-1]]) - ROUTE_DATA_MARGIN_M, route_end) if len(seen) else -math.inf
    k0 = int(np.argmin(np.abs(s)))

    def end(a):
        """The station where a's run from the truck ends, when it ends within reach."""
        if not a[k0]:
            return None
        off = np.flatnonzero(~a[k0:])
        k = k0 + int(off[0]) if len(off) else None
        return k if k is not None and s[k] <= reach else None

    out = {}
    k = end(on["lane"])
    out["lane"] = k is not None and bool(on["left"][k] or on["right"][k])
    for name, raw in (("left", left_on), ("right", right_on)):
        k = end(on[name])
        out[name] = bool(own_on[span].any() and not raw[span].any()) or (k is not None and bool(on["lane"][k]))
    return out


def wanted_side(scene, seen=None) -> tuple:
    """The planner's wanted side (teacher.want_side) when the planner has a lane there: a scene lane with rel
    equal to it (its lane files beside the followed one), or one seen for the same want less than
    LANE_GONE_HOLD_S of scene time ago; else 0, the route as with no side wanted. seen: the last call's
    (side, scene time that side's lane was last there), or None. Returns (side, seen for the next call)."""
    want = int((scene.get("teacher") or {}).get("want_side", 0))
    if not want:
        return 0, None
    t = float(scene.get("t", 0.0))
    if any(l.get("rel") == want for l in scene.get("lanes") or []):
        return want, (want, t)
    if seen is not None and seen[0] == want and 0.0 <= t - seen[1] < LANE_GONE_HOLD_S:
        return want, seen
    return 0, seen if seen is not None and seen[0] == want else None


def change_under_way(scene, side) -> bool:
    """The planner's lane change to side has started (ego.lane_change: its state machine in execute, the
    executor moving over); before, it signals and waits for its signal time and gap."""
    lc = (scene.get("ego") or {}).get("lane_change") or {}
    return lc.get("state") == "execute" and int(lc.get("side", 0)) == side


def route_misses(scene, branches, want=None) -> np.ndarray:
    """Per branch: whether it misses the route. With a wanted side (want; wanted_side without it) whose lane
    change is under way (change_under_way), every branch but that side's; while that change has not started,
    every branch off the lane (the lane is kept while the change signals and waits); with no side wanted, the
    branches onto lanes off the route (Branch.leaves_route)."""
    want = wanted_side(scene)[0] if want is None else want
    side = np.array([b.side for b in branches])
    if want and change_under_way(scene, want):
        return side != want
    if want:
        return side != 0
    return np.array([b.leaves_route for b in branches])


def answer_lever(scene, side, want=None) -> int:
    """The answer's lever: the chosen branch's side, or on the lane the wanted side (want; wanted_side without
    it), so that the lane change it waits for is asked (its signal, then the executor's start)."""
    return side if side else (wanted_side(scene)[0] if want is None else want)


def side_allowed(cfg: Config, scene, side, want) -> bool:
    """Whether a side branch to side is considered: with side_on_request, only to the wanted side (want) once its
    lane change executes (change_under_way); a lane change the planner has not asked for, or one still signalling
    or waiting for its gap, has none."""
    return not cfg.side_on_request or (side == want and change_under_way(scene, side))


def keeps_lane(scene, pf, st, owner, same, in_lane, s_oh, d_oh, half_lane, horizon_s):
    """A same-way object outside the truck's lane now (in_lane [H, T] at frame 0) keeps its lane: its hypotheses
    entering the truck's lane are not where it goes unless something supports one, its past offset rate
    (road.lateral_rate) carrying it into the lane within horizon_s, or its side's lane ending outside a junction
    where it enters (the stations cover it, no lane centre on that side). Returns (keep [H], held): unsupported
    entering hypotheses are left out where another of the object stays out, else the first is held in its lane
    (held: those hypothesis indices, for road.lane_keeping) and the others left out."""
    keep = np.ones(len(owner), dtype=bool)
    held = []
    rows = [o for o in scene.get("objects") or [] if len(o) >= 8]
    for o in np.unique(owner):
        hs = np.flatnonzero(owner == o)
        if not same[hs].all() or in_lane[hs, 0].any():
            continue
        enters = in_lane[hs].any(1)
        if not enters.any():
            continue
        d0 = float(d_oh[hs[0], 0])
        if abs(d0 + W.lateral_rate(scene, rows[int(o)], pf) * horizon_s) < half_lane:
            continue
        side = st.left if d0 > 0 else st.right
        ends = False
        for h in hs[enters]:
            k = int(np.clip(round((float(s_oh[h, int(in_lane[h].argmax())]) - pf.s[0]) / W.STATION_M), 0, len(pf.s) - 1))
            ends |= bool(st.covered[k] and not st.junction[k] and not np.isfinite(side[k]))
        if ends:
            continue
        keep[hs[enters]] = False
        if enters.all():
            keep[hs[0]] = True
            held.append(int(hs[0]))
    return keep, held


def near_window(cen, times, point, radius):
    """Per hypothesis (centres [H, T, 2] at times [T]) the first and last time it is within radius of point
    ([H] each, inf where it never is). Past the last time each goes on straight at its last heading and speed (as
    traj/scorer._along goes on past a lane's end), so a hypothesis that is still near at the last time, or only
    comes near after it, gets the times it would have there."""
    times = np.asarray(times, dtype=np.float64)
    h_n = len(cen)
    t_in, t_out = np.full(h_n, math.inf), np.full(h_n, math.inf)
    if not h_n:
        return t_in, t_out
    near = np.hypot(cen[..., 0] - point[0], cen[..., 1] - point[1]) <= radius
    seen = near.any(1)
    first = near.argmax(1)
    last = len(times) - 1 - near[:, ::-1].argmax(1)
    t_in[seen], t_out[seen] = times[first[seen]], times[last[seen]]
    if len(times) < 2:
        return t_in, t_out
    step = cen[:, -1] - cen[:, -2]
    speed = np.hypot(step[:, 0], step[:, 1]) / (times[-1] - times[-2])
    moving = speed > 1e-9
    way = np.where(moving[:, None], step / np.maximum(np.hypot(step[:, 0], step[:, 1]), 1e-12)[:, None], 0.0)
    rel = np.asarray(point, dtype=np.float64)[None, :] - cen[:, -1]
    along = (rel * way).sum(1)
    across2 = (rel ** 2).sum(1) - along ** 2
    half = np.sqrt(np.maximum(radius ** 2 - across2, 0.0))
    ext = moving & (across2 <= radius ** 2) & (along + half > 0)
    later = ext & ~seen
    t_in[later] = times[-1] + np.maximum(along - half, 0.0)[later] / speed[later]
    on = ext & (later | near[:, -1])
    t_out[on] = times[-1] + (along + half)[on] / speed[on]
    return t_in, t_out


def arrival(s, v_ref, s0, v0, accel, dist) -> np.ndarray:
    """Times (s from now) at which the drive axle, at s0 with speed v0 on stations s [N], has gone dist [n]: at the
    reference speed v_ref [N], reached from v0 at most accel up; inf where v_ref stops it first."""
    dist = np.asarray(dist, dtype=np.float64)
    ahead = s >= s0
    ss = s[ahead] - s0
    if len(ss) < 2:
        return np.where(dist <= 0, 0.0, dist / max(v0, 1e-9))
    v = np.minimum(v_ref[ahead], np.sqrt(max(v0, 0.0) ** 2 + 2 * accel * ss))
    vm = 0.5 * (v[1:] + v[:-1])
    t = np.concatenate([[0.0], np.cumsum(np.where(vm > 0, np.diff(ss) / np.maximum(vm, 1e-9), np.inf))])
    k = np.clip(np.searchsorted(ss, dist), 0, len(ss) - 1)
    beyond = np.maximum(dist - ss[-1], 0.0) / max(float(v[-1]), 1e-9)
    return np.where(dist <= 0, 0.0, t[k] + beyond)


def moving_side(scene, want, d_ego, width0) -> int:
    """The side of the planner's lane change whose target lane joins the route lane (lane_edges): want once its
    change executes (change_under_way), else 0. Also 0 when the truck's drive axle (offset d_ego, left +) lies past
    the route lane (width width0) on the side away from want: drive_speed has moved the route line onto the target
    lane, and the lane beside it on the want side is no target."""
    if not want or not change_under_way(scene, want):
        return 0
    return 0 if d_ego * want > width0 / 2 else want


def lane_edges(st, want_moving):
    """Per station the route lane's edges (right [N], left [N], offsets left +; Stations.width about the route
    line), the edge on the side of the lane change under way (want_moving: -1 left, 1 right, 0 none) moved out to
    its lane's (Stations.left, right) where there is one."""
    right, left = -st.width / 2, st.width / 2
    if want_moving == -1:
        left = np.where(np.isfinite(st.left), np.maximum(left, st.left + st.width / 2), left)
    elif want_moving == 1:
        right = np.where(np.isfinite(st.right), np.minimum(right, st.right - st.width / 2), right)
    return right, left


def detour_band(st, zone, want_moving, half):
    """Per station the lateral range (lo [N], hi [N]) a detour line may take so that the body (half width
    half) stays within lane_edges; unbounded at stations in a low-speed zone (zone [N])."""
    right, left = lane_edges(st, want_moving)
    return np.where(zone, -math.inf, right + half), np.where(zone, math.inf, left - half)


def body_band(st, zone, want_moving):
    """Per station the lateral range (right [N], left [N]) the body keeps to: lane_edges, unbounded at stations in a
    low-speed zone (zone [N]) or a junction (Stations.junction), where the corridor's edges alone bound it."""
    right, left = lane_edges(st, want_moving)
    free = zone | st.junction
    return np.where(free, -math.inf, right), np.where(free, math.inf, left)


def boxes_overlap(boxes, cen, yaw, half) -> torch.Tensor:
    """[C, J] whether any of the boxes (centre [C, J, 2], heading [C, J], half length, half width) overlaps any of the
    boxes cen [H, J, 2], yaw [H, J], half [H, 2] (half length, half width) at the same step j: no separating axis
    among the four box sides."""
    cb, sb = torch.cos(yaw).T[None], torch.sin(yaw).T[None]             # [1, J, H]
    hlb, hwb = half[:, 0], half[:, 1]
    out = None
    for centre, heading, hla, hwa in boxes:
        d = cen.permute(1, 0, 2)[None] - centre[:, :, None]            # [C, J, H, 2]
        dx, dy = d[..., 0], d[..., 1]
        ca, sa = torch.cos(heading)[..., None], torch.sin(heading)[..., None]
        cp = (ca * cb + sa * sb).abs()                                  # |cos| and |sin| of the heading difference
        sp = (ca * sb - sa * cb).abs()
        apart = ((dx * ca + dy * sa).abs() > hla + hlb * cp + hwb * sp) \
            | ((dy * ca - dx * sa).abs() > hwa + hlb * sp + hwb * cp) \
            | ((dx * cb + dy * sb).abs() > hlb + hla * cp + hwa * sp) \
            | ((dy * cb - dx * sb).abs() > hwb + hla * sp + hwa * cp)
        hit = (~apart).any(-1)
        out = hit if out is None else out | hit
    return out


class SectionClock:
    """Section times of one solve on the wall clock: a section ends when the CPU has issued its work and
    the device has run it. On CUDA each mark records an event; after the answer's transfer (anchor, then
    synced) every event has run, and a mark's device end is the transfer's return minus the device time
    from the mark to the anchor. No synchronization is added. sync=True synchronizes at every mark
    instead (the reference the event split is checked against). <name>_cpu: the CPU's time from the
    last mark to this one (its own work, and any wait inside the section for the device)."""

    def __init__(self, device, sync=False):
        self.cuda = device.type == "cuda"
        self.sync = sync and self.cuda
        self.t0 = time.perf_counter()
        self.marks = []
        self.anchor_ev = self.t_sync = None

    def _event(self):
        if not self.cuda or self.sync:
            return None
        ev = torch.cuda.Event(enable_timing=True)
        ev.record()
        return ev

    def mark(self, name):
        if self.sync:
            torch.cuda.synchronize()
        self.marks.append((name, time.perf_counter(), self._event()))

    def anchor(self):
        self.anchor_ev = self._event()

    def synced(self):
        self.t_sync = time.perf_counter()

    def ms(self, last="post"):
        t_end = time.perf_counter()
        out, prev, prev_t = {}, self.t0, self.t0
        for name, t, ev in self.marks:
            end = t
            if ev is not None and self.anchor_ev is not None:
                end = max(end, self.t_sync - ev.elapsed_time(self.anchor_ev) / 1e3)
            end = max(end, prev)
            out[name] = (end - prev) * 1e3
            out[name + "_cpu"] = (t - prev_t) * 1e3
            prev, prev_t = end, t
        out[last] = (t_end - prev) * 1e3
        out["total"] = (t_end - self.t0) * 1e3
        return out


@dataclass
class Memory:
    branch: tuple | None = None   # (lateral, longitudinal)
    probe_world: np.ndarray | None = None
    since_t: float = -1e9
    want_seen: tuple | None = None   # wanted_side's (side, scene time its lane was last there)
    means: dict = field(default_factory=dict)   # (lateral, longitudinal) -> (time, world pose at the time, U [T, 2] cpu)
    plan: tuple | None = None     # the last answer: (time, world pose at the time, [T + 1, 4] x, y, yaw, front angle from t = 0)
    request: tuple | None = None  # the last answer's acceleration requests: (time, [T])
    lanes: dict = field(default_factory=dict)   # road.lane_keep's memory: object id -> its lane in the last scene


class RoadMppi:
    def __init__(self, cfg: Config | None = None, device="cpu", seed=0, model: R.RigModel | None = None, providers=None, graph=True):
        self.cfg = cfg or Config()
        self.device = torch.device(device)
        self.gen = torch.Generator(device=self.device).manual_seed(seed)
        self.m = model or R.RigModel(front_per_unit=WHEEL_PER_APPLIED)
        self.mem = Memory()
        self.last = {}
        self.providers = [NominalProvider(), GeometricProvider()] if providers is None else list(providers)
        self.roll = GraphedRollout(self.cfg, self.device) if graph else (lambda m, s0, init, u, tr: rollout(self.cfg, m, s0, init, u, tr))
        self.fused = FU.Fused(self.device) if self.cfg.compiled and self.device.type == "cuda" else None
        lib = NV.load() if self.cfg.native else None
        self.native = NV.Native(lib) if lib is not None else None
        self.raster_buf = W.raster_buffers(self.device, self.cfg.horizon + 1)
        self.sync_sections = False

    def warm(self):
        """Solves warm_scenes() so that the first real scene finds every compiled and captured graph ready;
        the random state, the rig model and the memory are restored afterwards, so later answers are the
        same as without it. Returns the seconds it took."""
        t0 = time.perf_counter()
        gen, model = self.gen.get_state(), self.m
        for scene in warm_scenes():
            self.solve(scene)
        self.gen.set_state(gen)
        self.m, self.mem, self.last = model, Memory(), {}
        return time.perf_counter() - t0

    def sample_bases(self, br, ctx, kept):
        """The samples' mean sequences [K, T, 2], branches [K] and noise-free flags [K]: the providers'
        proposals, each provider's samples (allocate) split evenly over its proposals, the first sample
        of each proposal without noise, and per branch with ctx["seeds"] one full brake (self.last_brake [K]).
        A proposal without a branch joins the kept branch (else the first)."""
        k = self.cfg.samples
        props = [p.provide(ctx) for p in self.providers]
        counts = allocate(k, self.providers, [len(p) for p in props])
        base, bo, fresh, source, rows = [], [], [], [], []
        for prov, plist, n in zip(self.providers, props, counts):
            if not n:
                continue
            split = [len(a) for a in np.array_split(np.arange(n), len(plist))]
            for prop, c in zip(plist, split):
                if not c:
                    continue
                base += [len(rows)] * c
                rows.append(np.asarray(prop.u, dtype=np.float32))
                b = prop.branch if prop.branch is not None else (kept if kept is not None else 0)
                bo += [b] * c
                fresh += [True] + [False] * (c - 1)
                source += [prov.label] * c
        # Each branch's last noisy sample about its seed (else any) becomes its full brake with the seed's steering: the
        # plan with the most braking is always among the samples.
        bo_np, fresh_np, geo = np.array(bo), np.array(fresh), np.array(source) == GeometricProvider.label
        brake = np.zeros(len(bo), dtype=bool)
        for i, seed in enumerate(ctx.get("seeds") if ctx.get("seeds") is not None else []):
            noisy = np.flatnonzero((bo_np == i) & ~fresh_np & geo)
            noisy = noisy if len(noisy) else np.flatnonzero((bo_np == i) & ~fresh_np)
            if len(noisy):
                j = int(noisy[-1])
                rows.append(np.column_stack((seed[:, 0], np.full(len(seed), -self.cfg.brake_max))).astype(np.float32))
                base[j], fresh[j], source[j], brake[j] = len(rows) - 1, True, "brake", True
        self.last_brake = brake
        self.last_alloc = {p.label: n for p, n in zip(self.providers, counts)}
        self.last_source = source
        self.last_proposal = np.array(base, dtype=np.int64)
        table = W.to_device(np.stack(rows), self.device)
        return table[W.to_device(np.array(base, dtype=np.int64), self.device)], np.array(bo), np.array(fresh)

    # ---- the world -------------------------------------------------------------------------------
    def world(self, scene, ahead_m=None):
        cfg = self.cfg
        ego = scene.get("ego") or {}
        v0 = float(ego.get("v", 0.0))
        horizon_s = cfg.horizon * cfg.dt
        reach = max(60.0, v0 * horizon_s + 40.0) if ahead_m is None else ahead_m
        pf = W.PathFrame.build(scene.get("route") or [], reach, self.device, compiled=self.fused is not None, native=self.native)
        times = np.arange(0, cfg.horizon + 1) * cfg.dt
        keep, matched = W.lane_keep(scene, self.mem.lanes), []
        if self.native is not None:
            lane_xy, (cen, yaw, half, owner, speed) = self.native.prepare(scene, times, keep, matched)
            lane_pts = [lane_xy]
        else:
            chunks = W.lane_chunks(scene)
            lanes_dense = W.lane_points(scene)
            cen, yaw, half, owner, speed = W.predict_objects(scene, times, chunks, keep, matched)
            lane_pts = [p for p, _ in lanes_dense[1]]
        self.mem.lanes = W.lane_memory(scene, matched)
        cen, yaw = W.follow_unmatched(scene, times, cen, yaw, owner, pf)
        tr = ego.get("trailer") or {}
        trailer = float(tr.get("l2_m") or 0) > 0
        dev = self.device
        cover = self._cover(trailer)
        body = self._body_now(cover, trailer, float(ego.get("hitch", 0.0)))
        # One lookup and one transfer: the drive axle, the kept branch's probe, the body's circles now, every
        # hypothesis point, the lane points.
        probe = self._probe_local(scene)
        b0 = 1 + len(probe)
        o0, n_o = b0 + len(body), cen.shape[0] * cen.shape[1] if len(cen) else 0
        q = pf.lookup(W.to_device(np.concatenate([np.zeros((1, 2)), probe, body, cen.reshape(-1, 2), *lane_pts]), dev, np.float32))
        n_p = len(q[0])
        host = torch.cat((torch.stack(q).reshape(-1), torch.atan2(q[3][o0:o0 + n_o], q[2][o0:o0 + n_o]))).cpu().numpy()
        hq = host[:4 * n_p].reshape(4, n_p)
        s_ego, d_ego = float(hq[0, 0]), float(hq[1, 0])
        probe_sd = (float(hq[0, 1]), float(hq[1, 1])) if len(probe) else None
        if self.native is not None:
            st = self.native.stations(pf, scene, hq[:, o0 + n_o:])
        else:
            st = W.Stations.build(pf, scene, chunks, lanes_dense, hq[:, o0 + n_o:])
        v_base = W.curves_past(st.v_ref, pf.s, scene)
        v_limited = W.limit_ahead(v_base, pf.s, scene)
        v_final = W.junction_ahead(v_limited, pf.s, scene)
        st.v_ref, a_floor = W.decel_floor(v_final, pf.s, s_ego, v0, scene, cfg.stop_decel)
        same = np.zeros(len(cen), dtype=bool)
        follower = np.zeros(len(cen), dtype=bool)
        s_o = d_o = None
        s_front0 = s_ego + SC.EGO_FRONT_M
        if len(cen):
            s_o = q[0][o0:o0 + n_o].reshape(len(cen), -1)
            d_o = q[1][o0:o0 + n_o].reshape(len(cen), -1)
            s_oh = hq[0, o0:o0 + n_o].reshape(len(cen), -1)
            d_oh = hq[1, o0:o0 + n_o].reshape(len(cen), -1)
            ph = host[4 * n_p:].reshape(len(cen), -1)
            way = np.cos(yaw - ph) > math.cos(W.SAME_HEADING_RAD)
            same = way[:, 0] & (np.abs(d_oh[:, 0]) < W.SAME_OFFSET_M)
            half_lane = 0.5 * float(st.width[int(np.clip(round((s_ego - pf.s[0]) / W.STATION_M), 0, len(pf.s) - 1))])
            in_lane = np.abs(d_oh) < half_lane
            keep, held = keeps_lane(scene, pf, st, owner, same, in_lane, s_oh, d_oh, half_lane, horizon_s)
            if held:
                objs = [o for o in scene.get("objects") or [] if len(o) >= 8]
                cen, yaw, s_oh, d_oh, ph, in_lane = cen.copy(), yaw.copy(), s_oh.copy(), d_oh.copy(), ph.copy(), in_lane.copy()
                for h in held:
                    r = objs[int(owner[h])]
                    cen[h], yaw[h], s_oh[h], d_oh[h] = W.lane_keeping(pf, float(s_oh[h, 0]), float(d_oh[h, 0]), W.lateral_rate(scene, r, pf),
                                                                       SC.travel(float(r[3]), float(r[6]), times), times)
                    ph[h] = yaw[h]
                    in_lane[h] = np.abs(d_oh[h]) < half_lane
                idx = torch.as_tensor(held, device=s_o.device)
                s_o, d_o = s_o.clone(), d_o.clone()
                s_o[idx] = torch.as_tensor(s_oh[held], dtype=s_o.dtype, device=s_o.device)
                d_o[idx] = torch.as_tensor(d_oh[held], dtype=d_o.dtype, device=d_o.device)
                way = np.cos(yaw - ph) > math.cos(W.SAME_HEADING_RAD)
            if not keep.all():
                sel = torch.as_tensor(np.flatnonzero(keep), device=s_o.device)
                s_o, d_o = s_o[sel], d_o[sel]
                cen, yaw, half, owner, speed = cen[keep], yaw[keep], half[keep], owner[keep], speed[keep]
                s_oh, d_oh, ph, way, same, in_lane = s_oh[keep], d_oh[keep], ph[keep], way[keep], same[keep], in_lane[keep]
            # Same-way objects behind the truck in its lane, and those entering its lane behind it, brake for
            # it: no occupancy and no headway. One in the next lane behind the axle keeps its occupancy: it
            # can be beside the tractor when a lane change moves over.
            first = in_lane.argmax(1)
            rows = np.arange(len(cen))
            enters_behind = in_lane.any(1) & (s_oh[rows, first] < s_ego) & way[rows, first]
            follower = (same & in_lane[:, 0] & (s_oh[:, 0] < s_ego)) | enters_behind
        lead = ~follower
        raster = W.build_raster(cen[lead], yaw[lead], half[lead], ~same[lead], cfg.dt, float(cover["radius"].max()), dev,
                               buffers=self.raster_buf)
        lines = W.stop_lines(scene, s_front0, pf.length_given, reach)
        return {"pf": pf, "st": st, "raster": raster, "same": same, "cen": cen, "s_o": s_o, "d_o": d_o, "half": half, "obj_v": speed,
                "owner": owner, "yaw": yaw, "lines": lines, "trailer": trailer, "cover": cover, "times": times, "s_front0": s_front0, "v0": v0,
                "follower": follower, "s_ego": s_ego, "d_ego": d_ego, "scene": scene, "probe_sd": probe_sd,
                "body_sd": hq[:2, b0:o0], "near": NR.decode(scene.get("near")), "v_steps": (v_base, v_limited, v_final), "a_floor": a_floor}

    def _cover(self, trailer):
        m, cfg = self.m, self.cfg
        def axis(ahead, behind, hw, n):
            half_seg = (ahead + behind) / (2 * n)
            return [-behind + (2 * i + 1) * half_seg for i in range(n)], math.hypot(half_seg, hw), hw
        to, tr_, thw = axis(SC.EGO_FRONT_M, SC.EGO_REAR_M, SC.EGO_WIDTH_M / 2, cfg.tractor_circles)
        offs = [("t", o) for o in to]
        radii = [tr_] * len(to)
        hws = [thw] * len(to)
        if trailer:
            lo, lr, lhw = axis(SC.TRAILER_FRONT_M, self.trailer_length - SC.TRAILER_FRONT_M, SC.TRAILER_WIDTH_M / 2, cfg.trailer_circles)
            offs += [("k", o) for o in lo]
            radii += [lr] * len(lo)
            hws += [lhw] * len(lo)
        dev = self.device
        host = {"tractor": np.array([o for k, o in offs if k == "t"]), "trailer": np.array([o for k, o in offs if k == "k"]),
                "half_width": np.array(hws)}
        return {"tractor": W.to_device(host["tractor"], dev, np.float32), "trailer": W.to_device(host["trailer"], dev, np.float32),
                "radius": np.array(radii), "half_width": W.to_device(hws, dev, np.float32), "host": host}

    def _body_now(self, cover, trailer, hitch):
        """The circles' centres [n, 2] of the truck now (the drive axle at the origin heading 0, the trailer at hitch
        angle hitch), in the order of the costs' circles."""
        h = cover["host"]
        pts = [np.column_stack((h["tractor"], np.zeros(len(h["tractor"]))))]
        if trailer:
            ty = -hitch
            kx = -self.m.hitch_offset_m
            pts.append(np.column_stack((kx + h["trailer"] * math.cos(ty), h["trailer"] * math.sin(ty))))
        return np.concatenate(pts)

    def band(self, w):
        """The body's band (body_band about the route lane, and the target lane of moving_side) with side_on_request:
        w["hard"] [N], the stations where it holds, and the corridor's edges narrowed to it there. Each side is
        widened by as much as the body now lies past it (the truck off-centre, or in the lane drive_speed leaves once
        it moved the route line onto the target), so that the start never leaves it. A sample whose body leaves it
        is excluded (solve)."""
        st, pf, scene = w["st"], w["pf"], w["scene"]
        n = len(pf.s)
        w["band_widened"] = (0.0, 0.0)
        if not self.cfg.side_on_request:
            w["hard"] = np.zeros(n, dtype=bool)
            return
        k0 = int(np.clip(round((0.0 - pf.s[0]) / W.STATION_M), 0, n - 1))
        want = w["want"] if "want" in w else wanted_side(scene)[0]
        side = moving_side(scene, want, w["d_ego"], float(st.width[k0]))
        right, left = body_band(st, W.zone_stations(pf.s, scene, w["s_front0"]), side)
        s_b, d_b = w["body_sd"]
        k = np.clip(np.round((s_b - pf.s[0]) / W.STATION_M).astype(int), 0, n - 1)
        hw = w["cover"]["host"]["half_width"]
        past_l = float(np.max(np.maximum(d_b + hw - left[k], 0.0), initial=0.0))
        past_r = float(np.max(np.maximum(right[k] - (d_b - hw), 0.0), initial=0.0))
        hard = np.isfinite(left)
        left, right = left + past_l, right - past_r
        w["st"] = dataclasses.replace(st, edge_left=np.where(hard, left, st.edge_left), edge_right=np.where(hard, right, st.edge_right))
        w["hard"] = hard
        w["band_widened"] = (past_r, past_l)

    def steer_sigma(self, w, v0):
        """The steering rate noise of this call: cfg.sigma_rate, lowered where the band holds so that the spread it gives
        the axle's lateral offset at the horizon's end is no wider than the band's room beside the body. That spread is
        linear in the noise: a rate impulse at step j (after the steering delay) moves the offset at step T by
        v0^2 / wheelbase x dt^3 x n (n + 1) / 2 with n = T - j, so its standard deviation is
        sigma x v0^2 / wheelbase x dt^3 x sqrt(sum over n of (n (n + 1) / 2)^2). The room is the narrowest
        (left - right) / 2 less the body's widest half width over the band's stations within v0 x horizon."""
        cfg = self.cfg
        hard, st, pf = w["hard"], w["st"], w["pf"]
        reach = hard & (pf.s >= w["s_ego"]) & (pf.s <= w["s_ego"] + max(v0, 0.0) * cfg.horizon * cfg.dt)
        if v0 <= 0.0 or not reach.any():
            return cfg.sigma_rate
        half = float(np.max(w["cover"]["host"]["half_width"]))
        room = max(float(np.min((st.edge_left[reach] - st.edge_right[reach]) / 2)) - half, 0.0)
        n = np.arange(1, cfg.horizon - int(round(cfg.steer_delay_s / cfg.dt)) + 1, dtype=np.float64)
        per_sigma = v0 ** 2 / self.m.wheelbase_m * cfg.dt ** 3 * math.sqrt(float(np.sum((n * (n + 1) / 2) ** 2)))
        return min(cfg.sigma_rate, room / per_sigma)

    # ---- branches --------------------------------------------------------------------------------
    def branches(self, scene, w):
        pf, st = w["pf"], w["st"]
        ego = scene.get("ego") or {}
        v0 = float(ego.get("v", 0.0))
        s_lo, s_hi = 10.0, max(50.0, 3.0 * v0 + 20.0)
        span = (pf.s >= s_lo) & (pf.s <= s_hi)
        leaves = route_leaves(pf.s, st.own_on, st.left_on, st.right_on, v0, pf.length_given)
        lat = {"lane": (np.zeros(len(pf.s)), 0, leaves["lane"])}
        want = w["want"] if "want" in w else wanted_side(scene)[0]
        for name, arr, side in (("left", st.left, -1), ("right", st.right, 1)):
            if not side_allowed(self.cfg, scene, side, want):
                continue
            if span.any() and np.isfinite(arr[span]).all():
                tgt = np.where(np.isfinite(arr), arr, 0.0)
                lat[name] = (tgt, side, leaves[name])
        horizon_s = self.cfg.horizon * self.cfg.dt
        lines = [ln for ln in w["lines"] if ln.s > w["s_front0"] - 2.0
                 and (ln.stopped_for or any(start < horizon_s for start, _, _ in ln.windows))]
        first = min(lines, key=lambda ln: ln.s, default=None)
        stop_line = None if first is None else first.s
        if stop_line is not None:
            stop_line = max(stop_line - self.cfg.stop_margin_m, w["s_front0"])
        yield_line, w["yield_by"] = self.yield_line(scene, w)
        lon = {"go": None}
        if yield_line is not None and (stop_line is None or yield_line < stop_line - 2.0):
            lon["yield"] = yield_line
        if stop_line is not None:
            lon["stop"] = stop_line
        line_by = {"go": "", "yield": "yield", "stop": "" if first is None else "stop:" + first.kind}
        br = [Branch(a, b, lat[a][0], lon[b], lat[a][1], lat[a][2], line_by[b]) for a in LATERAL if a in lat for b in LONGITUDINAL if b in lon]
        self.lead_stop(w, br)
        return br

    def lead_stop(self, w, br):
        """Per lateral, the nearest standing lead (a same-way hypothesis ahead of the front, not a follower, slower than
        lead_stopped_mps now, or braking with its measured deceleration to below it within the horizon, where its
        hypothesis then stands) whose half width and the truck's reach within 0.4 m of the lateral target at its station (as
        the headway cost's beside): the lateral's stop branch stops its front lead_gap_m behind the lead's rear
        (_stop_before). Without it the go branch's reference speed runs into the lead's headway cost and the samples
        start late from standstill."""
        if w["s_o"] is None or not w["same"].any():
            return
        pf, cfg = w["pf"], self.cfg
        objs = [o for o in w["scene"].get("objects") or [] if len(o) >= 8]
        v = np.asarray(w["obj_v"], dtype=np.float64)
        a = np.array([float(objs[int(i)][6]) for i in w["owner"]], dtype=np.float64)
        now = v < cfg.lead_stopped_mps
        braking = (a < 0) & (v + a * cfg.horizon * cfg.dt < cfg.lead_stopped_mps)
        lead = w["same"] & ~w["follower"] & (now | braking)
        if not lead.any():
            return
        s_all, d_all = (torch.as_tensor(x).cpu().numpy() for x in (w["s_o"], w["d_o"]))
        col = np.where(now, 0, s_all.shape[1] - 1)
        s0, d0 = s_all[np.arange(len(col)), col], d_all[np.arange(len(col)), col]
        lead &= s_all[:, 0] > w["s_front0"]
        s0, d0, half = s0[lead], d0[lead], np.asarray(w["half"])[lead]
        k = np.clip(np.round((s0 - pf.s[0]) / W.STATION_M).astype(int), 0, len(pf.s) - 1)
        for name in dict.fromkeys(b.lateral for b in br):
            tgt = next(b.target for b in br if b.lateral == name)
            on = np.abs(d0 - tgt[k]) < SC.EGO_WIDTH_M / 2 + half[:, 1] + 0.4
            if on.any():
                rear = float((s0 - half[:, 0])[on].min())
                self._stop_before(br, name, max(rear - cfg.lead_gap_m, w["s_front0"]), "lead")

    def yield_line(self, scene, w):
        """The yield branch's line (front-bumper s) and the id of the object it yields to, or (None, None). Per
        junction conflict point ahead (its distance d from the drive axle, more than 2 m past the front) and crossing
        hypothesis: their time within YIELD_NEAR_M of the point [t_in, t_out] (near_window, past the horizon too) against the truck's, from its front
        YIELD_NEAR_M before the point to its rear YIELD_NEAR_M past it at the stations' reference speed (arrival
        with cfg.ramp_accel); they meet within the C9 margin (road.conflict_margin at t_in) unless the object's
        flow is below the truck's priority and it can stop for the truck at WAIT_MAX_DECEL or less (its speed over
        2 t_in), or it moves and could stop at FIRST_YIELD_DECEL with the truck there LAUNCH_DELAY_S before
        (st_plan.hpp's first_by). An equal priority is theirs. The line: YIELD_SHORT_M before the nearest such point."""
        cross = ~w["same"] & ~w["follower"]
        if not len(w["cen"]) or not cross.any():
            return None, None
        rows = [o for o in scene.get("objects") or [] if len(o) >= 8]
        cen, owner, speed = w["cen"][cross], w["owner"][cross], w["obj_v"][cross]
        times, st, pf = w["times"], w["st"], w["pf"]
        best = None
        for j in scene.get("junctions") or []:
            for c in j.get("conflicts") or []:
                d = float(c[0])
                if d - SC.EGO_FRONT_M <= 2.0:
                    continue
                t_ins, t_outs = near_window(cen, times, (float(c[1]), float(c[2])), YIELD_NEAR_M)
                reach = np.flatnonzero(np.isfinite(t_ins))
                if not len(reach):
                    continue
                rear = self.m.hitch_offset_m + self.trailer_length - SC.TRAILER_FRONT_M if w["trailer"] else SC.EGO_REAR_M
                ego_in, ego_out = arrival(pf.s, st.v_ref, w["s_ego"], w["v0"], self.cfg.ramp_accel,
                                          [d - SC.EGO_FRONT_M - YIELD_NEAR_M, d + YIELD_NEAR_M + rear])
                ours = len(c) > 4 and int(c[3]) > int(c[4])
                for h in reach:
                    t_in, t_out = float(t_ins[h]), float(t_outs[h])
                    margin = float(W.conflict_margin(t_in))
                    if ego_in > t_out + margin or ego_out < t_in - margin:
                        continue
                    row, v = rows[int(owner[h])], float(speed[h])
                    if ours and t_in > 0 and v / (2 * t_in) <= WAIT_MAX_DECEL:
                        continue
                    if v > MOVING_MPS and float(row[6]) <= MOVING_ACCEL and ego_in <= t_in - margin - v / (2 * FIRST_YIELD_DECEL) - LAUNCH_DELAY_S:
                        continue
                    s = max(w["s_front0"] - SC.EGO_FRONT_M + d - YIELD_SHORT_M, w["s_front0"])
                    if best is None or s < best[0]:
                        best = (s, int(row[8]))
        return best if best is not None else (None, None)

    def near_grid(self, w, br):
        """The near grid's field on the device (w["near_field"], w["near_meta"]; in the compiled path's fixed
        buffer when the grid fits it) and the detour of every lateral target the grid blocks
        (near.detour_target): the branches' targets move onto the free line, and the corridor widens to hold
        that line's lane. The line keeps the body on the route lane, or on it and the lane of the lane change
        under way, outside low-speed zones (detour_band); inside them the grid alone bounds it. A target with no
        free line stays (w["near_blocked"]: lateral -> the first blocked station from the front bumper), so the
        near cost stops the samples in front of the block. Returns {lateral: offset}."""
        near, cfg, dev = w["near"], self.cfg, self.device
        pf, st = w["pf"], w["st"]
        fixed = self.fused is not None and near.nx <= NR.NEAR_MAX and near.ny <= NR.NEAR_MAX
        occ = NR.occupancy_tensor(near, dev, NR.NEAR_MAX if fixed else None)
        fld = self.fused.near_field(occ, near.cell) if fixed else NR.field(occ, near.cell)
        m = NR.meta(near, dev)
        w["near_field"], w["near_meta"], w["near_fixed"] = fld, m, fixed
        targets = {}
        for b in br:
            targets.setdefault(b.lateral, b.target)
        names = list(targets)
        n_off = len(NR.OFFSETS)
        d = np.concatenate([np.broadcast_to(NR.OFFSETS, (len(pf.s), n_off)), np.stack([targets[k] for k in names], 1)], 1)
        normal = np.stack([-np.sin(pf.heading), np.cos(pf.heading)], 1)
        pts = (pf.xy[:, None, :] + d[..., None] * normal[:, None, :]).astype(np.float32)
        if fixed and len(pf.s) <= FU.STATIONS_MAX:
            buf = np.zeros((FU.STATIONS_MAX, n_off + len(LATERAL), 2), dtype=np.float32)
            buf[:pts.shape[0], :pts.shape[1]] = pts
            vals = self.fused.near_lookup(fld, m, torch.as_tensor(buf).to(dev)).cpu().numpy()[:pts.shape[0], :pts.shape[1]]
        else:
            vals = NR.lookup(fld, m, torch.as_tensor(pts).to(dev)).cpu().numpy()
        half = max(SC.EGO_WIDTH_M, SC.TRAILER_WIDTH_M) / 2 if w["trailer"] else SC.EGO_WIDTH_M / 2
        scene = w["scene"]
        want = w["want"] if "want" in w else wanted_side(scene)[0]
        k0 = int(np.clip(round((0.0 - pf.s[0]) / W.STATION_M), 0, len(pf.s) - 1))
        band = detour_band(st, W.zone_stations(pf.s, scene, w["s_front0"]), moving_side(scene, want, w["d_ego"], float(st.width[k0])), half)
        el, er = st.edge_left.copy(), st.edge_right.copy()
        moved, blocked = {}, {}
        for q, name in enumerate(names):
            res = NR.detour_target(pf.s, targets[name], vals[:, n_off + q], vals[:, :n_off], NR.OFFSETS, half + cfg.near_clear_m,
                                   w["s_ego"] - self.rear_reach, float(pf.s[-1]), cfg.near_lead_m, cfg.near_ramp_m, self.rear_reach + 2.0,
                                   band)
            if res is None:
                continue
            new, weight = res
            if new is None:
                blocked[name] = weight - w["s_front0"]
                continue
            for b in br:
                if b.lateral == name:
                    b.target = new
            on = weight > 0
            el[on] = np.maximum(el[on], new[on] + st.width[on] / 2)
            er[on] = np.minimum(er[on], new[on] - st.width[on] / 2)
            moved[name] = float(new[int(np.argmax(weight))])
        w["st"] = dataclasses.replace(st, edge_left=el, edge_right=er)
        w["near_blocked"] = blocked
        for name, ahead in blocked.items():
            self._stop_before(br, name, max(w["s_front0"] + ahead - cfg.stop_margin_m, w["s_front0"]))
        return moved

    @staticmethod
    def _stop_before(br, lateral, line, by="near"):
        """The stop branch of lateral stops its front at line (front-bumper s) or at its own target when that is
        nearer; one is added when there is none. A blocked target with no free line has no seed that brakes for the
        block otherwise, and the samples about the other seeds leave the band at speed."""
        mine = [b for b in br if b.lateral == lateral]
        stop = next((b for b in mine if b.longitudinal == "stop"), None)
        if stop is not None:
            if line < stop.line:
                stop.line, stop.line_by = line, by
        elif mine:
            br.append(Branch(lateral, "stop", mine[0].target, line, mine[0].side, mine[0].leaves_route, by))

    # ---- costs -----------------------------------------------------------------------------------
    def cost_inputs(self, w, branches, bo):
        """The costs' per-scene arrays on the device in one upload: per branch [B, N] targets, per
        station edges, the body's band (band, set up here when w has none) and reference speed, per sample [K] branch
        properties, the same-way hypotheses."""
        if "hard" not in w:
            self.band(w)
        st, pf = w["st"], w["pf"]
        n_same = int(w["same"].sum())
        t_last = float(np.float32(w["times"][self.cfg.horizon]))
        rows = FU.line_rows(w["lines"], self.cfg, t_last)
        near = w.get("near_field") is not None
        fused = (self.fused is not None and self.fused.fits(pf, len(branches), n_same) and rows is not None
                 and (not near or w["near_fixed"]))
        pad = (lambda a, n: np.concatenate([a, np.repeat(a[-1:], n - len(a), 0)])) if fused else (lambda a, n: a)
        tgt = np.stack([b.target for b in branches])
        if fused:
            tgt = np.pad(tgt, ((0, FU.BRANCHES_MAX - len(tgt)), (0, FU.STATIONS_MAX - tgt.shape[1])))
        parts = {"tgt": tgt, "edge_left": pad(st.edge_left, FU.STATIONS_MAX), "edge_right": pad(st.edge_right, FU.STATIONS_MAX),
                 "hard": pad(w["hard"], FU.STATIONS_MAX), "v_ref": pad(st.v_ref, FU.STATIONS_MAX),
                 "times": w["times"][1:self.cfg.horizon + 1],
                 "target": np.array([math.inf if b.line is None else b.line for b in branches])[bo],
                 "has_line": np.array([b.line is not None for b in branches])[bo],
                 "moving_over": np.array([b.side != 0 for b in branches])[bo],
                 "side": np.array([b.side for b in branches])[bo],
                 "miss": route_misses(w["scene"], branches, w.get("want"))[bo],
                 "req_now": [w.get("req_now", math.nan)]}
        if w["same"].any():
            parts |= {"sel": np.flatnonzero(w["same"]), "half": w["half"][w["same"]], "obj_v": w["obj_v"][w["same"]],
                      "leading": ~w["follower"][w["same"]]}
        if fused:
            n_pad = FU.SAME_MAX - n_same
            _, _, h, wd = pf.field.shape
            k0 = int(np.clip(round((0.0 - pf.s[0]) / W.STATION_M), 0, len(pf.s) - 1))
            parts |= {"fmeta": [pf.x0, pf.y0, wd, h, pf.cell], "n_st": [len(pf.s)], "s_first": [pf.s[0]], "v0": [w["v0"]],
                      "width0": [st.width[k0]], "rear_reach": [self.rear_reach],
                      "rig": [self.m.hitch_offset_m, self.m.trailer_wheelbase_m, self.m.wheelbase_m, self.m.wheelbase_per_rad2],
                      "f_half": np.concatenate([parts.get("half", np.zeros((0, 2))), np.zeros((n_pad, 2))]),
                      "f_obj_v": np.concatenate([parts.get("obj_v", np.zeros(0)), np.zeros(n_pad)]),
                      "f_leading": np.concatenate([parts.get("leading", np.zeros(0, bool)), np.zeros(n_pad, bool)]),
                      "f_valid": np.arange(FU.SAME_MAX) < n_same, "lines": rows}
        if near:
            parts["near_radius"] = w["cover"]["radius"]
        arrays = [np.asarray(v, dtype=np.float64).astype(np.float32) for v in parts.values()]
        flat = W.to_device(np.concatenate([a.reshape(-1) for a in arrays]), self.device)
        out = dict(zip(parts, (x.reshape(a.shape) for x, a in zip(torch.split(flat, [a.size for a in arrays]), arrays))))
        for k in ("hard", "has_line", "moving_over", "miss", "leading", "f_leading", "f_valid"):
            if k in out:
                out[k] = out[k] > 0.5
        if "sel" in out:
            out["sel"] = out["sel"].long()
        out["fused"] = fused
        return out

    def costs(self, w, scene, states, speed, acc, delta, u, branch_of, branches, ci=None):
        """Total cost per sample [K], per-term sums [K] (dict), how far the body leaves the band (band) at its
        farthest [K] (0: never) and per step whether a circle is in an object's grown box [K, T] (after the
        stand rule); ci: cost_inputs(w, branches, branch_of)."""
        if ci is None:
            ci = self.cost_inputs(w, branches, branch_of.cpu().numpy())
        if ci["fused"]:
            step = self._costs_fused(w, states, speed, acc, delta, u, branch_of, ci)
        else:
            step = self._costs_eager(w, states, speed, acc, delta, u, branch_of, ci)
        band_out = step.pop("band_out")
        touch = step.pop("touch")
        return sum(step.values()), step, band_out, touch

    def imminent_contact(self, w, states, touch, steps):
        """Per sample [K] the step of its first contact within the first steps (the horizon: none): a step where
        touch (the cost's grown boxes) holds and the truck's boxes (tractor, trailer) overlap a hypothesis's box of the
        scene's length and width."""
        cfg, m, dev = self.cfg, self.m, self.device
        k_n = touch.shape[0]
        clear = torch.full((k_n,), float(cfg.horizon), device=dev)
        lead = ~np.asarray(w["follower"], dtype=bool)
        cand = torch.nonzero(touch[:, :steps].any(1)).flatten()
        if steps <= 0 or len(cand) == 0 or not lead.any():
            return clear
        cen = W.to_device(np.ascontiguousarray(np.asarray(w["cen"])[lead][:, 1:steps + 1]), dev, np.float32)
        yaw = W.to_device(np.ascontiguousarray(np.asarray(w["yaw"])[lead][:, 1:steps + 1]), dev, np.float32)
        half = W.to_device(np.ascontiguousarray(np.asarray(w["half"])[lead]), dev, np.float32)
        tf, tr = SC.EGO_FRONT_M, SC.EGO_REAR_M
        chunk = max(1, int(4_000_000 // max(1, steps * len(half))))
        for a in range(0, len(cand), chunk):
            ks = cand[a:a + chunk]
            x, y, hd, hitch = states[ks, :steps].unbind(-1)
            c_, s_ = torch.cos(hd), torch.sin(hd)
            off = 0.5 * (tf - tr)
            boxes = [(torch.stack((x + off * c_, y + off * s_), -1), hd, 0.5 * (tf + tr), SC.EGO_WIDTH_M / 2)]
            if w["trailer"]:
                ty = hd - hitch
                kx, ky = x - m.hitch_offset_m * c_, y - m.hitch_offset_m * s_
                off_k = SC.TRAILER_FRONT_M - 0.5 * self.trailer_length
                boxes.append((torch.stack((kx + off_k * torch.cos(ty), ky + off_k * torch.sin(ty)), -1), ty,
                              0.5 * self.trailer_length, SC.TRAILER_WIDTH_M / 2))
            contact = touch[ks, :steps] & boxes_overlap(boxes, cen, yaw, half)
            first = torch.where(contact.any(1), contact.float().argmax(1).float(), torch.full_like(clear[ks], float(cfg.horizon)))
            clear[ks] = first
        return clear

    def _costs_eager(self, w, states, speed, acc, delta, u, branch_of, ci):
        cfg, m = self.cfg, self.m
        pf, st, dev = w["pf"], w["st"], self.device
        x, y, yaw, hitch = states.unbind(-1)
        k_n, t_n = x.shape
        s_p, d_p, hc, hs = pf.lookup(states[..., :2])
        idx = pf.station(s_p)
        tgt = ci["tgt"]                                  # [B, N]
        d_tgt = tgt[branch_of[:, None].expand(k_n, t_n), idx]
        c_, s_ = torch.cos(yaw), torch.sin(yaw)
        ty = yaw - hitch
        tc, ts = torch.cos(ty), torch.sin(ty)
        kx, ky = x - m.hitch_offset_m * c_, y - m.hitch_offset_m * s_
        terms = {}
        lat_err = d_p - d_tgt
        head = s_ * hc - c_ * hs                         # sin(yaw - path heading)
        terms["lane"] = cfg.w_lat * lat_err ** 2 + cfg.w_heading * head ** 2
        cover = w["cover"]
        cx = [x[..., None] + cover["tractor"] * c_[..., None]]
        cy = [y[..., None] + cover["tractor"] * s_[..., None]]
        if w["trailer"]:
            ax, ay = kx - m.trailer_wheelbase_m * tc, ky - m.trailer_wheelbase_m * ts
            s_a, d_a, _, _ = pf.lookup(torch.stack((ax, ay), -1))
            d_ta = tgt[branch_of[:, None].expand(k_n, t_n), pf.station(s_a)]
            terms["lane"] = terms["lane"] + cfg.w_lat_trailer * (d_a - d_ta) ** 2
            cx.append(kx[..., None] + cover["trailer"] * tc[..., None])
            cy.append(ky[..., None] + cover["trailer"] * ts[..., None])
        centres = torch.stack((torch.cat(cx, -1), torch.cat(cy, -1)), -1)            # [K, T, n, 2]
        s_c, d_c, _, _ = pf.lookup(centres)
        ic = pf.station(s_c)
        el = ci["edge_left"][ic]
        er = ci["edge_right"][ic]
        hw = cover["half_width"]
        out = torch.relu(d_c + hw - el) + torch.relu(er - (d_c - hw))
        terms["edge"] = cfg.w_edge * (out ** 2).sum(-1)
        band_out = torch.where(ci["hard"][ic], out, torch.zeros_like(out)).amax(-1).amax(-1)
        # Speed, comfort.
        vref = ci["v_ref"][idx]
        target = ci["target"][:, None]
        gap = target - (s_p + SC.EGO_FRONT_M)
        vref = torch.minimum(vref, torch.sqrt(2 * cfg.stop_decel * torch.relu(gap)))
        times = ci["times"]
        vref = torch.minimum(vref, max(w["v0"], 0.0) + cfg.ramp_accel * times[None, :])
        terms["stop"] = cfg.w_stop_over * torch.relu(-gap) ** 2
        terms["speed"] = cfg.w_speed * (speed - vref) ** 2 + cfg.w_over_speed * torch.relu(speed - vref) ** 2
        curv = torch.tan(delta) / (m.wheelbase_m + m.wheelbase_per_rad2 * delta * delta)
        a_lat = speed * speed * curv
        terms["comfort"] = cfg.w_lat_acc * torch.relu(a_lat.abs() - cfg.lat_acc_free) ** 2 + cfg.w_accel * acc ** 2
        req = u[..., 1]
        first = torch.where(torch.isfinite(ci["req_now"]), ci["req_now"], req[:, 0])
        jerk = torch.diff(req, dim=1, prepend=first[:, None]) / cfg.dt
        terms["comfort"] = terms["comfort"] + cfg.w_jerk * jerk ** 2 + cfg.w_rate * u[..., 0] ** 2
        terms["hitch"] = cfg.w_hitch * torch.relu(hitch.abs() - cfg.hitch_max) ** 2
        # Objects: occupancy (exact time and the C9 margin), headway and rear gap in path coordinates.
        frame = torch.arange(1, t_n + 1, device=dev)[None, :, None]
        occ = w["raster"].at(centres, frame)
        # Who stands there first: a stop or yield sample standing since frame f_s is not hit where every
        # hypothesis first arrives later than f_s plus the C9 margin (it would stop behind the truck).
        stands = (speed < cfg.stand_mps) & ci["has_line"][:, None]
        steps = torch.arange(t_n, device=dev)[None, :].expand(k_n, t_n)
        began = torch.cat((stands[:, :1], stands[:, 1:] & ~stands[:, :-1]), 1)
        f_s = torch.cummax(torch.where(began, steps, torch.full_like(steps, -1)), 1).values + 1
        late = f_s + torch.round(W.conflict_margin(f_s * cfg.dt) / cfg.dt).long()
        later = w["raster"].first_at(centres).long() > late[..., None]
        occ = torch.where(stands[..., None] & later, torch.zeros_like(occ), occ)
        # A contact lasts: every step from the first one on counts, so that driving through an object costs no less
        # than stopping in it, and an earlier contact more than a later one.
        touch = (occ & 1).amax(-1) > 0
        hit = torch.cummax(touch.float(), 1).values
        terms["objects"] = cfg.w_hit * hit + cfg.w_margin * ((occ >> 1) & 1).amax(-1).float()
        if w["same"].any():
            sel = ci["sel"]
            so = w["s_o"][sel][:, 1:t_n + 1].T                                           # [T, H]
            do = w["d_o"][sel][:, 1:t_n + 1].T
            half = ci["half"]
            vo = ci["obj_v"]
            beside = (do[None] - d_p[:, :, None]).abs() < (SC.EGO_WIDTH_M / 2 + half[None, None, :, 1] + 0.4)
            gap = so[None] - half[None, None, :, 0] - (s_p[:, :, None] + SC.EGO_FRONT_M)
            ahead = so[None] > s_p[:, :, None]
            need = cfg.headway_m + cfg.headway_s * speed[:, :, None]
            leading = ci["leading"][None, None]
            # Headway up to a contact: past it the contact's cost holds, not a deeper shortfall (that would favour driving through).
            short = torch.where(beside & ahead & leading, torch.relu(need - gap.clamp(min=0.0)), torch.zeros_like(gap))
            terms["objects"] = terms["objects"] + cfg.w_headway * (short ** 2).amax(-1)
            rear = s_p[:, :, None] - self.rear_reach - (so[None] + half[None, None, :, 0])
            other_lane = ((w["d_o"][sel][:, 0] - 0.0).abs() > 0.5 * float(st.width[pf.station(torch.zeros(1)).item()]))[None, None]
            need_r = cfg.rear_m + cfg.rear_s * vo[None, None]
            moving_over = ci["moving_over"][:, None, None]
            short_r = torch.where(beside & ~ahead & other_lane & moving_over, torch.relu(need_r - rear), torch.zeros_like(rear))
            terms["objects"] = terms["objects"] + cfg.w_rear * (short_r ** 2).amax(-1)
        step = {k: v.sum(1) for k, v in terms.items()}
        step["lines"] = self._line_costs(w, s_p, speed, times, t_n)
        # Route: lane changes cost; a sample on a branch that misses the route (route_misses) pays the miss.
        side = ci["side"]
        route = torch.where(side == 0, torch.zeros(k_n, device=dev), torch.full((k_n,), cfg.w_change * t_n, device=dev))
        route = route + torch.where(ci["miss"], torch.full((k_n,), cfg.w_route_miss, device=dev), torch.zeros(k_n, device=dev))
        step["route"] = route
        if w.get("near_field") is not None:
            step["near"] = NR.cost(cfg, w["near_field"], w["near_meta"], centres, ci["near_radius"]).sum(1)
        step["band_out"] = band_out
        step["touch"] = touch
        return step

    def _line_costs(self, w, s_p, speed, times, t_n):
        """Lines (stop in force, lights, route end) on the front bumper's s, per sample [K]."""
        cfg, dev = self.cfg, self.device
        k_n = s_p.shape[0]
        front = s_p + SC.EGO_FRONT_M
        line_cost = torch.zeros(k_n, device=dev)
        t_last = float(np.float32(w["times"][t_n]))
        for ln in w["lines"]:
            over = front > ln.s + cfg.line_tolerance_m
            crossed = over.any(1)
            ti = torch.where(crossed, over.float().argmax(1), torch.full_like(crossed, t_n - 1, dtype=torch.long))
            tc = times[ti]
            bad = torch.zeros(k_n, dtype=torch.bool, device=dev)
            amber = torch.zeros(k_n, dtype=torch.bool, device=dev)
            for start, end, kind in ln.windows:
                inside = crossed & (tc >= start) & (tc < end + (cfg.red_after_s if kind == "red" else 0.0))
                if kind == "red" or ln.stopped_for:
                    bad |= inside
                else:
                    amber |= inside
            excess = torch.relu(front.amax(1) - ln.s)
            line_cost = line_cost + torch.where(bad, cfg.w_line + cfg.w_line_over * excess, torch.zeros_like(excess)) + cfg.w_amber * amber.float()
            # Beyond the horizon: a line still ahead, red at the horizon's end, must be reachable to stop.
            red_end = any(start <= t_last < end for start, end, kind in ln.windows if kind == "red" or ln.stopped_for)
            if red_end:
                room = torch.clamp(ln.s - front[:, -1], min=0.5)
                need = speed[:, -1] ** 2 / (2 * room)
                line_cost = line_cost + torch.where(crossed, torch.zeros_like(need), cfg.w_terminal * torch.relu(need - cfg.terminal_decel) ** 2)
        return line_cost

    def _costs_fused(self, w, states, speed, acc, delta, u, branch_of, ci):
        cfg, t_n, dev = self.cfg, states.shape[1], self.device
        so = torch.zeros((FU.SAME_MAX, t_n), device=dev)
        do = torch.zeros((FU.SAME_MAX, t_n), device=dev)
        do0 = torch.zeros(FU.SAME_MAX, device=dev)
        if "sel" in ci:
            n = len(ci["sel"])
            so[:n] = w["s_o"][ci["sel"]][:, 1:t_n + 1]
            do[:n] = w["d_o"][ci["sel"]][:, 1:t_n + 1]
            do0[:n] = w["d_o"][ci["sel"]][:, 0]
        occ, first = self.fused.raster(w["raster"], cfg.horizon + 1)
        cover = w["cover"]
        near = (w["near_field"], w["near_meta"], ci["near_radius"]) if w.get("near_field") is not None else ()
        step = self.fused.fn(cfg, w["trailer"], ci["rig"], states, speed, acc, delta, u, branch_of, self.fused.load_field(w["pf"]),
                                   ci["fmeta"], ci["n_st"][0], ci["s_first"][0], ci["tgt"], ci["edge_left"], ci["edge_right"], ci["hard"],
                                   ci["v_ref"], cover["tractor"], cover["trailer"], cover["half_width"], occ, first, ci["target"], ci["has_line"],
                                   ci["moving_over"], ci["side"], ci["miss"], ci["times"], ci["v0"][0], so, do, do0,
                                   ci["f_half"], ci["f_obj_v"], ci["f_leading"], ci["f_valid"], ci["width0"][0], ci["rear_reach"][0], ci["lines"],
                                   ci["req_now"], *near)
        return dict(step)

    # ---- one call --------------------------------------------------------------------------------
    def solve(self, scene):
        scene = SC.S.finite_scene(scene)
        cfg, m, dev = self.cfg, self.m, self.device
        clock = SectionClock(dev, self.sync_sections)
        ego = scene.get("ego") or {}
        v0, a0 = float(ego.get("v", 0.0)), float(ego.get("a", 0.0))
        delta0 = float(ego.get("steer", 0.0))
        tr = ego.get("trailer") or {}
        tag = ego.get("tag_axle")
        base = R.RigModel.named(tag) if tag in ("raised", "lowered") else None
        if float(tr.get("l2_m") or 0) > 0:
            self.m = m = dataclasses.replace(base or R.RigModel(), front_per_unit=WHEEL_PER_APPLIED,
                                             hitch_offset_m=float(tr.get("c_m", m.hitch_offset_m)), trailer_wheelbase_m=float(tr["l2_m"]))
            self.trailer_length = float(tr.get("length_m") or 13.6)
        else:
            if base is not None:
                self.m = m = dataclasses.replace(base, front_per_unit=WHEEL_PER_APPLIED)
            self.trailer_length = 13.6
        self.rear_reach = m.hitch_offset_m + self.trailer_length - SC.TRAILER_FRONT_M
        w = self.world(scene)
        clock.mark("world")
        w["want"], self.mem.want_seen = wanted_side(scene, self.mem.want_seen)
        br = self.branches(scene, w)
        moved = None
        if w["near"] is not None:
            moved = self.near_grid(w, br)
            clock.mark("near")
        pf = w["pf"]
        seeds = tracker_seed(cfg, m, pf, v0, a0, delta0, np.stack([b.target for b in br]),
                             np.array([math.nan if b.line is None else b.line for b in br]), w["st"].v_ref, self.native)
        clock.mark("seed")
        n_b = len(br)
        per = max(8, cfg.samples // n_b)
        now = float(scene.get("t", 0.0))
        pose = np.asarray(scene.get("pose") or [0.0, 0.0, 0.0], dtype=np.float64)
        kept = self._kept(br, pf, w["probe_sd"])
        old = self.mem.means
        if kept is not None and br[kept].lateral != self.mem.branch[0]:
            # The route line moved under the kept branch: its lateral names shift by the same side.
            shift = LATERAL_SIDE[self.mem.branch[0]] - br[kept].side
            names = {v: k for k, v in LATERAL_SIDE.items()}
            old = {(names[LATERAL_SIDE[a] - shift], b): u for (a, b), u in old.items() if LATERAL_SIDE[a] - shift in names}
        base, bo, fresh = self.sample_bases(br, {"cfg": cfg, "branches": br, "previous": old, "now": now, "seeds": seeds,
                                                 "scene": scene, "world": w}, kept)
        members_np = [np.flatnonzero(bo == i) for i in range(n_b)]
        live = [i for i in range(n_b) if len(members_np[i])]
        # Each live branch's samples in one row of a padded table (padding: index -1).
        sizes = np.array([len(members_np[i]) for i in live])
        n_l, k_max = len(live), int(sizes.max())
        table = np.full((n_l, k_max), -1)
        for j, i in enumerate(live):
            table[j, :sizes[j]] = members_np[i]
        flat = W.to_device(np.concatenate([bo, table.ravel()]), dev)
        branch_of = flat[:len(bo)]
        rows = flat[len(bo):].view(n_l, k_max)
        k_n = len(bo)
        if "hard" not in w:
            self.band(w)
        sigma_rate = self.steer_sigma(w, v0)
        noise = torch.randn((k_n, cfg.horizon, 2), device=dev, generator=self.gen)
        eps = torch.stack((noise[..., 0] * sigma_rate, torch.cumsum(noise[..., 1] * cfg.sigma_jerk * cfg.dt, 1)), -1)
        eps.masked_fill_(W.to_device(fresh, dev)[:, None, None], 0.0)
        u = base + eps
        u[..., 0] = u[..., 0].clamp(-STEER_RATE_MAX, STEER_RATE_MAX)
        floor = torch.where(W.to_device(self.last_brake, dev), -cfg.brake_max, cfg.accel_min)
        u[..., 1] = torch.maximum(u[..., 1], floor[:, None]).clamp(max=cfg.accel_max)
        start = stitch(cfg, self.mem.plan, now, pose)
        self.stitched = start is not None
        x0, y0, yaw0, d0 = start if start is not None else (0.0, 0.0, 0.0, delta0)
        s0 = W.to_device([x0, y0, yaw0, float(ego.get("hitch", 0.0))], dev, np.float32)
        init = W.to_device([d0, v0, a0], dev, np.float32)
        w["req_now"] = self.request_now(now)
        ci = self.cost_inputs(w, br, bo)
        states, speed, acc, delta = self.roll(m, s0, init, u, w["trailer"])
        total, step, band_out, touch = self.costs(w, scene, states, speed, acc, delta, u, branch_of, br, ci)
        clock.mark("rollout_cost")
        # A contact is imminent within the time the truck needs to stop at its full brake (later ones a later answer
        # can still brake for: their cost alone counts), and only where the truck's and the object's boxes overlap (the
        # cost's grown boxes do not decide it). Apart from its full brake, a branch with samples whose body stays in the
        # band (band) has only those; one with none keeps all its samples and loses to every branch with some (choose
        # below). The branch's full brake joins them only when every one of them meets an object imminently. Then a
        # branch with samples clear of imminent contacts has only those: a plan into an object loses to every plan
        # without one; without any, the branches whose samples meet an object latest are chosen from (choose below).
        # Per branch: softmax weights over its kept samples (temperature x the branch's noise cost: the median over its
        # kept noisy samples of their cost above their proposal's noise-free sample), then every branch's weighted
        # inputs, poses, speed, front angle and terms in one batched product and one transfer.
        imminent = min(cfg.horizon, math.ceil((max(v0, 0.0) / cfg.brake_max + cfg.accel_lag_s) / cfg.dt))
        clear = self.imminent_contact(w, states, touch, imminent)
        valid = rows >= 0
        idx = rows.clamp(min=0)
        brake = W.to_device(self.last_brake, dev)[idx] & valid
        banded = band_out[idx] <= BAND_ROUNDING_M
        inside = valid & ~brake & banded
        some = inside.any(1)
        keep = inside | (valid & ~brake & ~some[:, None])
        others_clear = (keep & (clear[idx] >= cfg.horizon)).any(1)
        use_brake = brake & ~others_clear[:, None]
        keep = keep | use_brake
        n_in = (inside | (use_brake & banded)).sum(1)
        clear_k = torch.where(keep, clear[idx], torch.full_like(clear[idx], -1.0))
        free = clear_k >= cfg.horizon
        n_free = free.sum(1)
        latest = clear_k.amax(1)
        keep = torch.where((n_free > 0)[:, None], free, keep)
        c = torch.where(keep, total[idx], torch.full_like(total[idx], math.inf))
        c_min = c.min(1).values
        prop = self.last_proposal
        own = np.zeros(int(prop.max()) + 1, dtype=np.int64)
        own[prop[fresh]] = np.flatnonzero(fresh)
        excess = total - total[W.to_device(own[prop], dev)]
        noisy = keep & ~W.to_device(fresh, dev)[idx]
        noise_cost = torch.nanmedian(torch.where(noisy & torch.isfinite(excess[idx]), excess[idx], torch.full_like(c, math.nan)), 1).values
        noise_cost = torch.nan_to_num(noise_cost, nan=0.0).clamp(min=1e-6)
        wgt = torch.softmax(-(c - c_min[:, None]) / (cfg.temperature * noise_cost[:, None]), 1)
        n_t, n_s = cfg.horizon, len(step)
        yaw = states[..., 2]
        feat = torch.cat((torch.stack((u[..., 0], u[..., 1], states[..., 0], states[..., 1], torch.sin(yaw), torch.cos(yaw), speed, delta), -1).reshape(k_n, -1),
                          torch.stack(list(step.values()), 1)), 1)
        mean = torch.bmm(wgt[:, None, :], feat[idx])[:, 0]
        best_k = idx.gather(1, c.argmin(1, keepdim=True))[:, 0]
        per_t = mean[:, :n_t * 8].reshape(n_l, n_t, 8)
        ds = per_t[..., 7]
        out = torch.cat((c_min[:, None], per_t[..., :2].reshape(n_l, -1), per_t[..., 2:4].reshape(n_l, -1),
                         torch.atan2(per_t[..., 4], per_t[..., 5]), per_t[..., 6], ds, ds / WHEEL_PER_APPLIED,
                         per_t[..., 1].clamp(-cfg.brake_max, cfg.accel_max), mean[:, n_t * 8:], feat[best_k, n_t * 8:],
                         n_in[:, None].to(mean.dtype), (valid.sum(1) - n_in)[:, None].to(mean.dtype),
                         n_free[:, None].to(mean.dtype), latest[:, None].to(mean.dtype)), 1)
        clock.anchor()
        out = out.cpu().numpy()
        clock.synced()
        o = np.cumsum([0, 1, 2 * n_t, 2 * n_t, n_t, n_t, n_t, n_t, n_t, n_s, n_s, 1, 1, 1, 1])
        part = [out[:, o[q]:o[q + 1]] for q in range(len(o) - 1)]
        best_b = np.full(n_b, math.inf)
        best_b[live] = part[0][:, 0]
        in_band = np.zeros(n_b, dtype=bool)
        in_band[live] = part[10][:, 0] > 0
        free_b = np.zeros(n_b, dtype=bool)
        free_b[live] = part[12][:, 0] > 0
        latest_b = np.full(n_b, -1.0)
        latest_b[live] = part[13][:, 0]
        # Branch choice with hysteresis, among the branches with samples in the band when there are any, and of those
        # the branches with samples clear of every object, else the branches meeting an object latest.
        rank = best_b
        if in_band.any():
            rank = np.where(in_band, best_b, math.inf)
            kept = kept if kept is not None and in_band[kept] else None
        cand = np.isfinite(rank)
        if cand.any():
            first = cand & free_b if (cand & free_b).any() else cand & (latest_b >= latest_b[cand].max())
            rank = np.where(first, rank, math.inf)
            kept = kept if kept is not None and first[kept] else None
        choice = choose(cfg, rank, kept, [b.lateral for b in br], now - self.mem.since_t)
        jc = live.index(choice)
        means_np = part[1].reshape(n_l, n_t, 2)
        terms = {k: float(v) for k, v in zip(step, part[8][jc])}
        best_terms = part[9].T
        new_means = {(br[i].lateral, br[i].longitudinal): (now, pose, means_np[j]) for j, i in enumerate(live)}
        xy, yaw_m, v_m, d_m, steer, accel = part[2][jc].reshape(n_t, 2), part[3][jc], part[4][jc], part[5][jc], part[6][jc], part[7][jc]
        held = abs(v0) < cfg.stand_mps and float(np.clip(v_m, 0.0, None).sum()) * cfg.dt < cfg.depart_m
        if held:
            accel = np.minimum(accel, 0.0)
        self.mem.request = (now, accel.copy())
        traj = np.column_stack((xy, yaw_m, v_m))
        controls = {"dt": cfg.dt, "steer": [round(float(x), 5) for x in np.append(steer, steer[-1])],
                    "accel": [round(float(x), 4) for x in accel]}
        plan = np.concatenate(([[x0, y0, yaw0, d0]], np.column_stack((xy, yaw_m, d_m))))
        self.mem.means = new_means
        self.mem.plan = (now, pose.copy(), plan)
        b = br[choice]
        key = (b.lateral, b.longitudinal)
        if self.mem.branch is None or self.mem.branch[0] != b.lateral:
            self.mem.since_t = now
        self.mem.branch = key
        s_now = w["s_ego"]
        probe = pf.point(s_now + KEEP_PROBE_M, float(b.target[int(np.clip(round((s_now + KEEP_PROBE_M - pf.s[0]) / W.STATION_M), 0, len(pf.s) - 1))]))
        c, s = math.cos(pose[2]), math.sin(pose[2])
        self.mem.probe_world = np.array([pose[0] + probe[0] * c - probe[1] * s, pose[1] + probe[0] * s + probe[1] * c])
        # The start and a point behind it on the start heading: the follower takes its heading reference at
        # the drive axle from the answer's points around the axle.
        back = max(0.5, v0 * cfg.out_step * cfg.dt)
        rows = [[round(-cfg.out_step * cfg.dt, 3), round(x0 - back * math.cos(yaw0), 3), round(y0 - back * math.sin(yaw0), 3), round(yaw0, 4), round(v0, 3)],
                [0.0, round(x0, 3), round(y0, 3), round(yaw0, 4), round(v0, 3)]]
        for t in range(cfg.out_step - 1, cfg.horizon, cfg.out_step):
            rows.append([round((t + 1) * cfg.dt, 3), round(float(traj[t, 0]), 3), round(float(traj[t, 1]), 3), round(float(traj[t, 2]), 4),
                         round(max(0.0, float(traj[t, 3])), 3)])
        ms = clock.ms()
        self.last_terms = {f"{br[i].lateral}/{br[i].longitudinal}": {k: round(float(best_terms[n, j]), 1) for n, k in enumerate(step)}
                           for j, i in enumerate(live)}
        self.last = {"branch": f"{b.lateral}/{b.longitudinal}", "branches": {f"{x.lateral}/{x.longitudinal}": round(float(c_), 1) for x, c_ in zip(br, best_b)},
                     "terms": {k: round(v, 1) for k, v in terms.items()}, "ms": ms,
                     "v": round(v0, 2), "off": round(w["d_ego"], 2),
                     "kept": None if kept is None else f"{br[kept].lateral}/{br[kept].longitudinal}",
                     "targets": {f"{x.lateral}/{x.longitudinal}": round(x.line - w["s_front0"], 1) for x in br if x.line is not None},
                     "lines": [[ln.kind, round(ln.s - w["s_front0"], 1), ln.stopped_for, [[round(a, 1), round(e, 1) if math.isfinite(e) else None, k] for a, e, k in ln.windows[:2]]]
                               for ln in w["lines"]],
                     "crossing": int((~w["same"] & ~w["follower"]).sum()), "yield_by": w.get("yield_by"), "branch_terms": self.last_terms, "held": held,
                     "req_now": None if not math.isfinite(w["req_now"]) else round(w["req_now"], 3),
                     "clear": {f"{br[i].lateral}/{br[i].longitudinal}": int(latest_b[i]) for i in live}}
        if moved is not None:
            self.last["detour"] = {k: round(v, 2) for k, v in moved.items()}
            if w["near_blocked"]:
                self.last["near_blocked"] = {k: round(v, 1) for k, v in w["near_blocked"].items()}
        self.last["want"] = w["want"]
        self.last["vref"] = self.vref_record(w, b, xy, v0)
        if w["hard"].any():
            self.last["band"] = {"left_out": int(part[11][:, 0].sum()), "none_in": [f"{br[i].lateral}/{br[i].longitudinal}" for i in live if not in_band[i]],
                                 "widened": [round(x, 3) for x in w["band_widened"]], "sigma_rate": round(sigma_rate, 6)}
        return {"traj": rows, "lever": answer_lever(scene, b.side, w["want"]), "controls": controls}

    def vref_record(self, w, b, xy, v0):
        """The speed cost's reference along the answer's plan (xy [T, 2], steps 1..T) as the costs build it: the
        station reference at the plan's station, the chosen branch's stopping profile, the ramp from the speed now.
        Its lowest value over the horizon: {"min" m/s, "m" its station ahead of the drive axle now, "t" s, "by"
        its source: road.VREF_BY, b.line_by or "ramp"}, at the drive axle now {"now" m/s, "now_by"}, and the
        deceleration of road.decel_floor {"a" m/s^2}."""
        cfg, pf, st = self.cfg, w["pf"], w["st"]
        n = len(pf.s)
        base, limited, final = w["v_steps"]
        by = W.vref_by(base, limited, final, pf.s, w["scene"])
        by = np.where(st.v_ref > final + 1e-3, W.VREF_BY.index("decel_floor"), by)
        s_t = pf.s[0] + W.project(xy, pf.xy)[0]
        k = np.clip(np.round((s_t - pf.s[0]) / W.STATION_M).astype(int), 0, n - 1)
        times = w["times"][1:cfg.horizon + 1]
        line = (np.sqrt(2 * cfg.stop_decel * np.maximum(b.line - (s_t + SC.EGO_FRONT_M), 0.0)) if b.line is not None
                else np.full(len(k), math.inf))
        ramp = max(v0, 0.0) + cfg.ramp_accel * times
        parts = np.stack((st.v_ref[k], line, ramp))
        which = parts.argmin(0)
        v = parts[which, np.arange(len(k))]
        i = int(np.argmin(v))
        name = W.VREF_BY[by[k[i]]] if which[i] == 0 else (b.line_by or "stop") if which[i] == 1 else "ramp"
        k0 = int(np.clip(round((w["s_ego"] - pf.s[0]) / W.STATION_M), 0, n - 1))
        return {"min": round(float(v[i]), 2), "m": round(float(s_t[i] - w["s_ego"]), 1), "t": round(float(times[i]), 1), "by": name,
                "now": round(float(st.v_ref[k0]), 2), "now_by": W.VREF_BY[by[k0]],
                "a": round(float(w["a_floor"]), 2)}

    def request_now(self, now):
        """The last answer's request at now, its step floor(age / dt) as drive_speed applies it, while the answer
        is at most 1 s old; else NaN."""
        if self.mem.request is None:
            return math.nan
        t, reqs = self.mem.request
        age = now - t
        if not 0 < age <= 1.0:
            return math.nan
        return float(reqs[min(int(age / self.cfg.dt + 1e-6), len(reqs) - 1)])

    def _probe_local(self, scene):
        """The remembered world probe in the ego frame of the scene's pose ([1, 2]), or none ([0, 2])."""
        if self.mem.branch is None or self.mem.probe_world is None:
            return np.zeros((0, 2))
        pose = np.asarray(scene.get("pose") or [0.0, 0.0, 0.0], dtype=np.float64)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = self.mem.probe_world - pose[:2]
        return np.array([[dx * c + dy * s, -dx * s + dy * c]])

    def _kept(self, br, pf, probe_sd):
        """The index of the branch kept from the last call: same longitudinal kind, the lateral target
        nearest the remembered world probe (within 1.5 m), or None. probe_sd: the probe's (s, d)."""
        if probe_sd is None:
            return None
        sp, dp = probe_sd
        k = int(np.clip(round((sp - pf.s[0]) / W.STATION_M), 0, len(pf.s) - 1))
        best, best_d = None, 1.5
        for i, b in enumerate(br):
            if b.longitudinal != self.mem.branch[1]:
                continue
            e = abs(float(b.target[k]) - dp)
            if e < best_d:
                best, best_d = i, e
        return best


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
    for trailer in ({"c_m": 0.513, "l2_m": 7.937, "length_m": 13.6}, {}):
        for extra in ({"objects": [], "lights": [], "junctions": []}, busy, blocked):
            out.append({"t": 0.0, "pose": [0.0, 0.0, 0.0], "route": route, "lanes": lanes, "stop": {"reason": 0, "distance_m": -1.0},
                        "teacher": {"want_side": 0}, **extra,
                        "ego": {"v": 10.0, "a": 0.0, "steer": 0.0, "hitch": 0.0, "set_speed": 15.0, "speed_limit": -1.0, "trailer": trailer}})
    return out
