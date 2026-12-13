"""The road MPPI's per-step costs as one fixed-shape function for torch.compile.

Every per-scene array is padded to a fixed size so that one compiled graph serves every scene of a
session (one per trailer flag and rig model): the (s, d, cos, sin) field into FIELD_MAX cells per
side with its true size beside it (lookup clamps to the true border, as grid_sample's border
padding), the stations to STATIONS_MAX, the branches to BRANCHES_MAX, the same-way hypotheses to
SAME_MAX, the lines to LINES_MAX rows of line_rows, the occupancy raster always to its full frame count,
the near grid's field to near.NEAR_MAX cells per side with its true size in its meta. A scene past a limit
goes the eager way (planner.RoadMppi.costs). A scene without a near grid runs the graph without its term.
"""
from __future__ import annotations

import os
from functools import cached_property
from pathlib import Path

import torch

from traj import scorer as SC

from . import near as NR
from . import rig as R
from . import road as W

CACHE_DIR = Path(__file__).resolve().parents[1] / "runs" / "torch_cache"


def use_project_cache():
    """Inductor's compile cache, and Triton's beneath it, in apps/learn/runs/torch_cache (git-ignored)
    unless TORCHINDUCTOR_CACHE_DIR names another folder already."""
    os.environ.setdefault("TORCHINDUCTOR_CACHE_DIR", str(CACHE_DIR))


use_project_cache()

FIELD_MAX = 512
STATIONS_MAX = 512
BRANCHES_MAX = 9
SAME_MAX = 64
LINES_MAX = 8
WINDOWS_MAX = 4
LINE_COLS = 4 + 3 * WINDOWS_MAX


def lookup(field, meta, xy):
    """(s, d, cos, sin) at points [..., 2] from field [4, FIELD_MAX, FIELD_MAX] whose true grid is
    meta = (x0, y0, w, h, cell): bilinear between cell centres, clamped to the true border."""
    x0, y0, w, h, cell = meta.unbind()
    ix = ((xy[..., 0] - x0) / cell - 0.5).clamp(min=0.0).minimum(w - 1)
    iy = ((xy[..., 1] - y0) / cell - 0.5).clamp(min=0.0).minimum(h - 1)
    jx, jy = ix.floor(), iy.floor()
    fx, fy = ix - jx, iy - jy
    jx0, jy0 = jx.long(), jy.long()
    jx1 = (jx0 + 1).minimum((w - 1).long())
    jy1 = (jy0 + 1).minimum((h - 1).long())
    flat = field.reshape(4, -1)
    side = field.shape[-1]
    v00 = flat[:, jy0 * side + jx0]
    v01 = flat[:, jy0 * side + jx1]
    v10 = flat[:, jy1 * side + jx0]
    v11 = flat[:, jy1 * side + jx1]
    out = (v00 * (1 - fx) + v01 * fx) * (1 - fy) + (v10 * (1 - fx) + v11 * fx) * fy
    return out.unbind(0)


def station(s, s_first, n):
    return torch.round(s - s_first).clamp(min=0.0).minimum(n - 1).long()


def raster_index(xy, raster_shape):
    _, h, w = raster_shape
    ix = torch.floor((xy[..., 0] - W.RASTER_X[0]) / W.RASTER_CELL_M).long()
    iy = torch.floor((xy[..., 1] - W.RASTER_Y[0]) / W.RASTER_CELL_M).long()
    inside = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
    return iy.clamp(0, h - 1) * w + ix.clamp(0, w - 1), inside


def counted_windows(ln, cfg):
    """[(start, end, red)] of a line as the costs count them: a red window lasts red_after_s past its end, and a
    window counts as red when it is red or the planner stops for the line."""
    return [(start, end + (cfg.red_after_s if kind == "red" else 0.0), kind == "red" or ln.stopped_for) for start, end, kind in ln.windows]


def line_rows(lines, cfg, t_last, front0):
    """[LINES_MAX, LINE_COLS] per line: s, 1, red at the horizon's end (1/0), then per window start, end and
    whether it counts as red (1) or amber (0) (counted_windows); padding rows and windows never apply. None when
    the lines do not fit. The last column includes arrival at a signal ahead."""
    if len(lines) > LINES_MAX or any(len(ln.windows) > WINDOWS_MAX for ln in lines):
        return None
    rows = [[0.0, 0.0, 0.0] + [float("inf"), float("inf"), 0.0] * WINDOWS_MAX + [0.0] for _ in range(LINES_MAX)]
    for r, ln in zip(rows, lines):
        windows = counted_windows(ln, cfg)
        r[:3] = [ln.s, 1.0, float(any(red and start <= t_last < end for start, end, red in windows))]
        r[-1] = float(ln.kind == "light" and ln.s > front0)
        for q, (start, end, red) in enumerate(windows):
            r[3 + 3 * q:6 + 3 * q] = [start, end, float(red)]
    return rows


def line_costs(c, lines, s_p, speed, times):
    """The lines' costs per sample [K] on the front bumper's s (planner.RoadMppi._line_costs)."""
    t_n = s_p.shape[1]
    front = (s_p + SC.EGO_FRONT_M)[:, None, :]
    ls, live, red_end = lines[:, 0], lines[:, 1] > 0.5, lines[:, 2] > 0.5
    threshold = (ls + c.line_tolerance_m)[None, :, None]
    over = (front > threshold) | ((lines[None, :, -1:] > 0) & (front == threshold))
    crossed = over.any(-1)
    ti = torch.where(crossed, over.float().argmax(-1), torch.full_like(crossed, t_n - 1, dtype=torch.long))
    tc = times[ti]
    win = lines[:, 3:3 + 3 * WINDOWS_MAX].reshape(-1, WINDOWS_MAX, 3)
    inside = crossed[..., None] & (tc[..., None] >= win[None, :, :, 0]) & (tc[..., None] < win[None, :, :, 1])
    red = win[None, :, :, 2] > 0.5
    bad = (inside & red).any(-1)
    amber = (inside & ~red).any(-1)
    excess = torch.relu(front.amax(-1) - ls[None])
    cost = torch.where(bad, c.w_line + c.w_line_over * excess, torch.zeros_like(excess)) + c.w_amber * amber.float()
    room = torch.clamp(ls[None] - front[:, :, -1], min=0.5)
    need = speed[:, -1:] ** 2 / (2 * room)
    cost = cost + torch.where(crossed | ~red_end[None], torch.zeros_like(need), c.w_terminal * torch.relu(need - c.terminal_decel) ** 2)
    return torch.where(live[None], cost, torch.zeros_like(cost)).sum(-1)


def step_costs(c, trailer, rig, states, speed, acc, delta, u, branch_of, field, fmeta, n_st, s_first, tgt, edge_left, edge_right, hard,
               v_ref, cover_t, cover_k, half_width, occ, first, target, has_line, moving_over, side, miss, times, v0,
               so, do, do0, half, vo, leading, valid, width0, rear_reach, lines, req_now, near_field=None, near_meta=None, near_radius=None, cover_second=None,
               policy_speed=None):
    """Per-term costs summed over the horizon [K] (lane, edge, stop, speed, comfort, hitch, objects,
    lines, route, and near with a near grid) and band_out [K], the farthest a circle leaves the edges at a station
    of hard (the body's band): planner.RoadMppi.costs; lines: line_rows; req_now [1]: the request
    in force, the first step's jerk from it (NaN: none, that step's jerk 0). c: the config's
    weights (a planner.Config, constant in the compiled graph); rig: (hitch offset, trailer wheelbase,
    wheelbase, wheelbase per rad^2, offset to second kingpin, second wheelbase)."""
    hitch_offset, trailer_wb, wheelbase, wb_per_rad2 = rig[:4].unbind()
    x, y, yaw = states[..., :3].unbind(-1)
    k_n, t_n = x.shape
    s_p, d_p, hc, hs = lookup(field, fmeta, states[..., :2])
    idx = station(s_p, s_first, n_st)
    bk = branch_of[:, None].expand(k_n, t_n)
    d_tgt = tgt[bk, idx]
    c_, s_ = torch.cos(yaw), torch.sin(yaw)
    lat_err = d_p - d_tgt
    head = s_ * hc - c_ * hs
    lane = c.w_lat * lat_err ** 2 + c.w_heading * head ** 2
    centres, axle, bend = R.body_centres(states, cover_t, cover_k, cover_second, hitch_offset, trailer_wb, *rig[4:].unbind())
    if trailer:
        s_a, d_a, _, _ = lookup(field, fmeta, axle)
        ia = station(s_a, s_first, n_st)
        tail_error = d_a - tgt[bk, ia]
        if states.shape[-1] == 5 and c.side_on_request and near_field is not None:
            tail_error = torch.where(hard[ia], tail_error, 0.0)
        lane = lane + c.w_lat_trailer * tail_error ** 2
    s_c, d_c, _, _ = lookup(field, fmeta, centres)
    ic = station(s_c, s_first, n_st)
    out = torch.relu(d_c + half_width - edge_left[ic]) + torch.relu(edge_right[ic] - (d_c - half_width))
    edge = c.w_edge * (out ** 2).sum(-1)
    band_out = torch.where(hard[ic], out, torch.zeros_like(out)).amax(-1).amax(-1)
    vref = v_ref[idx]
    gap = target[:, None] - (s_p + SC.EGO_FRONT_M)
    vref = torch.minimum(vref, torch.sqrt(2 * c.stop_decel * torch.relu(gap)))
    vref = torch.minimum(vref, v0.clamp(min=0.0) + c.ramp_accel * times[None, :])
    if policy_speed is not None:
        vref = torch.minimum(vref, policy_speed[None, :])
    stop = c.w_stop_over * torch.relu(-gap) ** 2
    spd = c.w_speed * (speed - vref) ** 2 + c.w_over_speed * torch.relu(speed - vref) ** 2
    curv = torch.tan(delta) / (wheelbase + wb_per_rad2 * delta * delta)
    a_lat = speed * speed * curv
    comfort = c.w_lat_acc * torch.relu(a_lat.abs() - c.lat_acc_free) ** 2 + c.w_accel * acc ** 2
    req = u[..., 1]
    req_first = torch.where(torch.isfinite(req_now), req_now, req[:, 0])
    jerk = torch.diff(req, dim=1, prepend=req_first[:, None]) / c.dt
    comfort = comfort + c.w_jerk * jerk ** 2 + c.w_rate * u[..., 0] ** 2
    hitch_c = c.w_hitch * torch.relu(bend - c.hitch_max) ** 2
    # Objects: the occupancy raster at the exact frame, the stand rule, headway and rear gap.
    frame = torch.arange(1, t_n + 1, device=x.device)[None, :, None]
    cell, inside = raster_index(centres, occ.shape)
    n_f = occ.shape[0]
    plane = occ.shape[1] * occ.shape[2]
    o = torch.where(inside, occ.reshape(-1)[frame.clamp(max=n_f - 1) * plane + cell], torch.zeros_like(cell, dtype=occ.dtype))
    stands = (speed < c.stand_mps) & has_line[:, None]
    steps = torch.arange(t_n, device=x.device)[None, :].expand(k_n, t_n)
    began = torch.cat((stands[:, :1], stands[:, 1:] & ~stands[:, :-1]), 1)
    f_s = torch.cummax(torch.where(began, steps, torch.full_like(steps, -1)), 1).values + 1
    late = f_s + torch.round(W.conflict_margin(f_s * c.dt) / c.dt).long()
    fa = torch.where(inside, first.reshape(-1)[cell], torch.full_like(cell, W.Raster.NEVER, dtype=first.dtype))
    later = fa.long() > late[..., None]
    o = torch.where(stands[..., None] & later, torch.zeros_like(o), o)
    hit = torch.cummax((o & 1).amax(-1).float(), 1).values
    objects = c.w_hit * hit + c.w_margin * ((o >> 1) & 1).amax(-1).float()
    so_t, do_t = so.T[None], do.T[None]
    beside = (do_t - d_p[:, :, None]).abs() < (SC.EGO_WIDTH_M / 2 + half[None, None, :, 1] + 0.4)
    gap_o = so_t - half[None, None, :, 0] - (s_p[:, :, None] + SC.EGO_FRONT_M)
    ahead = so_t > s_p[:, :, None]
    need = c.headway_m + c.headway_s * speed[:, :, None]
    short = torch.where(beside & ahead & (leading & valid)[None, None], torch.relu(need - gap_o.clamp(min=0.0)), torch.zeros_like(gap_o))
    objects = objects + c.w_headway * (short ** 2).amax(-1)
    rear = s_p[:, :, None] - rear_reach - (so_t + half[None, None, :, 0])
    other_lane = ((do0.abs() > 0.5 * width0) & valid)[None, None]
    need_r = c.rear_m + c.rear_s * vo[None, None]
    short_r = torch.where(beside & ~ahead & other_lane & moving_over[:, None, None], torch.relu(need_r - rear), torch.zeros_like(rear))
    objects = objects + c.w_rear * (short_r ** 2).amax(-1)
    route = torch.where(side == 0, torch.zeros_like(target), torch.full_like(target, c.w_change * t_n))
    route = route + torch.where(miss, torch.full_like(target, c.w_route_miss), torch.zeros_like(target))
    out = {"lane": lane.sum(1), "edge": edge.sum(1), "stop": stop.sum(1), "speed": spd.sum(1), "comfort": comfort.sum(1),
           "hitch": hitch_c.sum(1), "objects": objects.sum(1), "lines": line_costs(c, lines, s_p, speed, times), "route": route,
           "band_out": band_out, "hit": hit[:, -1]}
    if near_field is not None:
        out["near"] = NR.cost(c, near_field, near_meta, centres, near_radius).sum(1)
    return out


def _speed_costs(*args, **kwargs):
    # A separate compile entry keeps the six rig/near variants for a
    # temporary speed proposal out of the nominal graph's Dynamo cache.
    return step_costs(*args, **kwargs)


class Fused:
    """The compiled step_costs with its padded buffers, one per planner."""

    def __init__(self, device):
        self.device = torch.device(device)
        self.fn = torch.compile(step_costs, dynamic=False, fullgraph=True)
        self.near_fn = torch.compile(NR.field, dynamic=False, fullgraph=True)
        self.near_lookup = torch.compile(NR.lookup, dynamic=False, fullgraph=True)
        self.field = torch.zeros((4, FIELD_MAX, FIELD_MAX), device=self.device)
        self.empty = {}

    @cached_property
    def speed_fn(self):
        return torch.compile(_speed_costs, dynamic=False, fullgraph=True)

    def fits(self, pf, n_branches, n_same):
        _, _, h, w = pf.field.shape
        return h <= FIELD_MAX and w <= FIELD_MAX and len(pf.s) <= STATIONS_MAX and n_branches <= BRANCHES_MAX and n_same <= SAME_MAX

    def load_field(self, pf):
        _, _, h, w = pf.field.shape
        self.field[:, :h, :w] = pf.field[0]
        return self.field

    def near_field(self, occ, cell):
        """near.field of a [NEAR_MAX, NEAR_MAX] occupancy buffer."""
        return self.near_fn(occ, cell)

    def raster(self, r, frames):
        """occ and first of raster r with frames frames (an empty raster's single frame as zeros)."""
        if r.occ.shape[0] == frames:
            return r.occ, r.first
        key = (frames,) + tuple(r.occ.shape[1:])
        if key not in self.empty:
            self.empty[key] = torch.zeros(key, dtype=r.occ.dtype, device=self.device)
        return self.empty[key], r.first
