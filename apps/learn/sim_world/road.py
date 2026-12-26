"""The road world of the road-general policy, built once per scene (sim_city's C7 v2 scene, ego frame:
x forward from the drive axle, y left).

  PathFrame   the route line resampled every STATION_M, straight on past its ends, and a lookup grid
              of (s, d, cos, sin) about it: arc length from the drive axle's projection, signed offset
              (left +), the line's heading. Every rollout point gets its path coordinates by bilinear
              lookup.
  Stations    per station: the route lane's width, the centre offset of the same-direction lane next
              to it on the left and on the right (NaN: none), the corridor's left and right edges
              (the route lane and those two lanes; wider by JUNCTION_ROOM_M inside a junction), the
              reference speed (set speed, speed limit, curve speed, braking ahead at PREVIEW_DECEL).
  Objects     every object's hypotheses along the lane centrelines (traj/scorer.py predict: one per
              branch at a fork, the speed now with the acceleration held), every OBJ_DT to the horizon.
              Same-direction hypotheses (near the route, heading within SAME_HEADING_RAD) are kept in
              path coordinates for the headway and rear gap; every hypothesis is drawn into the
              exact-time occupancy raster, crossing ones also into the margin raster: a cell is
              occupied at ego time t when the object covers it at any time within conflict_margin(t)
              of t.
  Stops       the stop in force and the light tokens as lines in s of the front bumper, with the
              light's red and amber windows (traj/scorer.py light_windows); a route line that ends
              short of the scene's reach is a stop line at its end.
"""
from __future__ import annotations

import collections
import math
from dataclasses import dataclass

import numpy as np
import torch
import torch.nn.functional as F

from traj import scorer as SC

STATION_M = 1.0
GRID_CELL_M = 1.0
GRID_SIDE_M = 40.0           # the lookup grid reaches this far beside the path
BEHIND_M = 30.0
SAME_HEADING_RAD = math.radians(35)
SAME_OFFSET_M = 14.0
ADJ_BAND = (0.6, 1.5)        # an adjacent lane centre lies this many route lane widths aside
FOLLOW_DEPTH = 3             # successor lanes followed past an adjacent lane that diverges
FOLLOW_MAX_M = GRID_SIDE_M - 5.0
JUNCTION_ROOM_M = 3.0
LANE_WIDTH_DEFAULT_M = 3.5
LAT_ACCEL_MAX = 1.5
PREVIEW_DECEL = 1.0
# The game changes its speed limit 0.8 to 1.8 m before the map's position of the sign (two drives,
# bridge/map_lane_provider README): the drive_speed preview's sdk_lead_m.
LIMIT_SDK_LEAD_M = 2.0
RASTER_CELL_M = 0.5
RASTER_X = (-40.0, 240.0)
RASTER_Y = (-100.0, 100.0)
ROUTE_END_MARGIN_M = 4.0


# The junction yield's margin (junction_yield.hpp YieldSettings margin_s, margin_per_s, margin_max_s: the cap is the
# user's choice of 2026-12-11, so that vehicles 100-170 m away no longer block the truck's crossing).
MARGIN_BASE_S, MARGIN_PER_S, MARGIN_MAX_S = 1.0, 0.2, 2.0


def to_device(a, device, dtype=None) -> torch.Tensor:
    """A numpy array (or list) as a tensor on device (dtype: a numpy dtype to convert to first). On CUDA the copy
    goes through pinned memory without blocking: the CPU does not wait for the work queued on the device."""
    a = np.ascontiguousarray(a, dtype=dtype)
    dev = torch.device(device)
    if dev.type != "cuda":
        return torch.as_tensor(a, device=dev)
    return torch.from_numpy(a).pin_memory().to(dev, non_blocking=True)


def _number(d, key, default):
    """d[key] as a float when it is a finite number, else default."""
    v = (d or {}).get(key)
    try:
        v = float(v)
    except (TypeError, ValueError):
        return default
    return v if math.isfinite(v) else default


def limit_speed(limit, rule):
    """The speed the rule stack keeps for speed limit limit (m/s, > 0) by the scene's ego limit_rule: limit (1 +
    tolerance) - margin_mps, at least 0, at most max_mps (none without it). Without a rule the limit itself."""
    v = max(0.0, limit * (1 + _number(rule, "tolerance", 0.0)) - _number(rule, "margin_mps", 0.0))
    top = _number(rule, "max_mps", math.inf)
    return min(v, top) if top > 0 else v


def speed_cap(ego):
    """The reference speed's cap now: the set speed, at most the speed the rule keeps for the game's limit."""
    v_set = _number(ego, "set_speed", 13.9)
    lim = _number(ego, "speed_limit", -1.0)
    return min(v_set, limit_speed(lim, (ego or {}).get("limit_rule"))) if lim > 0 else v_set


def curve_rule(ego):
    """(lateral acceleration, deceleration) of the curve speed: the ego's style (the rule stack's at the rig's
    mass), else LAT_ACCEL_MAX and PREVIEW_DECEL."""
    style = (ego or {}).get("style") or {}
    a = _number(style, "curve_lateral_mps2", LAT_ACCEL_MAX)
    d = _number(style, "curve_deceleration_mps2", PREVIEW_DECEL)
    return (a if a > 0 else LAT_ACCEL_MAX), (d if d > 0 else PREVIEW_DECEL)


def conflict_margin(t):
    """The C9 time margin at prediction time t (s): 1 s + 0.2 s per second, at most 2 s; a tensor stays a tensor."""
    if isinstance(t, torch.Tensor):
        return torch.clamp(MARGIN_BASE_S + MARGIN_PER_S * t, max=MARGIN_MAX_S)
    return np.minimum(MARGIN_BASE_S + MARGIN_PER_S * np.asarray(t, dtype=np.float64), MARGIN_MAX_S)


# ---- Path frame ---------------------------------------------------------------------------------
def _polyline(pts):
    pts = np.asarray(pts, dtype=np.float64).reshape(-1, 2)
    if len(pts) < 2:
        return np.array([[0.0, 0.0], [1.0, 0.0]])
    seg = np.hypot(*np.diff(pts, axis=0).T)
    return np.vstack([pts[:1], pts[1:][seg > 1e-6]])


def _densify(line, step):
    """Points every step along a polyline (its last point included) and the heading at each."""
    seg = np.diff(line, axis=0)
    n = np.hypot(seg[:, 0], seg[:, 1])
    cum = np.concatenate([[0.0], np.cumsum(n)])
    s = np.concatenate([np.arange(0.0, cum[-1], step), [cum[-1]]])
    i = np.clip(np.searchsorted(cum, s, side="right") - 1, 0, len(n) - 1)
    u = (s - cum[i]) / n[i]
    return line[i] + u[:, None] * seg[i], np.arctan2(seg[i, 1], seg[i, 0])


def project(points, line):
    """(s from the line's first point, signed offset left +, heading) of points [M, 2] on the nearest
    finite segment of a polyline [N, 2]. Extrapolate only if the selected segment is terminal."""
    p = np.asarray(points, dtype=np.float64).reshape(-1, 2)
    a, ab = line[:-1], np.diff(line, axis=0)
    l2 = (ab ** 2).sum(1)
    cum = np.concatenate([[0.0], np.cumsum(np.sqrt(l2))])
    rel = p[:, None] - a[None]
    u = (rel * ab[None]).sum(-1) / l2[None]
    lo = np.where(np.arange(len(a)) == 0, -np.inf, 0.0)
    hi = np.where(np.arange(len(a)) == len(a) - 1, np.inf, 1.0)
    u = np.clip(u, lo[None], hi[None])
    q = a[None] + u.clip(0., 1.)[..., None] * ab[None]
    dist = np.hypot(*(p[:, None] - q).transpose(2, 0, 1))
    i = dist.argmin(1)
    r = np.arange(len(p))
    n = np.sqrt(l2[i])
    s = cum[i] + u[r, i] * n
    d = (ab[i, 0] * rel[r, i, 1] - ab[i, 1] * rel[r, i, 0]) / n
    return s, d, np.arctan2(ab[i, 1], ab[i, 0])


@dataclass
class PathFrame:
    xy: np.ndarray          # [N, 2] stations every STATION_M
    heading: np.ndarray     # [N]
    s: np.ndarray           # [N], 0 at the drive axle's projection
    length_given: float     # the given line's reach past the drive axle
    field: torch.Tensor     # [1, 4, H, W]: s, d, cos, sin
    x0: float
    y0: float
    cell: float

    @staticmethod
    def build(route, ahead_m: float, device="cpu", compiled=False, native=None) -> "PathFrame":
        """native: a native.Native computes the stations in C++."""
        if native is not None:
            xy, hd, s, length_given = native.path(route, ahead_m)
            field, x0, y0 = (_sd_field_compiled if compiled and len(xy) <= SD_SEGMENTS_MAX else _sd_field)(xy, s, device)
            return PathFrame(xy, hd, s, length_given, field, x0, y0, GRID_CELL_M)
        line = _polyline(route)
        s_line, _, _ = project(np.zeros((1, 2)), line)
        cum = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(line, axis=0).T))])
        s0 = float(s_line[0])
        start, end = s0 - BEHIND_M, s0 + ahead_m
        ss = np.arange(start, end + 1e-9, STATION_M)
        seg = np.diff(line, axis=0)
        seg_h = np.array([math.atan2(dy, dx) for dx, dy in seg])
        h_first, h_last = seg_h[0], seg_h[-1]
        xy = np.empty((len(ss), 2))
        hd = np.empty(len(ss))
        before, past = ss <= 0, ss >= cum[-1]
        mid = ~before & ~past
        xy[before] = line[0] + ss[before, None] * np.array([math.cos(h_first), math.sin(h_first)])
        hd[before] = h_first
        xy[past] = line[-1] + (ss[past, None] - cum[-1]) * np.array([math.cos(h_last), math.sin(h_last)])
        hd[past] = h_last
        i = np.searchsorted(cum, ss[mid], side="right") - 1
        u = (ss[mid] - cum[i]) / (cum[i + 1] - cum[i])
        xy[mid] = line[i] + u[:, None] * seg[i]
        hd[mid] = seg_h[i]
        field, x0, y0 = (_sd_field_compiled if compiled and len(xy) <= SD_SEGMENTS_MAX else _sd_field)(xy, ss - s0, device)
        return PathFrame(xy, hd, ss - s0, float(cum[-1] - s0), field, x0, y0, GRID_CELL_M)

    def lookup(self, xy: torch.Tensor):
        """(s, d, cos, sin) at points [..., 2]; past the grid the border values."""
        _, _, h, w = self.field.shape
        shape = xy.shape[:-1]
        gx = 2 * (xy[..., 0] - self.x0) / (w * self.cell) - 1
        gy = 2 * (xy[..., 1] - self.y0) / (h * self.cell) - 1
        g = torch.stack((gx, gy), -1).reshape(1, 1, -1, 2).to(self.field.dtype)
        out = F.grid_sample(self.field, g, mode="bilinear", padding_mode="border", align_corners=False)
        return tuple(out[0, i, 0].reshape(shape) for i in range(4))

    def station(self, s: torch.Tensor) -> torch.Tensor:
        return torch.clamp(torch.round((s - float(self.s[0])) / STATION_M), 0, len(self.s) - 1).long()

    def point(self, s: float, d: float) -> np.ndarray:
        k = int(np.clip(round((s - self.s[0]) / STATION_M), 0, len(self.s) - 1))
        h = self.heading[k]
        return self.xy[k] + d * np.array([-math.sin(h), math.cos(h)])


def _sd_field(xy, s, device):
    """The (s, d, cos, sin) of the nearest station segment at every cell centre of a grid about xy."""
    lo = xy.min(0) - GRID_SIDE_M
    hi = xy.max(0) + GRID_SIDE_M
    w = int(math.ceil((hi[0] - lo[0]) / GRID_CELL_M))
    h = int(math.ceil((hi[1] - lo[1]) / GRID_CELL_M))
    dev = torch.device(device)
    a = torch.as_tensor(xy[:-1], dtype=torch.float32, device=dev)
    ab = torch.as_tensor(np.diff(xy, axis=0), dtype=torch.float32, device=dev)
    sa = torch.as_tensor(s[:-1], dtype=torch.float32, device=dev)
    l2 = (ab ** 2).sum(1).clamp_min(1e-9)
    n = torch.sqrt(l2)
    gx = lo[0] + (torch.arange(w, device=dev, dtype=torch.float32) + 0.5) * GRID_CELL_M
    gy = lo[1] + (torch.arange(h, device=dev, dtype=torch.float32) + 0.5) * GRID_CELL_M
    p = torch.stack(torch.meshgrid(gx, gy, indexing="xy"), -1).reshape(-1, 2)
    m = len(a)
    first = torch.zeros(m, dtype=torch.bool, device=dev)
    first[0] = True
    last = torch.zeros(m, dtype=torch.bool, device=dev)
    last[-1] = True
    out = torch.empty((p.shape[0], 4), device=dev)
    for c in range(0, p.shape[0], 8192):
        q = p[c:c + 8192]
        rel = q[:, None] - a[None]
        u = (rel * ab[None]).sum(-1) / l2[None]
        u = torch.where(first[None], torch.clamp(u, max=1.0), torch.where(last[None], torch.clamp(u, min=0.0), u.clamp(0.0, 1.0)))
        dist = ((rel - u[..., None] * ab[None]) ** 2).sum(-1)
        i = dist.argmin(1)
        r = torch.arange(len(q), device=dev)
        ui = u[r, i]
        out[c:c + 8192, 0] = sa[i] + ui * n[i]
        out[c:c + 8192, 1] = (ab[i, 0] * rel[r, i, 1] - ab[i, 1] * rel[r, i, 0]) / n[i]
        out[c:c + 8192, 2] = ab[i, 0] / n[i]
        out[c:c + 8192, 3] = ab[i, 1] / n[i]
    return out.reshape(h, w, 4).permute(2, 0, 1)[None].contiguous(), float(lo[0]), float(lo[1])


SD_CHUNK = 16384
SD_SEGMENTS_MAX = 512
_SD_FAR = 1e6


def _sd_chunk(q, a, ab, sa, l2, n, first, last):
    """_sd_field's nearest segment and its (s, d, cos, sin) for cells q [SD_CHUNK, 2] over segments padded
    to SD_SEGMENTS_MAX (padding far away)."""
    rel = q[:, None] - a[None]
    u = (rel * ab[None]).sum(-1) / l2[None]
    u = torch.where(first[None], torch.clamp(u, max=1.0), torch.where(last[None], torch.clamp(u, min=0.0), u.clamp(0.0, 1.0)))
    i = ((rel - u[..., None] * ab[None]) ** 2).sum(-1).argmin(1)
    ri = q - a[i]
    abi = ab[i]
    ui = (ri * abi).sum(-1) / l2[i]
    ui = torch.where(first[i], torch.clamp(ui, max=1.0), torch.where(last[i], torch.clamp(ui, min=0.0), ui.clamp(0.0, 1.0)))
    return torch.stack((sa[i] + ui * n[i], (abi[:, 0] * ri[:, 1] - abi[:, 1] * ri[:, 0]) / n[i], abi[:, 0] / n[i], abi[:, 1] / n[i]), -1)


_sd_chunk_compiled = None


def _sd_field_compiled(xy, s, device):
    """_sd_field through one compiled kernel per SD_CHUNK cells."""
    global _sd_chunk_compiled
    if _sd_chunk_compiled is None:
        _sd_chunk_compiled = torch.compile(_sd_chunk, dynamic=False, fullgraph=True)
    lo = xy.min(0) - GRID_SIDE_M
    hi = xy.max(0) + GRID_SIDE_M
    w = int(math.ceil((hi[0] - lo[0]) / GRID_CELL_M))
    h = int(math.ceil((hi[1] - lo[1]) / GRID_CELL_M))
    dev = torch.device(device)
    m = len(xy) - 1
    pad = SD_SEGMENTS_MAX - m
    a_np = np.concatenate([xy[:-1], np.full((pad, 2), _SD_FAR)])
    ab_np = np.concatenate([np.diff(xy, axis=0), np.tile([[1.0, 0.0]], (pad, 1))])
    flags = np.zeros((2, SD_SEGMENTS_MAX))
    flags[0, 0] = flags[1, m - 1] = 1
    packed = to_device(np.concatenate([a_np.ravel(), ab_np.ravel(), np.concatenate([s[:-1], np.zeros(pad)]), flags.ravel()]),
                       dev, np.float32)
    a, ab, sa, fl = torch.split(packed, [2 * SD_SEGMENTS_MAX, 2 * SD_SEGMENTS_MAX, SD_SEGMENTS_MAX, 2 * SD_SEGMENTS_MAX])
    a, ab, fl = a.view(-1, 2), ab.view(-1, 2), fl.view(2, -1) > 0.5
    l2 = (ab ** 2).sum(1).clamp_min(1e-9)
    n = torch.sqrt(l2)
    gx = lo[0] + (torch.arange(w, device=dev, dtype=torch.float32) + 0.5) * GRID_CELL_M
    gy = lo[1] + (torch.arange(h, device=dev, dtype=torch.float32) + 0.5) * GRID_CELL_M
    p = torch.stack(torch.meshgrid(gx, gy, indexing="xy"), -1).reshape(-1, 2)
    cells = p.shape[0]
    chunks = -(-cells // SD_CHUNK)
    p = torch.cat([p, p[:1].expand(chunks * SD_CHUNK - cells, 2)])
    out = torch.cat([_sd_chunk_compiled(p[c * SD_CHUNK:(c + 1) * SD_CHUNK], a, ab, sa, l2, n, fl[0], fl[1]) for c in range(chunks)])[:cells]
    return out.reshape(h, w, 4).permute(2, 0, 1)[None].contiguous(), float(lo[0]), float(lo[1])


# ---- Stations -----------------------------------------------------------------------------------
def _fill(a):
    """Forward fill, then backward fill, of NaNs; all NaN stays NaN."""
    a = a.copy()
    idx = np.where(np.isfinite(a), np.arange(len(a)), -1)
    np.maximum.accumulate(idx, out=idx)
    ok = idx >= 0
    a[ok] = a[idx[ok]]
    if ok.any() and not ok.all():
        a[~ok] = a[int(np.argmax(ok))]
    return a


def _gap_fill(a, max_gap):
    """Forward fill of NaN runs no longer than max_gap stations that follow a value."""
    a = a.copy()
    k = np.arange(len(a))
    ok = np.isfinite(a)
    j = np.maximum.accumulate(np.where(ok, k, -1))
    fill = ~ok & (j >= 0) & (k - j <= max_gap)
    a[fill] = a[j[fill]]
    return a


@dataclass
class Stations:
    width: np.ndarray
    left: np.ndarray        # adjacent lane centre offsets, NaN: none
    right: np.ndarray
    edge_left: np.ndarray
    edge_right: np.ndarray
    junction: np.ndarray    # bool
    v_ref: np.ndarray
    covered: np.ndarray     # bool: lane data at the station
    own_on: np.ndarray      # bool: the route lane at the station is on the route (scene lane on_route)
    left_on: np.ndarray     # bool: a lane giving the left target there is on the route
    right_on: np.ndarray

    @staticmethod
    def build(pf: PathFrame, scene, chunks=None, lanes_dense=None, q=None) -> "Stations":
        """lanes_dense: lane_points(scene); q: the path frame's (s, d, cos, sin) at its points, each [P]
        (both computed here when not given)."""
        n = len(pf.s)
        width = np.full(n, np.nan)
        left = np.full(n, np.nan)
        right = np.full(n, np.nan)
        junction = np.zeros(n, dtype=bool)
        begin, end = np.full(n, np.inf), np.full(n, -np.inf)
        own_cov = np.zeros(n, dtype=bool)
        on = {0: np.zeros(n, dtype=bool), 1: np.zeros(n, dtype=bool), -1: np.zeros(n, dtype=bool)}
        lanes, dense = lanes_dense or lane_points(scene)
        if dense:
            if q is None:
                allp = np.concatenate([p for p, _ in dense])
                q = [x.cpu().numpy() for x in pf.lookup(torch.as_tensor(allp, dtype=torch.float32, device=pf.field.device))]
            sa, da, ca, sn = (np.asarray(x, dtype=np.float64) for x in q)
            split = np.cumsum([len(p) for p, _ in dense])[:-1]
            parts = list(zip(np.split(sa, split), np.split(da, split), np.split(np.arctan2(sn, ca), split)))
        band_end = {1: {}, -1: {}}     # side (left +1) -> lane index -> the last s it is the adjacent lane at
        for i, (lane, (_, hdg), (s, d, ph)) in enumerate(zip(lanes, dense, parts if dense else [])):
            same = (np.cos(hdg - ph) > math.cos(SAME_HEADING_RAD)) & (np.abs(d) < SAME_OFFSET_M) & (s >= pf.s[0]) & (s <= pf.s[-1])
            if not same.any():
                continue
            lw = float(lane.get("width_m") or LANE_WIDTH_DEFAULT_M)
            ks = np.round((s[same] - pf.s[0]) / STATION_M).astype(int)
            dd = d[same]
            own = np.abs(dd) < 0.35 * lw
            width[ks[own]] = lw
            own_cov[ks[own]] = True
            route_lane = bool(lane.get("on_route"))
            on[0][ks[own]] |= route_lane
            if lane.get("kind") == "junction":
                junction[ks[own]] = True
                np.minimum.at(begin, ks[own], s[same][own])
                np.maximum.at(end, ks[own], s[same][own])
            wl = lw
            l_ok = (dd > ADJ_BAND[0] * wl) & (dd < ADJ_BAND[1] * wl)
            r_ok = (dd < -ADJ_BAND[0] * wl) & (dd > -ADJ_BAND[1] * wl)
            np.fmin.at(left, ks[l_ok], dd[l_ok])
            np.fmax.at(right, ks[r_ok], dd[r_ok])
            for side, ok in ((1, l_ok), (-1, r_ok)):
                on[side][ks[ok]] |= route_lane
                if ok.any():
                    band_end[side][i] = float(s[same][ok].max())
        covered = own_cov.copy()
        width = _fill(width)
        width = np.where(np.isfinite(width), width, LANE_WIDTH_DEFAULT_M)
        if dense:
            # An adjacent lane that diverges (an exit, a fork): its centre line and its successors' carry
            # the side's target on past the adjacent band, where no adjacent lane is left.
            succ = (chunks or lane_chunks(scene))[1]
            dense_of, chunk_of = lane_numbers(scene)
            for side, arr in ((1, left), (-1, right)):
                follow = np.full(n, np.nan)
                todo = collections.deque((i, s_end, 0) for i, s_end in band_end[side].items())
                seen = set()
                while todo:
                    i, s_from, depth = todo.popleft()
                    if i in seen:
                        continue
                    seen.add(i)
                    (_, hdg), (s, d, ph) = dense[i], parts[i]
                    lw = float(lanes[i].get("width_m") or LANE_WIDTH_DEFAULT_M)
                    out = ((np.cos(hdg - ph) > 0.0) & (side * d > ADJ_BAND[1] * lw) & (np.abs(d) < FOLLOW_MAX_M)
                           & (s > s_from) & (s >= pf.s[0]) & (s <= pf.s[-1]))
                    kk = np.round((s[out] - pf.s[0]) / STATION_M).astype(int)
                    (np.fmin if side > 0 else np.fmax).at(follow, kk, d[out])
                    on[side][kk] |= bool(lanes[i].get("on_route"))
                    if depth < FOLLOW_DEPTH:
                        todo += [(dense_of[j], -math.inf, depth + 1) for j in succ[chunk_of[i]] if dense_of[j] >= 0]
                free = ~np.isfinite(arr) & np.isfinite(follow)
                arr[free] = follow[free]
        left, right = _gap_fill(left, 3), _gap_fill(right, 3)
        # Past the lane data the last known neighbours carry on.
        last = int(np.flatnonzero(covered).max()) if covered.any() else -1
        if 0 <= last < n - 1:
            left[last + 1:] = left[last]
            right[last + 1:] = right[last]
        room = np.zeros(n)
        transitions = np.flatnonzero(np.diff(np.r_[False, junction, False]))
        cell = .5*STATION_M
        for first, after in transitions.reshape(-1, 2):
            last = after - 1
            inside = np.minimum((pf.s-begin[first]+cell)/width[first], (end[last]-pf.s+cell)/width[last])
            u = np.clip(.5+inside, 0, 1)
            room = np.maximum(room, JUNCTION_ROOM_M*u*u*u*(10+u*(6*u-15)))
        edge_left = np.where(np.isfinite(left), left + width / 2, width / 2) + room
        edge_right = np.where(np.isfinite(right), right - width / 2, -width / 2) - room
        ego = scene.get("ego") or {}
        v_cap = speed_cap(ego)
        a_lat, decel = curve_rule(ego)
        h = np.unwrap(pf.heading)
        span = int(round(5.0 / STATION_M))
        kappa = np.zeros(n)
        if n > 2 * span:
            kappa[span:-span] = np.abs(h[2 * span:] - h[:-2 * span]) / (2 * span * STATION_M)
        v_curve = np.sqrt(a_lat / np.maximum(kappa, 1e-6))
        v = np.minimum(v_cap, v_curve)
        for k in range(n - 2, -1, -1):
            v[k] = min(v[k], math.sqrt(v[k + 1] ** 2 + 2 * decel * STATION_M))
        return Stations(width, left, right, edge_left, edge_right, junction, v, covered, on[0], on[1], on[-1])


def _cap_ahead(v_ref, s, cap, decel):
    """min(v_ref, cap) with every station able to slow at decel to every later one's."""
    v = np.minimum(np.asarray(v_ref, dtype=np.float64), cap)
    # v_k^2 <= v_j^2 + 2 a (s_j - s_k) for every j >= k: the suffix minimum of v_j^2 + 2 a s_j.
    reach = np.minimum.accumulate((v ** 2 + 2 * decel * s)[::-1])[::-1]
    return np.minimum(v, np.sqrt(np.maximum(reach - 2 * decel * s, 0.0)))


def curves_past(v_ref, s, scene):
    """v_ref [N] at stations s [N] (the drive axle's arc length from its projection) with the scene's curve rows past
    the last station (planning/neural_scene.hpp "curves": the distance from the drive axle along the followed lane, the
    lane's |curvature|): the last station at most the speed that slows at the curve rule's deceleration to each row's
    curve speed sqrt(lateral acceleration / |curvature|) by its distance, the stations before slowing to it. A new
    array; v_ref itself without such a row."""
    s = np.asarray(s, dtype=np.float64)
    far = [(float(r[0]), float(r[1])) for r in scene.get("curves") or [] if len(r) >= 2 and len(s) and float(r[0]) > s[-1] and float(r[1]) > 0]
    if not far:
        return v_ref
    a_lat, decel = curve_rule(scene.get("ego"))
    cap = np.full(len(s), np.inf)
    cap[-1] = min(math.sqrt(a_lat / k + 2 * decel * (d - s[-1])) for d, k in far)
    return _cap_ahead(v_ref, s, cap, decel)


def limit_caps(s, scene):
    """(map cap [N], zone cap [N], deceleration) of the scene's speed_limits at stations s [N] (the drive axle's arc
    length from its projection): from a limit's station (the front bumper LIMIT_SDK_LEAD_M before its map position)
    to the next one, min(set speed, the speed the ego's limit_rule keeps for a map limit) in the map cap or a zone
    row's speed as it is in the zone cap (a limit 0 lowers nothing; inf: no cap); a row past the last station caps
    the last station at the speed that slows to its cap by its station; the deceleration is the rule's
    deceleration_mps2 (PREVIEW_DECEL without it)."""
    s = np.asarray(s, dtype=np.float64)
    caps = {False: np.full(len(s), np.inf), True: np.full(len(s), np.inf)}
    ego = scene.get("ego") or {}
    rule = ego.get("limit_rule")
    decel = _number(rule, "deceleration_mps2", PREVIEW_DECEL)
    v_set = _number(ego, "set_speed", 13.9)
    rows = sorted((float(r[0]) - LIMIT_SDK_LEAD_M, float(r[1]), len(r) >= 3 and r[2] == 1)
                  for r in scene.get("speed_limits") or [] if len(r) >= 2)
    decel = decel if decel > 0 else PREVIEW_DECEL
    for k, (start, lim, zone) in enumerate(rows):
        end = rows[k + 1][0] if k + 1 < len(rows) else np.inf
        if lim > 0:
            cap = min(v_set, lim if zone else limit_speed(lim, rule))
            caps[zone][(s >= start) & (s < end)] = cap
            if len(s) and start > s[-1]:
                caps[zone][-1] = min(caps[zone][-1], math.sqrt(cap ** 2 + 2 * decel * (start - s[-1])))
    return caps[False], caps[True], decel


def limit_ahead(v_ref, s, scene):
    """v_ref [N] at stations s [N] (the drive axle's arc length from its projection) at most limit_caps' caps, and
    before each slowing at its deceleration. A new array; v_ref itself when the scene has no cap."""
    cap_map, cap_zone, decel = limit_caps(s, scene)
    cap = np.minimum(cap_map, cap_zone)
    if not np.isfinite(cap).any():
        return v_ref
    return _cap_ahead(v_ref, np.asarray(s, dtype=np.float64), cap, decel)


VREF_BY = ("set", "limit", "curve", "limit_preview", "zone", "junction", "decel_floor", "accel_limit")


def accel_limit(v_ref, s, s_ego, accel):
    """Forward pass from the axle: after a bottleneck the reference can rise by at most
    2 a ds in squared speed. The time ramp from the actual speed is applied in the rollout."""
    start = int(np.searchsorted(s, s_ego))
    v = v_ref.copy()
    rise = 2 * accel * (s[start:] - s_ego)
    v[start:] = np.sqrt(np.maximum(0, np.minimum.accumulate(v[start:] ** 2 - rise) + rise))
    return v


def decel_floor(v_ref, s, s_ego, v0, scene, a_max):
    """(v_ref [N] at stations s [N] at least the speed of slowing from v0 at the drive axle's station s_ego at a
    constant deceleration, that deceleration): the higher of the limit rule's and the curve rule's, or more where
    that misses a lowest point of v_ref ahead (a station below the one before and not above the one after, the
    last station included), the least that meets every one, at most a_max."""
    s = np.asarray(s, dtype=np.float64)
    v = np.asarray(v_ref, dtype=np.float64)
    ego = scene.get("ego") or {}
    rule = _number(ego.get("limit_rule"), "deceleration_mps2", PREVIEW_DECEL)
    a = max(rule if rule > 0 else PREVIEW_DECEL, curve_rule(ego)[1])
    tol = 1e-6
    if len(v) > 1:
        low = (np.r_[False, v[1:] < v[:-1] - tol] & np.r_[v[:-1] <= v[1:] + tol, True] & (s > s_ego + tol))
        if low.any():
            a = max(a, min(a_max, float(((v0 ** 2 - v[low] ** 2) / (2 * (s[low] - s_ego))).max())))
    floor = np.sqrt(np.maximum(v0 ** 2 - 2 * a * np.maximum(s - s_ego, 0.0), 0.0))
    return np.maximum(v, floor), a


def vref_by(base, limited, final, s, scene):
    """Per station s [N], the index in VREF_BY of what sets the reference speed final [N], from the stations' own
    reference base (Stations.v_ref: the set speed, the rule's speed for the game's limit now, the curve speed; with
    curves_past the curves past the stations),
    limited = limit_ahead(base) and final = junction_ahead(limited): junction where the junction caps lowered it,
    zone or limit_preview where the scene's speed_limits did (zone where the zone rows alone reach as low), else
    curve below speed_cap, else limit when the game's limit is below the set speed, else set."""
    ego = scene.get("ego") or {}
    cap, v_set = speed_cap(ego), _number(ego, "set_speed", 13.9)
    tol = 1e-3
    by = np.where(base < cap - tol, VREF_BY.index("curve"), VREF_BY.index("limit") if cap < v_set - tol else VREF_BY.index("set"))
    if limited is not base:
        _, cap_zone, decel = limit_caps(s, scene)
        zone = _cap_ahead(np.full(len(base), np.inf), np.asarray(s, dtype=np.float64), cap_zone, decel)
        by = np.where(limited < base - tol, np.where(zone <= limited + tol, VREF_BY.index("zone"), VREF_BY.index("limit_preview")), by)
    return np.where(final < limited - tol, VREF_BY.index("junction"), by)


def zone_stations(s, scene, s_front0) -> np.ndarray:
    """Per station s [N] (the drive axle's arc length): whether the front bumper there is in a low-speed zone, a
    speed_limits row of kind 1 from its distance ahead of the front bumper now (front bumper s s_front0) to the
    next row's."""
    rows = sorted((float(r[0]), len(r) >= 3 and r[2] == 1) for r in scene.get("speed_limits") or [] if len(r) >= 2)
    front = np.asarray(s, dtype=np.float64) + SC.EGO_FRONT_M - s_front0
    out = np.zeros(len(front), dtype=bool)
    for k, (start, zone) in enumerate(rows):
        if zone:
            end = rows[k + 1][0] if k + 1 < len(rows) else math.inf
            out |= (front >= start) & (front < end)
    return out


def junction_ahead(v_ref, s, scene):
    """v_ref [N] at stations s [N] (the drive axle's arc length from its projection) with the scene's junction caps:
    at most cap_mps while the drive axle is between d_m and end_m, and before it slowing at the curve rule's
    deceleration (drive_speed's junction speed cap). A new array; v_ref itself without a cap."""
    s = np.asarray(s, dtype=np.float64)
    cap = np.full(len(s), np.inf)
    for j in scene.get("junctions") or []:
        v, a, b = _number(j, "cap_mps", math.inf), _number(j, "d_m", math.nan), _number(j, "end_m", math.nan)
        if math.isfinite(v) and v > 0 and math.isfinite(a) and math.isfinite(b):
            inside = (s >= a) & (s <= b)
            cap[inside] = np.minimum(cap[inside], v)
    if not np.isfinite(cap).any():
        return v_ref
    return _cap_ahead(v_ref, s, cap, curve_rule(scene.get("ego"))[1])


def _chunk_lines(scene):
    """Per lane_chunks chunk (a scene lane with two points or more): the lane and its points without repeats, or
    None when they are fewer than two distinct points."""
    out = []
    for lane in scene.get("lanes") or []:
        if len(lane.get("pts") or []) >= 2:
            line = _polyline(lane["pts"])
            out.append((lane, line if len(line) >= 2 else None))
    return out


def lane_points(scene):
    """The scene's lanes with two distinct points or more and each one's points every STATION_M with headings."""
    kept, dense = [], []
    for lane, line in _chunk_lines(scene):
        if line is not None:
            kept.append(lane)
            dense.append(_densify(line, STATION_M))
    return kept, dense


def lane_numbers(scene):
    """(per lane_chunks chunk its index in lane_points or -1 under two distinct points, per lane_points lane its
    chunk)."""
    dense_of, chunk_of = [], []
    for c, (_, line) in enumerate(_chunk_lines(scene)):
        dense_of.append(-1 if line is None else len(chunk_of))
        if line is not None:
            chunk_of.append(c)
    return dense_of, chunk_of


# ---- Objects ------------------------------------------------------------------------------------
def lane_arrays(scene):
    """Every scene lane of two points or more as a chunk, its points [n, 2]."""
    return [np.asarray(l["pts"], dtype=np.float64).reshape(-1, 2) for l in scene.get("lanes") or [] if len(l.get("pts") or []) >= 2]


def lane_chunks(scene):
    """Every scene lane's points as a chunk and each chunk's successors (traj/scorer.py lanes_of)."""
    return chunk_successors(lane_arrays(scene))


def chunk_successors(chunks):
    """(chunks, each chunk's successors): the chunks starting at its end, straightest first."""
    if not chunks:
        return [], []
    first = np.array([c[0] for c in chunks])
    last = np.array([c[-1] for c in chunks])
    h_in = np.array([math.atan2(*(c[1] - c[0])[::-1]) for c in chunks])
    h_out = np.array([math.atan2(*(c[-1] - c[-2])[::-1]) for c in chunks])
    gap = np.linalg.norm(last[:, None] - first[None], axis=-1)
    turn = np.abs(SC.S.wrap(h_in[None] - h_out[:, None]))
    np.fill_diagonal(gap, np.inf)
    succ = [sorted(np.flatnonzero((gap[i] < SC.LANE_JOIN_M) & (turn[i] < SC.LANE_TURN_RAD)), key=lambda j, i=i: turn[i, j])
            for i in range(len(chunks))]
    return chunks, succ


def match_reversed(segments, lanes, x, y, yaw):
    """Use a nearby road's curvature for an unmapped opposing lane. Junction curves have a direction
    and offer no evidence about the opposite lane. Return the match in the road chunk reversed."""
    a, ab, chunk, index = segments
    seg = (ab ** 2).sum(1)
    ok = seg > 1e-9
    t = ((x - a[:, 0]) * ab[:, 0] + (y - a[:, 1]) * ab[:, 1]) / np.maximum(seg, 1e-9)
    u = np.clip(t, 0.0, 1.0)
    d = np.where(ok, np.hypot(a[:, 0] + u * ab[:, 0] - x, a[:, 1] + u * ab[:, 1] - y), np.inf)
    i = int(np.argmin(d))
    c = int(chunk[i])
    n = int((chunk == c).sum())
    past = (index[i] == 0 and -t[i] * math.sqrt(seg[i]) > SC.LANE_JOIN_M
            or index[i] == n - 1 and (t[i] - 1) * math.sqrt(seg[i]) > SC.LANE_JOIN_M)
    width = float(lanes[c].get("width_m") or LANE_WIDTH_DEFAULT_M)
    if (not ok[i] or past or lanes[c].get("kind") == "junction" or d[i] > 1.5 * width
            or math.cos(math.atan2(ab[i, 1], ab[i, 0]) - yaw) > -math.cos(SC.LANE_HEADING_RAD)):
        return None
    lat = -(ab[i, 0] * (y - a[i, 1]) - ab[i, 1] * (x - a[i, 0])) / math.sqrt(seg[i])
    return c, n - 1 - int(index[i]), a[i] + u[i] * ab[i], lat


def predict_objects(scene, times, chunks=None, keep=None, matched=None):
    """Hypotheses: centres [H, T, 2], yaw [H, T], half sizes [H, 2] (along, across), owner [H], speed [H].
    keep: per object row (chunk, half width) of its lane before or None (SC._match); matched: a list that
    gets per object row its match along a lane, (chunk, projection [2]) or None."""
    rows = [o for o in scene.get("objects") or [] if len(o) >= 8]
    times = np.asarray(times, dtype=np.float64)
    lanes = [l for l in scene.get("lanes") or [] if len(l.get("pts") or []) >= 2]
    chunks, succ = chunks or lane_chunks(scene)
    segments = SC._segments(chunks) if chunks else None
    back = None
    cen, yaw, half, owner, speed = [], [], [], [], []
    for o, r in enumerate(rows):
        x, y, h, v, length, width, a = (float(r[i]) for i in range(7))
        length = length if length > 0.1 else SC.OBJ_DEFAULT_M[0]
        width = width if width > 0.1 else SC.OBJ_DEFAULT_M[1]
        s = SC.travel(v, a, times)
        start = SC._match(segments, x, y, h, keep[o] if keep is not None else None) if chunks else None
        if matched is not None:
            matched.append(None if start is None else (start[0], np.asarray(start[2], dtype=np.float64)))
        on = (chunks, succ)
        if start is None and chunks:
            start = match_reversed(segments, lanes, x, y, h)
            if start is not None:
                if back is None:
                    reverse_chunks, reverse_succ = chunk_successors([c[::-1] for c in chunks])
                    back = (reverse_chunks, [[j for j in nxt if lanes[j].get("kind") != "junction"] for nxt in reverse_succ])
                on = back
        lines = SC._branches(*on, start, float(s[-1]) if len(s) else 0.0) if start else []
        if not lines:
            start = None
            lines = [np.array([[x, y], [x + math.cos(h), y + math.sin(h)]])]
        for line in lines:
            p, hh = SC._along(line, s)
            if start is None:
                hh = np.full(len(times), h)
            else:
                p = p + start[3] * np.stack([-np.sin(hh), np.cos(hh)], -1)
            cen.append(p)
            yaw.append(hh)
            half.append((0.5 * length, 0.5 * width))
            owner.append(o)
            speed.append(max(v, 0.0))
    if not cen:
        return np.zeros((0, len(times), 2)), np.zeros((0, len(times))), np.zeros((0, 2)), np.zeros(0, int), np.zeros(0)
    return np.array(cen), np.array(yaw), np.array(half), np.array(owner), np.array(speed)


def to_world(pose, xy):
    """Ego frame points [n, 2] in the world of the scene pose (x, y, yaw)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    xy = np.asarray(xy, dtype=np.float64).reshape(-1, 2)
    return np.column_stack((pose[0] + xy[:, 0] * c - xy[:, 1] * s, pose[1] + xy[:, 0] * s + xy[:, 1] * c))


def to_ego(pose, xy):
    """World points [n, 2] in the ego frame of the scene pose (x, y, yaw)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    xy = np.asarray(xy, dtype=np.float64).reshape(-1, 2) - np.asarray(pose[:2], dtype=np.float64)
    return np.column_stack((xy[:, 0] * c + xy[:, 1] * s, -xy[:, 0] * s + xy[:, 1] * c))


def lane_keep(scene, memory):
    """Per object row of the scene, (chunk, half width) of the lane it matched in the last scene, or None. memory:
    object id -> (its projection on that lane, the lane piece's last point), world. The lanes come anew each scene,
    so the piece is found again as the chunk that passes within SC.LANE_JOIN_M of both points."""
    rows = [o for o in scene.get("objects") or [] if len(o) >= 8]
    pose = scene.get("pose")
    lanes = [l for l in scene.get("lanes") or [] if len(l.get("pts") or []) >= 2]
    out = [None] * len(rows)
    if not memory or pose is None or not lanes:
        return out
    a, ab, chunk, _ = SC._segments([np.asarray(l["pts"], dtype=np.float64).reshape(-1, 2) for l in lanes])
    seg = np.maximum((ab ** 2).sum(1), 1e-9)

    def gap(p):
        u = np.clip(((p[0] - a[:, 0]) * ab[:, 0] + (p[1] - a[:, 1]) * ab[:, 1]) / seg, 0.0, 1.0)
        per = np.full(len(lanes), np.inf)
        np.minimum.at(per, chunk, np.hypot(a[:, 0] + u * ab[:, 0] - p[0], a[:, 1] + u * ab[:, 1] - p[1]))
        return per

    for o, r in enumerate(rows):
        m = memory.get(int(r[8]))
        if m is None:
            continue
        q, e = to_ego(pose, np.asarray(m))
        both = np.maximum(gap(q), gap(e))
        c = int(np.argmin(both))
        if both[c] < SC.LANE_JOIN_M:
            out[o] = (c, 0.5 * float(lanes[c].get("width_m") or LANE_WIDTH_DEFAULT_M))
    return out


def lane_memory(scene, matched):
    """lane_keep's memory for the next scene from this scene's matches (predict_objects' matched)."""
    rows = [o for o in scene.get("objects") or [] if len(o) >= 8]
    pose = scene.get("pose")
    if pose is None:
        return {}
    lanes = [l for l in scene.get("lanes") or [] if len(l.get("pts") or []) >= 2]
    out = {}
    for r, m in zip(rows, matched):
        if m is not None:
            out[int(r[8])] = to_world(pose, [m[1], lanes[m[0]]["pts"][-1]])
    return out


def past_of(scene, row):
    """The object's past positions from the scene's objects_past, oldest first: [(dt, x, y, heading)]."""
    rows = (scene.get("objects_past") or {}).get(str(int(row[8]))) or []
    return sorted((float(p[0]), float(p[1]), float(p[2]), float(p[3])) for p in rows if len(p) >= 4)


def path_at(pf, s):
    """Points [n, 2] and headings [n] of the path frame's stations at s [n], straight on past both ends."""
    s = np.asarray(s, dtype=np.float64)
    c = np.clip(s, pf.s[0], pf.s[-1])
    k = np.clip(np.searchsorted(pf.s, c, side="right") - 1, 0, len(pf.s) - 2)
    u = ((c - pf.s[k]) / np.maximum(pf.s[k + 1] - pf.s[k], 1e-9))[:, None]
    xy = pf.xy[k] * (1 - u) + pf.xy[k + 1] * u
    hd = np.where(s > pf.s[-1], pf.heading[-1], np.where(s < pf.s[0], pf.heading[0], pf.heading[k]))
    over = (s - c)[:, None]
    return xy + over * np.stack((np.cos(hd), np.sin(hd)), -1), hd


def _before(chunks, c, used):
    """The chunks not in used that end within SC.LANE_JOIN_M of chunk c's start and turn less than SC.LANE_TURN_RAD
    into it (the chunks c is a successor of, chunk_successors): chunk -> turn."""
    h_in = math.atan2(*(chunks[c][1] - chunks[c][0])[::-1])
    out = {}
    for j, p in enumerate(chunks):
        if j in used or math.hypot(*(p[-1] - chunks[c][0])) >= SC.LANE_JOIN_M:
            continue
        turn = abs(math.remainder(h_in - math.atan2(*(p[-1] - p[-2])[::-1]), 2 * math.pi))
        if turn < SC.LANE_TURN_RAD:
            out[j] = turn
    return out


def _gap(xy, pts):
    """The distance from the point xy [2] to the polyline pts [n, 2]."""
    a, ab = pts[:-1], np.diff(pts, axis=0)
    u = np.clip(((xy - a) * ab).sum(1) / np.maximum((ab ** 2).sum(1), 1e-9), 0.0, 1.0)
    return float(np.hypot(*(a + u[:, None] * ab - xy).T).min())


def route_line(scene):
    """The route line led back from its first point along the followed lane chain (the scene's lanes of rel 0:
    the piece the first point lies on, within SC.LANE_JOIN_M, then before each piece the one it follows (_before),
    the straightest): points [n, 2] from the oldest; None without a route line."""
    route = np.asarray(scene.get("route") or [], dtype=np.float64).reshape(-1, 2)
    if len(route) < 2:
        return None
    chain = [np.asarray(l["pts"], dtype=np.float64).reshape(-1, 2) for l in scene.get("lanes") or []
             if l.get("rel") == 0 and len(l.get("pts") or []) >= 2]
    if not chain:
        return _polyline(route)
    a, ab, chunk, index = SC._segments(chain)
    u = np.clip(((route[0] - a) * ab).sum(1) / np.maximum((ab ** 2).sum(1), 1e-9), 0.0, 1.0)
    gap = np.hypot(*(a + u[:, None] * ab - route[0]).T)
    k = int(np.argmin(gap))
    if gap[k] >= SC.LANE_JOIN_M:
        return _polyline(route)
    c = int(chunk[k])
    behind = [chain[c][:int(index[k]) + 1]]
    used = {c}
    while turn := _before(chain, c, used):
        c = min(turn, key=turn.get)
        behind.insert(0, chain[c][:-1])
        used.add(c)
    return _polyline(np.concatenate(behind + [route]))


def lane_behind(chunks, c, xy):
    """Chunk c led back to the point xy (an object's oldest past position): before each piece the one it follows
    (_before) nearest xy, the straightest of equals, until the line starts no later than xy's foot on it or no piece
    is before it: points [n, 2] from the oldest."""
    line, used = _polyline(chunks[c]), {c}
    while project(xy[None], line)[0][0] < 0.0 and (turn := _before(chunks, c, used)):
        c = min(turn, key=lambda j: (_gap(xy, chunks[j]), turn[j]))
        line = _polyline(np.concatenate([chunks[c][:-1], line]))
        used.add(c)
    return line


def lateral_rate(scene, row, match=None, chunks=None):
    """The object's offset rate from its lane (m/s, left +) that its past supports: each position's offset on the
    lane it matched (match: its chunk and projection, as predict_objects' matched) led back by lane_behind to its
    oldest past position, or without a match on route_line; the least-squares slope of its offsets over its past
    positions and now, less the slope's standard error toward 0 (0 when the error is larger); with one past
    position the slope through it and now. Positions beyond either end of the line are left out; 0 when now is,
    or no past position is left. chunks: lane_arrays(scene), the chunks match counts in."""
    past = [p for p in past_of(scene, row) if p[0] < 0]
    if not past:
        return 0.0
    if match is not None:
        line = lane_behind(lane_arrays(scene) if chunks is None else chunks, int(match[0]), np.array(past[0][1:3]))
    else:
        line = route_line(scene)
    if line is None:
        return 0.0
    s, d, _ = project(np.array([[p[1], p[2]] for p in past] + [[float(row[0]), float(row[1])]]), line)
    inside = (s >= 0.0) & (s <= float(np.hypot(*np.diff(line, axis=0).T).sum()))
    if not inside[-1] or inside.sum() < 2:
        return 0.0
    t = np.array([p[0] for p in past] + [0.0])[inside]
    d = d[inside]
    tc = t - t.mean()
    sxx = float((tc ** 2).sum())
    slope = float((tc * (d - d.mean())).sum()) / sxx
    if len(t) < 3:
        return slope
    resid = d - d.mean() - slope * tc
    se = math.sqrt(float((resid ** 2).sum()) / (len(t) - 2) / sxx)
    return math.copysign(max(abs(slope) - se, 0.0), slope)


def lane_keeping(pf, s0, d0, rate, dist, times):
    """A hypothesis along the path from s0 (path frame s) at offset d0 moved by rate (m/s, left +) at most
    LANE_WIDTH_DEFAULT_M, dist [T] along: centres [T, 2], headings [T], s [T], offsets [T]."""
    s = s0 + np.asarray(dist, dtype=np.float64)
    d = d0 + np.clip(rate * np.asarray(times, dtype=np.float64), -LANE_WIDTH_DEFAULT_M, LANE_WIDTH_DEFAULT_M)
    p, hd = path_at(pf, s)
    return p + d[:, None] * np.stack((-np.sin(hd), np.cos(hd)), -1), hd, s, d


def follow_unmatched(scene, times, cen, yaw, owner, pf, matched=None):
    """predict_objects' hypothesis for an object no lane takes (its one hypothesis, the heading held) replaced:
    one going the path's way (heading within SAME_HEADING_RAD at its offset, nearer than SAME_OFFSET_M) along
    the path at its offset, moved by its past offset rate by at most LANE_WIDTH_DEFAULT_M; any other on the circle
    of its past. Matched forward lanes, including straight ones, already provide their own hypothesis."""
    rows = [o for o in scene.get("objects") or [] if len(o) >= 8]
    if not len(cen) or not rows:
        return cen, yaw
    n_of = np.bincount(owner, minlength=len(rows))
    cen, yaw = cen.copy(), yaw.copy()
    for h in range(len(cen)):
        o = int(owner[h])
        r = rows[o]
        x, y, hd, v, a = float(r[0]), float(r[1]), float(r[2]), float(r[3]), float(r[6])
        if (matched is not None and matched[o] is not None) or n_of[o] != 1 or not np.all(yaw[h] == hd):
            continue
        dist = SC.travel(v, a, times)
        s0, d0, ph = project(np.array([[x, y]]), pf.xy)
        if math.cos(hd - ph[0]) > math.cos(SAME_HEADING_RAD) and abs(d0[0]) < SAME_OFFSET_M:
            rate = lateral_rate(scene, r)
            cen[h], yaw[h], _, _ = lane_keeping(pf, pf.s[0] + s0[0], d0[0], rate, dist, times)
            continue
        past = past_of(scene, r)
        if not past:
            continue
        pts = np.array([[p[1], p[2]] for p in past] + [[x, y]])
        went = float(np.hypot(*np.diff(pts, axis=0).T).sum())
        if went <= 0.0:
            continue
        k = math.remainder(hd - past[0][3], 2 * math.pi) / went
        turn = hd + k * dist
        if abs(k) * float(dist[-1]) < 1e-9:
            continue
        cen[h] = np.stack((x + (np.sin(turn) - math.sin(hd)) / k, y - (np.cos(turn) - math.cos(hd)) / k), -1)
        yaw[h] = turn
    return cen, yaw


@dataclass
class Raster:
    """Occupancy frames [F, H, W] uint8 (bit 0 exact time, bit 1 within the conflict margin) about the
    ego frame, frame f at time f * dt, and per cell the first frame [H, W] any hypothesis covers it
    (NEVER: none)."""
    occ: torch.Tensor
    x0: float
    y0: float
    cell: float
    first: torch.Tensor

    NEVER = 32767

    def _index(self, xy):
        _, h, w = self.occ.shape
        ix = torch.floor((xy[..., 0] - self.x0) / self.cell).long()
        iy = torch.floor((xy[..., 1] - self.y0) / self.cell).long()
        inside = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
        return iy.clamp(0, h - 1) * w + ix.clamp(0, w - 1), inside

    def at(self, xy: torch.Tensor, frame: torch.Tensor) -> torch.Tensor:
        """Values at points [..., 2] in frames [...] (broadcast); 0 outside."""
        f, h, w = self.occ.shape
        cell, inside = self._index(xy)
        flat = frame.clamp(max=f - 1) * (h * w) + cell
        return torch.where(inside, self.occ.reshape(-1)[flat], torch.zeros_like(flat, dtype=self.occ.dtype))

    def first_at(self, xy: torch.Tensor) -> torch.Tensor:
        """The first covered frame at points [..., 2]; NEVER outside."""
        cell, inside = self._index(xy)
        return torch.where(inside, self.first.reshape(-1)[cell], torch.full_like(cell, self.NEVER, dtype=self.first.dtype))


def raster_buffers(device, frames: int, x_range=RASTER_X, y_range=RASTER_Y, cell=RASTER_CELL_M):
    """build_raster's device memory kept from one scene to the next (CUDA with the Triton kernels and at most
    raster_kernel.FRAMES_MAX frames), else None."""
    dev = torch.device(device)
    if dev.type != "cuda":
        return None
    from . import raster_kernel as RK
    if frames > RK.FRAMES_MAX:
        return None
    w = int(round((x_range[1] - x_range[0]) / cell))
    h = int(round((y_range[1] - y_range[0]) / cell))
    return RK.RasterBuffers(dev, frames, h, w, Raster.NEVER)


def build_raster(cen, yaw, half, crossing, dt, inflate, device, x_range=RASTER_X, y_range=RASTER_Y, cell=RASTER_CELL_M,
                 buffers=None) -> Raster:
    """cen [H, F, 2], yaw [H, F], half [H, 2], crossing [H] bool; frame f at time f * dt (f = 0 now). Boxes
    grown by inflate (the ego circles' radius) on every side. buffers: raster_buffers(...) for F frames; the
    raster is then built in them by raster_kernel, and the next build overwrites it."""
    dev = torch.device(device)
    w = int(round((x_range[1] - x_range[0]) / cell))
    h = int(round((y_range[1] - y_range[0]) / cell))
    n_h, n_f = cen.shape[:2] if len(cen) else (0, 0)
    if n_h == 0:
        if buffers is not None:
            return Raster(buffers.empty_occ, x_range[0], y_range[0], cell, buffers.empty_first)
        return Raster(torch.zeros((1, h, w), dtype=torch.uint8, device=dev), x_range[0], y_range[0], cell,
                      torch.full((h, w), Raster.NEVER, dtype=torch.int16, device=dev))
    n = n_h * n_f
    half_w = np.round(conflict_margin(np.arange(n_f) * dt) / dt).astype(int)
    reach = int(math.ceil(float(np.hypot(half[:, 0] + inflate, half[:, 1] + inflate).max()) / cell)) + 1
    if buffers is not None and buffers.key == (n_f, h, w):
        from . import raster_kernel as RK
        packed = to_device(np.concatenate([np.asarray(cen, dtype=np.float64).ravel(), np.asarray(yaw, dtype=np.float64).ravel(), half[:, 0] + inflate,
                                           half[:, 1] + inflate, np.asarray(crossing, dtype=np.float64)]), dev, np.float32)
        c, a, hl, hw, crossing_t = torch.split(packed, [2 * n, n, n_h, n_h, n_h])
        cs = torch.stack((torch.cos(a), torch.sin(a)), -1)
        occ, first = RK.build(buffers, c, cs, hl, hw, crossing_t, half_w, dt, reach, x_range[0], y_range[0], cell, Raster.NEVER)
        return Raster(occ, x_range[0], y_range[0], cell, first)
    hi_lo = np.concatenate([np.minimum(n_f, np.arange(n_f) + half_w + 1), np.maximum(0, np.arange(n_f) - half_w)])
    packed = to_device(np.concatenate([np.asarray(cen, dtype=np.float64).ravel(), np.asarray(yaw, dtype=np.float64).ravel(), half[:, 0] + inflate,
                                       half[:, 1] + inflate, np.asarray(crossing, dtype=np.float64), hi_lo]), dev, np.float32)
    c, a, hl, hw, crossing_t, hi_lo_t = torch.split(packed, [2 * n, n, n_h, n_h, n_h, 2 * n_f])
    hi, lo = hi_lo_t.long().view(2, n_f)
    c, a, hl, hw = c.view(n_h, n_f, 2), a.view(n_h, n_f), hl[:, None], hw[:, None]
    off = torch.arange(-reach, reach + 1, device=dev)
    oy, ox = torch.meshgrid(off, off, indexing="ij")
    ix = torch.floor((c[..., 0] - x_range[0]) / cell).long()[..., None] + ox.reshape(-1)
    iy = torch.floor((c[..., 1] - y_range[0]) / cell).long()[..., None] + oy.reshape(-1)
    px = x_range[0] + (ix.float() + 0.5) * cell - c[..., 0:1]
    py = y_range[0] + (iy.float() + 0.5) * cell - c[..., 1:2]
    ca, sa = torch.cos(a)[..., None], torch.sin(a)[..., None]
    along = px * ca + py * sa
    across = -px * sa + py * ca
    inside = (along.abs() <= hl[..., None]) & (across.abs() <= hw[..., None]) & (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
    frame = torch.arange(n_f, device=dev)[None, :, None].expand_as(ix)
    flat = (frame * h + iy.clamp(0, h - 1)) * w + ix.clamp(0, w - 1)
    # Points outside a box go to one spare element past the frames.
    size = n_f * h * w
    exact = torch.zeros(size + 1, dtype=torch.uint8, device=dev)
    exact.index_fill_(0, torch.where(inside, flat, size).reshape(-1), 1)
    exact = exact[:size].view(n_f, h, w)
    sel = inside & (crossing_t > 0.5)[:, None, None]
    # Margin: occupied by a crossing hypothesis at any frame within conflict_margin(t) of t; prefix[0] = 0.
    cross = torch.zeros(size + h * w + 1, dtype=torch.uint8, device=dev)
    cross.index_fill_(0, torch.where(sel, flat + h * w, size + h * w).reshape(-1), 1)
    cross = cross[:size + h * w].view(n_f + 1, h, w)
    assert n_f < 256
    prefix = torch.cumsum(cross, 0, dtype=torch.uint8)
    occ = exact | ((prefix[hi] != prefix[lo]).to(torch.uint8) << 1)
    first = torch.where(exact.amax(0) > 0, exact.argmax(0).to(torch.int16), torch.full((h, w), Raster.NEVER, dtype=torch.int16, device=dev))
    return Raster(occ, x_range[0], y_range[0], cell, first)


# ---- Stops and lights ---------------------------------------------------------------------------
@dataclass
class Line:
    s: float                  # the front bumper's s at the line
    windows: list             # [(start, end, "red" | "amber")]; a stop line: [(0, inf, "red")]
    stopped_for: bool
    kind: str


def stop_lines(scene, s_front0: float, route_reach: float, scene_reach: float):
    """The stop in force, the light tokens ahead and the route line's end (when it ends short)."""
    out = []
    stop = scene.get("stop") or {}
    reason, dist = int(stop.get("reason", 0)), float(stop.get("distance_m", -1.0))
    paired = False
    for row in scene.get("lights") or []:
        d, state, rem = float(row[0]), int(row[1]), float(row[2])
        if d < -1.0:
            continue
        stopped_for = reason == 1 and dist >= 0 and abs(d - dist) <= SC.LIGHT_PAIR_M
        paired |= stopped_for
        # SignalStop owns an active stop, which the longitudinal controller also sees.
        # Re-evaluate on the next observation. A countdown cannot release it early in policy alone.
        windows = [(0.0, math.inf, "red")] if stopped_for else SC.light_windows(
            state, rem if rem >= 0 else math.nan, False)
        if windows:
            out.append(Line(s_front0 + d, windows, stopped_for, "light"))
    if reason > 0 and dist >= 0 and not (reason == 1 and paired):
        out.append(Line(s_front0 + dist, [(0.0, math.inf, "red")], True, SC.S.STOP_REASONS[reason] if reason < len(SC.S.STOP_REASONS) else "stop"))
    if route_reach < scene_reach - 2 * STATION_M:
        out.append(Line(route_reach + SC.EGO_FRONT_M - ROUTE_END_MARGIN_M, [(0.0, math.inf, "red")], True, "route_end"))
    return out
