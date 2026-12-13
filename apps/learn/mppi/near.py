"""The near occupancy grid of a road scene: the scene field "near", its signed distance field on the
device, the static obstacle cost of the road MPPI and the detour of a lateral target the grid blocks.

Scene field, in the scene's ego frame (x forward from the drive axle, y left):

  "near": {"cell": 0.25, "x": x0, "y": y0, "yaw": a, "nx": W, "ny": H, "bits": "<base64>"}

Cell (i, j) is the square centred at (x0, y0) + R(a) ((i + 0.5) cell, (j + 0.5) cell). Bit j W + i of the
decoded bytes, most significant bit of each byte first, is 1 for an obstacle and 0 for free or unknown.
Outside the grid nothing is known and nothing costs.

from_world() cuts the field out of a world-aligned map of cell-sized squares (perception/local_map.hpp
LocalObstacleMap): the map's cells that overlap the ego rectangle WINDOW_X x WINDOW_Y, as their bounding
block, a = -(ego yaw), so no cell is resampled.
"""
from __future__ import annotations

import base64
import math
from dataclasses import dataclass

import numpy as np
import torch

CELL_M = 0.25
NEAR_MAX = 336                 # up to 73 x 40 m at any yaw (B-double), 0.25 m cells
SDF_MAX_M = 6.0
WINDOW_X = (-15.0, 50.0)
WINDOW_Y = (-20.0, 20.0)
OFFSETS = np.arange(-12.0, 12.0 + 1e-9, 0.25)   # the detour's candidate lateral lines about the route line


@dataclass
class Near:
    bits: np.ndarray    # uint8, at least ceil(nx ny / 8) bytes
    nx: int
    ny: int
    x0: float
    y0: float
    yaw: float
    cell: float

    def contains(self, xy: np.ndarray) -> np.ndarray:
        """Stations within this grid in the ego frame."""
        dx, dy = xy[:, 0] - self.x0, xy[:, 1] - self.y0
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        u, v = c * dx + s * dy, c * dy - s * dx
        return (u >= 0) & (u < self.nx * self.cell) & (v >= 0) & (v < self.ny * self.cell)

    def occupancy(self) -> np.ndarray:
        """[ny, nx] bool."""
        return np.unpackbits(self.bits)[:self.nx * self.ny].reshape(self.ny, self.nx).astype(bool)


def decode(obj) -> Near | None:
    """The scene's "near" field, or None when it is missing or does not hold nx ny bits."""
    if not isinstance(obj, dict):
        return None
    try:
        nx, ny, cell = int(obj["nx"]), int(obj["ny"]), float(obj["cell"])
        bits = np.frombuffer(base64.b64decode(obj["bits"]), dtype=np.uint8).copy()
        x0, y0, yaw = float(obj["x"]), float(obj["y"]), float(obj["yaw"])
    except (KeyError, TypeError, ValueError):
        return None
    if nx <= 0 or ny <= 0 or not cell > 0 or len(bits) * 8 < nx * ny:
        return None
    return Near(bits, nx, ny, x0, y0, yaw, cell)


def encode(occ: np.ndarray, x0: float, y0: float, yaw: float, cell: float = CELL_M) -> dict:
    occ = np.asarray(occ, dtype=bool)
    ny, nx = occ.shape
    return {"cell": cell, "x": round(float(x0), 4), "y": round(float(y0), 4), "yaw": round(float(yaw), 6), "nx": int(nx), "ny": int(ny),
            "bits": base64.b64encode(np.packbits(occ.reshape(-1)).tobytes()).decode("ascii")}


def from_world(occ_world: np.ndarray, gx0: float, gy0: float, cell: float, pose, window_x=WINDOW_X, window_y=WINDOW_Y) -> dict:
    """The near field of a world-aligned grid occ_world [rows j, columns i] whose cell (i, j) spans
    [gx0 + i cell, gx0 + (i + 1) cell) x [gy0 + j cell, ...), for the drive axle at pose (x, y, yaw)."""
    px, py, pyaw = (float(v) for v in pose)
    c, s = math.cos(pyaw), math.sin(pyaw)
    u = np.array([window_x[0], window_x[1], window_x[0], window_x[1]])
    v = np.array([window_y[0], window_y[0], window_y[1], window_y[1]])
    wx, wy = px + u * c - v * s, py + u * s + v * c
    i0, j0 = int(math.floor((wx.min() - gx0) / cell)), int(math.floor((wy.min() - gy0) / cell))
    i1, j1 = int(math.floor((wx.max() - gx0) / cell)), int(math.floor((wy.max() - gy0) / cell))
    nx, ny = i1 - i0 + 1, j1 - j0 + 1
    block = np.zeros((ny, nx), dtype=bool)
    h, w = occ_world.shape
    a0, a1, b0, b1 = max(i0, 0), min(i1 + 1, w), max(j0, 0), min(j1 + 1, h)
    if a0 < a1 and b0 < b1:
        block[b0 - j0:b1 - j0, a0 - i0:a1 - i0] = occ_world[b0:b1, a0:a1]
    ox, oy = gx0 + i0 * cell - px, gy0 + j0 * cell - py
    return encode(block, ox * c + oy * s, -ox * s + oy * c, math.remainder(-pyaw, 2 * math.pi), cell)


# ---- on the device -------------------------------------------------------------------------------
_SHIFTS = None


def occupancy_tensor(near: Near, device, side: int | None = None) -> torch.Tensor:
    """[ny, nx] bool on the device from the packed bits (one small upload); side: a zero [side, side]
    buffer with the grid in its corner."""
    global _SHIFTS
    dev = torch.device(device)
    if _SHIFTS is None or _SHIFTS.device != dev:
        _SHIFTS = torch.arange(7, -1, -1, dtype=torch.uint8, device=dev)
    b = torch.as_tensor(near.bits[:(near.nx * near.ny + 7) // 8]).to(dev)
    occ = ((b[:, None] >> _SHIFTS) & 1).reshape(-1)[:near.nx * near.ny].view(near.ny, near.nx).bool()
    if side is None:
        return occ
    buf = torch.zeros((side, side), dtype=torch.bool, device=dev)
    buf[:near.ny, :near.nx] = occ
    return buf


def _row_nearest_sq(mask: torch.Tensor) -> torch.Tensor:
    """Squared distance in cells from each cell to the nearest True cell of the same row."""
    h, w = mask.shape
    idx = torch.arange(w, device=mask.device, dtype=torch.float32).expand(h, w)
    big = float(4 * (w + mask.shape[0]) ** 2)
    left = torch.where(mask, idx, torch.full_like(idx, -1e9)).cummax(dim=1).values
    right = torch.where(mask, idx, torch.full_like(idx, 1e9)).flip(1).cummin(dim=1).values.flip(1)
    g = torch.minimum((idx - left) ** 2, (right - idx) ** 2)
    return torch.clamp(g, max=big)


def edt_sq(mask: torch.Tensor, max_cells: int | None = None) -> torch.Tensor:
    """Squared Euclidean distance (in cells, between cell centres) to the nearest True cell.

    Separable: the row pass by running min/max of indices, the column pass as a minimum over row
    shifts of up to max_cells. Exact where the distance is at most max_cells (the nearest cell is at
    most that many rows away); elsewhere at least max_cells^2. None: every shift, exact everywhere.
    """
    g = _row_nearest_sq(mask)
    h = mask.shape[0]
    r = h - 1 if max_cells is None else min(int(max_cells), h - 1)
    out = g.clone()
    for k in range(1, r + 1):
        k2 = float(k * k)
        out[k:] = torch.minimum(out[k:], g[:-k] + k2)
        out[:-k] = torch.minimum(out[:-k], g[k:] + k2)
    return out


def field(occ: torch.Tensor, cell: float = CELL_M, max_m: float = SDF_MAX_M) -> torch.Tensor:
    """Signed distance from a cell centre to the nearest
    blocked cell's centre less half a cell, negative inside, clamped to +-max_m."""
    cells = int(math.ceil(max_m / cell)) + 1
    half = cell / 2
    out = torch.sqrt(edt_sq(occ, cells)) * cell - half
    ins = torch.sqrt(edt_sq(~occ, cells)) * cell - half
    return torch.where(occ, -ins, out).clamp(-max_m, max_m)


def meta(near: Near, device) -> torch.Tensor:
    return torch.tensor([near.x0, near.y0, math.cos(near.yaw), math.sin(near.yaw), near.nx, near.ny, near.cell],
                        dtype=torch.float32, device=device)


def lookup(fld: torch.Tensor, m: torch.Tensor, xy: torch.Tensor) -> torch.Tensor:
    """The field at ego points xy [..., 2]: bilinear between cell centres, clamped to the grid's true
    nx, ny (fld may be a larger buffer with the grid in its corner); SDF_MAX_M outside the grid."""
    x0, y0, c, s, nx, ny, cell = m.unbind()
    dx, dy = xy[..., 0] - x0, xy[..., 1] - y0
    u, v = (c * dx + s * dy) / cell, (c * dy - s * dx) / cell
    inside = (u >= 0) & (u <= nx) & (v >= 0) & (v <= ny)
    fi = (u - 0.5).clamp(min=0.0).minimum(nx - 1)
    fj = (v - 0.5).clamp(min=0.0).minimum(ny - 1)
    i0, j0 = fi.floor(), fj.floor()
    ax, ay = fi - i0, fj - j0
    i0, j0 = i0.long(), j0.long()
    i1, j1 = (i0 + 1).minimum((nx - 1).long()), (j0 + 1).minimum((ny - 1).long())
    flat = fld.reshape(-1)
    side = fld.shape[-1]
    val = ((flat[j0 * side + i0] * (1 - ax) + flat[j0 * side + i1] * ax) * (1 - ay)
           + (flat[j1 * side + i0] * (1 - ax) + flat[j1 * side + i1] * ax) * ay)
    return torch.where(inside, val, torch.full_like(val, SDF_MAX_M))


def cost(c, fld, m, centres, radius):
    """Per step [K, T] for circle centres [K, T, n, 2] of radii [n]: from the first step a circle reaches
    into an obstacle to the horizon's end w_near_hit, w_near_depth per metre of the deepest summed depth of
    the circles so far, and per step w_near_margin per m^2 of each circle's clearance (field - radius)
    short of near_margin_m."""
    gap = lookup(fld, m, centres) - radius
    depth = torch.relu(-gap)
    hit = torch.cummax((depth > 0).any(-1).float(), 1).values
    deepest = torch.cummax(depth.sum(-1), 1).values
    return c.w_near_hit * hit + c.w_near_depth * deepest + c.w_near_margin * (torch.relu(c.near_margin_m - gap) ** 2).sum(-1)


# ---- detour of a blocked lateral target -----------------------------------------------------------
def _smooth(q):
    q = np.clip(q, 0.0, 1.0)
    return q * q * (3 - 2 * q)


def reachable(fld_rows, d_now, offsets, fit_m):
    """[L] whether the body (half width fit_m) slides from the lateral offset d_now onto each line at every one of
    the rows (sdf_lines at one station [L]): on each, the run of neighbouring lines holding d_now whose field is at
    least fit_m."""
    ok = np.ones(len(offsets), dtype=bool)
    k = int(np.argmin(np.abs(offsets - d_now)))
    for f in fld_rows:
        run = np.zeros(len(offsets), dtype=bool)
        if f[k] >= fit_m:
            fit = f >= fit_m
            lo = k - int(np.argmin(fit[k::-1])) + 1 if not fit[:k + 1].all() else 0
            hi = k + int(np.argmin(fit[k:])) if not fit[k:].all() else len(offsets)
            run[lo:hi] = True
        ok &= run
    return ok


def detour_target(s, target, sdf_target, sdf_lines, offsets, need_m, s_from, s_to, lead_m, ramp_m, behind_m, band=None, fit_m=None,
                  now=None):
    """A lateral target per station moved onto the free line nearest it where the grid blocks it.

    s [N] stations; target [N]; sdf_target [N] the field on the target; sdf_lines [N, L] on the lines
    at offsets [L] from the route line. The target is blocked where sdf_target < fit_m (the body's half width:
    the body on the target reaches into a cell; need_m when None) between s_from and s_to. A candidate line is
    free where the field on it is at least need_m from lead_m before the first blocked station to behind_m past
    the last, and, with band (lo [N], hi [N]), where it lies within [lo, hi] there; with now (s, d: the drive
    axle's station and lateral offset), it must also be reachable: at every station from s on where the body moves
    over (up to lead_m before the first blocked station, up to that station when s is already past that point, and
    over ramp_m when s is past the first blocked station too), the field is at least fit_m on every line between d
    and it.
    Of the free runs of neighbouring candidates the one nearest the target's mean there wins, and in it the
    candidate with the largest smallest field. The new target reaches that line lead_m before the first
    blocked station over ramp_m and leaves it behind_m past the last over ramp_m. Returns the new target and
    the weight [N] of the line (0: not moved), None when the target is not blocked, or (None, first blocked
    station's s) when no line is free."""
    fit_m = need_m if fit_m is None else fit_m
    span = (s >= s_from) & (s <= s_to)
    blocked = span & (sdf_target < fit_m)
    if not blocked.any():
        return None
    b0, b1 = float(s[blocked].min()), float(s[blocked].max())
    w0, w1 = b0 - lead_m, b1 + behind_m
    win = (s >= w0) & (s <= w1)
    low = sdf_lines[win].min(0) if win.any() else np.full(len(offsets), SDF_MAX_M)
    free = low >= need_m
    if band is not None and win.any():
        free &= (offsets >= band[0][win].max()) & (offsets <= band[1][win].min())
    if now is not None and free.any():
        end = w0 if w0 > now[0] else b0 if b0 > now[0] else now[0] + ramp_m
        slide = (s >= now[0]) & (s <= end)
        free &= reachable(sdf_lines[slide], now[1], offsets, fit_m) if slide.any() else False
    if not free.any():
        return None, b0
    mean_t = float(target[win].mean()) if win.any() else float(target[0])
    runs, start = [], None
    for k in range(len(offsets) + 1):
        if k < len(offsets) and free[k]:
            start = k if start is None else start
        elif start is not None:
            runs.append((start, k))
            start = None
    def gap(r):
        a, e = offsets[r[0]], offsets[r[1] - 1]
        return 0.0 if a <= mean_t <= e else min(abs(a - mean_t), abs(e - mean_t))
    r0, r1 = min(runs, key=gap)
    best = r0 + int(np.argmax(low[r0:r1]))
    weight = np.minimum(_smooth((s - (w0 - ramp_m)) / ramp_m), 1.0 - _smooth((s - w1) / ramp_m))
    return target + (offsets[best] - target) * weight, weight
