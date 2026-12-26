"""Near-field occupancy geometry and signed distance lookup for recorded road scenes.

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


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, s], [-s, c]])


def cell_gap(boxes, grid):
    """Minimum separating-axis gap to full occupied cells. Positive is a lower bound on
    clearance, zero or negative means intersection. Only the frozen grid is measured."""
    j, i = grid.occupancy().nonzero()
    cells = (np.column_stack((i, j)) + .5) * grid.cell
    result = []
    covered = np.ones(len(boxes[0]), dtype=bool)
    for box in boxes:
        p = (box - [grid.x0, grid.y0]) @ rotation(-grid.yaw)
        covered &= ((p >= 0) & (p < np.array([grid.nx, grid.ny]) * grid.cell)).all(axis=(1, 2))
        if not len(cells):
            result.append(None)
            continue
        # World grid axes, then the two body axes. Project each square by its support radius.
        gap = np.full((len(p), len(cells)), -np.inf)
        axes = np.diff(p[:, :3], axis=1)
        axes /= np.linalg.norm(axes, axis=2, keepdims=True)
        for axis in [*np.broadcast_to(np.eye(2)[:, None], (2, len(p), 2)), *axes.transpose(1, 0, 2)]:
            body = (p * axis[:, None]).sum(-1)
            centre = axis @ cells.T
            sep = np.maximum(centre - body.max(1)[:, None], body.min(1)[:, None] - centre)
            np.maximum(gap, sep - (grid.cell / 2) * np.abs(axis).sum(1)[:, None], out=gap)
        result.append(round(float(gap.min()), 4))
    return result, covered
