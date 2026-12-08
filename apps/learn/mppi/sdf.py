"""Signed distance field of an occupancy grid, its batched lookup and the circle cover of the rig.

Grid convention: occupancy[iy, ix] (True = blocked), world-aligned axes, cell ix, iy spans
x0 + ix c .. x0 + (ix + 1) c and y0 + iy c .. y0 + (iy + 1) c.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import torch
import torch.nn.functional as F

from . import rig as R

FAR_M = 50.0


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


@dataclass
class Sdf:
    field: torch.Tensor   # [H, W], metres; > 0 outside obstacles, < 0 inside
    x0: float
    y0: float
    cell: float

    @staticmethod
    def from_occupancy(occ: torch.Tensor, x0: float, y0: float, cell: float, max_m: float | None = 6.0) -> "Sdf":
        """Distance from a cell centre to the nearest blocked cell's centre less half a cell (the cell's
        side for a neighbour along an axis); negative inside blocked cells. Truncated at max_m."""
        occ = occ.bool()
        half = cell / 2
        far = FAR_M if max_m is None else max_m
        cells = None if max_m is None else int(math.ceil(max_m / cell)) + 1
        if not bool(occ.any()):
            return Sdf(torch.full(occ.shape, far, device=occ.device), x0, y0, cell)
        outside = torch.sqrt(edt_sq(occ, cells)) * cell - half
        inside = torch.sqrt(edt_sq(~occ, cells)) * cell - half if bool((~occ).any()) else torch.full(occ.shape, far, device=occ.device)
        field = torch.where(occ, -inside, outside).clamp(-far, far)
        return Sdf(field, x0, y0, cell)

    def to(self, device, dtype=torch.float32) -> "Sdf":
        return Sdf(self.field.to(device=device, dtype=dtype), self.x0, self.y0, self.cell)

    def lookup(self, xy: torch.Tensor) -> torch.Tensor:
        """Bilinear SDF at world points xy[..., 2]; outside the grid the border value."""
        h, w = self.field.shape
        shape = xy.shape[:-1]
        gx = 2 * (xy[..., 0] - self.x0) / (w * self.cell) - 1
        gy = 2 * (xy[..., 1] - self.y0) / (h * self.cell) - 1
        grid = torch.stack((gx, gy), dim=-1).reshape(1, 1, -1, 2).to(self.field.dtype)
        out = F.grid_sample(self.field[None, None], grid, mode="bilinear", padding_mode="border", align_corners=False)
        return out.reshape(shape)


@dataclass(frozen=True)
class CircleCover:
    """n equal circles on the body axis covering the box from `behind` to `ahead` and +-half_width."""
    offsets: tuple
    radius: float
    half_width: float


def cover_box(ahead: float, behind: float, half_width: float, n: int) -> CircleCover:
    length = ahead + behind
    half_seg = length / (2 * n)
    offsets = tuple(-behind + (2 * i + 1) * half_seg for i in range(n))
    return CircleCover(offsets, math.hypot(half_seg, half_width), half_width)


@dataclass(frozen=True)
class RigCover:
    tractor: CircleCover
    trailer: CircleCover


def rig_cover(m: R.RigModel, tractor_circles: int = 8, trailer_circles: int = 16) -> RigCover:
    return RigCover(cover_box(m.front_m, m.rear_m, m.half_width_m, tractor_circles),
                    cover_box(m.trailer_front_m, m.trailer_rear_m, m.trailer_half_width_m, trailer_circles))


def _centres(pose: torch.Tensor, cover: CircleCover) -> torch.Tensor:
    u = torch.tensor(cover.offsets, dtype=pose.dtype, device=pose.device)
    c, s = torch.cos(pose[..., 2:3]), torch.sin(pose[..., 2:3])
    return torch.stack((pose[..., 0:1] + u * c, pose[..., 1:2] + u * s), dim=-1)


def circle_centres(state: torch.Tensor, m: R.RigModel, cover: RigCover, trailer: bool) -> tuple[torch.Tensor, torch.Tensor]:
    """Circle centres [..., n, 2] and each circle's half width of its body [n]."""
    parts = [_centres(R.base_pose(state, m), cover.tractor)]
    widths = [cover.tractor.half_width] * len(cover.tractor.offsets)
    if trailer:
        parts.append(_centres(R.kingpin_pose(state, m), cover.trailer))
        widths += [cover.trailer.half_width] * len(cover.trailer.offsets)
    return torch.cat(parts, dim=-2), torch.tensor(widths, dtype=state.dtype, device=state.device)


def circle_radii(m: R.RigModel, cover: RigCover, trailer: bool, dtype=torch.float32, device="cpu") -> torch.Tensor:
    r = [cover.tractor.radius] * len(cover.tractor.offsets)
    if trailer:
        r += [cover.trailer.radius] * len(cover.trailer.offsets)
    return torch.tensor(r, dtype=dtype, device=device)
