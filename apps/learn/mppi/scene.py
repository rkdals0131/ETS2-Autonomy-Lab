"""Scenes for the zone MPPI: a straight lane, obstacle boxes, their 0.25 m world-aligned occupancy grid,
and an exact clearance check of the rig's rectangles that does not use the grid or the circle cover.

The synthetic toll checkpoint is the one of ros2 zone_planner_test.cpp: on the straight of the real
toll lane (heading 119 deg), booth islands 1.5 m wide centred at lateral -8.25, -2.75, 2.75, 8.25 m
(left +) from s 560 to 575, the middle booth blocked (s 563-567, +-1.5 m), a truck in the right booth
(s 558-574, -6.75..-4.25 m). Kerbs line the road from the outer islands' outer faces (+-9.0 m) out.
The left booth is 4.0 m wide, centred at +5.5 m. The rig starts with P
40 m before where the lane sweep first touches the obstacle (563 - front 4.658 - margin 0.15).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
import torch

from . import rig as R


@dataclass(frozen=True)
class Lane:
    """A straight lane: the world point of s = 0 and the heading."""
    ox: float
    oy: float
    heading: float

    def world(self, s, lateral):
        c, n = math.cos(self.heading), math.sin(self.heading)
        s, lateral = np.asarray(s, dtype=float), np.asarray(lateral, dtype=float)
        return np.stack((self.ox + s * c - lateral * n, self.oy + s * n + lateral * c), axis=-1)

    def frame(self, xy: np.ndarray) -> np.ndarray:
        """World points [..., 2] -> lane s, lateral [..., 2]."""
        c, n = math.cos(self.heading), math.sin(self.heading)
        dx, dy = xy[..., 0] - self.ox, xy[..., 1] - self.oy
        return np.stack((dx * c + dy * n, -dx * n + dy * c), axis=-1)


@dataclass(frozen=True)
class Box:
    """A box along the lane: s from s0 to s1, lateral from lo to hi."""
    s0: float
    s1: float
    lo: float
    hi: float
    name: str = ""

    def corners(self, lane: Lane) -> np.ndarray:
        s = np.array([self.s1, self.s0, self.s0, self.s1])
        v = np.array([self.hi, self.hi, self.lo, self.lo])
        return lane.world(s, v)


@dataclass
class Scene:
    lane: Lane
    boxes: list
    start_s: float
    target_lateral: float
    shift_s: tuple          # lane s range over which the reference moves from the lane to target_lateral
    booth_s: tuple          # s range of the booth check: P within booth_tolerance of target_lateral
    booth_tolerance: float
    end_s: float            # done when the trailer's rear passes this s
    grid_x0: float = 0.0
    grid_y0: float = 0.0
    grid_nx: int = 0
    grid_ny: int = 0
    cell: float = 0.25
    occupancy: np.ndarray = field(default=None, repr=False)


def toll_checkpoint(heading_deg: float = 119.0, cell: float = 0.25, origin_xy=(0.3, 0.1), origin_s: float = 560.0) -> Scene:
    h = math.radians(heading_deg)
    lane = Lane(origin_xy[0] - origin_s * math.cos(h), origin_xy[1] - origin_s * math.sin(h), h)
    boxes = [Box(560, 575, c - 0.75, c + 0.75, f"island {c:+.2f}") for c in (-8.25, -2.75, 2.75, 8.25)]
    boxes.append(Box(563, 567, -1.5, 1.5, "blocked booth"))
    boxes.append(Box(558, 574, -5.5 - 1.25, -5.5 + 1.25, "truck"))
    first_touch = 563 - 4.658 - 0.15
    road_s = (first_touch - 50, 640)
    boxes.append(Box(road_s[0], road_s[1], 9.0, 10.0, "left kerb"))
    boxes.append(Box(road_s[0], road_s[1], -10.0, -9.0, "right kerb"))
    sc = Scene(lane=lane, boxes=boxes, start_s=first_touch - 40, target_lateral=5.5, shift_s=(520, 540), booth_s=(561, 574),
               booth_tolerance=4.0 / 2 - 2.55 / 2, end_s=577.0, cell=cell)
    rasterise(sc, s_range=road_s, lateral_range=(-12, 12))
    return sc


def rasterise(sc: Scene, s_range, lateral_range) -> None:
    """World-aligned cells of sc.cell over the lane-frame rectangle; a cell is blocked if it overlaps a box."""
    corners = sc.lane.world(np.array([s_range[0], s_range[0], s_range[1], s_range[1]]),
                            np.array([lateral_range[0], lateral_range[1], lateral_range[0], lateral_range[1]]))
    c = sc.cell
    x0, y0 = math.floor(corners[:, 0].min() / c) * c, math.floor(corners[:, 1].min() / c) * c
    nx, ny = int(math.ceil((corners[:, 0].max() - x0) / c)), int(math.ceil((corners[:, 1].max() - y0) / c))
    xs = x0 + (np.arange(nx) + 0.5) * c
    ys = y0 + (np.arange(ny) + 0.5) * c
    cx, cy = np.meshgrid(xs, ys)           # [ny, nx]
    occ = np.zeros((ny, nx), dtype=bool)
    for b in sc.boxes:
        q = b.corners(sc.lane)
        # Separating axes: the world axes (cell sides) and the box's two edge directions.
        hit = (cx + c / 2 > q[:, 0].min()) & (cx - c / 2 < q[:, 0].max()) & (cy + c / 2 > q[:, 1].min()) & (cy - c / 2 < q[:, 1].max())
        for e in (q[1] - q[0], q[2] - q[1]):
            a = e / np.linalg.norm(e)
            proj_box = q @ a
            centre = cx * a[0] + cy * a[1]
            reach = c / 2 * (abs(a[0]) + abs(a[1]))
            hit &= (centre + reach > proj_box.min()) & (centre - reach < proj_box.max())
        occ |= hit
    sc.grid_x0, sc.grid_y0, sc.grid_nx, sc.grid_ny, sc.occupancy = x0, y0, nx, ny, occ


def booth_free_span(sc: Scene, step: float = 0.05) -> tuple:
    """The narrowest free lateral span the grid leaves around target_lateral over the booth's s range."""
    best = None
    for s in np.arange(sc.booth_s[0] - 0.75, sc.booth_s[1] + 1.0, 0.5):
        def free(v):
            x, y = sc.lane.world(s, v)
            ix, iy = int((x - sc.grid_x0) // sc.cell), int((y - sc.grid_y0) // sc.cell)
            return not sc.occupancy[iy, ix]
        lo = hi = sc.target_lateral
        while lo > 0 and free(lo - step):
            lo -= step
        while hi < 12 and free(hi + step):
            hi += step
        if best is None or hi - lo < best[1] - best[0]:
            best = (lo, hi)
    return best


# ---- exact geometry


def rect(x, y, yaw, ahead, behind, half) -> np.ndarray:
    """Rectangles [N, 4, 2] about reference points x, y [N] with heading yaw [N]."""
    c, s = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
    u = np.array([ahead, -behind, -behind, ahead])
    v = np.array([half, half, -half, -half])
    return np.stack((x[:, None] + u * c - v * s, y[:, None] + u * s + v * c), axis=-1)


def rig_rectangles(states: np.ndarray, m: R.RigModel, trailer: bool = True, geometry=None) -> list:
    st = torch.as_tensor(states, dtype=torch.float64)
    b = R.base_pose(st, m).numpy()
    out = [rect(b[:, 0], b[:, 1], b[:, 2], m.front_m, m.rear_m, m.half_width_m)]
    if trailer:
        k = R.kingpin_pose(st, m).numpy()
        if geometry and geometry.get("second"):
            def add(pin, box):
                out.append(rect(*pin.T, box["front_m"], box["rear_m"], box["half_width_m"]))
            add(k, geometry)
            if geometry.get("chassis"):
                add(k, geometry["chassis"])
            axle = R.trailer_axle_pose(st, m).numpy()
            h = axle[:, 2]
            pin = np.stack((axle[:, 0] - m.second_offset_m * np.cos(h), axle[:, 1] - m.second_offset_m * np.sin(h),
                            h - states[:, 4]), axis=1)
            add(pin, geometry["second"])
        else:
            out.append(rect(k[:, 0], k[:, 1], k[:, 2], m.trailer_front_m, m.trailer_rear_m, m.trailer_half_width_m))
    return out


def _point_segment(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> np.ndarray:
    ab = b - a
    t = np.clip(((p - a) * ab).sum(-1) / np.maximum((ab * ab).sum(-1), 1e-12), 0, 1)
    return np.linalg.norm(p - a - t[..., None] * ab, axis=-1)


def _overlap(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """SAT overlap of convex quadrilaterals a [N, 4, 2] and b [4, 2]."""
    bb = np.broadcast_to(b, a.shape)
    sep = np.zeros(a.shape[0], dtype=bool)
    for poly in (a, bb):
        for i in range(4):
            e = poly[:, (i + 1) % 4] - poly[:, i]
            n = np.stack((-e[:, 1], e[:, 0]), axis=-1)
            pa = (a * n[:, None]).sum(-1)
            pb = (bb * n[:, None]).sum(-1)
            sep |= (pa.max(1) < pb.min(1)) | (pb.max(1) < pa.min(1))
    return ~sep


def polygon_distance(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Distance from each quadrilateral a [N, 4, 2] to the quadrilateral b [4, 2]; -1 where they overlap."""
    d = np.full(a.shape[0], np.inf)
    for i in range(4):
        for j in range(4):
            d = np.minimum(d, _point_segment(a[:, j], b[i], b[(i + 1) % 4]))
            d = np.minimum(d, _point_segment(np.broadcast_to(b[j], a[:, 0].shape), a[:, i], a[:, (i + 1) % 4]))
    return np.where(_overlap(a, b), -1.0, d)


def clearance(states: np.ndarray, m: R.RigModel, sc: Scene, trailer: bool = True) -> tuple:
    """Smallest distance from the rig's rectangles to any box, and the box it was to."""
    best, which = np.inf, ""
    for body in rig_rectangles(states, m, trailer):
        for b in sc.boxes:
            d = polygon_distance(body, b.corners(sc.lane)).min()
            if d < best:
                best, which = float(d), b.name
    return best, which
