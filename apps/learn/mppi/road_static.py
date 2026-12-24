"""Close the road-toll control loop on the geometry of one recorded scene.

The starting grid stays fixed in the world. No new observations, moving traffic, priority
decisions or control overrides. Keep the road geometry, speed constraints and articulated rig.
Measure the swept rectangles independently of the planner's circle cover at each plant step.
"""
from __future__ import annotations

import dataclasses
import datetime as dt
import gzip
import json
import math
from pathlib import Path
import sys

import numpy as np
import torch

from . import near, planner, road, road_toll, scene

sys.path.append(str(Path(__file__).resolve().parents[3]/"tools"))
import recorded_names  # noqa: E402


def load(folder, at, seconds):
    """Select a start by recording time. Keep measured poses for a parallel clearance check."""
    folder = Path(folder)
    clock = dt.time.fromisoformat(at)
    kst = dt.timezone(dt.timedelta(hours=9))
    run = json.loads((folder / "run.json").read_text(encoding="utf8"))
    start, end = run["play_from_ns"] / 1e9, run["play_to_ns"] / 1e9
    day = dt.datetime.fromtimestamp(start, kst).date()
    target = dt.datetime.combine(day, clock, kst).timestamp()
    if target < start:
        target += 86400
    if target >= end:
        raise ValueError(f"{at} outside replay")
    with recorded_names.result(folder, "neural.jsonl").open(encoding="utf8") as f:
        times = {r["t"]: r["t_ns"] / 1e9 - r["arrive_age_ms"] * run["rate"] / 1e3
                 for r in map(json.loads, f) if r.get("kind") == "answer" and r.get("controls")}
    first = min((t for t in times if start <= times[t] < end), key=lambda t: abs(times[t] - target))
    ref, poses = None, []
    with gzip.open(folder / "scenes.jsonl.gz", "rt", encoding="utf8") as f:
        for line in f:
            current = json.loads(line)["scene"]
            t = current["t"]
            if t not in times or t < first:
                continue
            if times[t] >= end or times[t] - times[first] > seconds:
                break
            if t == first:
                ref = current
            ego = current["ego"]
            tr = ego.get("trailer") or {}
            poses.append([times[t] - times[first], *current["pose"], ego.get("hitch", 0.),
                          (tr.get("second") or {}).get("hitch", math.nan)])
    if ref is None:
        raise ValueError("scene dump missing the nearest answer")
    return ref, np.array(poses)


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


def recorded(start, poses, distance):
    """Measure the recorded poses including any overrides against the same initial grid.
    Stop at the first of the distance limit, a detached link or the end of the excerpt."""
    mp = planner.RoadMppi(device="cpu")
    mp._set_rig(start["ego"])
    tr = start["ego"].get("trailer") or {}
    origin = np.array(start["pose"])
    states = poses[:, 1:6 if tr.get("second") else 5].copy()
    states[:, :3] -= origin
    states[:, :2] = states[:, :2] @ rotation(-origin[2])
    progress = road.project(states[:, :2], np.asarray(start["route"]))[0]
    progress -= progress[0]
    stop = np.flatnonzero(progress >= distance)
    n = int(stop[0]) + 1 if len(stop) else len(states)
    missing = np.flatnonzero(~np.isfinite(states[:n, -1]))
    if len(missing):
        n = int(missing[0])
    boxes = scene.rig_rectangles(states[:n], road_toll.body(mp.m), bool(tr), tr)
    gaps, inside = cell_gap(boxes, near.decode(start["near"]))
    return {"time_s": round(float(poses[n-1, 0]), 2), "progress_m": round(float(progress[n-1]), 2),
            "cell_gap_m": gaps, "poses": n, "full_rig_in_grid_poses": int(inside.sum())}


def drive(start, device, samples, seed, distance, seconds, stationary=False):
    g = near.decode(start.get("near"))
    if g is None:
        raise ValueError("a recorded near grid is required")
    route = np.asarray(start["route"])
    s0 = road.project(np.zeros((1, 2)), route)[0][0]
    if distance > np.linalg.norm(np.diff(route, axis=0), axis=1).sum() - s0:
        raise ValueError("requested distance exceeds the recorded route")
    cfg = planner.Config(samples=samples)
    mp = planner.RoadMppi(cfg, device, seed)
    plant = dataclasses.replace(cfg, dt=cfg.dt / 5, steer_delay_s=0.)
    lag = planner.lag_matrix(plant, 1).double()
    ego = start["ego"]
    tr = ego.get("trailer") or {}
    second = tr.get("second")
    v, a, front, pending = ego["v"], ego["a"], ego["steer"], 0.
    state = torch.tensor([0., 0., 0., ego.get("hitch", 0.)] + ([second["hitch"]] if second else []), dtype=torch.float64)
    stopped = [o for o in start["objects"] if stationary and o[3] == 0]
    states = [state.numpy().copy()]
    progress = 0.
    for k in range(int(seconds / cfg.dt)):
        x, y, h, hitch, *tail = state.tolist()
        rot = rotation(-h)

        def local(points):
            return ((np.asarray(points) - [x, y]) @ rot).tolist()

        gx, gy = local([g.x0, g.y0])
        if second:
            tr = {**tr, "second": {**second, "hitch": tail[0]}}
        cur = {**start, "t": k * cfg.dt, "pose": [x, y, h], "route": local(route),
               "near": {**start["near"], "yaw": g.yaw - h, "x": gx, "y": gy},
               "ego": {**ego, "v": v, "a": a, "steer": front, "hitch": hitch, "trailer": tr},
               "lanes": [{**l, "pts": local(l["pts"])} for l in start["lanes"] if l.get("pts")],
               "junctions": [{**j, "d_m": j["d_m"] - progress, "end_m": j["end_m"] - progress, "conflicts": []}
                             for j in start.get("junctions", [])],
               "stop": {"reason": 0, "distance_m": -1}, "goal": None, "lights": [], "objects_past": {},
               "objects": [[*local(o[:2]), o[2] - h, *o[3:]] for o in stopped]}
        for key in ("curves", "speed_limits"):
            cur[key] = [[s - progress, *rest] for s, *rest in start.get(key, [])]
        mp.solve(cur)
        state, v, a, front, pending = road_toll.advance(mp, plant, lag, state, v, a, front, pending, bool(tr), states)
        progress = road.project(state.numpy()[None, :2], route)[0][0] - s0
        if progress >= distance:
            break
    boxes = scene.rig_rectangles(np.asarray(states), road_toll.body(mp.m), bool(tr), tr)
    gaps, covered = cell_gap(boxes, g)
    cars = [scene.rect(np.array([x]), np.array([y]), np.array([h]), l / 2, l / 2, w / 2)[0]
            for x, y, h, _, l, w, *_ in stopped]
    return {"scene_t": start["t"], "seed": seed, "samples": samples, "progress_m": round(float(progress), 2),
            "time_s": round((len(states) - 1) * plant.dt, 2), "reached": bool(progress >= distance),
            "cell_gap_m": gaps, "full_rig_in_grid_s": round(float(covered[1:].sum()) * plant.dt, 2),
            "stationary": len(cars), "vehicle_overlap": any(scene._overlap(box, car).any() for box in boxes for car in cars)}
