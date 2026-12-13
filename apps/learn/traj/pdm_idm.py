"""Compare longitudinal proposals on recorded C7 scenes with tuplan_garage on PYTHONPATH."""
import argparse
import json
from pathlib import Path

import numpy as np
from tuplan_garage.planning.simulation.planner.pdm_planner.proposal.batch_idm_policy import BatchIDMPolicy

from mppi.planner import Config
from . import interactive, scene, scorer


def policy(accel):
    return BatchIDMPolicy(fallback_target_velocity=15., speed_limit_fraction=[.2, .4, .6, .8, 1.],
                          min_gap_to_lead_agent=1., headway_time=1.5, accel_max=accel, decel_max=3.)


def leaders(d, path, origin, end):
    stop = d.get("stop") or {}
    gap = stop.get("distance_m", -1.)
    if stop.get("reason") and gap >= 0:
        end = min(end, gap)
    # Recorded acceleration can be unknown. Leader selection needs only pose, speed and size.
    objects = np.asarray([o[:6] for o in d["objects"]], dtype=float)
    if not len(objects):
        return np.array([end]), np.zeros(1)
    s, lat, heading = scene.route_project(objects[:, :2], path)
    angle = objects[:, 2] - heading
    c, a = np.cos(angle), np.abs(np.sin(angle))
    length, width = objects[:, 4] / 2, objects[:, 5] / 2
    ahead = (s > origin) & (np.abs(lat) < scorer.EGO_WIDTH_M/2 + width*np.abs(c) + length*a)
    rear = s - origin - scorer.EGO_FRONT_M - length*np.abs(c) - width*a
    return np.r_[end, rear[ahead]], np.r_[0., (objects[:, 3]*c)[ahead]]


def proposals(d, idm, route_end):
    path = np.asarray(d["route"])
    origin = scene.route_project([[0., 0.]], path)[0][0]
    s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))] - origin
    length = (d["ego"].get("size") or {}).get("length_m", scorer.EGO_FRONT_M + scorer.EGO_REAR_M)
    gap, velocity = leaders(d, path, origin, s[-1] - length/2 if route_end else np.inf)
    limit = d["ego"].get("speed_limit", -1.)
    idm.update(limit if limit > 0 else None)
    indices = list(range(idm.num_policies))
    state = np.tile([0., max(0., d["ego"]["v"])], (len(indices), 1))
    out = []
    for step in range(40):
        positions = gap + .1 * step * velocity
        i = positions.argmin()
        lead = np.tile([positions[i], velocity[i], 0.], (len(indices), 1))
        state = idm.propagate(state, lead, indices, .1)
        state[:, 1] = np.maximum(state[:, 1], 0.)
        if (step+1) % 5 == 0:
            out.append(state)
    arc, speed = np.stack(out, 1).transpose(2, 0, 1)
    if arc.max() > s[-1]:
        return None
    return interactive.on_route(path, s, arc, speed)


def compare(file, route_end):
    grid, cfg = scene.Grid(horizon=4.), Config()
    policies = [policy(1.5), policy(cfg.accel_max)]
    results = []
    total = 0
    with file.open(encoding="utf8") as f:
        for d in map(json.loads, f):
            total += 1
            d.pop("future", None)
            if len(d["route"]) < 2 or d["ego"].get("v") is None or not all(d["objects_future"].values()):
                continue
            base = interactive.candidates(d, grid.times, cfg.accel_min, cfg.accel_max)
            if base is None or base.shape[1] != len(grid.times):
                continue
            groups = [base] + [proposals(d, p, route_end) for p in policies]
            if any(g is None for g in groups):
                continue
            paths = np.concatenate(groups)
            valid, scores, _ = interactive.evaluate(d, paths, grid)
            values = np.where(valid, scores, -np.inf)
            results.append([part.max() for part in np.split(values, np.cumsum(list(map(len, groups)))[:-1])])
    scores = np.asarray(results)
    print(file.parent.name, "paired", len(results), "of", total, "feasible", np.isfinite(scores).sum(0))
    for name, other in zip(("original", "truck"), scores.T[1:]):
        base = scores[:, 0]
        common = np.isfinite(base) & np.isfinite(other)
        diff = other[common] - base[common]
        print(name, "only base", sum(np.isfinite(base) & ~np.isfinite(other)), "only IDM",
              sum(~np.isfinite(base) & np.isfinite(other)), "both", len(diff),
              "IDM better", sum(diff > 0), "mean delta", diff.mean(), "median delta", np.median(diff))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("samples", type=Path, nargs="+")
    parser.add_argument("--open-end", action="store_true", help="omit the virtual vehicle at the recording crop")
    args = parser.parse_args()
    for file in args.samples:
        compare(file, not args.open_end)
