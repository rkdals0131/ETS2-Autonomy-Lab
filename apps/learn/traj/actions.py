"""Joint lane and speed actions for an offline teacher and a current-observation student.

The second request can change halfway through the rollout. Both epochs use the
action set of traj.carl. A lateral action asks for a lane, not an immediate swerve.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from . import interactive, scene, scorer, waymax
from .carl import ACTIONS

GRID = scene.Grid(step=waymax.STEP, horizon=waymax.STEPS * waymax.STEP)
CURRENT = ("ego", "route", "lanes", "objects", "objects_past", "lights", "stop", "junctions", "goal")


@dataclass
class Choices:
    paths: np.ndarray
    actions: np.ndarray             # lane (left -1), early acceleration, late acceleration
    times: np.ndarray
    arrays: dict
    obs: np.ndarray
    live: np.ndarray


def profiles(ego):
    """From CitySim's measured response. All candidates start with the same v, a."""
    times = GRID.times
    first, second = np.meshgrid(ACTIONS, ACTIONS, indexing="ij")
    pair = np.stack([first.ravel(), second.ravel()], -1)
    v = np.full(len(pair), float(ego["v"]))
    a = np.full(len(pair), np.clip(ego.get("a") or 0., ACTIONS[0], ACTIONS[-1]))
    limit = ego.get("set_speed") or -1.
    if limit <= 0:
        limit = ego.get("speed_limit") or -1.
    if limit <= 0:
        limit = np.inf
    distance, speeds = [], []
    dt, lag = GRID.step, .4
    for time in times:
        target = pair[:, int(time > times[-1] * .5)]
        # Integral of da/dt=(target-a)/lag through this sample.
        after = target + (a-target) * np.exp(-dt/lag)
        dv = dt * target + lag * (a - after)
        v_next = np.maximum(0., np.minimum(v + dv, np.maximum(limit, v + dt * ACTIONS[0])))
        distance.append(dt * .5 * (v + v_next))
        speeds.append(v_next)
        saturated = (v_next == 0) | (v_next >= limit)
        a = np.where(saturated, (v_next - v) / dt, after)
        v = v_next
    return pair, np.array(distance).T.cumsum(1), np.array(speeds).T


def side_paths(raw, main, distance):
    """Adjacent road segments that span the potential change. Blend by distance
    with zero lateral derivative and acceleration at both ends. The downstream
    lane-change executor still owns turn signaling and gap acceptance."""
    path = np.asarray(raw["route"], float)
    origin = scene.route_project([[0., 0.]], path)[0][0]
    # Same completion distance as the MPPI branch's route compatibility check.
    length = max(50., 3 * raw["ego"]["v"] + 20.)
    if distance.max() < length:
        return
    found = set()
    for lane in raw["lanes"]:
        side = lane.get("rel")
        if side not in (-1, 1) or side in found or lane.get("kind") != "road":
            continue
        pts = np.asarray(lane["pts"], float)
        if len(pts) < 2:
            continue
        s, d, _ = scene.route_project(pts, path)
        s -= origin
        if s[0] > 0. or s[-1] < distance.max() or np.any(np.diff(s) < 0.):
            continue
        if side * np.interp(0., s, d) >= 0.:
            continue
        fraction = np.minimum(1., distance / length)
        fraction = fraction**3 * (10 - 15 * fraction + 6 * fraction**2)
        target = np.stack([np.interp(distance, s, col) for col in pts.T], -1)
        xy = main[..., :2] + (target - main[..., :2]) * fraction[..., None]
        diff = np.diff(xy, axis=1, prepend=np.zeros((len(xy), 1, 2)))
        yaw = np.arctan2(diff[..., 1], diff[..., 0])
        paths = main.copy()
        paths[..., :2] = xy
        paths[..., 2] = np.where(main[..., 3] > 0., yaw, main[..., 2])
        found.add(side)
        yield side, paths


def proposals(raw):
    route = np.asarray(raw.get("route") or [], float)
    ego = raw.get("ego") or {}
    if len(route) < 2 or ego.get("v") is None or ego["v"] < 0:
        return
    s = waymax.arc_length(route) - scene.route_project([[0., 0.]], route)[0][0]
    pair, distance, speeds = profiles(ego)
    steps = int((distance.max(0) <= s[-1]).sum())
    if not steps:
        return
    # When the scene ends before the action changes, only constant actions differ.
    keep = (pair[:, 0] == pair[:, 1]) | (steps > GRID.steps // 2)
    pair, distance, speeds = pair[keep], distance[keep, :steps], speeds[keep, :steps]
    main = interactive.on_route(route, s, distance, speeds)
    paths = [main]
    actions = [np.column_stack([np.zeros(len(pair)), pair])]
    for side, extra in side_paths(raw, main, distance):
        completed = distance[:, -1] >= max(50., 3 * ego["v"] + 20.)
        paths.append(extra[completed])
        actions.append(np.column_stack([np.full(int(completed.sum()), side), pair[completed]]))
    return np.concatenate(paths), np.concatenate(actions)


def outcomes(paths, times, arrays, world=None, lost=None, brake=None):
    costs, d = scorer.costs(paths, np.zeros(len(paths)), times, arrays, world=world)
    hit = np.isfinite(d["collide_t"])
    violation = (d["light_cross"] > 0) | (d["stop_cross"] > 0)
    v = np.column_stack([np.full(len(paths), arrays["ego_v"]), paths[..., 3]])
    acc = np.diff(v) / GRID.step
    jerk = np.diff(acc, prepend=np.full((len(paths), 1), arrays["ego"][1] * scene.ACC), axis=1) / GRID.step
    zero = np.zeros(len(paths))
    return np.column_stack([hit, violation, d["progress_m"], costs["headway"], costs["comfort"],
                            zero if lost is None else lost, zero if brake is None else brake,
                            np.mean(abs(jerk), axis=1), d["light_cross"]])


def traffic_context(raw, paths, actions):
    """Nearest vehicles ahead and behind the current and prospective lane.
    Reuse the scorer's geometric lane match, without a future track or actor ID."""
    result = np.zeros((len(paths), 2, 2, 6))
    if not raw.get("objects"):
        return result.reshape(len(paths), -1)
    route = np.asarray(raw["route"])
    actors = np.asarray(raw["objects"], float)
    ego_v = raw["ego"]["v"]
    s, d, h = scene.route_project(np.vstack([np.zeros(2), actors[:, :2]]), route)
    arc = s[1:] - s[0]
    heading = actors[:, 2] - h[1:]
    for side in np.unique(actions[:, 0]):
        idx = actions[:, 0] == side
        offset = 0.
        if side:
            offset = scene.route_project(paths[idx][0, -1:, :2], route)[1][0]
        for j, center in enumerate([0., offset]):
            same = (np.abs(d[1:] - center) <= scorer.LANE_MATCH_M) & (np.cos(heading) > np.sqrt(.5))
            for k, mask in enumerate((arc >= 0, arc < 0)):
                match = np.flatnonzero(same & mask)
                if not match.size:
                    continue
                i = match[np.argmin(abs(arc[match]))]
                speed, length, _, acc = actors[i, 3:7]
                result[idx, j, k] = [1., arc[i] / scene.DIST, (speed - ego_v) / scene.SPEED,
                                     np.nan_to_num(acc) / scene.ACC, length / 10., np.sin(heading[i])]
    return result.reshape(len(paths), -1)


def relative_motion(paths, times, arrays, world):
    """Closest approach to a visible actor at each time of the proposed motion.

    Project both rectangles onto their four separating axes. The largest signed
    separation is positive for disjoint boxes. Keep the relative motion of the
    closest pair, including the trailer, even when it is crossing or behind.
    Distinct lane hypotheses of the same object compete for the same slot.
    """
    n, steps = paths.shape[:2]
    result = np.zeros((n, GRID.steps, 14), dtype=np.float32)
    result[:, :steps, 0] = paths[..., 3] / scene.SPEED
    result[:, :steps, 1] = 1.
    if not len(world["obj_c"]):
        return result.reshape(n, -1)
    centers, heading, size = scorer.ego_boxes(paths, times, arrays)
    actors = scorer.objects_of(arrays)[world["obj_owner"]]
    # [candidate, time, truck body, traffic hypothesis]
    diff = world["obj_c"].transpose(1, 0, 2)[None, :, None] - centers[:, :, :, None]
    c, s = np.cos(heading)[..., None], np.sin(heading)[..., None]
    dx = c*diff[..., 0] + s*diff[..., 1]
    dy = c*diff[..., 1] - s*diff[..., 0]
    yaw = world["obj_yaw"].T[None, :, None] - heading[..., None]
    co, si = np.cos(yaw), np.sin(yaw)
    a, b = np.abs(co), np.abs(si)
    l, w = size.T[:, :, None]
    u, v = world["obj_half"].T
    longitudinal = np.abs(dx) - l - a*u - b*v
    lateral = np.abs(dy) - w - b*u - a*v
    clearance = np.maximum.reduce((longitudinal, lateral, np.abs(dx*co + dy*si) - u - a*l - b*w,
                                   np.abs(dy*co - dx*si) - v - b*l - a*w))
    nearest = clearance.reshape(n, steps, -1).argmin(-1)
    body, other = np.divmod(nearest, len(actors))
    i, j = np.indices((n, steps))
    k = (i, j, body, other)
    speed = actors[other, 3]
    scale = lambda d: np.sign(d) * np.log1p(np.abs(d))
    result[:, :steps, 2:] = np.stack((
        np.ones_like(speed), scale(dx[k]), scale(dy[k]), scale(longitudinal[k]), scale(lateral[k]),
        scale(clearance[k]), co[k], si[k], (speed*co[k] - paths[..., 3]) / scene.SPEED,
        speed*si[k] / scene.SPEED, actors[other, 6] / scene.ACC, world["obj_lane"][other],
    ), axis=-1)
    return result.reshape(n, -1)


def observe(sample, relative=False):
    raw = {k: sample[k] for k in CURRENT if k in sample}
    raw["v"] = 3
    proposal = proposals(raw)
    if proposal is None:
        return None
    paths, actions = proposal
    times = GRID.times[:paths.shape[1]]
    arrays = scorer.scoring_inputs(raw, GRID)
    world = scorer.prepare(arrays, times)
    live = outcomes(paths, times, arrays, world)
    if relative:
        # Decisions about signs and signals belong to the common legality mask.
        # Only traffic features reach the predictor, never a stop type or distance.
        obs = np.column_stack((actions, live[:, 0], np.log1p(live[:, 3]),
                               relative_motion(paths, times, arrays, world)))
        return Choices(paths, actions, times, arrays, obs.astype(np.float32), live)
    ego = raw["ego"]
    tail = ((ego.get("trailer") or {}).get("second") or {})
    rig = [float(bool(tail)), tail.get("hitch", 0.), (tail.get("l2_m", 0.) / 10.)]
    context = np.concatenate((arrays["ego"][:20], rig, arrays["stop"], arrays["light"][0],
                              [len(times) / GRID.steps]))
    x, y, yaw, speed = paths.transpose(2, 0, 1)
    points = np.stack((x / scene.POS, y / scene.POS, np.sin(yaw), np.cos(yaw), speed / scene.SPEED), -1)
    points = np.pad(points, ((0, 0), (0, GRID.steps - len(times)), (0, 0))).reshape(len(paths), -1)
    info = np.column_stack([live[:, :2], live[:, 2] / scene.DIST, np.log1p(live[:, 3:5]), live[:, 7]])
    obs = np.column_stack([actions, info, points, np.broadcast_to(context, (len(paths), len(context))),
                           traffic_context(raw, paths, actions)])
    return Choices(paths, actions, times, arrays, obs.astype(np.float32), live)
