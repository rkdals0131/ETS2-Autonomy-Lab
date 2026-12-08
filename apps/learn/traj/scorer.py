"""Choosing one of a multi-candidate head's trajectories (flow, multi) by cost, for one scene (numpy).

Inputs: candidates [K, T, 4] (ego frame: x, y, yaw, v of base_link), the mode logits [K], the grid
times [T] (s) and the scene's tensorized arrays (scene.tensorize, or one sample of a cache): route,
route_n, stop_reason, stop_distance, obj_pts, obj_attr, obj_mask, ego_v.

Cost of a candidate (lower is better; Weights):
  prior     -log of the mode probability (softmax of the logits)
  stop      a stop in force whose line is stop_distance ahead of the front bumper: the candidate's
            progress along the route (the largest arc length past base_link's projection, as
            metrics.progress; the bumper moves as far as base_link) passing it by more than
            STOP_TOLERANCE_M costs `stop_hit`, plus `stop_over` per metre past the line
  collide   every object moved at constant velocity along its heading; the first grid time at which
            the ego box (EGO_REAR_M behind base_link to EGO_FRONT_M ahead, EGO_WIDTH_M wide, at
            the candidate's pose) overlaps an object's box (separating axes) costs
            `collide` x (horizon - t + step) / horizon (an earlier contact costs more)
  headway   an object box ahead of the ego box and overlapping its width (in the candidate's frame
            at that time) nearer than GAP_M + GAP_S x v: `headway` x the mean squared shortfall (m^2)
  route     |lateral offset from the route line| beyond ROUTE_FREE_M: `route` x mean squared excess
  comfort   from the speeds (starting at ego_v) and yaw: `accel` x mean a^2, `jerk` x mean j^2,
            `lat` x mean (v x yaw rate)^2
Candidates below min_prob are not chosen (the top mode always may be). With no cost but the prior
the most likely mode wins.
"""
import dataclasses
import math

import numpy as np

from . import scene as S

EGO_FRONT_M = 5.2           # base_link (drive axle) to the tractor's front bumper
EGO_REAR_M = 1.5
EGO_WIDTH_M = 2.5
OBJ_DEFAULT_M = (4.6, 1.9)  # an object without a size
GAP_M, GAP_S = 2.0, 1.0
ROUTE_FREE_M = 1.0
STOP_TOLERANCE_M = 1.0
STOP_RANGE_M = 80.0


@dataclasses.dataclass
class Weights:
    prior: float = 1.0
    stop_hit: float = 100.0
    stop_over: float = 5.0
    collide: float = 200.0
    headway: float = 1.0
    route: float = 2.0
    accel: float = 0.05
    jerk: float = 0.01
    lat: float = 0.05
    min_prob: float = 1e-3


TERMS = ("prior", "stop", "collide", "headway", "route", "comfort")


def _progress(xy, route):
    """(arc length along the route past base_link's projection, signed lateral offset) of points
    [..., 2]."""
    s, lat, _ = S.route_project(np.vstack([[0.0, 0.0], xy.reshape(-1, 2)]), route)
    return (s[1:] - s[0]).reshape(xy.shape[:-1]), lat[1:].reshape(xy.shape[:-1])


def objects_of(arrays):
    """Objects now: (x, y, yaw, v, length, width) rows [O, 6] from the tensorized arrays."""
    mask = np.asarray(arrays["obj_mask"])[:, 0] > 0.5
    p = np.asarray(arrays["obj_pts"], dtype=np.float64)[mask, 0]
    attr = np.asarray(arrays["obj_attr"], dtype=np.float64)[mask]
    length, width = attr[:, 0] * 10.0, attr[:, 1] * 3.0
    length = np.where(length > 0.1, length, OBJ_DEFAULT_M[0])
    width = np.where(width > 0.1, width, OBJ_DEFAULT_M[1])
    return np.stack([p[:, 0] * S.POS, p[:, 1] * S.POS, np.arctan2(p[:, 3], p[:, 2]), p[:, 4] * S.SPEED, length, width], 1)


def _boxes_overlap(c1, h1, a1, c2, h2, a2):
    """Separating axes of oriented rectangles (centres [..., 2], half sizes [..., 2] along and across,
    headings [...]); broadcast; True where they overlap."""
    u1 = np.stack([np.cos(a1), np.sin(a1)], -1)
    v1 = np.stack([-np.sin(a1), np.cos(a1)], -1)
    u2 = np.stack([np.cos(a2), np.sin(a2)], -1)
    v2 = np.stack([-np.sin(a2), np.cos(a2)], -1)
    d = c2 - c1
    apart = np.zeros(np.broadcast_shapes(d.shape[:-1], u1.shape[:-1], u2.shape[:-1]), dtype=bool)
    for ax in (u1, v1, u2, v2):
        dot = lambda w: np.abs((w * ax).sum(-1))  # noqa: E731
        reach = h1[..., 0] * dot(u1) + h1[..., 1] * dot(v1) + h2[..., 0] * dot(u2) + h2[..., 1] * dot(v2)
        apart |= dot(d) > reach
    return ~apart


def costs(cands, logits, times, arrays, w=None):
    """Per-candidate costs: dict of TERMS -> [K] and the details (collide_t: first contact time or
    nan, overshoot_m: progress past the stop line or nan, headway_short_m: the largest shortfall,
    progress_m)."""
    w = w or Weights()
    c = np.asarray(cands, dtype=np.float64)
    k_n, t_n = c.shape[:2]
    times = np.asarray(times, dtype=np.float64)[:t_n]
    lg = np.asarray(logits, dtype=np.float64)
    logp = lg - lg.max() - math.log(np.exp(lg - lg.max()).sum())
    out = {"prior": -w.prior * logp}

    n = int(arrays["route_n"])
    route = np.asarray(arrays["route"], dtype=np.float64)[:n] if n >= 2 else None
    if route is not None:
        prog, lat = _progress(c[..., :2], route)
    else:
        prog, lat = c[..., 0], np.zeros((k_n, t_n))
    reach = prog.max(1)
    reason, dist = int(arrays["stop_reason"]), float(arrays["stop_distance"])
    over = np.full(k_n, np.nan)
    stop = np.zeros(k_n)
    if reason > 0 and 0 <= dist <= STOP_RANGE_M:
        over = reach - dist
        stop = np.where(over > STOP_TOLERANCE_M, w.stop_hit, 0.0) + w.stop_over * np.maximum(over, 0.0)
    out["stop"] = stop
    out["route"] = w.route * (np.maximum(np.abs(lat) - ROUTE_FREE_M, 0.0) ** 2).mean(1)

    obj = objects_of(arrays)
    collide_t = np.full(k_n, np.nan)
    short = np.zeros(k_n)
    head = np.zeros(k_n)
    collide = np.zeros(k_n)
    if len(obj):
        ox = obj[:, 0, None] + obj[:, 3, None] * np.cos(obj[:, 2, None]) * times[None]       # [O, T]
        oy = obj[:, 1, None] + obj[:, 3, None] * np.sin(obj[:, 2, None]) * times[None]
        ego_yaw = c[..., 2][:, :, None]                                                         # [K, T, 1]
        off = 0.5 * (EGO_FRONT_M - EGO_REAR_M)
        ec = np.stack([c[..., 0] + off * np.cos(c[..., 2]), c[..., 1] + off * np.sin(c[..., 2])], -1)[:, :, None]
        eh = np.array([0.5 * (EGO_FRONT_M + EGO_REAR_M), 0.5 * EGO_WIDTH_M])
        oc = np.stack([ox, oy], -1)[None]                                                       # [1, O, T, 2]
        oc = np.moveaxis(oc, 1, 2)                                                              # [1, T, O, 2]
        oh = np.stack([0.5 * obj[:, 4], 0.5 * obj[:, 5]], -1)[None, None]                      # [1, 1, O, 2]
        oyaw = obj[:, 2][None, None]
        hit = _boxes_overlap(ec, eh, ego_yaw, oc, oh, oyaw).any(-1)                             # [K, T]
        first = np.where(hit.any(1), hit.argmax(1), -1)
        horizon = times[-1]
        step = times[0]
        for k in range(k_n):
            if first[k] >= 0:
                collide_t[k] = times[first[k]]
                collide[k] = w.collide * (horizon - collide_t[k] + step) / horizon
        # Headway in the candidate's frame at each time.
        dx = oc[..., 0] - c[..., 0][:, :, None]
        dy = oc[..., 1] - c[..., 1][:, :, None]
        cy, sy = np.cos(ego_yaw), np.sin(ego_yaw)
        fx, fy = dx * cy + dy * sy, -dx * sy + dy * cy                                          # [K, T, O]
        rel = oyaw - ego_yaw
        half_len = np.abs(np.cos(rel)) * oh[..., 0] + np.abs(np.sin(rel)) * oh[..., 1]
        half_wid = np.abs(np.sin(rel)) * oh[..., 0] + np.abs(np.cos(rel)) * oh[..., 1]
        ahead = (np.abs(fy) < 0.5 * EGO_WIDTH_M + half_wid) & (fx > 0)
        gap = fx - half_len - EGO_FRONT_M
        need = GAP_M + GAP_S * np.maximum(c[..., 3], 0.0)[:, :, None]
        shortfall = np.where(ahead, np.maximum(need - gap, 0.0), 0.0).max(-1)                  # [K, T]
        short = shortfall.max(1)
        head = w.headway * (shortfall ** 2).mean(1)
    out["collide"] = collide
    out["headway"] = head

    v0 = float(arrays["ego_v"])
    dt = np.diff(np.concatenate([[0.0], times]))
    acc = np.diff(np.concatenate([np.full((k_n, 1), v0), c[..., 3]], 1), axis=1) / dt
    jerk = np.diff(acc, axis=1) / dt[1:] if t_n > 1 else np.zeros((k_n, 0))
    yaw = np.unwrap(np.concatenate([np.zeros((k_n, 1)), c[..., 2]], 1), axis=1)
    a_lat = c[..., 3] * np.diff(yaw, axis=1) / dt
    out["comfort"] = (w.accel * (acc ** 2).mean(1) + w.jerk * ((jerk ** 2).mean(1) if t_n > 1 else 0.0)
                      + w.lat * (a_lat ** 2).mean(1))
    details = {"collide_t": collide_t, "overshoot_m": over, "headway_short_m": short, "progress_m": reach}
    return out, details


def pick(cands, logits, times, arrays, w=None):
    """{"index": the chosen candidate, "top": the most likely mode, "total": [K], "costs", "details"}."""
    w = w or Weights()
    terms, details = costs(cands, logits, times, arrays, w)
    total = sum(terms[t] for t in TERMS)
    lg = np.asarray(logits, dtype=np.float64)
    top = int(np.argmax(lg))
    prob = np.exp(lg - lg.max())
    prob /= prob.sum()
    allowed = prob >= w.min_prob
    allowed[top] = True
    index = int(np.argmin(np.where(allowed, total, np.inf)))
    return {"index": index, "top": top, "total": total, "costs": terms, "details": details}


def check(traj, times, arrays, w=None):
    """The details of one trajectory [T, 4] (only its first len(times) points)."""
    t = np.asarray(traj)[None, :len(times)]
    _, details = costs(t, np.zeros(1), times, arrays, w)
    return {k: float(v[0]) for k, v in details.items()}


KEYS = ("route", "route_n", "stop_reason", "stop_distance", "obj_pts", "obj_attr", "obj_mask", "ego_v")


def evaluate(traj, logits, data, times, w=None):
    """Over a split: traj [N, K, T, 4], logits [N, K], data the KEYS arrays plus target,
    target_mask and situation [N, ...]. Returns {"pick": [N] chosen candidates (the top mode when
    K is 1), "summary": per trajectory kind (top: the most likely mode, scored: the pick, target:
    the stack's, on its valid points) the shares of samples whose trajectory meets a constant
    velocity object box (collide; collide_following among the "following" samples), falls short of
    the headway (headway_short, following samples), passes a traffic-light stop line in force within
    STOP_RANGE_M (light_cross, among those samples); and changed: the share where the pick is not
    the top mode}."""
    traj, logits = np.asarray(traj), np.asarray(logits)
    times = np.asarray(times)
    n, k_n = traj.shape[:2]
    follow = np.asarray(data["situation"])[:, S.SITUATIONS.index("following")]
    picks = np.zeros(n, dtype=np.int64)
    rows = {"top": [], "scored": [], "target": []}
    for i in range(n):
        arrays = {k: data[k][i] for k in KEYS}
        top = int(np.argmax(logits[i]))
        if k_n > 1:
            choice = pick(traj[i], logits[i], times, arrays, w)
            picks[i] = choice["index"]
            det = choice["details"]
            rows["top"].append({k: float(v[top]) for k, v in det.items()})
            rows["scored"].append({k: float(v[picks[i]]) for k, v in det.items()})
        else:
            rows["top"].append(check(traj[i, 0], times, arrays, w))
            rows["scored"].append(rows["top"][-1])
        valid = int(np.asarray(data["target_mask"][i]).sum())
        rows["target"].append(check(data["target"][i], times[:valid], arrays, w) if valid else None)
    light = (np.asarray(data["stop_reason"]) == 1) & (np.asarray(data["stop_distance"]) >= 0) & (np.asarray(data["stop_distance"]) <= STOP_RANGE_M)

    def share(flags, sel):
        sel = sel & np.array([f is not None for f in flags])
        return {"n": int(sel.sum()), "share": float(np.mean([flags[j] for j in np.flatnonzero(sel)])) if sel.any() else float("nan")}

    summary = {}
    for kind, r in rows.items():
        ok = np.array([x is not None for x in r])
        collide = [None if x is None else bool(np.isfinite(x["collide_t"])) for x in r]
        short = [None if x is None else x["headway_short_m"] > 0 for x in r]
        cross = [None if x is None else bool(np.isfinite(x["overshoot_m"]) and x["overshoot_m"] > STOP_TOLERANCE_M) for x in r]
        summary[kind] = {"collide": share(collide, ok), "collide_following": share(collide, ok & follow),
                         "headway_short": share(short, ok & follow), "light_cross": share(cross, ok & light)}
    summary["changed"] = float(np.mean(picks != np.asarray(logits).argmax(1))) if n else float("nan")
    return {"pick": picks, "summary": summary}
