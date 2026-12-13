"""Open-loop metrics of predicted trajectories against the rule stack's (stage B, docs/40).

All on numpy arrays: pred and target [N, T, 4] (x, y, yaw, v in the ego frame), mask [N, T]
(1 = the target point exists), times [T] (s).
- ADE@h: per sample the mean displacement over its points up to h, averaged over the samples
  whose target reaches h; FDE@h: the displacement at h over the same samples. HORIZONS 1, 3, 5, 8 s
  (a horizon past the grid's last time uses the last time).
- Lateral and longitudinal errors: the displacement in the target point's own frame (its yaw):
  along it (lon) and across it (lat), mean absolute over all valid points and at the last time.
- Speed (m/s) and yaw (deg) mean absolute errors over all valid points.
- The executed span (EXEC_S): the closed loop (sim_city --traj-policy) asks for a new trajectory
  every sample_every_s (0.5 s) and its follower's speed feed-forward reads the trajectory up to
  lag_s + 0.25 s (0.65 s) ahead, so the points up to EXEC_S are the ones the truck drives on.
  ADE, FDE, |lat|, |lon| and |v| over those points, on the samples whose target reaches EXEC_S
  ("*_exec").
- A multi-mode prediction is scored by its most likely mode; min-of-K (minADE, minFDE) is extra.
- Situations (scene.SITUATIONS): the same metrics on the samples of each situation.
- Stop compliance: samples with a stop in force (stop reason > 0) whose line is within
  STOP_RANGE_M of the front bumper. Progress = the largest arc length along the route of any
  trajectory point beyond base_link's projection (the front bumper moves as far as base_link);
  reaching the signal line counts, while other stops allow
  STOP_TOLERANCE_M. Reported: the crossing rate of the target and of the prediction, the
  violation rate (the prediction crosses where the target does not: the stack held the line),
  and the mean overshoot past the line of those violations; per stop reason too.
"""
import math

import numpy as np

from . import scene as S, scorer

HORIZONS = (1.0, 3.0, 5.0, 8.0)
EXEC_S = 1.0
EXEC_KEYS = ("ade_exec", "fde_exec", "lat_exec", "lon_exec", "v_mae_exec")
STOP_RANGE_M = 80.0
STOP_TOLERANCE_M = scorer.STOP_TOLERANCE_M


def horizon_index(times, h):
    """Index of the last grid time at or before h (the last index when h is past the grid)."""
    times = np.asarray(times)
    k = int(np.searchsorted(times, h + 1e-6, side="right")) - 1
    return min(max(k, 0), len(times) - 1)


def pointwise(pred, target):
    """Displacement, |lat|, |lon|, |yaw| (rad) and |v| errors, each [N, T]."""
    e = pred[..., :2] - target[..., :2]
    psi = target[..., 2]
    c, s = np.cos(psi), np.sin(psi)
    return {"disp": np.linalg.norm(e, axis=-1), "lon": np.abs(e[..., 0] * c + e[..., 1] * s),
            "lat": np.abs(-e[..., 0] * s + e[..., 1] * c), "yaw": np.abs(S.wrap(pred[..., 2] - target[..., 2])),
            "v": np.abs(pred[..., 3] - target[..., 3])}


def _mean_over_points(x, mask):
    """Per sample mean over its valid points (nan without any)."""
    n = mask.sum(1)
    with np.errstate(invalid="ignore", divide="ignore"):
        return np.where(n > 0, (x * mask).sum(1) / np.maximum(n, 1), np.nan)


def _nanmean(x):
    x = np.asarray(x, dtype=np.float64)
    x = x[np.isfinite(x)]
    return float(x.mean()) if len(x) else float("nan")


def summary(pred, target, mask, times, select=None):
    """The metrics of the module docstring for the selected samples (boolean [N] or None)."""
    pred, target, mask = np.asarray(pred, np.float64), np.asarray(target, np.float64), np.asarray(mask, np.float64)
    if select is not None:
        pred, target, mask = pred[select], target[select], mask[select]
    has = mask.sum(1) > 0
    out = {"n": int(has.sum())}
    if not has.any():
        for h in HORIZONS:
            out[f"ade_{h:g}"] = out[f"fde_{h:g}"] = float("nan")
            out[f"n_{h:g}"] = 0
        for k in ("ade", "lat", "lon", "lat_end", "lon_end", "v_mae", "yaw_mae_deg") + EXEC_KEYS:
            out[k] = float("nan")
        out["n_exec"] = 0
        return out
    p = pointwise(pred, target)
    for h in HORIZONS:
        k = horizon_index(times, h)
        reach = mask[:, k] > 0.5
        sub = mask[:, :k + 1]
        out[f"ade_{h:g}"] = _nanmean(_mean_over_points(p["disp"][:, :k + 1], sub)[reach])
        out[f"fde_{h:g}"] = _nanmean(p["disp"][reach, k])
        out[f"n_{h:g}"] = int(reach.sum())
    k = horizon_index(times, EXEC_S)
    reach = mask[:, k] > 0.5
    sub = mask[:, :k + 1]
    for name, key in (("ade", "disp"), ("lat", "lat"), ("lon", "lon"), ("v_mae", "v")):
        out[f"{name}_exec"] = _nanmean(_mean_over_points(p[key][:, :k + 1], sub)[reach])
    out["fde_exec"] = _nanmean(p["disp"][reach, k])
    out["n_exec"] = int(reach.sum())
    out["ade"] = _nanmean(_mean_over_points(p["disp"], mask))
    out["lat"] = _nanmean(_mean_over_points(p["lat"], mask))
    out["lon"] = _nanmean(_mean_over_points(p["lon"], mask))
    last = mask[:, -1] > 0.5
    out["lat_end"] = _nanmean(p["lat"][last, -1])
    out["lon_end"] = _nanmean(p["lon"][last, -1])
    out["v_mae"] = _nanmean(_mean_over_points(p["v"], mask))
    out["yaw_mae_deg"] = math.degrees(_nanmean(_mean_over_points(p["yaw"], mask))) if out["n"] else float("nan")
    return out


def fde_curve(pred, target, mask):
    """Mean displacement at every grid time over the samples that reach it, [T]."""
    disp = np.linalg.norm(np.asarray(pred)[..., :2] - np.asarray(target)[..., :2], axis=-1)
    m = np.asarray(mask) > 0.5
    with np.errstate(invalid="ignore", divide="ignore"):
        return np.where(m.sum(0) > 0, (disp * m).sum(0) / np.maximum(m.sum(0), 1), np.nan)


def best_mode(traj, logits):
    """The most likely mode of each sample: traj [N, K, T, 4], logits [N, K] -> [N, T, 4]."""
    k = np.asarray(logits).argmax(1)
    return np.asarray(traj)[np.arange(len(k)), k]


def min_of_k(traj, target, mask, times):
    """minADE (over all points) and minFDE at the last grid time over the K modes."""
    traj = np.asarray(traj, np.float64)
    disp = np.linalg.norm(traj[..., :2] - np.asarray(target, np.float64)[:, None, :, :2], axis=-1)   # [N, K, T]
    m = np.asarray(mask, np.float64)[:, None]
    n = m.sum(-1)
    with np.errstate(invalid="ignore", divide="ignore"):
        ade = np.where(n > 0, (disp * m).sum(-1) / np.maximum(n, 1), np.nan)
    has = np.asarray(mask).sum(1) > 0
    last = np.asarray(mask)[:, -1] > 0.5
    return {"min_ade": _nanmean(np.nanmin(ade[has], axis=1)) if has.any() else float("nan"),
            "min_fde_end": _nanmean(disp[last, :, -1].min(1)) if last.any() else float("nan"), "k": int(traj.shape[1])}


def progress(points, mask, route, route_n):
    """Largest arc length along the route beyond base_link's projection reached by the valid
    points of each sample ([N]; nan without a route)."""
    out = np.full(len(points), np.nan)
    for i in range(len(points)):
        n = int(route_n[i])
        valid = np.asarray(mask[i]) > 0.5
        if n < 2 or not valid.any():
            continue
        r = np.asarray(route[i][:n], np.float64)
        s, _, _ = S.route_project(np.vstack([[0.0, 0.0], np.asarray(points[i])[valid, :2]]), r)
        out[i] = float((s[1:] - s[0]).max())
    return out


def stop_compliance(pred, target, mask, route, route_n, stop_reason, stop_distance, select=None,
                    max_distance=STOP_RANGE_M, tolerance=STOP_TOLERANCE_M):
    reason = np.asarray(stop_reason)
    dist = np.asarray(stop_distance, np.float64)
    sel = (reason > 0) & (dist >= 0) & (dist <= max_distance)
    if select is not None:
        sel &= select
    idx = np.flatnonzero(sel)

    def block(ids):
        if not len(ids):
            return {"n": 0, "target_cross": float("nan"), "pred_cross": float("nan"), "violation": float("nan"),
                    "overshoot_m": float("nan"), "violations": 0}
        pp = progress(np.asarray(pred)[ids], np.asarray(mask)[ids], np.asarray(route)[ids], np.asarray(route_n)[ids])
        pt = progress(np.asarray(target)[ids], np.asarray(mask)[ids], np.asarray(route)[ids], np.asarray(route_n)[ids])
        d = dist[ids]
        ok = np.isfinite(pp) & np.isfinite(pt)
        light = reason[ids] == 1
        cross_p = ok & np.where(light, scorer.signal_reached(pp, d), pp > d + tolerance)
        cross_t = ok & np.where(light, scorer.signal_reached(pt, d), pt > d + tolerance)
        viol = cross_p & ~cross_t
        n = int(ok.sum())
        return {"n": n, "target_cross": float(cross_t.sum() / max(n, 1)), "pred_cross": float(cross_p.sum() / max(n, 1)),
                "violation": float(viol.sum() / max(n, 1)), "violations": int(viol.sum()),
                "overshoot_m": float((pp[viol] - d[viol]).mean()) if viol.any() else float("nan")}

    out = block(idx)
    out["by_reason"] = {S.STOP_REASONS[r]: block(idx[reason[idx] == r]) for r in range(1, len(S.STOP_REASONS))}
    out["range_m"], out["tolerance_m"] = max_distance, tolerance
    return out


def evaluate(traj, logits, data, times):
    """Every metric of one model (or baseline) on a split: traj [N, K, T, 4], logits [N, K]; data
    holds the split's target, target_mask, situation and the stop and route arrays."""
    pred = best_mode(traj, logits)
    target, mask = np.asarray(data["target"]), np.asarray(data["target_mask"])
    out = {"all": summary(pred, target, mask, times), "curve": fde_curve(pred, target, mask).tolist(),
           "situations": {}, "stop": stop_compliance(pred, target, mask, data["route"], data["route_n"], data["stop_reason"],
                                                     data["stop_distance"])}
    sit = np.asarray(data["situation"])
    for i, name in enumerate(S.SITUATIONS):
        out["situations"][name] = summary(pred, target, mask, times, sit[:, i])
    if np.asarray(traj).shape[1] > 1:
        out["min_of_k"] = min_of_k(traj, target, mask, times)
    return out
