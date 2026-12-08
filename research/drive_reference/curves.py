"""Curve and junction turn speeds of AI vehicles, of the user's own driving and of the assisted drive.

    apps/learn/.venv-cuda/Scripts/python research/drive_reference/curves.py [--jobs 6]

Every track (one AI vehicle, or the truck) is resampled every metre of its path. Curvature is the
heading change over 10 m (kappa10, the window of the stack's curve speed rule) and over 4 m
(kappa4, near the stack's junction radius: headings over +-2 m). A curve event is a run where the
10 m radius is under 400 m, one turning direction, with at least 20 degrees of heading change.
Per event: the least radius, the speed there, the lateral acceleration v^2 kappa10 (90th percentile
over the event's metres, so one noisy heading does not count), the least
speed, and the approach: the point where the speed last stopped rising before the least speed
(onset), the distance from it to the curve's start, the deceleration on the way (90th percentile
over its metres) and the
mean one (v_on^2 - v_min^2) / 2d.
Free flow: no vehicle ahead within 40 m bumper to bumper (any vehicle, trailer or parked box whose
centre is within 2 m of the follower's heading line, up to 60 m ahead) from the onset to the end of
the curve, and the follower never under 1 m/s on the way (a stop for a junction or a light is not a
curve speed choice).
Junction: in 20261207 only. AI: segment 0 of its game path is a prefab part (TrafficState
path_kind 2). Truck: within 3 m of a junction curve of the provider's scene.
"""
import argparse
import json
import math
import multiprocessing

import numpy as np

from common import OUT, Recording, names, wrap

R_EVENT = 400.0
MIN_TURN_DEG = 20.0
LEAD_FREE_M = 40.0


def lead_gaps(rec):
    """Bumper gap to the nearest box ahead, per actor row and per frame for the truck (inf: none)."""
    a = rec.a
    gap = np.full(len(a["id"]), np.inf)
    ego_gap = np.full(len(rec.t), np.inf)
    f = rec.f
    for fi in range(len(rec.t)):
        sl = rec.rows(fi)
        if sl.stop <= sl.start:
            continue
        ex, ey, eyaw = f["x"][fi], f["y"][fi], f["yaw"][fi]
        x = np.append(a["x"][sl], ex + (TRUCK_MID) * math.cos(eyaw))
        y = np.append(a["y"][sl], ey + (TRUCK_MID) * math.sin(eyaw))
        L = np.append(a["length"][sl], TRUCK_LEN)
        yaw = np.append(a["yaw"][sl], eyaw)
        near = np.hypot(x - ex, y - ey) < 300
        follower = np.append(rec.vehicle[sl], True) & near
        idx = np.nonzero(follower)[0]
        if not len(idx):
            continue
        c, s = np.cos(yaw[idx])[:, None], np.sin(yaw[idx])[:, None]
        dx = x[None, :] - x[idx][:, None]
        dy = y[None, :] - y[idx][:, None]
        along = dx * c + dy * s
        across = -dx * s + dy * c
        g = along - L[None, :] / 2 - L[idx][:, None] / 2
        ok = (along > 0) & (along < 60) & (np.abs(across) < 2.0) & near[None, :]
        ok[np.arange(len(idx)), idx] = False
        g = np.where(ok, g, np.inf).min(axis=1)
        n_actors = sl.stop - sl.start
        actor = idx < n_actors
        gap[sl.start + idx[actor]] = g[actor]
        if not actor[-1]:
            ego_gap[fi] = g[-1]
    return gap, ego_gap


# Truck box for the AI's lead search: the cab (front bumper 4.66 m, rear 2.29 m from the pose origin).
TRUCK_LEN = 4.66 + 2.29
TRUCK_MID = (4.66 - 2.29) / 2


def junction_index(rec):
    lines = rec.meta.get("junction_lines") or []
    # A scene with a handful of junction curves did not cover the drive (20261201: 1 curve).
    if len(lines) < 20:
        return None
    # Densify to about 1 m between points.
    dense = []
    for line in lines:
        p = np.asarray(line["points"])
        for i in range(len(p) - 1):
            n = max(1, int(math.ceil(math.hypot(*(p[i + 1] - p[i])))))
            for u in np.linspace(0, 1, n, endpoint=False):
                dense.append(p[i] + u * (p[i + 1] - p[i]))
        dense.append(p[-1])
    dense = np.asarray(dense)
    grid = {}
    for k, (x, y) in enumerate(dense):
        grid.setdefault((int(x // 5), int(y // 5)), []).append(k)
    return dense, grid


def near_junction(index, x, y, r=3.0):
    if index is None:
        return None
    dense, grid = index
    cx, cy = int(x // 5), int(y // 5)
    for i in (cx - 1, cx, cx + 1):
        for j in (cy - 1, cy, cy + 1):
            for k in grid.get((i, j), ()):
                if math.hypot(dense[k, 0] - x, dense[k, 1] - y) <= r:
                    return True
    return False


def resample(t, x, y, yaw, v, extra):
    """Every metre of path; extra: name -> per-sample array, taken at the nearest earlier sample."""
    ds = np.hypot(np.diff(x), np.diff(y))
    s = np.concatenate([[0], np.cumsum(ds)])
    keep = np.concatenate([[True], np.diff(s) > 1e-3])
    s, t, x, y, yaw, v = s[keep], t[keep], x[keep], y[keep], np.unwrap(yaw[keep]), v[keep]
    extra = {k: e[keep] for k, e in extra.items()}
    if len(s) < 5 or s[-1] < 60:
        return None
    g = np.arange(0, s[-1], 1.0)
    out = {"s": g, "t": np.interp(g, s, t), "x": np.interp(g, s, x), "y": np.interp(g, s, y),
           "psi": np.interp(g, s, yaw), "v": np.interp(g, s, v)}
    j = np.clip(np.searchsorted(s, g, side="right") - 1, 0, len(s) - 1)
    for k, e in extra.items():
        out[k] = e[j]
    n = len(g)

    def kappa(w):
        lo, hi = np.clip(np.arange(n) - w, 0, n - 1), np.clip(np.arange(n) + w, 0, n - 1)
        return (out["psi"][hi] - out["psi"][lo]) / np.maximum(hi - lo, 1)

    out["k10"], out["k4"] = kappa(5), kappa(2)
    lo, hi = np.clip(np.arange(n) - 3, 0, n - 1), np.clip(np.arange(n) + 3, 0, n - 1)
    out["along"] = out["v"] * (out["v"][hi] - out["v"][lo]) / np.maximum(hi - lo, 1)
    return out


def events_of(p):
    k = p["k10"]
    n = len(k)
    curved = np.abs(k) > 1 / R_EVENT
    sign = np.sign(k)
    events = []
    i = 0
    while i < n:
        if not curved[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and (curved[j + 1] and sign[j + 1] == sign[i] or
                             not curved[j + 1] and np.any(curved[j + 1:j + 11] & (sign[j + 1:j + 11] == sign[i]))):
            j += 1
        turn = abs(p["psi"][j] - p["psi"][i])
        if math.degrees(turn) >= MIN_TURN_DEG:
            events.append((i, j))
        i = j + 1
    return events


def describe(p, i, j, free_gap=None):
    v, k10, k4 = p["v"], p["k10"], p["k4"]
    seg = slice(i, j + 1)
    peak = i + int(np.argmax(np.abs(k10[seg])))
    lat = v[seg] ** 2 * np.abs(k10[seg])
    vmin_i = i + int(np.argmin(v[seg]))
    # Onset: walk back from the least speed while the speed keeps rising (0.05 m/s noise).
    on = vmin_i
    while on > 0 and v[on - 1] >= v[on] - .05 and vmin_i - on < 400:
        on -= 1
    dv = v[on] - v[vmin_i]
    d = p["s"][vmin_i] - p["s"][on]
    decel = -p["along"][on:vmin_i + 1]
    e = {"x": round(float(p["x"][peak]), 1), "y": round(float(p["y"][peak]), 1), "t": float(p["t"][peak]),
         "heading": round(float(wrap(p["psi"][peak])), 3), "turn_deg": round(math.degrees(abs(p["psi"][j] - p["psi"][i])), 1),
         "length_m": int(j - i), "r_min": round(1 / max(abs(k10[peak]), 1e-6), 1),
         "r_min4": round(1 / max(float(np.abs(k4[seg]).max()), 1e-6), 1),
         "v_peak": round(float(v[peak]), 2), "v_min": round(float(v[vmin_i]), 2), "v_on": round(float(v[on]), 2),
         "lat_peak": round(float(np.percentile(lat, 90)), 2), "lat_at_rmin": round(float(v[peak] ** 2 * abs(k10[peak])), 2),
         "onset_to_entry_m": round(float(p["s"][i] - p["s"][on]), 1) if dv >= .5 else None,
         "onset_to_vmin_m": round(float(d), 1) if dv >= .5 else None,
         "decel_max": round(float(np.percentile(decel, 90)), 2) if dv >= .5 and len(decel) else None,
         "decel_mean": round(float((v[on] ** 2 - v[vmin_i] ** 2) / (2 * d)), 2) if dv >= .5 and d > 1 else None,
         "slowed": bool(dv >= 1.0)}
    lo = max(0, on - 20)
    e["stopped"] = bool(v[lo:j + 1].min() < 1.0)
    if free_gap is not None:
        e["free"] = bool(np.all(free_gap[lo:j + 1] > LEAD_FREE_M)) and not e["stopped"]
    return e, peak


def analyse(name):
    rec = Recording(name)
    gap, ego_gap = lead_gaps(rec)
    jidx = junction_index(rec)
    out = []
    a = rec.a
    for vid, rows in rec.tracks().items():
        t = rec.t[a["f"][rows]]
        cut = np.nonzero(np.diff(t) > .3)[0] + 1
        cls = rec.cls[rows[0]]
        for part in np.split(np.arange(len(rows)), cut):
            if len(part) < 40:
                continue
            r = rows[part]
            p = resample(t[part], a["x"][r], a["y"][r], a["yaw"][r], a["speed"][r],
                         {"gap": gap[r], "seg": a["seg_kind"][r].astype(int)})
            if p is None:
                continue
            for i, j in events_of(p):
                e, peak = describe(p, i, j, p["gap"])
                seg = int(p["seg"][peak])
                e.update(recording=name, who="ai", cls=cls, id=vid, trailer=cls == "truck_trailer",
                         junction=None if seg == 0 else seg == 2)
                out.append(e)
    f = rec.f
    t = rec.t
    cut = np.nonzero(np.diff(t) > .3)[0] + 1
    mode_code = np.select([rec.mode == "assist", rec.mode == "human"], [1, 2], 0)
    for part in np.split(np.arange(len(t)), cut):
        if len(part) < 40:
            continue
        p = resample(t[part], f["x"][part], f["y"][part], f["yaw"][part], np.maximum(f["speed"][part], 0),
                     {"gap": ego_gap[part], "mode": mode_code[part], "trailer": f["trailer"][part], "limit": f["limit"][part],
                      "armed": f["armed"][part]})
        if p is None:
            continue
        for i, j in events_of(p):
            e, peak = describe(p, i, j, p["gap"])
            lo = max(0, i - 100)
            modes = set(p["mode"][lo:j + 1].tolist())
            who = "assist" if modes == {1} or modes == {0, 1} else "human" if 1 not in modes and 2 in modes else "mixed"
            e.update(recording=name, who=who, cls="ego", trailer=bool(p["trailer"][peak] > .5),
                     limit=None if not np.isfinite(p["limit"][peak]) else round(float(p["limit"][peak]), 2),
                     junction=near_junction(jidx, p["x"][peak], p["y"][peak]))
            out.append(e)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--jobs", type=int, default=6)
    a = ap.parse_args()
    with multiprocessing.Pool(min(a.jobs, 6)) as pool:
        parts = pool.map(analyse, names())
    events = [e for p in parts for e in p]
    OUT.mkdir(exist_ok=True)
    (OUT / "curve_events.json").write_text(json.dumps(events))
    print(len(events), "events")


if __name__ == "__main__":
    main()
