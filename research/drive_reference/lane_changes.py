"""Lane changes of AI vehicles and of the truck, and the gaps they took in the target lane.

    apps/learn/.venv-cuda/Scripts/python research/drive_reference/lane_changes.py [--jobs 6]

Two detectors:
- crossing (recordings with the provider's scene: 20261201-2106, 20261201-2340, 20261207): a
  track's centre crosses a "lane" boundary (between two lanes of one direction) while heading
  within 25 degrees of it. Works on curves; only where the scene was drawn (180 m around the truck).
- straight (every recording, from the track alone): a 12 s window above 5 m/s whose first and last
  2 s hold the same heading (within 2 degrees) and lie on two parallel lines 2.8-5.5 m apart, the
  window straight within 6 degrees. Where the scene exists each detection is checked: it crossed a
  "lane" boundary, a "centre" one (an overtake on the oncoming lane), or no boundary (a lane shift of
  the road itself, or a lane that ends) while the scene covered it.

Gaps, at the start of the lateral move (the decision) and when the centre crosses the boundary (or
half way): the nearest box ahead and behind in the target lane (centre 0.4-4.4 m beyond the crossed
boundary; straight detector: within 1.75 m of the end line), heading within 20 degrees, bumper to
bumper along the road direction. A changer's own trailers are part of it (its rear is the last
trailer's rear), the truck's trailer as in common.ego_rear. The vehicle behind: its least
acceleration (speed change over 1 s) and its speed drop over the next 6 s, and the least centre
distance to the changer.
"""
import argparse
import json
import math
import multiprocessing

import numpy as np

from common import OUT, TRUCK_FRONT_M, Recording, clock, names, wrap

WINDOW_S = 12.0
END_S = 2.0


class Boundaries:
    def __init__(self, meta):
        b = meta.get("boundaries") or {}
        self.seg, self.kind = [], []
        for kind in ("lane", "centre", "edge"):
            for s in b.get(kind, []):
                self.seg.append(s)
                self.kind.append(kind)
        self.seg = np.asarray(self.seg, float).reshape(-1, 4)
        self.grid = {}
        for k, (ax, ay, bx, by) in enumerate(self.seg):
            for gx in range(int(min(ax, bx) // 10), int(max(ax, bx) // 10) + 1):
                for gy in range(int(min(ay, by) // 10), int(max(ay, by) // 10) + 1):
                    self.grid.setdefault((gx, gy), []).append(k)

    def __bool__(self):
        return len(self.seg) > 0

    def near(self, p, q):
        ks = set()
        for gx in range(int(min(p[0], q[0]) // 10), int(max(p[0], q[0]) // 10) + 1):
            for gy in range(int(min(p[1], q[1]) // 10), int(max(p[1], q[1]) // 10) + 1):
                ks.update(self.grid.get((gx, gy), ()))
        return ks

    def crossing(self, p, q, kinds=("lane",)):
        """First boundary segment of these kinds that p->q crosses: (index, kind) or None."""
        for k in self.near(p, q):
            if self.kind[k] not in kinds:
                continue
            ax, ay, bx, by = self.seg[k]
            d1 = (bx - ax) * (p[1] - ay) - (by - ay) * (p[0] - ax)
            d2 = (bx - ax) * (q[1] - ay) - (by - ay) * (q[0] - ax)
            if d1 * d2 >= 0:
                continue
            e1 = (q[0] - p[0]) * (ay - p[1]) - (q[1] - p[1]) * (ax - p[0])
            e2 = (q[0] - p[0]) * (by - p[1]) - (q[1] - p[1]) * (bx - p[0])
            if e1 * e2 < 0:
                return k, self.kind[k]
        return None

    def covered(self, p, q):
        return any(self.kind[k] in ("lane", "centre", "edge") for k in self.near(p, q))


class Presence:
    """Where vehicles drove: every AI vehicle (4 Hz) and the truck, on a 10 m grid."""

    def __init__(self, rec):
        a = rec.a
        keep = rec.vehicle & (a["f"] % 5 == 0) & (a["speed"] > 2)
        x = np.concatenate([a["x"][keep], rec.f["x"][::5]])
        y = np.concatenate([a["y"][keep], rec.f["y"][::5]])
        yaw = np.concatenate([a["yaw"][keep], rec.f["yaw"][::5]])
        ids = np.concatenate([a["id"][keep].astype(np.int64), np.zeros(len(rec.f["x"][::5]), np.int64)])
        self.x, self.y, self.yaw, self.id = x, y, yaw, ids
        order = np.lexsort((y // 10, x // 10))
        keys = np.stack([(x[order] // 10).astype(np.int64), (y[order] // 10).astype(np.int64)], 1)
        self.grid = {}
        if len(order):
            cut = np.nonzero(np.any(np.diff(keys, axis=0) != 0, axis=1))[0] + 1
            for part in np.split(np.arange(len(order)), cut):
                self.grid[tuple(keys[part[0]])] = order[part]

    def vehicles_near(self, px, py, th, own_id, r=1.5, along=10.0):
        """Ids of vehicles (other than own_id) that drove within r metres across and along metres
        along of (px, py), heading within 10 degrees of th."""
        found = set()
        c, s = math.cos(th), math.sin(th)
        for gx in range(int((px - along) // 10), int((px + along) // 10) + 1):
            for gy in range(int((py - along) // 10), int((py + along) // 10) + 1):
                idx = self.grid.get((gx, gy))
                if idx is None:
                    continue
                dx, dy = self.x[idx] - px, self.y[idx] - py
                ok = (np.abs(dx * c + dy * s) <= along) & (np.abs(-dx * s + dy * c) <= r) &                      (np.abs(wrap(self.yaw[idx] - th)) < math.radians(10)) & (self.id[idx] != own_id)
                found.update(self.id[idx][ok].tolist())
        return found


def two_lanes(presence, origin, th, d0, d1, s0, s1, own_id):
    """The lane change went from one lane that goes on to another that was already there: some other
    vehicle drove the start lane 15 m past the end of the move, and some drove the target lane
    15 m before its start. Without both, the move is the road's own (a lane shift through a
    junction, a lane that ends) or unproven."""
    c, s = math.cos(th), math.sin(th)

    def at(along, lat):
        return origin[0] + along * c - lat * s, origin[1] + along * s + lat * c

    keep = presence.vehicles_near(*at(s1 + 15, d0), th, own_id)
    target = presence.vehicles_near(*at(s0 - 15, d1), th, own_id)
    return len(keep), len(target)


def detect_straight(t, x, y, yaw, v):
    out = []
    n = len(t)
    i = 0
    while i < n:
        j = int(np.searchsorted(t, t[i] + WINDOW_S))
        if j >= n:
            break
        if v[i:j].min() < 5:
            i += 4
            continue
        pre = slice(i, int(np.searchsorted(t, t[i] + END_S)))
        post = slice(int(np.searchsorted(t, t[j] - END_S)), j + 1)
        hp = math.atan2(np.sin(yaw[pre]).mean(), np.cos(yaw[pre]).mean())
        hq = math.atan2(np.sin(yaw[post]).mean(), np.cos(yaw[post]).mean())
        if abs(wrap(hp - hq)) > math.radians(2):
            i += 4
            continue
        th = math.atan2(math.sin(hp) + math.sin(hq), math.cos(hp) + math.cos(hq))
        if np.abs(wrap(yaw[i:j + 1] - th)).max() > math.radians(6):
            i += 4
            continue
        d = -(x[i:j + 1] - x[i]) * math.sin(th) + (y[i:j + 1] - y[i]) * math.cos(th)
        dp, dq = d[:pre.stop - i], d[post.start - i:]
        if dp.std() > .25 or dq.std() > .25:
            i += 4
            continue
        delta = dq.mean() - dp.mean()
        if not 2.8 <= abs(delta) <= 5.5:
            i += 4
            continue
        rel = (d - dp.mean()) / delta
        start = i + int(np.argmax(rel > .3 / abs(delta)))
        mid = i + int(np.argmax(rel > .5))
        end = i + int(np.argmax(rel > 1 - .3 / abs(delta)))
        # Target lane: within 1.75 m of the end line, in the frame through the window's first point.
        out.append({"origin": (float(x[i]), float(y[i])), "theta": th, "lat": (dq.mean() - 1.75, dq.mean() + 1.75),
                    "start": start, "mid": mid, "end": end, "side": "left" if delta > 0 else "right",
                    "lateral_m": round(abs(float(delta)), 2), "i0": i, "i1": j})
        i = int(np.searchsorted(t, t[end] + 6))
    return out


def detect_crossing(t, x, y, yaw, v, bounds):
    out = []
    n = len(t)
    i = 0
    step = 5
    while i + step < n:
        j = i + step
        if v[i] < 3:
            i = j
            continue
        hit = bounds.crossing((x[i], y[i]), (x[j], y[j]))
        if hit is None:
            i = j
            continue
        k, _ = hit
        ax, ay, bx, by = bounds.seg[k]
        th = math.atan2(by - ay, bx - ax)
        if abs(wrap(th - yaw[j])) > math.pi / 2:
            th = wrap(th + math.pi)
        if abs(wrap(th - yaw[j])) > math.radians(25):
            i = j
            continue
        c, s = math.cos(th), math.sin(th)
        # Signed distance to the boundary line (left of the road direction positive) around the crossing.
        lo = int(np.searchsorted(t, t[i] - 6))
        hi = int(np.searchsorted(t, t[j] + 6))
        d = -(x[lo:hi] - ax) * s + (y[lo:hi] - ay) * c
        side = "left" if d[j - lo] > d[i - lo] else "right"
        before = np.abs(d[:i - lo + 1])
        after = np.abs(d[j - lo:])
        start = lo + (int(np.nonzero(before >= .85 * before.max())[0][-1]) if len(before) else i)
        end = j + (int(np.argmax(after >= .85 * after.max())) if len(after) else 0)
        sign = 1 if side == "left" else -1
        lat = (.4, 4.4) if sign > 0 else (-4.4, -.4)
        out.append({"origin": (float(ax), float(ay)), "theta": th, "lat": lat, "start": start, "mid": i,
                    "end": end, "side": side, "lateral_m": round(float(abs(d[end - lo] - d[start - lo])), 2), "i0": start, "i1": end})
        i = int(np.searchsorted(t, t[j] + 6))
    return out


def combo_extent(rec, sl, k, c, s, cx, cy, length):
    a = rec.a
    front, rear = length / 2, -length / 2
    ids = {int(a["id"][k])}
    members = {k}
    for _ in range(4):
        for r in range(sl.start, sl.stop):
            if int(a["towed_by"][r]) in ids and r not in members:
                members.add(r)
                ids.add(int(a["id"][r]))
                al = (a["x"][r] - cx) * c + (a["y"][r] - cy) * s
                rear = min(rear, al - a["length"][r] / 2)
    return front, rear, members


def gaps_at(rec, fi, origin, th, lat_range, changer_id=None):
    a = rec.a
    sl = rec.rows(fi)
    c, s = math.cos(th), math.sin(th)
    f = rec.f
    if changer_id is None:
        cx, cy, cv = f["x"][fi], f["y"][fi], f["speed"][fi]
        front = TRUCK_FRONT_M
        rx, ry = rec.ego_rear(fi)
        rear = (rx - cx) * c + (ry - cy) * s
        members = set()
    else:
        m = np.nonzero(a["id"][sl] == changer_id)[0]
        if not len(m):
            return None
        k = sl.start + int(m[0])
        cx, cy, cv = a["x"][k], a["y"][k], a["speed"][k]
        front, rear, members = combo_extent(rec, sl, k, c, s, cx, cy, a["length"][k])
    ahead = behind = None
    for r in range(sl.start, sl.stop):
        if r in members or rec.cls[r] in ("train", "parked"):
            continue
        if abs(wrap(a["yaw"][r] - th)) > math.radians(20):
            continue
        lat = -(a["x"][r] - origin[0]) * s + (a["y"][r] - origin[1]) * c
        if not lat_range[0] <= lat <= lat_range[1]:
            continue
        al = (a["x"][r] - cx) * c + (a["y"][r] - cy) * s
        L = a["length"][r]
        info = {"speed": round(float(a["speed"][r]), 2), "rel": round(float(a["speed"][r] - cv), 2), "cls": rec.cls[r],
                "id": int(a["id"][r])}
        if al - L / 2 > front:
            g = al - L / 2 - front
            if g < 200 and (ahead is None or g < ahead["gap"]):
                ahead = dict(info, gap=round(float(g), 1))
        elif al + L / 2 < rear:
            g = rear - (al + L / 2)
            if g < 200 and (behind is None or g < behind["gap"]) and not (behind or {}).get("beside"):
                behind = dict(info, gap=round(float(g), 1))
        else:
            behind = dict(info, gap=0.0, beside=True)
    return {"ahead": ahead, "behind": behind, "speed": round(float(cv), 2), "rear": round(float(rear), 2)}


def follower_reaction(rec, fi, follower_id, changer_id, horizon=6.0):
    a = rec.a
    t0 = rec.t[fi]
    ts, vs, dist = [], [], []
    j = fi
    while j < len(rec.t) and rec.t[j] <= t0 + horizon:
        sl = rec.rows(j)
        ids = a["id"][sl]
        m = np.nonzero(ids == follower_id)[0]
        if len(m):
            r = sl.start + m[0]
            ts.append(rec.t[j])
            vs.append(a["speed"][r])
            if changer_id is None:
                cx, cy = rec.f["x"][j], rec.f["y"][j]
            else:
                n = np.nonzero(ids == changer_id)[0]
                cx, cy = (a["x"][sl.start + n[0]], a["y"][sl.start + n[0]]) if len(n) else (np.nan, np.nan)
            dist.append(math.hypot(a["x"][r] - cx, a["y"][r] - cy))
        j += 1
    if len(ts) < 10:
        return None
    ts, vs = np.asarray(ts), np.asarray(vs)
    k = np.searchsorted(ts, ts + 1.0)
    ok = k < len(ts)
    acc = (vs[k[ok]] - vs[ok]) / (ts[k[ok]] - ts[ok])
    return {"min_accel": round(float(acc.min()), 2) if len(acc) else None, "speed_drop": round(float(vs[0] - vs.min()), 2),
            "min_centre_dist": round(float(np.nanmin(dist)), 1)}


def describe(rec, ev, track_t, track_f, who, cls, vid, method, bounds, x, y, presence):
    th, origin = ev["theta"], ev["origin"]
    c, s = math.cos(th), math.sin(th)

    def frame(i):
        dx, dy = x[i] - origin[0], y[i] - origin[1]
        return dx * c + dy * s, -dx * s + dy * c

    s0, d0 = frame(ev["start"])
    s1, d1 = frame(ev["end"])
    keep, target = two_lanes(presence, origin, th, d0, d1, s0, s1, vid if who != "ego" else 0)
    out = {"recording": rec.name, "method": method, "who": who, "cls": cls, "id": vid, "time": clock(track_t[ev["start"]]),
           "t": float(track_t[ev["start"]]), "side": ev["side"], "duration_s": round(float(track_t[ev["end"]] - track_t[ev["start"]]), 2),
           "lateral_m": round(abs(d1 - d0), 2), "x": round(float(x[ev["mid"]]), 1), "y": round(float(y[ev["mid"]]), 1),
           "start_lane_users": keep, "target_lane_users": target, "valid": keep > 0 and target > 0 and 2.5 <= abs(d1 - d0) <= 5.5}
    changer = None if who == "ego" else vid
    for tag in ("start", "mid"):
        g = gaps_at(rec, int(track_f[ev[tag]]), ev["origin"], ev["theta"], ev["lat"], changer)
        if g is None:
            return None
        out[tag] = g
    b = out["start"]["behind"]
    if b:
        out["follower"] = follower_reaction(rec, int(track_f[ev["start"]]), b["id"], changer)
    fi = int(track_f[ev["start"]])
    if who == "ego":
        out["mode"] = rec.mode[fi]
        out["trailer"] = bool(rec.f["trailer"][fi] > .5)
    else:
        out["trailer"] = cls == "truck_trailer"
    if method == "straight" and bounds:
        p = (x[ev["i0"]], y[ev["i0"]])
        q = (x[ev["i1"]], y[ev["i1"]])
        hit = None
        for i in range(ev["i0"], ev["i1"] - 5, 5):
            hit = hit or bounds.crossing((x[i], y[i]), (x[i + 5], y[i + 5]), kinds=("lane", "centre"))
        out["check"] = hit[1] if hit else ("none" if bounds.covered(p, q) else "no_scene")
    return out


def analyse(name):
    rec = Recording(name)
    bounds = Boundaries(rec.meta)
    presence = Presence(rec)
    a = rec.a
    events = []
    tracks = []
    for vid, rows in rec.tracks().items():
        f = a["f"][rows]
        t = rec.t[f]
        cut = np.nonzero(np.diff(t) > .3)[0] + 1
        for part in np.split(np.arange(len(rows)), cut):
            if len(part) >= 200:
                r = rows[part]
                tracks.append(("ai", rec.cls[r[0]], vid, t[part], f[part], a["x"][r], a["y"][r], a["yaw"][r], a["speed"][r]))
    fr = rec.f
    cut = np.nonzero(np.diff(rec.t) > .3)[0] + 1
    for part in np.split(np.arange(len(rec.t)), cut):
        if len(part) >= 200:
            tracks.append(("ego", "ego", 0, rec.t[part], part, fr["x"][part], fr["y"][part], fr["yaw"][part], np.maximum(fr["speed"][part], 0)))
    for who, cls, vid, t, f, x, y, yaw, v in tracks:
        for ev in detect_straight(t, x, y, yaw, v):
            e = describe(rec, ev, t, f, who, cls, vid, "straight", bounds, x, y, presence)
            if e:
                events.append(e)
        if bounds:
            for ev in detect_crossing(t, x, y, yaw, v, bounds):
                e = describe(rec, ev, t, f, who, cls, vid, "crossing", bounds, x, y, presence)
                if e:
                    events.append(e)
    for e in events:
        if e["who"] == "ego":
            e["who"] = "assist" if e["mode"] == "assist" else "human"
    return events


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--jobs", type=int, default=6)
    a = ap.parse_args()
    with multiprocessing.Pool(min(a.jobs, 6)) as pool:
        parts = pool.map(analyse, names())
    events = [e for p in parts for e in p]
    OUT.mkdir(exist_ok=True)
    (OUT / "lane_change_events.json").write_text(json.dumps(events, default=float))
    print(len(events), "lane changes")


if __name__ == "__main__":
    main()
