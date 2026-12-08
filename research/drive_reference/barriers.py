"""Barrier openings and closings: who was near each barrier when it started to open (closed -> opening)
and when it started to close (open -> closing).

    apps/learn/.venv-cuda/Scripts/python research/drive_reference/barriers.py

Barrier frame: `along` is the distance along the barrier's yaw (SemaphoreState.yaw), `across` to
its left. The truck is placed by its front bumper, an AI vehicle by its box centre and its bumper
gap (distance from the barrier to the nearest point of its box along its own heading).
Barriers whose only state is 4 (unknown) are left out.
"""
import json
import math

import numpy as np

from common import OUT, Recording, clock, names, wrap

NEAR_M = 60.0


def frame_view(rec, fi, bx, by, byaw):
    c, s = math.cos(byaw), math.sin(byaw)

    def local(x, y):
        dx, dy = x - bx, y - by
        return dx * c + dy * s, -dx * s + dy * c

    f = rec.f
    ex, ey = rec.ego_front(fi)
    ea, ec = local(ex, ey)
    heading = float(wrap(f["yaw"][fi] - byaw))
    # Distance the truck still has to cover towards the barrier: along its own heading.
    to_barrier = (bx - ex) * math.cos(f["yaw"][fi]) + (by - ey) * math.sin(f["yaw"][fi])
    ego = {"along": round(ea, 1), "across": round(ec, 1), "dist": round(math.hypot(ea, ec), 1),
           "ahead_m": round(to_barrier, 1), "speed": round(float(f["speed"][fi]), 2),
           "heading_rel_deg": round(math.degrees(heading)), "mode": rec.mode[fi]}
    a = rec.a
    sl = rec.rows(fi)
    ai = []
    for k in range(sl.start, sl.stop):
        if not rec.vehicle[k]:
            continue
        al, ac = local(a["x"][k], a["y"][k])
        d = math.hypot(al, ac)
        if d > NEAR_M:
            continue
        hx, hy = math.cos(a["yaw"][k]), math.sin(a["yaw"][k])
        ahead = (bx - a["x"][k]) * hx + (by - a["y"][k]) * hy - a["length"][k] / 2
        ai.append({"id": int(a["id"][k]), "class": rec.cls[k], "along": round(al, 1), "across": round(ac, 1),
                   "dist": round(d, 1), "ahead_m": round(float(ahead), 1), "speed": round(float(a["speed"][k]), 2),
                   "heading_rel_deg": round(math.degrees(float(wrap(a["yaw"][k] - byaw))))})
    ai.sort(key=lambda r: r["dist"])
    return ego, ai


def analyse(name):
    rec = Recording(name)
    bc, bw, uid = rec.barrier_changes, rec.barrier_where, rec.barrier_uid
    events = []
    for k in range(len(bw)):
        rows = bc[bc[:, 1] == k]
        states = rows[:, 2].astype(int)
        if set(states) <= {4}:
            continue
        bx, by, _, byaw = bw[k]
        for i in range(1, len(rows)):
            prev, cur = states[i - 1], states[i]
            if (prev, cur) not in ((1, 2), (3, 0)):
                continue
            t = rows[i, 0]
            fi = rec.frame_at(t)
            ego, ai = frame_view(rec, fi, bx, by, byaw)
            e = {"recording": name, "barrier": k, "prefab_uid": f"{int(uid[k]):x}", "x": round(bx, 1), "y": round(by, 1),
                 "yaw": round(float(byaw), 2), "event": "opening" if cur == 2 else "closing", "time": clock(t), "t": t,
                 "frame_dt": round(float(rec.t[fi] - t), 3), "ego": ego, "ai": ai}
            following = rows[i + 1:]
            if cur == 2:
                nxt = {int(s): float(tt) for tt, _, s in following[::-1]}
                e["open_s"] = round(nxt[3] - t, 2) if 3 in nxt else None
                e["closing_after_open_s"] = round(nxt[0] - nxt[3], 2) if 0 in nxt and 3 in nxt and nxt[0] > nxt[3] else None
            else:
                nxt = {int(s): float(tt) for tt, _, s in following[::-1]}
                e["closed_after_s"] = round(nxt[1] - t, 2) if 1 in nxt else None
            events.append(e)
    return events


def summarise(events):
    """Who starts an opening: the nearest approaching actor (truck or AI) and its distance."""
    rows = []
    for e in events:
        if e["event"] != "opening":
            continue
        cands = []
        eg = e["ego"]
        if eg["dist"] <= NEAR_M:
            cands.append(("truck", eg["dist"], eg["ahead_m"], eg["speed"]))
        for r in e["ai"]:
            cands.append((r["class"], r["dist"], r["ahead_m"], r["speed"]))
        approaching = [c for c in cands if c[2] > -2]
        nearest = min(approaching, key=lambda c: c[1]) if approaching else None
        rows.append({"recording": e["recording"], "barrier": e["barrier"], "uid0": e["prefab_uid"] == "0", "time": e["time"],
                     "truck_dist": eg["dist"], "truck_ahead": eg["ahead_m"], "truck_speed": eg["speed"],
                     "truck_mode": eg["mode"], "nearest": nearest, "open_s": e.get("open_s")})
    return rows


def main():
    events = []
    for n in names():
        events += analyse(n)
    OUT.mkdir(exist_ok=True)
    (OUT / "barrier_events.json").write_text(json.dumps(events, indent=1, ensure_ascii=False))
    for r in summarise(events):
        print(r)
    closing = [e for e in events if e["event"] == "closing"]
    for e in closing:
        near = [(r["class"], r["dist"], r["ahead_m"], r["speed"]) for r in e["ai"][:3]]
        print("close", e["recording"][:15], e["barrier"], e["prefab_uid"] == "0", e["time"], "truck", e["ego"]["dist"],
              e["ego"]["ahead_m"], e["ego"]["speed"], "ai", near, "closed_after", e.get("closed_after_s"))


if __name__ == "__main__":
    main()
