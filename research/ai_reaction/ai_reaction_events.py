"""What the game's AI vehicles did around the player's truck, from existing recordings only (no game access).

  apps/learn/.venv-cuda/Scripts/python research/ai_reaction/ai_reaction_events.py <bag dir or .mcap> [...]
        [--out DIR] [--every 0.1]
  -> DIR/<recording>.events.json per recording and DIR/summary.json; a short table on stdout
     (DIR defaults to %TEMP%/s56/rec)

Inputs per recording: /ets2/ground_truth/traffic (AI boxes: centre x, y, yaw, length, width, speed,
acceleration; AI trailers are entries with kind "trailer"), /ets2/ground_truth/ego/pose (base_link,
drive axle), /ets2/ground_truth/trailer/pose (only while a trailer is coupled), /ets2/drive/assist
(truck_front_m, truck_rear_m), /ets2/vehicle/state (truck speed), /ets2/vehicle/status (the truck's
own turn lamps light_left_turn / light_right_turn, core 0.68.0 on; absent in older recordings).

The truck's footprint: the tractor box from truck_rear_m to truck_front_m around base_link (defaults
-2.3 and 4.7 m when the assist does not say), 2.5 m wide; the trailer box 13.6 x 2.55 m centred on the
trailer pose (the pose sits 5.57 m behind base_link on the 4th drive's straight stretches, i.e. at the
trailer's middle), only when a trailer pose came within 0.25 s.

Per AI vehicle and traffic frame (thinned to --every seconds) the corridor ahead of it: a strip as
wide as the vehicle plus 0.3 m on each side, from its front bumper forward. gap_truck is the
distance from the bumper to the first point of the truck's boxes inside the strip, gap_other the same
for every other traffic entry (AI trailers included). The truck is "in the path" when gap_truck is
at most 40 m and smaller than gap_other (nothing else between them).

Events (one per AI vehicle and contiguous stretch with the truck in its path, gaps of up to 1 s
joined), classified by the heading of the truck box hit relative to the AI vehicle:
  following   within 35 deg (the AI drives behind the truck or its trailer)
  crossing    35-145 deg (the truck stands or turns across the AI's lane)
  oncoming    over 145 deg (the truck comes towards the AI, e.g. a wide turn into its lane); counted
              as a junction turn when the truck turns at 0.1 rad/s or more below 8 m/s
Per event: AI speed at the start, lowest speed, strongest deceleration, whether and where it stopped
(gap_truck when its speed first fell under 0.3 m/s), how long it stood, how far it moved sideways
(in its heading at the event start), whether its id vanished while still held, and the truck's speed
and yaw rate. Also: standstill gaps of followers, the truck's creeps (from a stop of 1 s or more to
0.3-2.5 m/s for 1 s or more) with the crossing and oncoming AI within 40 m at that moment, and the
AI next to the truck when the truck's turn lamps came on.

What this cannot show: horns and headlight flashes (not recorded), the AI's internal tasks (yield,
warn, revive, overtake flags at +0x4C0 are not published), the intersection slot lists (E7), and
the cause of a stop when the corridor test is wrong (curved lanes: the strip is straight).
"""
import argparse
import ctypes
import json
import math
import os
import sys
from bisect import bisect_left
from pathlib import Path

import numpy as np

STRIP_MARGIN = 0.3
PATH_MAX_M = 40.0
STOP_MPS = 0.3
MOVE_MPS = 1.0
JOIN_S = 1.0
NEAR_STOP_M = 12.0   # a stop counts as "for the truck" when it ends this close to it
TRAILER_L, TRAILER_W = 13.6, 2.55
TRACTOR_W = 2.5
FRONT_DEFAULT, REAR_DEFAULT = 4.7, -2.3


def below_normal():
    if os.name == "nt":
        ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(), 0x4000)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def box_corners(cx, cy, yaw, front, rear, width):
    """Corners of a box from rear (negative) to front along yaw around (cx, cy)."""
    c, s = math.cos(yaw), math.sin(yaw)
    h = width / 2
    pts = [(front, h), (front, -h), (rear, -h), (rear, h)]
    return np.array([(cx + a * c - b * s, cy + a * s + b * c) for a, b in pts])


def clip_strip_min_x(poly, half_w):
    """Smallest x of the polygon (AI frame: x forward, y left) inside |y| <= half_w; None if outside."""
    def clip(points, sign):
        out = []
        n = len(points)
        for i in range(n):
            p, q = points[i], points[(i + 1) % n]
            pin, qin = sign * p[1] <= half_w, sign * q[1] <= half_w
            if pin:
                out.append(p)
            if pin != qin:
                t = (sign * half_w - p[1]) / (q[1] - p[1])
                out.append((p[0] + t * (q[0] - p[0]), sign * half_w))
        return out
    pts = clip(clip([tuple(p) for p in poly], 1), -1)
    return min(p[0] for p in pts) if pts else None


def read_recording(path, every):
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
    files = sorted(Path(path).glob("*.mcap")) if Path(path).is_dir() else [Path(path)]
    factory = DecoderFactory()
    decoders = {}
    ego, trailer, assist, state, lamps, traffic = [], [], [], [], [], []
    last_traffic = None
    topics = ["/ets2/ground_truth/traffic", "/ets2/ground_truth/ego/pose", "/ets2/ground_truth/trailer/pose",
              "/ets2/drive/assist", "/ets2/vehicle/state", "/ets2/vehicle/status"]
    for file in files:
        with open(file, "rb") as f:
            reader = make_reader(f)
            for schema, channel, message in reader.iter_messages(topics=topics):
                t = message.log_time / 1e9
                topic = channel.topic
                if topic == "/ets2/ground_truth/traffic":
                    if last_traffic is not None and t - last_traffic < every:
                        continue
                    last_traffic = t
                if topic == "/ets2/drive/assist" and assist and t - assist[-1][0] < 1.0:
                    continue
                if topic == "/ets2/vehicle/state" and state and t - state[-1][0] < 0.05:
                    continue
                key = channel.id
                if key not in decoders:
                    decoders[key] = factory.decoder_for(channel.message_encoding, schema)
                m = decoders[key](message.data)
                if topic == "/ets2/ground_truth/ego/pose" or topic == "/ets2/ground_truth/trailer/pose":
                    p = m.pose.position
                    (ego if topic.endswith("ego/pose") else trailer).append((t, p.x, p.y, yaw_of(m.pose.orientation)))
                elif topic == "/ets2/drive/assist":
                    assist.append((t, getattr(m, "truck_front_m", 0.0), getattr(m, "truck_rear_m", 0.0)))
                elif topic == "/ets2/vehicle/state":
                    state.append((t, m.speed_mps))
                elif topic == "/ets2/vehicle/status":
                    if hasattr(m, "light_left_turn"):
                        lamps.append((t, bool(m.light_left_turn), bool(m.light_right_turn), bool(getattr(m, "hazard_warning", False))))
                elif m.available and len(m.id):
                    n = len(m.id)
                    acc = list(m.accel_mps2) if len(m.accel_mps2) == n else [float("nan")] * n
                    kind = list(m.kind) if len(m.kind) == n else [""] * n
                    traffic.append((t, np.array(m.id, dtype=np.uint64), np.array(m.x), np.array(m.y), np.array(m.yaw),
                                    np.array(m.speed_mps), np.array(m.length_m), np.array(m.width_m), np.array(acc), kind))
    for series in (ego, trailer, assist, state, lamps):
        series.sort(key=lambda r: r[0])
    traffic.sort(key=lambda r: r[0])
    return ego, trailer, assist, state, lamps, traffic


def nearest(series, times, t, tol):
    i = bisect_left(times, t)
    best = None
    for j in (i - 1, i):
        if 0 <= j < len(series) and abs(series[j][0] - t) <= tol and (best is None or abs(series[j][0] - t) < abs(best[0] - t)):
            best = series[j]
    return best


def analyse(path, every=0.1):
    ego, trailer, assist, state, lamps, traffic = read_recording(path, every)
    et, tt, at, st = [e[0] for e in ego], [e[0] for e in trailer], [a[0] for a in assist], [s[0] for s in state]
    lt = [x[0] for x in lamps]
    per_ai = {}       # id -> list of samples
    truck_samples = []
    own_entry_seen = 0
    for (t, ids, xs, ys, yaws, speeds, lens, wids, accs, kinds) in traffic:
        e = nearest(ego, et, t, 0.1)
        if e is None:
            continue
        a = nearest(assist, at, t, 2.0)
        front = a[1] if a and a[1] > 1.0 else FRONT_DEFAULT
        rear = a[2] if a and a[2] < -0.5 else REAR_DEFAULT
        boxes = [("tractor", e[3], box_corners(e[1], e[2], e[3], front, rear, TRACTOR_W))]
        tr = nearest(trailer, tt, t, 0.25)
        if tr is not None:
            boxes.append(("trailer", tr[3], box_corners(tr[1], tr[2], tr[3], TRAILER_L / 2, -TRAILER_L / 2, TRAILER_W)))
        s = nearest(state, st, t, 0.2)
        ego_speed = s[1] if s else float("nan")
        truck_samples.append((t, e[1], e[2], e[3], ego_speed, tr is not None))
        d_ego = np.hypot(xs - e[1], ys - e[2])
        own = (d_ego < 1.0) & (np.abs([wrap(y - e[3]) for y in yaws]) < 0.1)
        own_entry_seen += int(own.any())
        near = np.where((d_ego < 60.0) & ~own)[0]
        if not len(near):
            continue
        # every entry within reach as a box, for gap_other
        pool = np.where((d_ego < 110.0) & ~own)[0]
        all_boxes = {}
        for i in near:
            if kinds[i] == "trailer":
                continue
            c, sn = math.cos(yaws[i]), math.sin(yaws[i])
            fx, fy = xs[i] + c * lens[i] / 2, ys[i] + sn * lens[i] / 2
            half_w = wids[i] / 2 + STRIP_MARGIN

            def to_ai(poly):
                dx, dy = poly[:, 0] - fx, poly[:, 1] - fy
                return np.stack([dx * c + dy * sn, -dx * sn + dy * c], axis=1)

            gap_truck, hit, hit_yaw = None, None, None
            for name, byaw, poly in boxes:
                g = clip_strip_min_x(to_ai(poly), half_w)
                if g is not None and g > -2.0 and (gap_truck is None or g < gap_truck):
                    gap_truck, hit, hit_yaw = g, name, byaw
            gap_other = None
            dxp, dyp = xs[pool] - fx, ys[pool] - fy
            ax, ay = dxp * c + dyp * sn, -dxp * sn + dyp * c
            reach = np.maximum(lens[pool], wids[pool]) / 2 + 0.5
            cand = pool[(ax > -reach) & (ax < PATH_MAX_M + reach) & (np.abs(ay) < half_w + reach)]
            for j in cand:
                if j == i:
                    continue
                j = int(j)
                if j not in all_boxes:
                    all_boxes[j] = box_corners(xs[j], ys[j], yaws[j], lens[j] / 2, -lens[j] / 2, wids[j])
                g = clip_strip_min_x(to_ai(all_boxes[j]), half_w)
                if g is not None and g > -0.5 and (gap_other is None or g < gap_other):
                    gap_other = g
            lat_to_truck = None
            pe = to_ai(np.array([[e[1], e[2]]]))[0]
            acc = accs[i]
            per_ai.setdefault(int(ids[i]), []).append({
                "t": t, "x": float(xs[i]), "y": float(ys[i]), "yaw": float(yaws[i]), "v": float(speeds[i]),
                "a": float(acc) if np.isfinite(acc) else None, "len": float(lens[i]), "kind": kinds[i],
                "gap_truck": gap_truck, "hit": hit, "rel": abs(wrap(hit_yaw - yaws[i])) if hit_yaw is not None else None,
                "gap_other": gap_other, "truck_ahead_m": float(pe[0]), "truck_left_m": float(pe[1]),
                "ego_v": ego_speed})
    return per_ai, truck_samples, lamps, own_entry_seen, len(traffic)


def classify(rel_rad):
    deg = math.degrees(rel_rad)
    return "following" if deg <= 35 else ("crossing" if deg <= 145 else "oncoming")


def events_of(per_ai, truck_samples):
    tts = [s[0] for s in truck_samples]
    out = []
    for vid, rows in per_ai.items():
        held = [r for r in rows if r["gap_truck"] is not None and r["gap_truck"] <= PATH_MAX_M
                and (r["gap_other"] is None or r["gap_truck"] < r["gap_other"])]
        if not held:
            continue
        spans, cur = [], [held[0]]
        for r in held[1:]:
            if r["t"] - cur[-1]["t"] <= JOIN_S:
                cur.append(r)
            else:
                spans.append(cur)
                cur = [r]
        spans.append(cur)
        last_seen = rows[-1]["t"]
        for sp in spans:
            if sp[-1]["t"] - sp[0]["t"] < 0.5:
                continue
            t0, t1 = sp[0]["t"], sp[-1]["t"]
            rels = sorted(r["rel"] for r in sp)
            kind = classify(rels[len(rels) // 2])
            v0 = sp[0]["v"]
            vmin = min(r["v"] for r in sp)
            # deceleration: the published acceleration, else the speed difference over 0.5 s
            decs = [r["a"] for r in sp if r["a"] is not None]
            if not decs:
                decs = [(sp[k + 5]["v"] - sp[k]["v"]) / (sp[k + 5]["t"] - sp[k]["t"]) for k in range(len(sp) - 5) if sp[k + 5]["t"] > sp[k]["t"]]
            stop_i = next((k for k, r in enumerate(sp) if r["v"] < STOP_MPS), None)
            stood = 0.0
            if stop_i is not None:
                stood = sum(sp[k + 1]["t"] - sp[k]["t"] for k in range(stop_i, len(sp) - 1) if sp[k]["v"] < STOP_MPS)
            c, s = math.cos(sp[0]["yaw"]), math.sin(sp[0]["yaw"])
            turn = max(abs(wrap(r["yaw"] - sp[0]["yaw"])) for r in sp)
            # sideways movement only on a straight stretch of the AI (heading within 10 deg), else None
            lat = [-(r["x"] - sp[0]["x"]) * s + (r["y"] - sp[0]["y"]) * c for r in sp] if turn <= math.radians(10) else None
            # after: when it still stood at the end of the stretch, how soon it moved on
            after = [r for r in rows if t1 < r["t"] <= t1 + 15.0]
            restart = next((r["t"] - t1 for r in after if r["v"] > MOVE_MPS), None) if sp[-1]["v"] < STOP_MPS else None
            vanished = (last_seen - t1) < 0.5 and sp[-1]["v"] < STOP_MPS
            k0 = bisect_left(tts, t0)
            k1 = bisect_left(tts, t1)
            tw = truck_samples[k0:max(k1, k0 + 1)]
            yr = 0.0
            for a, b in zip(tw, tw[1:]):
                if b[0] > a[0]:
                    yr = max(yr, abs(wrap(b[3] - a[3])) / (b[0] - a[0]))
            out.append({
                "id": vid, "kind": kind, "hit": sp[0]["hit"], "t0": round(t0, 2), "t1": round(t1, 2),
                "dur_s": round(t1 - t0, 2), "v0": round(v0, 2), "vmin": round(vmin, 2),
                "dec_max": round(min(decs), 2) if decs else None,
                "gap0": round(sp[0]["gap_truck"], 2), "gap_min": round(min(r["gap_truck"] for r in sp), 2),
                "stopped": stop_i is not None, "stop_gap": round(sp[stop_i]["gap_truck"], 2) if stop_i is not None else None,
                "stood_s": round(stood, 2), "ai_turn_deg": round(math.degrees(turn), 1),
                "lat_max": round(max(lat, key=abs), 2) if lat else None,
                "restart_after_s": round(restart, 2) if restart is not None else None, "vanished": vanished,
                "ego_v0": round(sp[0]["ego_v"], 2) if sp[0]["ego_v"] == sp[0]["ego_v"] else None,
                "ego_vmax": round(max((r["ego_v"] for r in sp if r["ego_v"] == r["ego_v"]), default=float("nan")), 2),
                "ego_yaw_rate_max": round(yr, 3)})
    out.sort(key=lambda e: e["t0"])
    return out


def creeps_of(per_ai, truck_samples):
    """Truck starts from a stop of >= 1 s to 0.3-2.5 m/s held >= 1 s; the AI within 40 m then."""
    out = []
    n = len(truck_samples)
    i = 0
    while i < n:
        if truck_samples[i][4] < 0.2:
            j = i
            while j < n and truck_samples[j][4] < 0.2:
                j += 1
            if j >= n:
                break
            stop_s = truck_samples[j - 1][0] - truck_samples[i][0]
            k = j
            while k < n and truck_samples[k][4] < 2.5 and truck_samples[k][4] >= 0.2:
                k += 1
            creep_s = truck_samples[min(k, n - 1)][0] - truck_samples[j][0]
            if stop_s >= 1.0 and creep_s >= 1.0:
                t_c = truck_samples[j][0]
                ex, ey, eyaw = truck_samples[j][1], truck_samples[j][2], truck_samples[j][3]
                around = []
                for vid, rows in per_ai.items():
                    r0 = next((r for r in rows if abs(r["t"] - t_c) <= 0.15), None)
                    if r0 is None or math.hypot(r0["x"] - ex, r0["y"] - ey) > 40.0:
                        continue
                    rel = math.degrees(abs(wrap(r0["yaw"] - eyaw)))
                    if rel < 35:
                        continue
                    later = [r for r in rows if t_c < r["t"] <= t_c + 8.0]
                    start = next((r["t"] - t_c for r in later if r["v"] > MOVE_MPS), None) if r0["v"] < STOP_MPS else None
                    stop = next((r["t"] - t_c for r in later if r["v"] < STOP_MPS), None) if r0["v"] >= STOP_MPS else None
                    around.append({"id": vid, "rel_deg": round(rel), "v": round(r0["v"], 2), "dist": round(math.hypot(r0["x"] - ex, r0["y"] - ey), 1),
                                   "truck_in_path": r0["gap_truck"] is not None and r0["gap_truck"] <= PATH_MAX_M,
                                   "started_after_s": round(start, 2) if start is not None else None,
                                   "stopped_after_s": round(stop, 2) if stop is not None else None,
                                   "vmin_8s": round(min((r["v"] for r in later), default=r0["v"]), 2)})
                out.append({"t": round(t_c, 2), "stop_s": round(stop_s, 1), "creep_s": round(creep_s, 1), "ai": around})
            i = max(k, j + 1)
        else:
            i += 1
    return out


def blinker_reactions(per_ai, truck_samples, lamps):
    """AI in the lane beside the truck (on the lamp side, 2-5.5 m off, 50 m behind to 10 m ahead, same
    heading) when a turn lamp came on: their acceleration 3 s before against 3 s after."""
    if not lamps:
        return None
    out = []
    tts = [s[0] for s in truck_samples]
    prev = (False, False)
    last_on = [-1e9, -1e9]   # a lamp blinks: it counts as on for HOLD_S after each lit sample
    HOLD_S = 1.0
    for (t, left, right, hazard) in lamps:
        if left and not hazard:
            last_on[0] = t
        if right and not hazard:
            last_on[1] = t
        l_on, r_on = t - last_on[0] <= HOLD_S, t - last_on[1] <= HOLD_S
        on = (l_on and not r_on, r_on and not l_on)
        for side, now, was in (("left", on[0], prev[0]), ("right", on[1], prev[1])):
            if now and not was:
                k = bisect_left(tts, t)
                if k >= len(truck_samples):
                    continue
                _, ex, ey, eyaw, ev, _ = truck_samples[k]
                c, s = math.cos(eyaw), math.sin(eyaw)
                beside = []
                for vid, rows in per_ai.items():
                    r0 = next((r for r in rows if abs(r["t"] - t) <= 0.15), None)
                    if r0 is None or abs(wrap(r0["yaw"] - eyaw)) > math.radians(20):
                        continue
                    dx, dy = r0["x"] - ex, r0["y"] - ey
                    along, lat = dx * c + dy * s, -dx * s + dy * c
                    if not (-50 <= along <= 10 and 2.0 <= (lat if side == "left" else -lat) <= 5.5):
                        continue
                    def mean_acc(a, b):
                        sel = [r for r in rows if a <= r["t"] - t <= b]
                        if len(sel) < 3:
                            return None
                        return (sel[-1]["v"] - sel[0]["v"]) / max(sel[-1]["t"] - sel[0]["t"], 1e-3)
                    beside.append({"id": vid, "along_m": round(along, 1), "lat_m": round(lat, 1), "v": round(r0["v"], 2),
                                   "acc_before": mean_acc(-3, 0), "acc_after": mean_acc(0, 3)})
                out.append({"t": round(t, 2), "side": side, "truck_v": round(ev, 2), "beside": beside})
        prev = on
    return out


def summarise(events, creeps, blinks):
    def stats(vals):
        vals = sorted(v for v in vals if v is not None)
        if not vals:
            return None
        q = lambda p: vals[min(len(vals) - 1, int(p * (len(vals) - 1) + 0.5))]
        return {"n": len(vals), "p10": round(q(0.1), 2), "median": round(q(0.5), 2), "p90": round(q(0.9), 2)}
    s = {}
    for kind in ("following", "crossing", "oncoming"):
        ev = [e for e in events if e["kind"] == kind]
        st = [e for e in ev if e["stopped"] and e["stop_gap"] is not None and e["stop_gap"] <= NEAR_STOP_M]
        s[kind] = {"events": len(ev), "stopped_near": len(st),
                   "stopped_far": sum(1 for e in ev if e["stopped"] and (e["stop_gap"] is None or e["stop_gap"] > NEAR_STOP_M)),
                   "stop_gap_m": stats([e["stop_gap"] for e in st]),
                   "dec_max": stats([e["dec_max"] for e in ev if e["v0"] > 2.0]), "stood_s": stats([e["stood_s"] for e in st]),
                   "straight_events": sum(1 for e in ev if e["lat_max"] is not None),
                   "lat_max_abs_m": stats([abs(e["lat_max"]) for e in ev if e["lat_max"] is not None]),
                   "went_aside_1m": sum(1 for e in ev if e["lat_max"] is not None and abs(e["lat_max"]) >= 1.0),
                   "vanished_while_held": sum(1 for e in ev if e["vanished"]),
                   "restart_after_s": stats([e["restart_after_s"] for e in st]),
                   "held_10s_or_more": sum(1 for e in st if e["stood_s"] >= 10)}
    # a junction turn: the truck turns (yaw rate >= 0.1 rad/s) below 8 m/s; faster ones are road curves,
    # where the straight corridor also catches oncoming cars in their own lane
    turning = [e for e in events if e["kind"] == "oncoming" and e["ego_yaw_rate_max"] >= 0.1
               and e["ego_v0"] is not None and abs(e["ego_v0"]) < 8.0]
    s["oncoming_while_truck_turns"] = {"events": len(turning), "stopped_near": sum(1 for e in turning if e["stopped"] and e["stop_gap"] <= NEAR_STOP_M),
                                       "dec_max": stats([e["dec_max"] for e in turning if e["v0"] > 2.0]),
                                       "lat_max_abs_m": stats([abs(e["lat_max"]) for e in turning if e["lat_max"] is not None]),
                                       "gap_min_m": stats([e["gap_min"] for e in turning]),
                                       "slowed_below_half": sum(1 for e in turning if e["v0"] > 2.0 and e["vmin"] < 0.6 * e["v0"])}
    ai = [a for c in creeps for a in c["ai"]]
    s["creeps"] = {"creeps": len(creeps), "ai_near": len(ai),
                   "stopped_ai_started_within_8s": sum(1 for a in ai if a["started_after_s"] is not None),
                   "stopped_ai_stayed": sum(1 for a in ai if a["v"] < STOP_MPS and a["started_after_s"] is None),
                   "moving_ai_stopped_within_8s": sum(1 for a in ai if a["stopped_after_s"] is not None),
                   "moving_ai_kept_going": sum(1 for a in ai if a["v"] >= STOP_MPS and a["stopped_after_s"] is None),
                   "started_after_s": stats([a["started_after_s"] for a in ai])}
    if blinks is None:
        s["blinkers"] = "no truck lamp channel in this recording (VehicleStatus before core 0.68.0)"
    else:
        b = [x for e in blinks for x in e["beside"]]
        s["blinkers"] = {"lamp_on_events": len(blinks), "ai_beside": len(b),
                         "acc_change": stats([x["acc_after"] - x["acc_before"] for x in b if x["acc_after"] is not None and x["acc_before"] is not None])}
    return s


def plain(o):
    """numpy scalars (bool_, float64) as Python values for json."""
    return o.item() if hasattr(o, "item") else str(o)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bags", nargs="+", type=Path)
    ap.add_argument("--out", type=Path, default=Path(os.environ.get("TEMP", ".")) / "s56" / "rec")
    ap.add_argument("--every", type=float, default=0.1)
    a = ap.parse_args()
    below_normal()
    a.out.mkdir(parents=True, exist_ok=True)
    summary = {}
    for bag in a.bags:
        name = bag.parent.name if bag.name == "bag" else bag.stem
        per_ai, truck, lamps, own_seen, frames = analyse(bag, a.every)
        events = events_of(per_ai, truck)
        creeps = creeps_of(per_ai, truck)
        blinks = blinker_reactions(per_ai, truck, lamps)
        s = summarise(events, creeps, blinks)
        s["frames"] = frames
        s["truck_seconds"] = round(truck[-1][0] - truck[0][0], 1) if truck else 0
        s["trailer_seconds"] = round(sum(b[0] - a_[0] for a_, b in zip(truck, truck[1:]) if b[5]), 1)
        s["truck_entry_in_traffic_frames"] = own_seen
        summary[name] = s
        (a.out / f"{name}.events.json").write_text(json.dumps({"events": events, "creeps": creeps, "blinkers": blinks, "summary": s}, indent=1, default=plain))
        print(name, json.dumps(s, indent=1, default=plain), flush=True)
    (a.out / "summary.json").write_text(json.dumps(summary, indent=1, default=plain))


if __name__ == "__main__":
    main()
