"""Offline analysis of a `world_probe.py --watch-raw` file: which bytes of an AI vehicle (or of its
rule objects) behave like turn signals and brake lights, and how a vehicle's path item list
moves as it drives. No game access.

  py -3 research/ai_intent_analysis.py research/live/<date>-world-probe/watch-raw-HHMMSS.jsonl.gz [--top 15]
  -> <input>.intent.json next to the input (or --out PATH), and a short table on stdout

Sources of bytes, per sample of a vehicle:
  "vehicle"          the vehicle object, bytes [0, 0x600)
  "rule:<type>"      the first rule object of that traffic type in its path_rules list, first 0xA0 bytes
  "has_rule:<type>"  1 when the path_rules list holds a rule of that type (one feature, no bytes)
For every byte that changes: change count, its values, the vehicles it changes on. Bits of bytes
with at most 32 distinct values, and value equality for bytes with at most 8, become binary
features (a feature on more than half the time is inverted: "bit clear").

Motion labels per sample (ETS2 world: x east, y up, z south; vehicle forward = -z of its
quaternion; yaw positive = left, about +y):
  left / right  within the next 1-4 s the heading changes by more than 0.25 rad to that side, or
                the vehicle moves more than 1.5 m sideways to that side (lane change)
  brake         physics acceleration below -1.0 m/s^2 (speed difference when acceleration is absent)
Scores (phi coefficient = Pearson correlation of two binary series, over samples of all vehicles):
  turn signal   max over sides of phi(feature, side label); the feature is also tried "held" for
                0.6 s either side (a lamp blinking at 1-2 Hz reads off in about half of the samples).
                A feature on more than half the time is not a candidate. Evidence: lead (how long
                before a turn starts the feature is already on), toggle rate while on, vehicles.
  brake light   phi(feature, brake label), also held 0.3 s.
Ranked by score, then by the number of vehicles the feature was seen on with its label.

Two checks of the AI intent (docs/34, core 0.69.0) against the provider's map:

  py -3 research/ai_intent_analysis.py --check-parts research/live/<day>-world-probe/paths-HHMMSS.json
        --map <provider --dump-junction-near JSON around the dump's truck position>
    Prefab parts of a `world_probe.py --once --paths` dump: the map prefabs inside the part's traffic
    prefab kdop whose descriptor curve chain +0x80..+0x84 has the part's length (+0x70) and whose
    map nodes are the part's entry / exit nibbles (+0x74 bits 16-23). With a dump from 2026-12-02
    on, also: the map uid the core takes (the traffic prefab's map item +0x77, the traffic road's
    +0x250) against the matched map prefab, the words of the map items that lead to node objects
    whose uid is a node of that prefab (the node uid path), and the floats of the vehicle object
    that equal the vehicle's distance along its prefab part (the progress offset).
  py -3 research/ai_intent_analysis.py --check-exits <bag directory or .mcap> [--map <provider
        --dump-junction JSON of the prefabs it lists>]
    /ets2/ground_truth/traffic of a recording (ets2_msgs 0.8.0): for each AI vehicle and each new
    prediction of the node by which it leaves the prefab ahead (the first prefab part with an exit
    node followed by a road lane), whether it came true: the game's own state (that part later
    becomes the vehicle's segment 0, map-free) and, with --map, the vehicle's positions (it passes
    within 6 m of that node's map position before any other node of the prefab). Without --map it
    also prints the prefab uids and the provider command for the map dump.

The planner's own verdicts (P1-17, planning/junction_intent.hpp, yield_use_intent shadow or on) against
what the vehicles then did:

  py -3 research/ai_intent_analysis.py --check-yield-intent <bag directory or .mcap> [--out PATH]
        [--pass-m 3] [--leave-m 5] [--horizon-s 60]
    /ets2/planning/debug (each vehicle the junction yield timed, with its intent: passes / leaves /
    unknown, the way that gave it, each way's own verdict, kept near the zone), /ets2/map/lane_file/main
    (the conflict event's flow line: others[].approach, matched by prefab, s and curve) and
    /ets2/ground_truth/traffic (where the vehicle went). Per vehicle and conflict (one key per vehicle,
    prefab, flow curve and conflict point), from the first tick it was judged: passed (its centre came
    within --pass-m of the flow line's last point, the record point, within --horizon-s), left (it went
    more than --leave-m off the flow line while still more than --pass-m before that point along it, and
    did not come back to the point), unknown (neither, or its track ended). Counts per verdict said at
    any tick (the combined one, uid's, position's, and the leaves the on mode would have dropped: not
    kept), the wrong ones (said leaves, passed: the dangerous kind; said passes, left), the vehicles given
    way to that were judged to leave, and the yield the other way (yield_intent: ticks and seconds where
    it differs). Needs the mcap readers (apps/learn/.venv-cuda, or pixi's python with mcap and mcap-ros2-support).
"""
import argparse
import json
import math
from pathlib import Path
import struct
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from world_probe import LAYOUT, TRAFFIC_TYPES, decode_placement, read_raw_watch  # noqa: E402

YAW_TURN = 0.25        # rad within the horizon
LATERAL_MOVE = 1.5     # m within the horizon
HORIZON = (1.0, 4.0)   # s; the label looks at [t, t + 4 s], reported horizons 1..4 s
BRAKE_ACCEL = -1.0     # m/s^2
HOLD_TURN = 0.6        # s each side
HOLD_BRAKE = 0.3
FEW_BITS, FEW_VALUES = 32, 8
MIN_SUPPORT = 3        # samples where feature and label are both on


def yaw_of(q):
    """Heading about +y (positive = left) of the forward axis -z rotated by q = (w, x, y, z)."""
    w, x, y, z = q
    fx = -(2 * (x * z + w * y))
    fz = -(1 - 2 * (x * x + y * y))
    return math.atan2(-fx, -fz)


def phi(x, y):
    """Phi coefficient of two boolean arrays (0 when either is constant)."""
    n = len(x)
    if not n:
        return 0.0
    a = np.count_nonzero(x & y)
    b = np.count_nonzero(x & ~y)
    c = np.count_nonzero(~x & y)
    d = n - a - b - c
    den = math.sqrt(float(a + b) * (c + d) * (a + c) * (b + d))
    return 0.0 if den == 0 else (a * d - b * c) / den


class Track:
    """One vehicle's valid samples as arrays."""

    def __init__(self, key, rows, rule_types):
        self.key = key
        self.t = np.array([r["t"] for r in rows])
        self.pos = np.array([r["pose"]["xyz"] for r in rows], dtype=float)
        self.yaw = np.unwrap(np.array([yaw_of(r["pose"]["q"]) for r in rows]))
        speed = [r.get("speed") for r in rows]
        accel = [r.get("accel") for r in rows]
        self.speed = np.array([np.nan if s is None else s for s in speed], dtype=float)
        self.accel = np.array([np.nan if a is None else a for a in accel], dtype=float)
        if np.all(np.isnan(self.accel)) and len(rows) > 2:
            sp = self.speed if not np.all(np.isnan(self.speed)) else self._planar_speed()
            self.accel = np.gradient(sp, self.t)
            self.accel_source = "speed difference"
        else:
            self.accel_source = "physics acceleration"
        self.obj = np.array([np.frombuffer(r["obj"], dtype=np.uint8) for r in rows])
        self.items = [tuple(r["items"]) for r in rows]
        self.rules = [tuple(r["rules"]) for r in rows]
        self.rule_bytes = [r["rule_bytes"] for r in rows]
        self.rule_types = rule_types
        self.travel = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(self.pos[:, [0, 2]], axis=0), axis=1))])

    def _planar_speed(self):
        if len(self.t) < 2:
            return np.zeros(len(self.t))
        d = np.linalg.norm(np.gradient(self.pos[:, [0, 2]], self.t, axis=0), axis=1)
        return d

    def labels(self):
        """(left, right, brake) boolean arrays and per-sample future heading/lateral extremes."""
        n = len(self.t)
        left, right = np.zeros(n, bool), np.zeros(n, bool)
        heading = self.yaw
        rx, rz = np.cos(heading), -np.sin(heading)  # right vector (yaw about +y)
        for k in range(n):
            end = np.searchsorted(self.t, self.t[k] + HORIZON[1], side="right")
            if end <= k + 1:
                continue
            dyaw = heading[k + 1:end] - heading[k]
            d = self.pos[k + 1:end] - self.pos[k]
            lateral = d[:, 0] * rx[k] + d[:, 2] * rz[k]
            score_left = max(dyaw.max() / YAW_TURN, -lateral.min() / LATERAL_MOVE)
            score_right = max(-dyaw.min() / YAW_TURN, lateral.max() / LATERAL_MOVE)
            if max(score_left, score_right) > 1:
                if score_left >= score_right:
                    left[k] = True
                else:
                    right[k] = True
        brake = np.nan_to_num(self.accel, nan=0.0) < BRAKE_ACCEL
        return left, right, brake

    def hold(self, f, seconds):
        """Feature held on for `seconds` either side of every on-sample."""
        if not f.any():
            return f
        on_t = self.t[f]
        lo = np.searchsorted(on_t, self.t - seconds, side="left")
        hi = np.searchsorted(on_t, self.t + seconds, side="right")
        return hi > lo

    def sources(self):
        """{source: (uint8 array n x size, present bool array n)}."""
        out = {"vehicle": (self.obj, np.ones(len(self.t), bool))}
        types = sorted({k for k in self.rule_types.values() if k is not None})
        for kind in types:
            size = max((len(b) for rb in self.rule_bytes for a, b in rb.items()
                        if b is not None and self.rule_types.get(a) == kind), default=0)
            data = np.zeros((len(self.t), size), np.uint8)
            present = np.zeros(len(self.t), bool)
            has = np.zeros((len(self.t), 1), np.uint8)
            for k, (order, rb) in enumerate(zip(self.rules, self.rule_bytes)):
                for a in order:
                    if self.rule_types.get(a) == kind:
                        has[k, 0] = 1
                        b = rb.get(a)
                        if b is not None and size:
                            data[k, :len(b)] = np.frombuffer(b, np.uint8)
                            present[k] = True
                            break
            name = f"{kind:#x}"
            if size:
                out[f"rule:{name}"] = (data, present)
            out[f"has_rule:{name}"] = (has, np.ones(len(self.t), bool))
        return out


def load_tracks(path):
    raw = read_raw_watch(path)
    roles = {t.get("key"): t.get("role") for t in (raw["metadata"] or {}).get("targets", [])}
    skipped = sorted(k for k, r in roles.items() if r == "player_actor")
    if skipped:  # the ego actor is not a traffic object: +0x28 is not known to be its pose
        raw["notes"].append(f"{', '.join(skipped)} (player_actor) left out: no known pose in that object")
    rows = {}
    for sample in raw["samples"]:
        for key, v in sample["vehicles"].items():
            if key in skipped or v.get("gone") or v.get("obj") is None or not v.get("pose"):
                continue
            rows.setdefault(key, []).append(dict(v, t=sample["t"]))
    tracks = []
    for key, r in rows.items():
        sizes = {len(x["obj"]) for x in r}
        if len(sizes) > 1:  # keep the common size only
            common = max(sizes, key=lambda s: sum(len(x["obj"]) == s for x in r))
            r = [x for x in r if len(x["obj"]) == common]
        if len(r) >= 3:
            tracks.append(Track(key, r, raw["vehicles"].get(key, {}).get("rule_types", {})))
    return raw, tracks


def segments(mask):
    """[(start, end)) index runs where mask is on."""
    edges = np.flatnonzero(np.diff(np.concatenate([[0], mask.astype(np.int8), [0]])))
    return list(zip(edges[::2], edges[1::2]))


def evidence(tracks, per_track, label_name, held_name):
    """Counts, example times, vehicles, lead before label onsets and toggle rate while held on."""
    on = both = label_n = 0
    vehicles, examples, leads, rates = set(), [], [], []
    for tr, f, held, label in per_track:
        on += int(f.sum())
        both += int((held & label).sum())
        label_n += int(label.sum())
        if (held & label).any():
            vehicles.add(tr.key)
        for start, end in segments(label):
            if start == 0:
                continue
            if held[start - 1] or held[start]:
                k = start
                while k > 0 and held[k - 1]:
                    k -= 1
                leads.append(float(tr.t[start] - tr.t[k]))
            if len(examples) < 5 and held[start]:
                examples.append({"vehicle": tr.key, "t": round(float(tr.t[start]), 2)})
        for start, end in segments(held):
            duration = tr.t[end - 1] - tr.t[start]
            if duration >= 1.0:
                toggles = int(np.count_nonzero(np.diff(f[start:end].astype(np.int8))))
                rates.append(toggles / 2 / duration)
    return {"samples_on": on, "samples_on_with_" + label_name: both, "samples_" + label_name: label_n,
            "vehicles_with_" + label_name: sorted(vehicles), "example_onsets": examples,
            "lead_s_median": round(float(np.median(leads)), 2) if leads else None, "onsets_with_lead": len(leads),
            "toggle_hz_while_on": round(float(np.median(rates)), 2) if rates else None,
            "feature_variant": held_name}


def features(tracks):
    """Yields (description, [(track, bool array)]) for every candidate binary feature, and fills
    the per-byte statistics."""
    names = sorted({name for tr in tracks for name in tr.sources()})
    stats = {}
    found = []
    per_source = {tr.key: tr.sources() for tr in tracks}
    for name in names:
        size = max(per_source[tr.key][name][0].shape[1] for tr in tracks if name in per_source[tr.key])
        cols = []
        for tr in tracks:
            if name in per_source[tr.key]:
                data, present = per_source[tr.key][name]
                if data.shape[1] < size:
                    data = np.pad(data, ((0, 0), (0, size - data.shape[1])))
            else:
                data, present = np.zeros((len(tr.t), size), np.uint8), np.zeros(len(tr.t), bool)
            cols.append((tr, data, present))
        allv = np.concatenate([d for _, d, _ in cols])
        for off in range(size):
            column = allv[:, off]
            values, counts = np.unique(column, return_counts=True)
            if len(values) < 2:
                continue
            changes, changed_on = 0, []
            for tr, data, _ in cols:
                c = int(np.count_nonzero(np.diff(data[:, off].astype(np.int16))))
                changes += c
                if c:
                    changed_on.append(tr.key)
            if not changes:
                continue
            word = off - off % 4
            words = np.ascontiguousarray(allv[:, word:word + 4]).view(np.uint32) if word + 4 <= size else column
            many = len(np.unique(words)) > 64
            stats.setdefault(name, []).append({
                "offset": hex(off), "changes": changes, "distinct": int(len(values)),
                "values": {hex(int(v)): int(n) for v, n in sorted(zip(values, counts), key=lambda x: -x[1])[:16]},
                "vehicles": changed_on, "word_has_many_values": bool(many)})
            base = {"source": name, "offset": hex(off), "word_has_many_values": bool(many)}
            if len(values) <= FEW_BITS:
                for bit in range(8):
                    bits = [(tr, ((d[:, off] >> bit) & 1).astype(bool), p) for tr, d, p in cols]
                    total = sum(int((b & p).sum()) for _, b, p in bits)
                    present = sum(int(p.sum()) for _, _, p in bits)
                    if total in (0, present):
                        continue
                    inverted = total * 2 > present
                    series = [(tr, (~b if inverted else b) & p) for tr, b, p in bits]
                    found.append((dict(base, bit=bit, inverted=inverted), series))
            if 3 <= len(values) <= FEW_VALUES:
                for v in values:
                    series = [(tr, (d[:, off] == v) & p) for tr, d, p in cols]
                    total = sum(int(s.sum()) for _, s in series)
                    if 0 < total * 2 <= len(column):
                        found.append((dict(base, value=hex(int(v))), series))
    return found, stats


def score_turn(series, labels):
    best = None
    for side, idx in (("left", 0), ("right", 1)):
        for held_name, hold in (("raw", 0.0), ("held", HOLD_TURN)):
            per = []
            for tr, f in series:
                held = tr.hold(f, hold) if hold else f
                per.append((tr, f, held, labels[tr.key][idx]))
            held_all = np.concatenate([p[2] for p in per])
            if held_all.mean() > 0.5:
                continue
            label_all = np.concatenate([p[3] for p in per])
            if np.count_nonzero(held_all & label_all) < MIN_SUPPORT:
                continue
            s = phi(held_all, label_all)
            if best is None or s > best[0]:
                best = (s, side, held_name, per)
    return best


def score_brake(series, labels):
    best = None
    for held_name, hold in (("raw", 0.0), ("held", HOLD_BRAKE)):
        per = []
        for tr, f in series:
            per.append((tr, f, tr.hold(f, hold) if hold else f, labels[tr.key][2]))
        held_all = np.concatenate([p[2] for p in per])
        label_all = np.concatenate([p[3] for p in per])
        if np.count_nonzero(held_all & label_all) < MIN_SUPPORT:
            continue
        s = phi(held_all, label_all)
        if best is None or s > best[0]:
            best = (s, held_name, per)
    return best


def path_window(tracks, which):
    """Per vehicle: how the path item (or rule) list changes as the vehicle drives."""
    out = {}
    for tr in tracks:
        lists = tr.items if which == "items" else tr.rules
        sizes = [len(x) for x in lists]
        kinds = {"unchanged": 0, "front_consumed": 0, "back_appended": 0, "front_and_back": 0, "other": 0}
        consumed = appended = 0
        first_seen, gone_at = {}, {}
        for k, items in enumerate(lists):
            for a in items:
                first_seen.setdefault(a, k)
            if k == 0:
                continue
            old, new = lists[k - 1], items
            for a in set(old) - set(new):
                gone_at.setdefault(a, k)
            if old == new:
                kinds["unchanged"] += 1
                continue
            shift = next((s for s in range(len(old) + 1) if tuple(new[:len(old) - s]) == tuple(old[s:])), None)
            if shift is None or (shift == len(old) and old and new):
                kinds["other"] += 1
                continue
            added = len(new) - (len(old) - shift)
            consumed += shift
            appended += added
            kinds["front_and_back" if shift and added else "front_consumed" if shift else "back_appended"] += 1
        ahead_added, ahead_initial = [], []
        for a, k0 in first_seen.items():
            if a in gone_at:
                travelled = float(tr.travel[gone_at[a]] - tr.travel[k0])
                (ahead_initial if k0 == 0 else ahead_added).append(travelled)
        dist = float(tr.travel[-1])
        out[tr.key] = {
            "samples": len(lists), "size_min": min(sizes), "size_median": float(np.median(sizes)), "size_max": max(sizes),
            "changes": kinds, "consumed_from_front": consumed, "appended_at_back": appended,
            "distance_m": round(dist, 1),
            "m_per_consumed_entry": round(dist / consumed, 1) if consumed else None,
            "travel_from_added_to_consumed_m_median": round(float(np.median(ahead_added)), 1) if ahead_added else None,
            "travel_from_added_to_consumed_m_max": round(float(np.max(ahead_added)), 1) if ahead_added else None,
            "entries_added_and_consumed": len(ahead_added),
            "travel_until_initial_entries_consumed_m_max": round(float(np.max(ahead_initial)), 1) if ahead_initial else None,
            "reading": ("entries leave from the front and arrive at the back: a window that moves with the vehicle"
                        if consumed and appended and kinds["other"] == 0 else
                        "entries leave from the front only: the plan is fixed at spawn or rebuilt rarely"
                        if consumed and not appended else
                        "no change seen" if not consumed and not appended and kinds["other"] == 0 else
                        "mixed; see changes")}
    return out


def describe(feature):
    name = f"{feature['source']} {feature['offset']}"
    if "bit" in feature:
        name += f" bit {feature['bit']}" + (" clear" if feature["inverted"] else "")
    else:
        name += f" == {feature['value']}"
    return name


def analyse(path, top=15):
    raw, tracks = load_tracks(path)
    result = {"input": str(path), "notes": list(raw["notes"]), "end": raw["end"],
              "vehicles": [], "labels": {}, "turn_signal_candidates": [], "brake_light_candidates": []}
    if not tracks:
        result["notes"].append("no vehicle with at least 3 samples holding bytes and a pose")
        return result
    labels = {}
    for tr in tracks:
        left, right, brake = tr.labels()
        labels[tr.key] = (left, right, brake)
        result["vehicles"].append({"key": tr.key, "samples": len(tr.t), "seconds": round(float(tr.t[-1] - tr.t[0]), 2),
                                   "distance_m": round(float(tr.travel[-1]), 1), "accel_source": tr.accel_source,
                                   "left": int(left.sum()), "right": int(right.sum()), "brake": int(brake.sum())})
    result["labels"] = {k: sum(v[k] for v in result["vehicles"]) for k in ("left", "right", "brake")}
    found, stats = features(tracks)
    turn, brake = [], []
    for feature, series in found:
        t = score_turn(series, labels)
        if t:
            s, side, held, per = t
            turn.append(dict(feature, name=describe(feature), score=round(s, 4), side=side,
                             evidence=evidence(tracks, per, side, held)))
        b = score_brake(series, labels)
        if b:
            s, held, per = b
            brake.append(dict(feature, name=describe(feature), score=round(s, 4),
                              evidence=evidence(tracks, per, "brake", held)))

    def rank(items, label):
        items.sort(key=lambda c: (-c["score"], -len(c["evidence"]["vehicles_with_" + (label or c["side"])])))
        return items[:top]

    result["turn_signal_candidates"] = rank(turn, None)
    result["brake_light_candidates"] = rank(brake, "brake")
    result["bytes"] = stats
    result["path_items"] = path_window(tracks, "items")
    result["path_rules"] = path_window(tracks, "rules")
    result["rule_types_seen"] = sorted({f"{k:#x} {TRAFFIC_TYPES.get(k, 'unknown')}" for tr in tracks
                                        for k in tr.rule_types.values() if k is not None})
    if not result["labels"]["left"] and not result["labels"]["right"]:
        result["notes"].append("no turn or lane change in the recording: turn signal scores are empty")
    if not result["labels"]["brake"]:
        result["notes"].append(f"no acceleration below {BRAKE_ACCEL} m/s^2: brake light scores are empty")
    return result


# ---- the AI intent against the provider's map --------------------------------------------------
ROAD_LANE_RVA, PREFAB_PART_RVA = 0x24141E0, 0x2414CA0  # 1.62.3.3 (docs/34)


def uid_int(text):
    return int(text, 16) if isinstance(text, str) and text else None


def map_prefabs(doc):
    """{uid: prefab} of a provider --dump-junction(-near) JSON (prefabs with curves)."""
    return {int(p["uid"], 16): p for p in doc.get("prefabs", []) if p.get("curves")}


def curve_chain(prefab, first, last):
    """Descriptor curves first..last following next links (shortest), or None."""
    curves = prefab["curves"]
    if not (0 <= first < len(curves) and 0 <= last < len(curves)):
        return None
    previous, queue = {first: None}, [first]
    while queue:
        c = queue.pop(0)
        if c == last:
            chain = []
            while c is not None:
                chain.append(c)
                c = previous[c]
            return chain[::-1]
        for n in curves[c]["next"]:
            if n >= 0 and n not in previous:
                previous[n] = c
                queue.append(n)
    return None


def node_index_map(prefab):
    """descriptor node -> map node index (the provider's map_index)."""
    return {n["node"]: n["map_index"] for n in prefab["nodes"]}


def chain_points(prefab, chain):
    """The chain's polyline on the ROS plane and the cumulative length of each point."""
    points = []
    for c in chain:
        pts = [tuple(x) for x in prefab["curves"][c]["points"]]
        points.extend(pts if not points else pts[1:])
    along = [0.0]
    for a, b in zip(points, points[1:]):
        along.append(along[-1] + math.dist(a, b))
    return points, along


def project(points, along, xy):
    """(distance along the polyline, distance off it) of the point xy."""
    best = (None, float("inf"))
    for i, (a, b) in enumerate(zip(points, points[1:])):
        dx, dy = b[0] - a[0], b[1] - a[1]
        span = dx * dx + dy * dy
        t = 0.0 if span == 0 else max(0.0, min(1.0, ((xy[0] - a[0]) * dx + (xy[1] - a[1]) * dy) / span))
        q = (a[0] + t * dx, a[1] + t * dy)
        off = math.dist(q, xy)
        if off < best[1]:
            best = (along[i] + t * math.sqrt(span), off)
    return best


def part_fields(entry, base):
    """(kind, length, flags, curves, traffic item) of a --paths path item entry from its bytes."""
    raw = bytes.fromhex(entry["hex"]) + (bytes.fromhex(entry["tail"]["hex"]) if "tail" in entry else b"")
    rva = struct.unpack_from("<Q", raw, 0)[0] - base
    kind = {ROAD_LANE_RVA: "road_lane", PREFAB_PART_RVA: "prefab_part"}.get(rva, hex(rva))
    length = struct.unpack_from("<f", raw, LAYOUT["path_item_length"])[0]
    flags = struct.unpack_from("<I", raw, LAYOUT["path_item_flags"])[0]
    curves = struct.unpack_from("<2I", raw, LAYOUT["part_curves"]) if len(raw) >= LAYOUT["part_curves"] + 8 else None
    return kind, length, flags, curves, entry.get("traffic_item")


def traffic_kdop(item):
    raw = bytes.fromhex(item.get("full_hex") or item["hex"])
    v = struct.unpack_from("<10f", raw, 0x38)
    return v[:5], v[5:]


def check_parts(paths, junctions, margin=0.5, progress_tolerance=0.5):
    """The prefab part decode against the map (see the module text). Returns a JSON-ready dict."""
    base = int(paths["metadata"]["module_base"], 16)
    prefabs = map_prefabs(junctions)
    traffic = paths.get("traffic_items", {})
    parts, seen = {}, set()
    for v in paths.get("vehicles", []):
        for e in (v.get("path_items") or {}).get("entries", []):
            if e["address"] in seen or "hex" not in e:
                continue
            seen.add(e["address"])
            kind, length, flags, curves, ti = part_fields(e, base)
            if kind == "prefab_part" and curves and ti in traffic:
                parts[e["address"]] = (length, flags, curves, ti)
    counts = {"prefab_parts": len(parts), "no_map_prefab_inside": 0, "matched": 0, "several_matches": 0, "no_match": 0}
    matched, failures = {}, []
    for address, (length, flags, (first, last), ti) in parts.items():
        lo, hi = traffic_kdop(traffic[ti])
        inside = [p for p in prefabs.values()
                  if all(lo[0] - margin <= n["ros"][0] <= hi[0] + margin and lo[2] - margin <= -n["ros"][1] <= hi[2] + margin for n in p["nodes"])]
        if not inside:
            counts["no_map_prefab_inside"] += 1
            continue
        node_in, node_out = ((flags >> 16) & 15) - 1, ((flags >> 20) & 15) - 1
        hits = []
        for p in inside:
            chain = curve_chain(p, first, last)
            if not chain:
                continue
            total = sum(p["curves"][c]["length_m"] for c in chain)
            if abs(total - length) > 0.05:
                continue
            index = node_index_map(p)
            fin, fout = p["curves"][chain[0]]["from_node"], p["curves"][chain[-1]]["to_node"]
            nodes = (index[fin] if fin is not None else -1, index[fout] if fout is not None else -1)
            if nodes == (node_in, node_out):
                hits.append((int(p["uid"], 16), chain))
        if not hits:
            counts["no_match"] += 1
            failures.append({"part": address, "length": round(length, 3), "curves": [first, last], "nodes": [node_in, node_out],
                             "inside": [p["uid"] for p in inside]})
            continue
        counts["matched"] += 1
        if len(hits) > 1:
            counts["several_matches"] += 1
        matched[address] = {"uids": [h[0] for h in hits], "chain": hits[0][1], "index": flags >> 24, "traffic_item": ti,
                            "node_in": node_in, "node_out": node_out}
    result = {"counts": counts, "failures": failures[:30]}
    # Map item index (+0x77): parts of one traffic prefab with distinct indices in distinct map prefabs.
    by_traffic = {}
    for m in matched.values():
        if len(m["uids"]) == 1:
            by_traffic.setdefault(m["traffic_item"], {}).setdefault(m["index"], set()).add(m["uids"][0])
    multi = {ti: {i: sorted(f"{u:x}" for u in uids) for i, uids in idx.items()} for ti, idx in by_traffic.items() if len(idx) > 1}
    consistent = all(len(u) == 1 for idx in multi.values() for u in idx.values()) and all(
        len({tuple(u) for u in idx.values()}) == len(idx) for idx in multi.values())
    ascending = all([idx[i][0] for i in sorted(idx)] == sorted(idx[i][0] for i in idx) for idx in multi.values())
    result["map_item_index"] = {"traffic_prefabs_with_several_map_prefabs": len(multi), "one_map_prefab_per_index": consistent,
                                "ascending_uid_order": ascending, "examples": dict(list(multi.items())[:6])}
    # The map uid as the core takes it (dumps from 2026-12-02 on).
    uid_check = {"parts_with_decoded_traffic_item": 0, "core_uid_equals_map_prefab": 0, "differs": [],
                 "traffic_uid_is_first_map_item": 0, "traffic_uid_checked": 0}
    node_offsets = {}
    for address, m in matched.items():
        decoded = traffic[m["traffic_item"]].get("decoded")
        if not decoded or "map_items" not in decoded:
            continue
        uid_check["parts_with_decoded_traffic_item"] += 1
        items = {i["index"]: i for i in decoded["map_items"]}
        item = items.get(m["index"])
        core_uid = uid_int(item.get("uid")) if item else None
        if core_uid in m["uids"]:
            uid_check["core_uid_equals_map_prefab"] += 1
        else:
            uid_check["differs"].append({"part": address, "core": f"{core_uid:x}" if core_uid else None, "map": [f"{u:x}" for u in m["uids"]]})
        if items.get(0):
            uid_check["traffic_uid_checked"] += 1
            uid_check["traffic_uid_is_first_map_item"] += uid_int(decoded.get("uid")) == uid_int(items[0].get("uid"))
        if item and len(m["uids"]) == 1:
            nodes = {int(n["uid"], 16): n["map_index"] for n in prefabs[m["uids"][0]]["nodes"]}
            for like in item.get("node_like", []):
                key = (like["off"], like.get("array_index"))
                tally = node_offsets.setdefault(f"{key[0]}" + (f"[{key[1]}]" if key[1] is not None else ""), {"node_of_prefab": 0, "same_map_index": 0, "seen": 0})
                tally["seen"] += 1
                index = nodes.get(uid_int(like["uid"]))
                if index is not None:
                    tally["node_of_prefab"] += 1
                    tally["same_map_index"] += index == key[1]
    uid_check["differs"] = uid_check["differs"][:20]
    result["map_uid"] = uid_check
    result["node_uid_words"] = dict(sorted(node_offsets.items(), key=lambda kv: -kv[1]["node_of_prefab"])[:12])
    # The list can retain past segments. Use position and cursor from the same vehicle read.
    placement = paths.get("layout_used", {}).get("actor_placement")
    at = int(placement, 16) if placement else None
    tally, comparisons = {}, []
    for v in paths.get("vehicles", []):
        entries = (v.get("path_items") or {}).get("entries", [])
        raw = bytes.fromhex(v.get("object_hex") or "")
        if at is None or len(raw) < max(at + 32, LAYOUT["ai_current_item"] + 12):
            continue
        item, distance = struct.unpack_from("<Qf", raw, LAYOUT["ai_current_item"])
        index = next((i for i, e in enumerate(entries) if e["address"] == hex(item)), None)
        if index is None or hex(item) not in matched or not math.isfinite(distance):
            continue
        m = matched[hex(item)]
        if len(m["uids"]) != 1:
            continue
        points, along = chain_points(prefabs[m["uids"][0]], m["chain"])
        xyz = decode_placement(raw, at)["world_xyz"]
        s, off = project(points, along, (xyz[0], -xyz[2]))
        if s is None or off > 3:
            continue
        comparisons.append({"vehicle": v["address"], "path_index": index, "projected_m": round(s, 3),
                            "distance_on_item_m": round(distance, 3), "error_m": round(distance - s, 3)})
        for k in range(0, len(raw) - 3, 4):
            f = struct.unpack_from("<f", raw, k)[0]
            for name, target in (("progress", s), ("remaining", along[-1] - s)):
                if math.isfinite(f) and abs(f - target) <= progress_tolerance:
                    tally.setdefault((hex(k), name), []).append(round(f - target, 3))
    result["progress"] = {"vehicles_on_a_matched_part": len(comparisons), "comparisons": comparisons,
                          "candidates": [{"offset": k[0], "reading": k[1], "vehicles": len(d), "errors_m": d[:12]}
                                         for k, d in sorted(tally.items(), key=lambda kv: -len(kv[1]))[:12]]}
    return result


def exit_prediction(segments):
    """(index, prefab uid, map node, last curve) of the first prefab part with an exit node that a
    road lane follows (or that ends the published segments), or None. segments: rows of
    (kind, length, uid, node_in, node_out, curve_first, curve_last)."""
    for i, s in enumerate(segments):
        if s[0] == 2 and s[4] >= 0 and (i + 1 == len(segments) or segments[i + 1][0] == 1):
            return i, s[2], s[4], s[6]
    return None


def check_exit_tracks(frames, nodes=None, radius=6.0, horizon_s=90.0):
    """frames: [(t seconds, {vehicle id: (x, y, segments)})] in time order. nodes: {(prefab uid,
    map node index): (x, y)} from the map (optional). Per new prediction of a vehicle (exit part
    and node changed since its previous message): came_true (the part later is its segment 0),
    other_exit (another exit part of the same prefab became its segment 0), unknown (it left
    the published set first); with nodes also reached / other_node / not_reached."""
    tracks = {}
    for t, vehicles in frames:
        for vid, (x, y, segments) in vehicles.items():
            tracks.setdefault(vid, []).append((t, x, y, segments))
    out = {"predictions": 0, "came_true": 0, "other_exit": 0, "unknown": 0, "reached": 0, "other_node": 0, "not_reached": 0,
           "examples": []}
    for vid, rows in tracks.items():
        last_key = None
        for k, (t, x, y, segments) in enumerate(rows):
            p = exit_prediction(segments)
            if not p or p[0] == 0:
                last_key = None if not p else (p[1], p[2], p[3])
                continue
            key = (p[1], p[2], p[3])
            if key == last_key:
                continue
            last_key = key
            out["predictions"] += 1
            verdict = "unknown"
            for t2, _, _, later in rows[k + 1:]:
                if t2 - t > horizon_s or not later:
                    continue
                first = later[0]
                if first[0] == 2 and first[2] == p[1] and first[4] >= 0 and (len(later) == 1 or later[1][0] == 1):
                    verdict = "came_true" if (first[4], first[6]) == (p[2], p[3]) else "other_exit"
                    break
            out[verdict] += 1
            reach = None
            if nodes is not None and (p[1], p[2]) in nodes:
                target = nodes[(p[1], p[2])]
                others = [xy for (uid, n), xy in nodes.items() if uid == p[1] and n != p[2]]
                reach = "not_reached"
                for t2, x2, y2, _ in rows[k + 1:]:
                    if t2 - t > horizon_s:
                        break
                    if math.dist((x2, y2), target) <= radius:
                        reach = "reached"
                        break
                    if any(math.dist((x2, y2), o) <= radius for o in others):
                        reach = "other_node"
                        break
                out[reach] += 1
            if len(out["examples"]) < 20 and (verdict != "came_true" or reach not in (None, "reached")):
                out["examples"].append({"vehicle": vid, "t": round(t, 2), "prefab": f"{p[1]:x}", "node": p[2], "curve": p[3],
                                        "game_state": verdict, "position": reach})
    return out


def read_traffic_frames(path):
    """[(t seconds, {id: (x, y, segments)})] of /ets2/ground_truth/traffic in a bag directory or .mcap."""
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
    files = sorted(path.glob("*.mcap")) if path.is_dir() else [path]
    frames = []
    for file in files:
        with open(file, "rb") as f:
            reader = make_reader(f, decoder_factories=[DecoderFactory()])
            for _, _, message, m in reader.iter_decoded_messages(topics=["/ets2/ground_truth/traffic"]):
                if not m.available or not hasattr(m, "path_first"):
                    continue
                vehicles = {}
                for i, vid in enumerate(m.id):
                    if i >= len(m.path_count) or not m.path_count[i]:
                        continue
                    a = m.path_first[i]
                    rows = [(m.path_kind[j], m.path_length_m[j], m.path_item_uid[j], m.path_node_in[j], m.path_node_out[j],
                             m.path_curve_first[j], m.path_curve_last[j]) for j in range(a, a + m.path_count[i])]
                    vehicles[vid] = (m.x[i], m.y[i], rows)
                frames.append((message.log_time / 1e9, vehicles))
    frames.sort(key=lambda f: f[0])
    return frames


def exit_nodes(junctions):
    """{(prefab uid, map node index): (x, y)} of a provider --dump-junction JSON."""
    out = {}
    for p in junctions.get("prefabs", []):
        for n in p.get("nodes", []):
            out[(int(p["uid"], 16), n["map_index"])] = tuple(n["ros"])
    return out


# ---- the planner's yield intent against the vehicles' tracks (P1-17) -----------------------------------
def flow_outcome(approach, track, pass_m=3.0, leave_m=5.0):
    """What a vehicle did against a flow line (the conflict event's approach, towards its last point, the
    record point): ("passed", t) when its centre came within pass_m of the last point; ("left", t) when it
    went more than leave_m off the line while more than pass_m before that point along it, and did not
    reach the point later; ("unknown", None) otherwise. track: [(t, x, y)] from the judgement on."""
    points = [tuple(p) for p in approach]
    if len(points) < 2 or not track:
        return "unknown", None
    along = [0.0]
    for a, b in zip(points, points[1:]):
        along.append(along[-1] + math.dist(a, b))
    end = points[-1]
    left_at = None
    for t, x, y in track:
        if math.dist((x, y), end) <= pass_m:
            return "passed", t
        if left_at is None:
            s, off = project(points, along, (x, y))
            if s is not None and off > leave_m and along[-1] - s > pass_m:
                left_at = t
    return ("left", left_at) if left_at is not None else ("unknown", None)


def lane_conflict_flow(lane_doc, prefab, s, curve=None, index=None, match_m=0.6):
    """The approach of a conflict event's flow in a lane file: the event of that prefab within match_m of s,
    its flow with that curve (else the index-th, the planner's order). None when not found."""
    for e in lane_doc.get("events", []):
        if e.get("type") != "conflict" or str(e.get("prefab", "")).lower() != prefab.lower():
            continue
        if not isinstance(e.get("s"), (int, float)) or abs(e["s"] - s) > match_m:
            continue
        others = [o for o in e.get("others", []) if isinstance(o.get("approach"), list) and len(o["approach"]) >= 2]
        if curve is not None:
            for o in others:
                if o.get("curve") == curve:
                    return o["approach"]
        if index is not None and 0 <= index < len(others):
            return others[index]["approach"]
    return None


def judgements(debug_records, lanes):
    """The vehicles the yield judged, per key (vehicle, prefab, flow curve, record point to 1 m): ticks
    [(t, intent dict, verdict)] and the flow line. debug_records: [(t, record)]; lanes: {(path_id,
    revision): lane file}. Also the yield the other way per tick. Returns (keys, ticks, notes)."""
    keys, notes, other = {}, set(), []
    for t, r in debug_records:
        yi = r.get("yield_intent")
        if yi:
            o = yi.get("with_intent") or yi.get("without_intent")
            other.append((t, yi.get("mode"), bool(o and yi.get("differs")), bool(o)))
        lane = r.get("lane") or {}
        doc = lanes.get((lane.get("path_id"), lane.get("revision")))
        for j in r.get("junctions", []):
            for c in j.get("conflicts", []):
                for k, f in enumerate(c.get("flows", [])):
                    judged = [v for v in f.get("vehicles", []) if v.get("intent")]
                    if not judged:
                        continue
                    if doc is None:
                        notes.add("a lane file version the debug record names is not in the recording")
                        continue
                    approach = lane_conflict_flow(doc, j.get("prefab", ""), c.get("s", float("nan")), f.get("curve"), k)
                    if approach is None:
                        notes.add("a conflict of the debug record not found in its lane file")
                        continue
                    point = tuple(round(v) for v in approach[-1])
                    for v in judged:
                        key = (v["id"], j.get("prefab"), f.get("curve", k), point)
                        entry = keys.setdefault(key, {"approach": approach, "ticks": [], "kind": c.get("kind"), "radius_m": c.get("radius_m")})
                        entry["ticks"].append((t, v["intent"], v.get("verdict", "")))
    return keys, other, notes


def check_yield_intent(debug_records, lanes, tracks, pass_m=3.0, leave_m=5.0, horizon_s=60.0):
    """The planner's intent verdicts against the vehicles' tracks (see the module text). tracks: {id: [(t,
    x, y)] in time order}. Returns a JSON-ready dict."""
    keys, other, notes = judgements(debug_records, lanes)
    tally = lambda: {"passed": 0, "left": 0, "unknown": 0}  # noqa: E731
    out = {"keys": len(keys), "outcome": tally(), "said": {}, "by_uid": {}, "by_position": {}, "dropped_by_on": tally(),
           "kept_near_zone": tally(), "given_way_to_and_dropped": tally(), "flipped_keys": 0, "methods": {},
           "wrong": [], "notes": sorted(notes)}
    for verdict in ("passes", "leaves", "unknown"):
        out["said"][verdict] = tally()
        out["by_uid"][verdict] = tally()
        out["by_position"][verdict] = tally()
    for (vid, prefab, curve, point), e in sorted(keys.items(), key=lambda kv: kv[1]["ticks"][0][0]):
        t0 = e["ticks"][0][0]
        track = [p for p in tracks.get(vid, []) if t0 <= p[0] <= t0 + horizon_s]
        outcome, when = flow_outcome(e["approach"], track, pass_m, leave_m)
        out["outcome"][outcome] += 1
        said = {i.get("exit") for _, i, _ in e["ticks"]}
        out["flipped_keys"] += len(said & {"passes", "leaves"}) == 2
        for verdict in said:
            out["said"].setdefault(verdict, tally())[outcome] += 1
        for way, name in (("uid", "by_uid"), ("position", "by_position")):
            for verdict in {i.get(way) for _, i, _ in e["ticks"] if i.get(way)}:
                out[name].setdefault(verdict, tally())[outcome] += 1
        for _, i, _ in e["ticks"]:
            if i.get("by"):
                out["methods"][i["by"]] = out["methods"].get(i["by"], 0) + 1
        dropped = [(t, i, v) for t, i, v in e["ticks"] if i.get("exit") == "leaves" and not i.get("kept")]
        if dropped:
            out["dropped_by_on"][outcome] += 1
            if any("given way to" in v for _, _, v in dropped):
                out["given_way_to_and_dropped"][outcome] += 1
        if any(i.get("kept") for _, i, _ in e["ticks"]):
            out["kept_near_zone"][outcome] += 1
        wrong = (dropped and outcome == "passed") or ("passes" in said and outcome == "left")
        if wrong and len(out["wrong"]) < 30:
            first = dropped[0] if dropped and outcome == "passed" else next((t, i, v) for t, i, v in e["ticks"] if i.get("exit") == "passes")
            out["wrong"].append({"vehicle": vid, "prefab": prefab, "curve": curve, "point": list(point), "kind": e["kind"], "t_judged": round(first[0], 2),
                                 "said": first[1], "outcome": outcome, "t_outcome": round(when, 2) if when is not None else None})
    # The yield the other way: ticks it was given, ticks it differed, and those as seconds (tick spacing).
    differs_s, previous = 0.0, None
    for t, _, differs, _ in other:
        if previous is not None and differs and t - previous < 1.0:
            differs_s += t - previous
        previous = t
    out["other_way"] = {"ticks": sum(1 for o in other if o[3]), "differs_ticks": sum(1 for o in other if o[2]), "differs_s": round(differs_s, 1),
                        "modes": sorted({o[1] for o in other if o[1]})}
    if not keys:
        out["notes"].append("no vehicle with an intent in the debug records (a planner before P1-17, yield_use_intent off, "
                            "or a core / relay without the intent arrays)")
    return out


def lane_file_doc(text):
    """The lane file of a /ets2/map/lane_file/main message (record/map_files.hpp: {exists, file, mtime,
    side, size, version, content: the file's JSON}), or a bare lane file; None when it has none."""
    try:
        doc = json.loads(text)
    except json.JSONDecodeError:
        return None
    if isinstance(doc, dict) and "content" in doc:
        doc = doc["content"]
    return doc if isinstance(doc, dict) and "path_id" in doc else None


def read_yield_intent_bag(path, every_s=0.1):
    """(debug records [(t, dict)], lane files {(path_id, revision): dict}, tracks {id: [(t, x, y)]}) of a
    bag directory or .mcap; the traffic thinned to one frame per every_s."""
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
    files = sorted(path.glob("*.mcap")) if path.is_dir() else [path]
    debug, lanes, tracks, last = [], {}, {}, None
    topics = ["/ets2/planning/debug", "/ets2/map/lane_file/main", "/ets2/ground_truth/traffic"]
    for file in files:
        with open(file, "rb") as f:
            reader = make_reader(f, decoder_factories=[DecoderFactory()])
            for _, channel, message, m in reader.iter_decoded_messages(topics=topics):
                t = message.log_time / 1e9
                if channel.topic == "/ets2/planning/debug":
                    try:
                        debug.append((t, json.loads(m.data)))
                    except json.JSONDecodeError:
                        pass
                elif channel.topic == "/ets2/map/lane_file/main":
                    doc = lane_file_doc(m.data)
                    if doc is not None:
                        lanes[(doc.get("path_id"), doc.get("revision"))] = doc
                elif m.available and (last is None or t - last >= every_s):
                    last = t
                    for i, vid in enumerate(m.id):
                        tracks.setdefault(vid, []).append((t, m.x[i], m.y[i]))
    debug.sort(key=lambda d: d[0])
    for v in tracks.values():
        v.sort()
    return debug, lanes, tracks


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("input", type=Path, nargs="?", help="watch-raw-*.jsonl.gz from world_probe.py --watch-raw")
    parser.add_argument("--out", type=Path, help="output JSON (default <input>.intent.json)")
    parser.add_argument("--top", type=int, default=15)
    parser.add_argument("--check-parts", type=Path, metavar="PATHS_JSON", help="a world_probe.py --once --paths dump")
    parser.add_argument("--check-exits", type=Path, metavar="BAG", help="a recording with /ets2/ground_truth/traffic (ets2_msgs 0.8.0)")
    parser.add_argument("--map", type=Path, help="provider --dump-junction(-near) JSON")
    parser.add_argument("--check-yield-intent", type=Path, metavar="BAG", help="a recording with /ets2/planning/debug from a planner with P1-17")
    parser.add_argument("--pass-m", type=float, default=3.0)
    parser.add_argument("--leave-m", type=float, default=5.0)
    parser.add_argument("--horizon-s", type=float, default=60.0)
    args = parser.parse_args()
    if args.check_yield_intent:
        debug, lanes, tracks = read_yield_intent_bag(args.check_yield_intent)
        result = check_yield_intent(debug, lanes, tracks, args.pass_m, args.leave_m, args.horizon_s)
        result["debug_records"], result["lane_files"] = len(debug), len(lanes)
        out = args.out or (args.check_yield_intent if args.check_yield_intent.is_dir() else args.check_yield_intent.parent) / "yield-intent-check.json"
        out.write_text(json.dumps(result, indent=1), encoding="utf-8", newline="\n")
        print(f"output: {out}")
        print(f"debug records {len(debug)}, lane files {len(lanes)}, vehicle-conflict keys {result['keys']}, outcome {result['outcome']}")
        for name in ("said", "by_uid", "by_position"):
            print(f"{name}: " + ", ".join(f"{k} {v}" for k, v in result[name].items()))
        print(f"dropped by on (leaves, not kept): {result['dropped_by_on']}; of them given way to: {result['given_way_to_and_dropped']}")
        print(f"kept near the zone: {result['kept_near_zone']}; flipped keys {result['flipped_keys']}; deciding way {result['methods']}")
        print(f"the yield the other way: {result['other_way']}")
        print(f"wrong: {len(result['wrong'])} (said leaves and passed, or said passes and left)")
        for note in result["notes"]:
            print("note:", note)
        return
    if args.check_parts:
        if not args.map:
            parser.error("--check-parts needs --map")
        result = check_parts(json.loads(args.check_parts.read_text(encoding="utf-8")), json.loads(args.map.read_text(encoding="utf-8")))
        out = args.out or args.check_parts.with_name(args.check_parts.stem + ".parts-check.json")
        out.write_text(json.dumps(result, indent=1), encoding="utf-8", newline="\n")
        print(f"output: {out}")
        print("prefab parts:", result["counts"])
        print("map item index (+0x77):", {k: v for k, v in result["map_item_index"].items() if k != "examples"})
        print("map uid as the core takes it:", {k: v for k, v in result["map_uid"].items() if k != "differs"})
        print("node uid words:", result["node_uid_words"] or "none (dump before 2026-12-02 or nothing found)")
        print("progress candidates:", result["progress"])
        return
    if args.check_exits:
        frames = read_traffic_frames(args.check_exits)
        nodes = exit_nodes(json.loads(args.map.read_text(encoding="utf-8"))) if args.map else None
        result = check_exit_tracks(frames, nodes)
        result["messages"] = len(frames)
        uids = sorted({s[2] for _, vs in frames for _, _, rows in vs.values() for s in rows if s[0] == 2 and s[2]})
        result["prefabs"] = [f"{u:x}" for u in uids]
        out = args.out or (args.check_exits if args.check_exits.is_dir() else args.check_exits.parent) / "exits-check.json"
        out.write_text(json.dumps(result, indent=1), encoding="utf-8", newline="\n")
        print(f"output: {out}")
        print({k: v for k, v in result.items() if k not in ("examples", "prefabs")})
        if not args.map:
            print("map dump for --map (game not needed):")
            print("  research/tools/dotnet10/dotnet.exe bridge/build/map_lane_provider/Release/net10.0/map_lane_provider.dll "
                  f"--dump-junction {','.join(result['prefabs'][:400])} > exits-map.json")
        return
    if not args.input:
        parser.error("input (a watch-raw file), --check-parts, --check-exits or --check-yield-intent")
    result = analyse(args.input, args.top)
    out = args.out or args.input.with_name(args.input.name.split(".")[0] + ".intent.json")
    out.write_text(json.dumps(result, indent=1), encoding="utf-8", newline="\n")
    print(f"output: {out}")
    print(f"vehicles: {len(result['vehicles'])}, labels: {result['labels']}")
    for note in result["notes"]:
        print("note:", note)
    for title, key, extra in (("turn signal", "turn_signal_candidates", "side"), ("brake light", "brake_light_candidates", None)):
        print(f"{title} candidates (score = phi):")
        for c in result[key][:8]:
            e = c["evidence"]
            label = c["side"] if extra else "brake"
            print(f"  {c['score']:+.3f} {c['name']:<34} {label:<5} on {e['samples_on']:>5}, "
                  f"with label {e['samples_on_with_' + label]:>5}/{e['samples_' + label]:<5} "
                  f"vehicles {len(e['vehicles_with_' + label])} lead {e['lead_s_median']} s toggle {e['toggle_hz_while_on']} Hz")
    for key in ("path_items", "path_rules"):
        print(f"{key}:")
        for vehicle, s in list(result.get(key, {}).items())[:6]:
            print(f"  {vehicle}: size {s['size_min']}-{s['size_max']}, consumed {s['consumed_from_front']}, "
                  f"appended {s['appended_at_back']}, {s['m_per_consumed_entry']} m/entry, "
                  f"added->consumed {s['travel_from_added_to_consumed_m_median']} m; {s['reading']}")


if __name__ == "__main__":
    main()
