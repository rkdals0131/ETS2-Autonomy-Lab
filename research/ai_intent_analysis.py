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
"""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from world_probe import TRAFFIC_TYPES, read_raw_watch  # noqa: E402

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


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("input", type=Path, help="watch-raw-*.jsonl.gz from world_probe.py --watch-raw")
    parser.add_argument("--out", type=Path, help="output JSON (default <input>.intent.json)")
    parser.add_argument("--top", type=int, default=15)
    args = parser.parse_args()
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
