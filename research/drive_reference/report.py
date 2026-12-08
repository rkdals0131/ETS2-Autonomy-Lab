"""Tables from the event files of curves.py, lane_changes.py and barriers.py: reference.json
and the markdown tables printed to stdout (README.md quotes them).

    apps/learn/.venv-cuda/Scripts/python research/drive_reference/report.py
"""
import collections
import json
import math

import numpy as np

from common import HERE, OUT, Recording, clock, names, pct, wrap
from lane_changes import gaps_at

BANDS = [0, 10, 15, 20, 30, 50, 100, 200, 400]
STACK_ROAD_LAT = 2.0
STACK_JUNCTION = dict(tight=8.0, wide=12.0, a_tight=1.0, a_wide=2.0, below=30.0, floor=8 / 3.6)


def group(e):
    if e["who"] == "ai":
        return {"van": "ai_car", "car": "ai_car"}.get(e["cls"], "ai_" + e["cls"])
    return f"{e['who']}_{'trailer' if e['trailer'] else 'solo'}"


def band(r):
    b = int(np.searchsorted(BANDS, r, side="right")) - 1
    return f"{BANDS[b]}-{BANDS[b + 1]}" if 0 <= b < len(BANDS) - 1 else None


def junction_cap(r):
    s = STACK_JUNCTION
    if r >= s["below"]:
        return math.sqrt(STACK_ROAD_LAT * r)
    f = min(max((r - s["tight"]) / (s["wide"] - s["tight"]), 0), 1)
    a = s["a_tight"] + f * (s["a_wide"] - s["a_tight"])
    return max(s["floor"], math.sqrt(a * r))


def curve_tables(events):
    free = [e for e in events if e.get("free") and band(e["r_min"])]
    table = collections.defaultdict(dict)
    for g in sorted({group(e) for e in free}):
        for b in BANDS[:-1]:
            name = band(b + .01)
            L = [e for e in free if group(e) == g and band(e["r_min"]) == name]
            if not L:
                continue
            table[g][name] = {"n": len(L), "slowed": sum(e["slowed"] for e in L),
                              "v_at_rmin": pct([e["v_peak"] for e in L]), "lat_at_rmin": pct([e["lat_at_rmin"] for e in L]),
                              "lat_p90_of_event": pct([e["lat_peak"] for e in L])}
    return table


def approach_tables(events):
    """Free curves the vehicle slowed for by 2 m/s or more."""
    out = collections.defaultdict(dict)
    for kind, lo, hi in (("turn_r_under_30", 0, 30), ("curve_r_30_400", 30, 400)):
        L = [e for e in events if e.get("free") and e["decel_mean"] is not None and e["v_on"] - e["v_min"] >= 2 and lo <= e["r_min"] < hi]
        for g in sorted({group(e) for e in L}):
            M = [e for e in L if group(e) == g]
            out[g][kind] = {"n": len(M), "v_on": pct([e["v_on"] for e in M]), "v_min": pct([e["v_min"] for e in M]),
                            "onset_to_entry_m": pct([e["onset_to_entry_m"] for e in M]),
                            "onset_to_vmin_m": pct([e["onset_to_vmin_m"] for e in M]),
                            "decel_mean": pct([e["decel_mean"] for e in M]), "decel_p90_in_approach": pct([e["decel_max"] for e in M])}
    return out


def junction_split(events):
    """20261207 only: AI events labelled by their game path (prefab part or road lane)."""
    out = {}
    L = [e for e in events if e["who"] == "ai" and e.get("free") and e["junction"] is not None and e["r_min"] < 60]
    for label, flag in (("junction", True), ("road", False)):
        for b in ("0-10", "10-15", "15-20", "20-30", "30-50", "50-100"):
            M = [e for e in L if e["junction"] == flag and band(e["r_min"]) == b]
            if M:
                out[f"{label} {b}"] = {"n": len(M), "v_at_rmin": pct([e["v_peak"] for e in M]), "lat_at_rmin": pct([e["lat_at_rmin"] for e in M])}
    return out


def same_place(events):
    """Each assisted curve pass next to the AI passes of the same curve (least-radius points within
    8 m, headings within 30 degrees, same recording; AI free flow, not stopped)."""
    ai = [e for e in events if e["who"] == "ai" and e.get("free")]
    rows = []
    for e in events:
        if e["who"] != "assist" or e["stopped"]:
            continue
        M = [a for a in ai if a["recording"] == e["recording"] and math.hypot(a["x"] - e["x"], a["y"] - e["y"]) < 8
             and abs(wrap(a["heading"] - e["heading"])) < math.radians(30)]
        if not M:
            continue
        trucks = [a["v_peak"] for a in M if a["cls"] == "truck_trailer"]
        rows.append({"recording": e["recording"], "time": clock(e["t"]), "r_min": e["r_min"], "trailer": e["trailer"],
                     "junction": e["junction"], "assist_v": e["v_peak"], "assist_v_min": e["v_min"], "assist_lat": e["lat_at_rmin"],
                     "ai_n": len(M), "ai_v_median": round(float(np.median([a["v_peak"] for a in M])), 2),
                     "ai_truck_v_median": round(float(np.median(trucks)), 2) if trucks else None,
                     "stack_cap": round(junction_cap(e["r_min4"] if e["r_min4"] < STACK_JUNCTION["below"] else e["r_min"]), 2)})
    return rows


def sample_lat():
    """Truck metres (human and assisted) on curves: lateral acceleration per radius band, from every
    resampled metre above 2 m/s (not only events)."""
    from curves import resample
    out = collections.defaultdict(lambda: collections.defaultdict(list))
    for n in names():
        rec = Recording(n)
        f = rec.f
        cut = np.nonzero(np.diff(rec.t) > .3)[0] + 1
        code = np.select([rec.mode == "assist", rec.mode == "human"], [1, 2], 0)
        for part in np.split(np.arange(len(rec.t)), cut):
            if len(part) < 40:
                continue
            p = resample(rec.t[part], f["x"][part], f["y"][part], f["yaw"][part], np.maximum(f["speed"][part], 0),
                         {"mode": code[part], "trailer": f["trailer"][part]})
            if p is None:
                continue
            r = 1 / np.maximum(np.abs(p["k10"]), 1e-6)
            ok = (p["v"] > 2) & (r < 400)
            for i in np.nonzero(ok)[0]:
                who = {1: "assist", 2: "human"}.get(int(p["mode"][i]))
                if who is None:
                    continue
                b = band(r[i])
                key = f"{who}_{'trailer' if p['trailer'][i] > .5 else 'solo'}"
                out[key][b].append((p["v"][i], p["v"][i] ** 2 / r[i]))
    table = {}
    for key, bands in out.items():
        table[key] = {}
        for b, vals in sorted(bands.items(), key=lambda kv: float(kv[0].split("-")[0])):
            v = np.asarray(vals)
            table[key][b] = {"metres": len(v), "v": pct(v[:, 0]), "lat": pct(v[:, 1], (50, 90, 95))}
    return table


def lane_change_tables(events):
    clean = [e for e in events if e["valid"] and 1.2 <= e["duration_s"] <= 4.0 and 3.0 <= e["lateral_m"] <= 4.8]
    rows = []
    for e in clean:
        s = e["start"]
        rows.append({"recording": e["recording"], "time": e["time"], "who": e["who"], "cls": e["cls"], "method": e["method"],
                     "side": e["side"], "speed": s["speed"], "duration_s": e["duration_s"],
                     "ahead_gap": (s["ahead"] or {}).get("gap"), "ahead_rel": (s["ahead"] or {}).get("rel"),
                     "behind_gap": (s["behind"] or {}).get("gap"), "behind_rel": (s["behind"] or {}).get("rel"),
                     "behind_time_gap_s": round(s["behind"]["gap"] / max(s["behind"]["speed"], .1), 2) if s["behind"] else None,
                     "follower": e.get("follower")})
    ai = [r for r in rows if r["who"] == "ai"]
    summary = {"ai_lane_changes": len(ai), "duration_s": pct([r["duration_s"] for r in ai]),
               "ahead_gap_within_60m": pct([r["ahead_gap"] for r in ai if r["ahead_gap"] is not None and r["ahead_gap"] < 60]),
               "behind_gap_within_80m": pct([r["behind_gap"] for r in ai if r["behind_gap"] is not None and r["behind_gap"] < 80]),
               "detections_all": collections.Counter(f"{e['method']} {e['who']} valid={e['valid']}" for e in events)}
    return rows, summary


def human_merge_20261207():
    """The user's own merge at 02:15:40 (20261207): the left lane merged into the truck's lane, the
    stack waited for the car beside, the user steered left behind it. Frame: the truck's pose at
    02:15:37.50; target lane 2.5-6.5 m to its left; lateral: the truck's move into it."""
    rec = Recording("20261207-021022-6a40681f")
    f0 = next(i for i in range(len(rec.t)) if clock(rec.t[i]) >= "02:15:37.50")
    origin, th = (rec.f["x"][f0], rec.f["y"][f0]), rec.f["yaw"][f0]
    out = []
    for when in ("02:15:37.50", "02:15:39.09", "02:15:40.15", "02:15:40.70", "02:15:41.23", "02:15:41.78", "02:15:42.29",
                 "02:15:42.83", "02:15:43.39", "02:15:44.41", "02:15:46.03"):
        fi = next(i for i in range(len(rec.t)) if clock(rec.t[i]) >= when)
        g = gaps_at(rec, fi, origin, th, (2.5, 6.5), None)
        lateral = -(rec.f["x"][fi] - origin[0]) * math.sin(th) + (rec.f["y"][fi] - origin[1]) * math.cos(th)
        need = None
        if g["behind"] and not g["behind"].get("beside"):
            need = round(5 + 3 * max(0.0, g["behind"]["speed"] - g["speed"]), 1)
        out.append({"time": clock(rec.t[fi]), "mode": rec.mode[fi], "truck_speed": g["speed"], "truck_ax": round(float(rec.f["ax"][fi]), 2),
                    "lateral_m": round(float(lateral), 2), "ahead": g["ahead"], "behind": g["behind"], "stack_behind_needed_m": need})
    return out


def main():
    curves = json.loads((OUT / "curve_events.json").read_text())
    lanes = json.loads((OUT / "lane_change_events.json").read_text())
    barriers = json.loads((OUT / "barrier_events.json").read_text())
    ref = {"curve_speed_by_radius": curve_tables(curves), "approach": approach_tables(curves),
           "ai_junction_vs_road_20261207": junction_split(curves), "assist_vs_ai_same_curve": same_place(curves),
           "truck_metres_by_radius": sample_lat()}
    rows, summary = lane_change_tables(lanes)
    ref["lane_changes"] = {"summary": summary, "clean": rows, "human_merge_20261207": human_merge_20261207()}
    opening = [e for e in barriers if e["event"] == "opening"]
    gate = [e for e in opening if e["prefab_uid"] == "0"]
    ref["barriers"] = {
        "gate_uid0_openings": [{"recording": e["recording"], "time": e["time"], "barrier": [e["x"], e["y"]],
                                "truck_front_dist": e["ego"]["dist"], "truck_speed": e["ego"]["speed"], "mode": e["ego"]["mode"],
                                "open_s": e.get("open_s"), "ai_within_60m": len(e["ai"])} for e in gate],
        "gate_uid0_closings": [{"recording": e["recording"], "time": e["time"], "truck_front_ahead_m": e["ego"]["ahead_m"],
                                "closed_after_s": e.get("closed_after_s")} for e in barriers if e["event"] == "closing" and e["prefab_uid"] == "0"],
        "other_openings": collections.Counter(f"{e['prefab_uid']} open {e.get('open_s')}" for e in opening if e["prefab_uid"] != "0"),
        "toll_nearest_ai_at_opening": pct([min((r["dist"] for r in e["ai"] if r["ahead_m"] > -2), default=None) for e in opening
                                          if e["prefab_uid"] != "0" and e.get("open_s") and e["open_s"] < 2]),
    }
    (HERE / "reference.json").write_text(json.dumps(ref, indent=1, default=lambda o: dict(o) if isinstance(o, collections.Counter) else float(o)))
    print(json.dumps(ref, indent=1, default=lambda o: dict(o) if isinstance(o, collections.Counter) else float(o))[:200])


if __name__ == "__main__":
    main()
