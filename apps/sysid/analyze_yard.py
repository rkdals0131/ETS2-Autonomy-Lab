"""Analyze turn_test.py's crawl and couple blocks (P2-11c): low-speed pedal response with the
trailer and the attach tolerance of the trailer coupling.

Usage: py -3 analyze_yard.py bridge/recordings/turn-<time>
Writes yard_summary.json next to frames.jsonl and prints the sections and a Markdown table.

Speeds are the SDK's per-frame local velocity (forward -v_lin[2], magnitudes below), distances
the path of the logged truck position. Frames of aborted step attempts, from the background
window and paused frames are left out (analyze_turn.Track).

- Throttle steps (crawl:<D|R>:pedal:<u>): the delay to motion (first frame above 0.05 m/s, less
  the time the initial acceleration needs for that speed; only above 0.05 m/s^2, and the
  summary's from steps above 0.1 m/s^2), the initial acceleration (line
  through the speed over the first 2 s of motion), the speed at the end and a plateau speed when
  the last 3 s changed less than 0.1 km/h. Per gear a = gain * (u - threshold) over the steps
  that moved; the threshold is the throttle that just overcomes the resistance.
- Brake steps (crawl:<D|R>:brake:<b>, 0 = coasting) from a steady 3 km/h: the delay and the
  deceleration of the line through the speeds between 80 % and 20 % of the starting speed, the
  time and the distance to standstill, and v0*delay + v0^2/(2*decel) against that distance.
- Speed holds (crawl:<D|R>:hold:<km/h>, the harness's PI): time to 90 % of the target, overshoot,
  the error over the last 12 s (mean, standard deviation, share within 0.3 km/h), stalls after
  the first arrival, throttle/brake switches.
- Couple: per attach press the fifth wheel's pose relative to the kingpin in the trailer frame
  (results.json, logged at the press) and whether trailer.0.connected turned true (checked
  against the frames), how far the trailer moved when it connected; the presses that connected
  and those that did not; the truck alone's speed on the approach (couple:rev at 2 km/h,
  couple:near at 1 km/h) and the throttle that first moved it.
"""
import json, sys
from pathlib import Path

import numpy as np

import turn_model as tm
from analyze_turn import Track

MOVE_MPS = 0.05
ACCEL_WINDOW_S = 2.0
STOP_MPS = 0.05


def parse(name):
    """'crawl:D:pedal:0.05' -> ('D', 'pedal', 0.05); (None, None, None) for rests and stops."""
    parts = name.split(":")
    if len(parts) < 4:
        return None, None, None
    return parts[1], parts[2], float(parts[3])


def line_fit(t, y):
    """(slope, intercept) of the least-squares line, None with fewer than 3 points."""
    if len(t) < 3 or np.ptp(t) <= 0:
        return None
    slope, icept = np.polyfit(t, y, 1)
    return float(slope), float(icept)


# ---- crawl ----------------------------------------------------------------------------------

def pedal_steps(tr, v, results):
    reasons = {x["phase"]: x.get("reason") for x in results}
    out = {"D": [], "R": []}
    for name, ix in tr.phases("crawl:").items():
        gear, kind, thr = parse(name)
        if kind != "pedal":
            continue
        t, s = tr.t[ix] - tr.t[ix[0]], np.abs(v[ix])
        item = {"throttle": thr, "reason": reasons.get(name), "seconds": round(float(t[-1]), 2),
                "distance_m": round(float(tr.path[ix[-1]] - tr.path[ix[0]]), 3), "end_kmh": round(float(s[-1] * 3.6), 2),
                "moved": False, "delay_s": None, "accel0": None, "plateau_kmh": None}
        moving = np.nonzero(s >= MOVE_MPS)[0]
        if len(moving):
            m0 = moving[0]
            peak = float(np.max(s))
            win = np.nonzero((t >= t[m0]) & (t <= t[m0] + ACCEL_WINDOW_S) & (s <= max(0.8 * peak, s[m0] + 1e-6)))[0]
            fit = line_fit(t[win], s[win])
            a0 = fit[0] if fit else (float(s[-1] - s[m0]) / max(1e-3, float(t[-1] - t[m0])))
            # The delay only where the truck clearly accelerates; near the threshold it creeps off late.
            item.update({"moved": True, "motion_s": round(float(t[m0]), 3), "accel0": round(a0, 4),
                         "delay_s": round(max(0.0, float(t[m0]) - MOVE_MPS / a0), 3) if a0 > 0.05 else None})
            tail = t >= t[-1] - 3.0
            if t[-1] - t[m0] > 4.0 and np.ptp(s[tail]) * 3.6 < 0.1 and item["reason"] == "time":
                item["plateau_kmh"] = round(float(np.mean(s[tail]) * 3.6), 2)
        out[gear].append(item)
    summary = {}
    for gear, items in out.items():
        items.sort(key=lambda x: x["throttle"])
        moved = [x for x in items if x["moved"] and x["accel0"] is not None]
        still = [x["throttle"] for x in items if not x["moved"]]
        sm = {"largest_not_moving": max(still) if still else None, "smallest_moving": min((x["throttle"] for x in moved), default=None)}
        if len({x["throttle"] for x in moved}) >= 2:
            g, c = np.polyfit([x["throttle"] for x in moved], [x["accel0"] for x in moved], 1)
            if g > 0:
                sm.update({"gain_mps2": round(float(g), 4), "threshold": round(float(-c / g), 4)})
        quick = [x["delay_s"] for x in moved if x["accel0"] > 0.1]
        if quick:
            sm["delay_s"] = round(float(np.median(quick)), 3)
        if items:
            summary[gear] = sm
    return {"steps": out, "summary": summary}


def brake_steps(tr, v):
    out = {"D": [], "R": []}
    for name, ix in tr.phases("crawl:").items():
        gear, kind, b = parse(name)
        if kind != "brake":
            continue
        t, s = tr.t[ix] - tr.t[ix[0]], np.abs(v[ix])
        v0 = float(s[0])
        item = {"brake": b, "v0_kmh": round(v0 * 3.6, 2), "stopped": False}
        stop = np.nonzero(s < STOP_MPS)[0]
        if not len(stop) or v0 < 2 * STOP_MPS:
            item["end_kmh"] = round(float(s[-1] * 3.6), 2)
            out[gear].append(item)
            continue
        k = stop[0]
        item.update({"stopped": True, "stop_s": round(float(t[k]), 3), "stop_m": round(float(tr.path[ix[k]] - tr.path[ix[0]]), 4)})
        win = np.nonzero((t < t[k]) & (s <= 0.8 * v0) & (s >= 0.2 * v0))[0]
        fit = line_fit(t[win], s[win])
        if fit and fit[0] < 0:
            decel, delay = -fit[0], (v0 - fit[1]) / fit[0]
        else:  # too few frames between 80 and 20 %: from the 95 % crossing to the stop
            k95 = np.nonzero(s < 0.95 * v0)[0][0]
            delay = float(t[k95])
            decel = 0.95 * v0 / max(1e-3, float(t[k] - t[k95]))
        delay = max(0.0, float(delay))
        item.update({"decel_mps2": round(float(decel), 4), "delay_s": round(delay, 3),
                     "model_stop_m": round(v0 * delay + v0 * v0 / (2 * decel), 4)})
        out[gear].append(item)
    for items in out.values():
        items.sort(key=lambda x: x["brake"])
    return out


def holds(tr, v):
    out = {"D": [], "R": []}
    for name, ix in tr.phases("crawl:").items():
        gear, kind, kmh = parse(name)
        if kind != "hold":
            continue
        t, s = tr.t[ix] - tr.t[ix[0]], np.abs(v[ix]) * 3.6
        thr, brk = tr.cmd_thr[ix], tr.cmd_brk[ix]
        item = {"target_kmh": kmh, "seconds": round(float(t[-1]), 2), "distance_m": round(float(tr.path[ix[-1]] - tr.path[ix[0]]), 2)}
        reach = np.nonzero(s >= 0.9 * kmh)[0]
        item["reach90_s"] = round(float(t[reach[0]]), 2) if len(reach) else None
        if len(reach):
            after = s[reach[0]:]
            item["overshoot_kmh"] = round(float(np.max(after) - kmh), 3)
            moving = after > MOVE_MPS * 3.6
            item["stalls"] = int(np.sum(moving[:-1] & ~moving[1:]))
        win = t >= (t[-1] - 12.0 if t[-1] >= 18.0 else t[-1] / 2)
        err = s[win] - kmh
        item.update({"mean_err_kmh": round(float(np.mean(err)), 3), "std_kmh": round(float(np.std(err)), 3),
                     "within_0.3_kmh": round(float(np.mean(np.abs(err) <= 0.3)), 3),
                     "mean_throttle": round(float(np.nanmean(thr[win])), 4), "max_throttle": round(float(np.nanmax(thr)), 4),
                     "brake_frames": int(np.sum(brk[win] > 0))})
        sign = np.where(thr > 1e-4, 1, np.where(brk > 1e-4, -1, 0))
        sign = sign[sign != 0]
        item["pedal_switches"] = int(np.sum(sign[1:] != sign[:-1])) if len(sign) > 1 else 0
        out[gear].append(item)
    for items in out.values():
        items.sort(key=lambda x: x["target_kmh"])
    return out


# ---- couple ---------------------------------------------------------------------------------

def couple(tr, v, results, rows):
    presses = [dict(x) for x in results if x["phase"].startswith("couple:press:")]
    phases = tr.phases("couple:")
    for p in presses:  # when the frames saw trailer.0.connected turn true
        ix = phases.get(p["phase"])
        if ix is None:
            continue
        on = [i for i in ix if (rows[i].get("x") or {}).get("trailer.0.connected") is True]
        p["frames_connected"] = bool(on)
        p["frames_connect_s"] = round(float(tr.t[on[0]] - tr.t[ix[0]]), 3) if on else None
    ok = [p for p in presses if p["connected"]]
    bad = [p for p in presses if not p["connected"]]

    def span(items, key, absolute=False):
        vals = [abs(p[key]) if absolute else p[key] for p in items]
        return [round(min(vals), 3), round(max(vals), 3)] if vals else None
    envelope = {"connected": len(ok), "not_connected": len(bad),
                "connected_lateral_m": span(ok, "lateral_m"), "connected_abs_lateral_max_m": (span(ok, "lateral_m", True) or [None, None])[1],
                "connected_gap_m": span(ok, "gap_m"), "connected_abs_angle_max_deg": (span(ok, "angle_deg", True) or [None, None])[1],
                "connected_height_m": span(ok, "height_m")}
    # Per attempt: the first press that connected and the last one before it that did not.
    attempts = []
    for a in [x for x in results if x["phase"].startswith("couple:attempt:")]:
        i = int(a["phase"].split(":")[2])
        mine = [p for p in presses if p["attempt"] == i]
        first = next((p for p in mine if p["connected"]), None)
        before = [p for p in mine if not p["connected"] and (first is None or p["gap_m"] > first["gap_m"])]
        attempts.append({"attempt": i, "offset_lateral_m": a["offset_lateral_m"], "offset_angle_deg": a["offset_angle_deg"],
                         "connected": a["connected"], "end": a["end"], "presses": len(mine),
                         "connected_at": {k: first[k] for k in ("gap_m", "lateral_m", "angle_deg", "height_m")} if first else None,
                         "last_failed_gap_m": before[-1]["gap_m"] if before else None,
                         "trailer_moved_m": first.get("trailer_moved_m") if first else None})
    # The truck alone on the approach (CrawlSpeed).
    approach = {}
    for kind, kmh in (("rev", 2.0), ("near", 1.0)):
        ix = np.concatenate([i for p, i in phases.items() if p.startswith(f"couple:{kind}:")] or [np.array([], int)])
        s = np.abs(v[ix]) * 3.6 if len(ix) else np.array([])
        moving = s[s > 0.2 * kmh]
        if len(moving):
            approach[f"{kmh:g} km/h"] = {"frames": int(len(ix)), "mean_kmh": round(float(np.mean(moving)), 3),
                                         "std_kmh": round(float(np.std(moving)), 3), "max_kmh": round(float(np.max(s)), 3)}
    detaches = [x for x in results if x["phase"].startswith("couple:detach:")]
    sources = sorted({p.get("trailer_pose_source") for p in presses if p.get("trailer_pose_source")})
    breakaway = [a.get("breakaway_throttle") for a in results if a["phase"].startswith("couple:attempt:")]
    return {"presses": presses, "attempts": attempts, "envelope": envelope, "approach": approach,
            "detaches": detaches, "trailer_pose_sources": sources, "breakaway_throttle_last": breakaway[-1] if breakaway else None,
            "re_attached": bool(attempts and attempts[-1]["connected"] and attempts[-1]["offset_lateral_m"] == 0
                                and attempts[-1]["offset_angle_deg"] == 0)}


# ---- everything ---------------------------------------------------------------------------

def analyze(rows, results=None):
    run = results if isinstance(results, dict) else {}
    results = run.get("results", []) if run else (results or [])
    tr = Track(rows)
    tr.cmd_thr = np.array([r.get("cmd_thr") or 0.0 for r in rows], float)
    tr.cmd_brk = np.array([r.get("cmd_brk") or 0.0 for r in rows], float)
    v = np.array([tm.signed_speed(r) for r in rows], float)
    out = {"frames": int(tr.use.sum()), "pedal": pedal_steps(tr, v, results), "brake": brake_steps(tr, v), "hold": holds(tr, v),
           "couple": couple(tr, v, results, rows)}
    out["table_md"] = table(out)
    return out


def fmt(v, spec=".3f"):
    return "-" if v is None else format(v, spec) if isinstance(v, (int, float)) else str(v)


def table(out):
    rows = []
    for gear in ("D", "R"):
        sm = out["pedal"]["summary"].get(gear)
        if sm:
            rows.append((f"{gear}: throttle threshold (a = 0) / gain (m/s^2 per unit) / delay to motion (s)",
                         f"{fmt(sm.get('threshold'))} / {fmt(sm.get('gain_mps2'))} / {fmt(sm.get('delay_s'))}"
                         f" (not moving up to {fmt(sm.get('largest_not_moving'), 'g')}, moving from {fmt(sm.get('smallest_moving'), 'g')})"))
        steps = out["pedal"]["steps"][gear]
        if steps:
            rows.append((f"{gear}: per throttle: initial accel m/s^2 [plateau km/h]",
                         ", ".join(f"{x['throttle']:g}: {fmt(x['accel0'], '.3f')}" + (f" [{x['plateau_kmh']:.2f}]" if x["plateau_kmh"] else "")
                                   for x in steps)))
        brakes = out["brake"][gear]
        if brakes:
            rows.append((f"{gear}: brake from 3 km/h: decel m/s^2 / delay s / stop m",
                         ", ".join(f"{x['brake']:g}: {fmt(x.get('decel_mps2'), '.2f')} / {fmt(x.get('delay_s'), '.2f')} / "
                                   f"{fmt(x.get('stop_m'), '.3f')}" for x in brakes)))
        hs = out["hold"][gear]
        if hs:
            rows.append((f"{gear}: speed PI hold: mean error / std (km/h), within 0.3 km/h, overshoot, reach 90 % s",
                         ", ".join(f"{x['target_kmh']:g} km/h: {x['mean_err_kmh']:+.2f} / {x['std_kmh']:.2f}, {x['within_0.3_kmh']:.0%}, "
                                   f"{fmt(x.get('overshoot_kmh'), '+.2f')}, {fmt(x.get('reach90_s'), '.1f')}" for x in hs)))
    cp = out["couple"]
    env = cp["envelope"]
    if env["connected"] or env["not_connected"]:
        rows.append(("couple: presses connected / not", f"{env['connected']} / {env['not_connected']}"))
        rows.append(("couple: connected within: largest abs lateral m, gap range m, largest abs angle deg, height range m",
                     f"{fmt(env['connected_abs_lateral_max_m'])}, {env['connected_gap_m']}, "
                     f"{fmt(env['connected_abs_angle_max_deg'], '.1f')}, {env['connected_height_m']}"))
        for a in cp["attempts"]:
            at = a["connected_at"]
            rows.append((f"couple {a['attempt']}: offset {a['offset_lateral_m']:+.2f} m, {a['offset_angle_deg']:+.0f} deg",
                         (f"connected at gap {at['gap_m']:+.2f}, lateral {at['lateral_m']:+.2f}, angle {at['angle_deg']:+.1f} "
                          f"(not at gap {fmt(a['last_failed_gap_m'], '+.2f')}); trailer moved {fmt(a['trailer_moved_m'], '.2f')} m")
                         if at else f"not connected ({a['end']})"))
        rows.append(("couple: trailer pose while detached (live = SDK placement, remembered = at detach)",
                     ", ".join(cp["trailer_pose_sources"]) or "-"))
        rows.append(("couple: re-attached at offset 0 at the end", "yes" if cp["re_attached"] else "NO"))
    return "| quantity | this run |\n|---|---|\n" + "\n".join(f"| {a} | {b} |" for a, b in rows)


def report(out):
    p = lambda *a: print(*a, flush=True)  # noqa: E731
    p(f"frames used: {out['frames']}")
    p("\n== throttle steps")
    for gear, items in out["pedal"]["steps"].items():
        for x in items:
            p(f"  {gear} " + json.dumps(x))
    p("  summary " + json.dumps(out["pedal"]["summary"]))
    p("\n== brake steps from 3 km/h")
    for gear, items in out["brake"].items():
        for x in items:
            p(f"  {gear} " + json.dumps(x))
    p("\n== speed holds (harness PI)")
    for gear, items in out["hold"].items():
        for x in items:
            p(f"  {gear} " + json.dumps(x))
    cp = out["couple"]
    p("\n== couple presses")
    for x in cp["presses"]:
        p("  " + json.dumps({k: x.get(k) for k in ("phase", "lateral_m", "gap_m", "angle_deg", "height_m", "connected", "connect_s",
                                                   "frames_connect_s", "trailer_moved_m", "trailer_pose_source")}))
    p("== couple attempts")
    for x in cp["attempts"]:
        p("  " + json.dumps(x))
    p("== couple envelope " + json.dumps(cp["envelope"]))
    p("== truck alone on the approach " + json.dumps(cp["approach"]) + "; breakaway throttle " + json.dumps(cp["breakaway_throttle_last"]))
    for d in cp["detaches"]:
        p("== detach " + json.dumps(d))
    p("\n" + out["table_md"])


def main():
    run = Path(sys.argv[1])
    rows = [json.loads(line) for line in (run / "frames.jsonl").open()]
    results = json.loads((run / "results.json").read_text()) if (run / "results.json").exists() else None
    out = analyze(rows, results)
    report(out)
    (run / "yard_summary.json").write_text(json.dumps(out, indent=1))
    print("wrote", run / "yard_summary.json", flush=True)


if __name__ == "__main__":
    main()
