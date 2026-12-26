"""Development diagnostics for closed_loop. Missing observations stay unscored."""
import gzip
import json
from collections import Counter, defaultdict
from pathlib import Path
import sys

import numpy as np

sys.path.append(str(Path(__file__).resolve().parents[3]/"tools"))
import recorded_names  # noqa: E402


def intervals(mask):
    indices = np.flatnonzero(np.diff(np.r_[False, mask, False]))
    return indices.reshape(-1, 2)


def reversals(values, threshold, minutes):
    """Schmitt trigger. Ignore the neutral band until reaching the opposite threshold."""
    active = values[np.abs(values) >= threshold]
    return int(np.count_nonzero(np.diff(np.sign(active)))) / minutes


def events(mask, dt, key):
    spans = intervals(mask)
    lengths = [dt[a:b].sum() for a, b in spans]
    return {key+"_s": float(sum(lengths)), key+"_longest_s": float(max(lengths, default=0)),
            key+"_segments": len(spans), key+"_returns": int(sum(b < len(mask) for _, b in spans))}


def read(folder):
    path = recorded_names.result(folder)
    if not path.exists():
        return {}
    with gzip.open(path, "rt", encoding="utf8") as f:
        rows = [json.loads(line) for line in f]
    if not rows or not all("all_zero" in (r.get("choice_terms") or {}) for r in rows):
        return {}
    data = dict(t=[r["t"] for r in rows], zero=[r["choice_terms"]["all_zero"] for r in rows])
    if "measured_edge_m" in rows[0]:
        data["edge"] = [r["measured_edge_m"] > .05 for r in rows]
    if "driving" in rows[0]:
        for k in ("offset", "width", "outside", "speed", "cap", "clear", "delta", "remaining",
                  "directed", "available", "selected"):
            data[k] = [r["driving"].get(k, False) for r in rows]
    return {k: np.asarray(v) for k, v in data.items()}


def fraction(a, b):
    return float(100*a/b) if b else None


def exits(d, progress, change, centered):
    # One approach can require several successive entries. A change of lane must
    # move the reference centre by one lane and decrease the remaining rank gap.
    delta, left = d["delta"], d["remaining"]
    need = (delta != 0) & (left >= 0) & (left <= 250)
    out = dict(exits=0, entered=0, passed_exit=0, observed_exit=0, margin_m=None,
               available=0, selected=0, directed=0, required_frames=int(need.sum()),
               available_frames=int(d["available"].sum()), selected_frames=int(d["selected"].sum()))
    margins = []
    for a, b in intervals(need):
        if a and b < len(left) and change[a] and change[a] == -change[b] and not centered[a:b].any():
            # A transient reference swap never established a new lane.
            continue
        out["exits"] += 1
        for k in ("directed", "available", "selected"):
            out[k] += int(d[k][a:b].any())
        # Reaching an allowed lane can remove exit_need altogether. Measure
        # the remaining distance from the last valid deadline and actual travel.
        entry = False
        if b < len(left) and abs(delta[b-1]) == 1 and change[b] == delta[b-1]:
            for i in range(b, len(left)):
                margin = left[b-1] - (d["travel"][i]-d["travel"][b-1])
                if margin < 0 or (i > b and change[i]):
                    break
                if centered[i]:
                    entry = True
                    out["entered"] += 1
                    margins.append(float(margin))
                    break
        if progress is not None and "on_route" in d:
            # Check the occupied lane on the far side, independently of signalling.
            j = np.searchsorted(d["travel"], d["travel"][b-1]+left[b-1])
            out["observed_exit"] += 1
            out["passed_exit"] += int(j < len(left) and d["on_route"][j]
                                      and abs(d["offset"][j]) <= d["width"][j]/2
                                      and progress[-1] > progress[a]+left[a])
    if margins:
        out["margin_m"] = float(np.mean(margins))
    return out


def toll_result(toll):
    if not toll:
        return None
    failed = [k for k in ("wrong_booth", "booth_contact", "unpaid_pass", "toll_deadlock", "press_mismatch",
                          "post_unconstrained") if toll[k]]
    if toll["passed_s"] < 0:
        failed.append("no_passage")
    return dict(toll, failures=failed, passed=not failed)


def episode(metrics):
    """50 Hz summaries share the same denominators for the teacher and both policy modes."""
    q = metrics.get("driving_quality")
    if not q:
        return {}
    return dict(q, free_road_efficiency=fraction(q["open_m"], q["target_m"]),
                slow_open_ratio=fraction(q["slow_s"], q["open_s"]))


def measure(trace, data, end, alignment=None):
    out = {}
    if trace is not None and len(trace) > 1:
        minutes = (trace[-1, 0]-trace[0, 0])/60
        if minutes > 0:
            if np.isfinite(trace[:, 4]).all():
                out["steer_reversals_min"] = reversals(trace[:, 4], .01, minutes)
            out["accel_reversals_min"] = reversals(trace[:, 3], .2, minutes)
    if not data:
        return out
    n = np.searchsorted(data["t"], end, side="right")
    if not n:
        return out
    d = {k: x[:n] for k, x in data.items()}
    dt = np.diff(np.r_[d["t"], end])
    for key in ("zero", "edge"):
        if key in d:
            out.update(events(d[key], dt, key))
    if "offset" not in d:
        return out
    progress = np.interp(d["t"], *alignment) if alignment is not None else None
    offset, width = d["offset"], d["width"]
    jump = np.diff(offset, prepend=offset[0])
    change = np.where((width > 0) & (np.abs(jump) > width/2), np.sign(jump), 0)
    # Reject jumps that do not cross the two facing lane boundaries.
    change[(offset*change <= 0) | (np.roll(offset, 1)*change >= 0)] = 0
    changing = np.zeros(n, bool)
    # Bound the transition by the last centred position and the first recentring.
    for i in np.flatnonzero(change):
        a, b = i-1, i
        while a > 0 and abs(offset[a]) > width[a]/4 and not change[a]:
            a -= 1
        while b < n and abs(offset[b]) > width[b]/4:
            b += 1
        changing[a+1:b] = True
    d["travel"] = np.r_[0., (d["speed"][:-1]*dt[:-1]).cumsum()]
    out.update(exits(d, progress, change, abs(offset) < width/4))
    for name, mask in (("keep", ~changing), ("change", changing)):
        m = mask & (width > 0) & (d["speed"] > 1)
        if m.any():
            for q in (50, 95):
                out[f"{name}_p{q}_m"] = float(np.percentile(abs(offset[m]), q))
            out[name+"_outside_pct"] = fraction(dt[m & d["outside"]].sum(), dt[m].sum())
    speed, cap = d["speed"], d["cap"]
    free = d["clear"] & (cap > 0)
    out["free_pct"] = fraction(speed[free] @ dt[free], cap[free] @ dt[free])
    out["over_pct"] = fraction(dt[speed > cap].sum(), dt.sum())
    if progress is not None:
        out["progress_pct"] = fraction(progress[-1], max(10., cap @ dt))
    return out


TOLL_COUNTS = ("wrong_booth", "booth_contact", "unpaid_pass", "toll_deadlock", "activate_presses",
               "post_toll_emergency", "post_unconstrained", "press_mismatch")
TOTALS = TOLL_COUNTS + ("open_s", "slow_s", "open_m", "target_m", "corner_open_s", "corner_hesitation", "collisions", "reds", "stopped_s", "emergencies", "ai_brakes", "ai_brakes_over_3", "all_zero", "edge_events_5cm",
          "zero_segments", "zero_returns", "zero_s", "edge_segments", "edge_returns", "edge_s",
          "exits", "entered", "passed_exit", "observed_exit", "directed", "available", "selected",
          "required_frames", "available_frames", "selected_frames")
PEAK = ("jerk_max", "ai_max_decel", "zero_longest_s", "edge_longest_s")


def aggregate(rows):
    groups = defaultdict(list)
    for r in rows:
        cfg = r.get("execution") or {}
        key = "/".join((r.get("case") or "all", r.get("model") or r["policy"],
                        cfg.get("architecture", r["policy"]), cfg.get("branch", r["policy"]), r["traffic"]))
        groups[key].append(r)
    result = {}
    for key, runs in groups.items():
        values = defaultdict(list)
        changes, withdrawals = Counter(), Counter()
        for r in runs:
            if r.get("toll"):
                for field in TOLL_COUNTS:
                    values[field].append(int(r["toll"][field]))
            for section in ({k: r.get(k) for k in TOTALS+PEAK}, r.get("comfort"), r.get("replanning"), r["quality"]):
                for k, v in (section or {}).items():
                    if k == "lane_change_stats":
                        changes.update({name: int(count) for name, count in v.items() if name != "withdrawn"})
                        withdrawals.update(v["withdrawn"])
                    elif k not in ("launch_times_s", "launch_s", "launch_throttle") and v is not None:
                        values[k].append(v)
        row = dict(runs=len(runs), arrived=sum(r["end"] == "arrived" for r in runs))
        for k, vs in values.items():
            row[k] = sum(vs) if k in TOTALS else max(vs) if k in PEAK else float(np.mean(vs))
        if "open_s" in row:
            row.update(free_road_efficiency=fraction(row["open_m"], row["target_m"]),
                       slow_open_ratio=fraction(row["slow_s"], row["open_s"]),
                       lane_change_stats=dict(changes, withdrawn=dict(withdrawals)))
        if row.get("exits"):
            for k, den in (("directed","exits"), ("available","exits"), ("selected","available"),
                           ("entered","exits"), ("passed_exit","observed_exit"),
                           ("available_frames","required_frames"), ("selected_frames","available_frames")):
                row[k+"_pct"] = fraction(row[k], row[den])
        result[key] = row
    return result


def table(groups):
    lines = ["", "## Driving quality", "", "Episode means, event totals and worst peaks. Missing data shown as N/A.", ""]
    for keys in (("runs", "arrived", "collisions", "reds", "edge_events_5cm", "edge_s", "edge_longest_s", "edge_returns"),
                 ("open_s", "free_road_efficiency", "slow_open_ratio", "corner_hesitation"),
                 TOLL_COUNTS,
                 ("all_zero", "zero_s", "zero_longest_s", "zero_segments", "zero_returns", "stopped_s",
                  "emergencies", "ai_brakes", "ai_brakes_over_3", "ai_max_decel"),
                 ("exits", "directed_pct", "available_pct", "selected_pct", "entered_pct", "margin_m", "passed_exit_pct"),
                 ("steer_tv_s", "lat_acc_p95", "lat_jerk_p95", "replan_p95_m", "steer_reversals_min"),
                 ("keep_p50_m", "keep_p95_m", "keep_outside_pct", "change_p50_m", "change_p95_m", "change_outside_pct"),
                 ("jerk_p95", "jerk_max", "request_tv_s", "accel_reversals_min", "free_pct", "over_pct", "progress_pct")):
        lines.extend(["| group | "+" | ".join(keys)+" |", "|---|"+"---|"*len(keys)])
        for key, row in groups.items():
            cells = ["N/A" if row.get(k) is None else f"{row[k]:.4g}" for k in keys]
            lines.append("| "+key+" | "+" | ".join(cells)+" |")
        lines.append("")
    return lines
