"""Pure parts of the drive audit (apps/audit): log parsers, geometry, signal helpers. No bag reader,
no ROS, no game; audit.py feeds them the arrays of audit_bag.py, tests/python/test_audit_lib.py
tests them. The detectors and the report are in audit_detect.py and audit_report.py.

Times are seconds since the epoch (the bag's log times; the logs' "HH:MM:SS.mmm" Korean local
times are converted with the bag's date). Positions are ROS world (x east, y north, m), yaw
counterclockwise from +x (rad).
"""
from datetime import datetime, timedelta, timezone
import json
import math
from pathlib import Path
import re
import sys

import numpy as np

sys.path.append(str(Path(__file__).resolve().parents[2] / "tools"))
import recorded_names  # noqa: E402

KST = timezone(timedelta(hours=9))


# ---- time -------------------------------------------------------------------------------------

def clock_text(t, digits=1):
    """Korean local time "HH:MM:SS.s" of an epoch time (s)."""
    if t is None or not math.isfinite(t):
        return "-"
    text = datetime.fromtimestamp(t, KST).strftime("%H:%M:%S.%f")
    return text[:9 + digits] if digits else text[:8]


_LINE = re.compile(r"^(\d{2}):(\d{2}):(\d{2}(?:\.\d+)?) (.*)$")


def log_time(hms, t_ref):
    """Epoch seconds of a log clock "HH:MM:SS[.f]" (Korean local) on the day of t_ref, moved a day
    when that is more than 12 h from t_ref (a log across midnight)."""
    h, m, s = hms
    day = datetime.fromtimestamp(t_ref, KST).replace(hour=0, minute=0, second=0, microsecond=0)
    t = (day + timedelta(hours=int(h), minutes=int(m), seconds=float(s))).timestamp()
    if t < t_ref - 12 * 3600:
        t += 86400
    elif t > t_ref + 12 * 3600:
        t -= 86400
    return t


def parse_log(text, t_ref):
    """A launcher log ("HH:MM:SS.mmm text" per line) as [(t, text)]; lines without a clock are joined
    to the one before."""
    out = []
    for line in text.splitlines():
        m = _LINE.match(line.rstrip("\r"))
        if m:
            out.append((log_time(m.groups()[:3], t_ref), m.group(4)))
        elif out and line.strip():
            out[-1] = (out[-1][0], out[-1][1] + " " + line.strip())
    return out


def find_logs_folder(names, recording_name, max_before_s=120):
    """The launcher's log folder (YYYYMMDD-HHMMSS) of a recording (YYYYMMDD-HHMMSS-xxxx): the latest one
    started at most max_before_s before it. None without one."""
    def stamp(name):
        try:
            return datetime.strptime(name[:15], "%Y%m%d-%H%M%S")
        except ValueError:
            return None
    started = stamp(recording_name)
    if started is None:
        return None
    best = None
    for name in names:
        t = stamp(name)
        if t is None or len(name) != 15 or t > started or (started - t).total_seconds() > max_before_s:
            continue
        if best is None or t > stamp(best):
            best = name
    return best


# ---- log parsers ------------------------------------------------------------------------------

_DISENGAGED = re.compile(r"^Disengaged: (\w+)(?: \((.*)\))? after ([\d.]+) s at (-?[\d.]+) km/h; last 2 s: (.*?)(?:; (\d+) samples|$)")
_ARMED = re.compile(r"^(?:Driving|Yard mode) armed;(?:.*?set (-?[\d.]+) km/h)?")
_KV = re.compile(r"(\w+)=(\S+)")


def _number(text):
    try:
        return float(text.split("(")[0])
    except ValueError:
        return text


def parse_drive_log(entries):
    """drive.log (drive_speed): armed (t, set km/h), yard_armed (the times of the armed lines that start the
    yard mode), disengaged (t, reason, detail, armed_s, kmh, last2s), status (t, {field: value}) from the
    once-a-second "speed=..." lines, and the other lines as events."""
    out = {"armed": [], "yard_armed": [], "disengaged": [], "status": [], "events": []}
    for t, body in entries:
        if body.startswith("speed="):
            out["status"].append((t, {k: _number(v) for k, v in _KV.findall(body)}))
            continue
        if "RTPS_TRANSPORT_SHM" in body:
            continue
        m = _ARMED.match(body)
        if m:
            out["armed"].append((t, float(m.group(1)) if m.group(1) else math.nan))
            if body.startswith("Yard mode armed;"):
                out["yard_armed"].append(t)
        m = _DISENGAGED.match(body)
        if m:
            out["disengaged"].append({"t": t, "reason": m.group(1), "detail": m.group(2) or "", "armed_s": float(m.group(3)),
                                      "kmh": float(m.group(4)), "last2s": m.group(5), "line": body})
        out["events"].append((t, body))
    return out


def unmatched_disengagements(entries, ends, tol_s=1.0):
    """disengage.jsonl "disengaged" entries (with "_t", epoch s) that no drive.log disengagement time in
    ends is within tol_s of, oldest first."""
    out = [e for e in entries if e.get("event", "disengaged") == "disengaged" and math.isfinite(e.get("_t", math.nan))
           and not any(abs(e["_t"] - t) < tol_s for t in ends)]
    return sorted(out, key=lambda e: e["_t"])


_LANE_FAR = re.compile(r"lane file is (-?[\d.]+) m from the truck")
_CAPTURE = re.compile(r"offset (-?[\d.]+) m, heading error (-?[\d.]+) rad")
_CAPTURE_WITHIN = re.compile(r"LCC takes it within ([\d.]+) m of its centre and ([\d.]+) rad")
LANE_FILE_CHANGES = (("took", re.compile(r"^Lane file: took path (\d+)")),
                     ("other_path", re.compile(r"^Lane file: .*belongs to another path")),
                     ("wide_turn", re.compile(r"^junction \S+: the lane was replaced during the wide turn")))


def lane_far_m(text):
    """drive_speed's "lane file is N m from the truck" (N, NaN without it)."""
    m = _LANE_FAR.search(text or "")
    return float(m.group(1)) if m else math.nan


def lcc_capture(text):
    """The truck against LCC's capture range in drive_speed's lines: "offset X m, heading error Y rad"
    ("LCC: searching for a lane (...)", "Autopilot: nobody steers (...)") and "LCC takes it within A m of
    its centre and B rad": dict offset_m, heading_rad, within_m, within_rad (NaN when missing) and
    outside: the names ("offset", "heading") over their limits."""
    out = {"offset_m": math.nan, "heading_rad": math.nan, "within_m": math.nan, "within_rad": math.nan}
    m = _CAPTURE.search(text or "")
    if m:
        out["offset_m"], out["heading_rad"] = float(m.group(1)), float(m.group(2))
    m = _CAPTURE_WITHIN.search(text or "")
    if m:
        out["within_m"], out["within_rad"] = float(m.group(1)), float(m.group(2))
    out["outside"] = [name for name, v, lim in (("offset", out["offset_m"], out["within_m"]),
                                                ("heading", out["heading_rad"], out["within_rad"]))
                      if math.isfinite(v) and math.isfinite(lim) and abs(v) > lim]
    return out


def lane_file_changes(events, t0, t1):
    """drive.log lines in [t0, t1] where the lane under drive_speed changed: (t, kind, text) with kind
    "took" (it took another path's file), "other_path" (the file belongs to another path) or
    "wide_turn" (the lane was replaced during a junction's wide turn)."""
    out = []
    for t, body in events:
        if t0 <= t <= t1:
            for kind, rx in LANE_FILE_CHANGES:
                if rx.search(body):
                    out.append((t, kind, body))
                    break
    return out


def no_steer_episodes(events):
    """The autopilot driving with nobody steering, from drive.log: from its first "Autopilot: nobody
    steers" line to the next line that ends it ("LCC: steering", "Disengaged:", "Autopilot off");
    dicts start, end (None when the log ends first), line (the first one), braking (the time of
    "braking to a stop", None without it)."""
    out, cur = [], None
    for t, body in events:
        if body.startswith("Autopilot: nobody steers"):
            if cur is None:
                cur = {"start": t, "end": None, "line": body, "braking": None}
            if "braking to a stop" in body and cur["braking"] is None:
                cur["braking"] = t
        elif cur is not None and (body.startswith("LCC: steering") or body.startswith("Disengaged:") or body.startswith("Autopilot off")):
            cur["end"] = t
            out.append(cur)
            cur = None
    if cur is not None:
        out.append(cur)
    return out


def bumper_frame(x, y, yaw, front_m, px, py):
    """(along, side) of point (px, py) from the front bumper's centre: along the truck's heading
    (positive ahead) and to its left (positive), m. (x, y, yaw) is the truck's pose, front_m the bumper
    ahead of it."""
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = px - x, py - y
    return dx * c + dy * s - front_m, -dx * s + dy * c


def barriers_ahead(x, y, yaw, front_m, items, ahead_m, behind_m, side_m, open_state=3, barrier_kind=2):
    """The barriers (kind barrier_kind) not open (state != open_state) in front of the bumper: along
    in [-behind_m, ahead_m] and |side| <= side_m. items: dicts with kind, state, x, y (more keys kept).
    Nearest first, each a copy with along and side added."""
    out = []
    for it in items:
        if int(it["kind"]) != barrier_kind or int(it["state"]) == open_state:
            continue
        along, side = bumper_frame(x, y, yaw, front_m, it["x"], it["y"])
        if -behind_m <= along <= ahead_m and abs(side) <= side_m:
            out.append(dict(it, along=along, side=side))
    return sorted(out, key=lambda it: abs(it["along"]))


def state_changes(times, states):
    """(t, before, after) wherever a state differs from the one sampled before it."""
    out = []
    for i in range(1, len(states)):
        if states[i] != states[i - 1]:
            out.append((times[i], states[i - 1], states[i]))
    return out


_PREFAB = re.compile(r"^prefab (\S+) ([0-9a-f]+) at \((-?[\d.]+), (-?[\d.]+)\): exits \[([^\]]*)\] (\w+) (\d+), lane rank (\d+)->(\d+)")
_PREFAB_PATH = re.compile(r", path (\d+)$")
_END = re.compile(r"^end (\w+) at node ([0-9a-f]+) after ([0-9a-f]+), SCS \((-?[\d.]+), (-?[\d.]+), (-?[\d.]+)\)")
_ROUTE = re.compile(r"^route: .*? game revision (\d+), (\d+) prefabs(?:, unavailable: (.*))?")
_NO_CURVES = re.compile(r"^prefab (\S+) ([0-9a-f]+): crossed without curves, ([\d.]+) m at lateral (-?[\d.]+) m, turn (-?[\d.]+) deg")
_ROUTE_AHEAD = re.compile(r"^prefab (\S+) ([0-9a-f]+): route ahead: (.*)")
_CLOSED = re.compile(r"^prefab (\S+) ([0-9a-f]+): (?:exit (\d+) closed to the player|the route's exit (\d+) is closed to the player)(.*)")
# The provider's site end (P1-14, Program.cs EndAt: "<why>: <kind>[ name][ city][ prefab X] at node N; the lane
# ends at its entry", just before its "end" line) and the route's end (P1-7: "<where>: the route ends; the lane
# ends X m from the route's end (x, y), Y m from its goal (x, y)"; before P1-11 "... X m from its goal (x, y)").
_SITE = re.compile(r"^(?P<why>.*): (?P<kind>[a-z_]+)(?P<rest>.*?) at node (?P<node>[0-9a-f]+); the lane ends at its entry$")
_ROUTE_ENDS = re.compile(r"^(.*?): the route ends; the lane ends ([\d.]+) m from (?:the route's end \([^)]*\), ([\d.]+) m from )?its goal")


def parse_exits(text):
    """"3:2:template28:90.0 2:1:template22:0.0" -> [(exit, lanes, look, turn_deg)]."""
    out = []
    for item in text.split():
        parts = item.split(":")
        if len(parts) >= 4:
            try:
                out.append((int(parts[0]), int(parts[1]), ":".join(parts[2:-1]), float(parts[-1])))
            except ValueError:
                pass
    return out


def parse_follow_log(entries):
    """follow.log (map provider --follow): status (t, JSON), prefab choices, lane ends, route reads,
    prefabs crossed without curves, route-ahead notes, exits closed to the player, the sites a lane ends at
    (kind, name and city, prefab, entry node), the route's ends (the lane's end to the goal), other lines."""
    out = {"status": [], "prefabs": [], "ends": [], "routes": [], "no_curves": [], "route_ahead": [], "closed": [],
           "sites": [], "route_ends": [], "other": []}
    for t, body in entries:
        if body.startswith("{"):
            try:
                out["status"].append((t, json.loads(body)))
            except ValueError:
                pass
            continue
        m = _PREFAB.match(body)
        if m:
            exits = parse_exits(m.group(5))
            out["prefabs"].append({"t": t, "model": m.group(1), "uid": m.group(2), "x": float(m.group(3)), "y": float(m.group(4)),
                                   "exits": exits, "rule": m.group(6), "exit": int(m.group(7)),
                                   "rank_in": int(m.group(8)), "rank_out": int(m.group(9)), "line": body})
            path = _PREFAB_PATH.search(body)
            if path:
                out["prefabs"][-1]["path"] = int(path.group(1))
            continue
        m = _END.match(body)
        if m:
            out["ends"].append({"t": t, "reason": m.group(1), "node": m.group(2), "after": m.group(3),
                                "x": float(m.group(4)), "y": -float(m.group(6)), "line": body})
            continue
        m = _ROUTE.match(body)
        if m:
            out["routes"].append({"t": t, "revision": int(m.group(1)), "prefabs": int(m.group(2)),
                                  "unavailable": m.group(3) or "", "line": body})
            continue
        m = _NO_CURVES.match(body)
        if m:
            out["no_curves"].append({"t": t, "model": m.group(1), "uid": m.group(2), "length_m": float(m.group(3)),
                                     "lateral_m": float(m.group(4)), "turn_deg": float(m.group(5)), "line": body})
            continue
        m = _ROUTE_AHEAD.match(body)
        if m:
            out["route_ahead"].append({"t": t, "model": m.group(1), "uid": m.group(2), "text": m.group(3), "line": body})
            continue
        m = _CLOSED.match(body)
        if m:
            out["closed"].append({"t": t, "uid": m.group(2), "line": body})
            continue
        m = _SITE.match(body)
        if m:
            words = m.group("rest").split()
            prefab = ""
            if "prefab" in words:
                i = words.index("prefab")
                prefab = words[i + 1] if i + 1 < len(words) else ""
                words = words[:i] + words[i + 2:]
            out["sites"].append({"t": t, "kind": m.group("kind"), "name": " ".join(words), "prefab": prefab,
                                 "node": m.group("node"), "why": m.group("why"), "line": body})
            continue
        m = _ROUTE_ENDS.match(body)
        if m:
            goal = m.group(3) if m.group(3) is not None else m.group(2)
            out["route_ends"].append({"t": t, "where": m.group(1), "goal_m": float(goal), "line": body})
            continue
        out["other"].append((t, body))
    return out


def site_at(sites, t, before_s=0.05):
    """The site line (parse_follow_log's "sites") the provider printed just before an "end" line at t (the
    same walk), else None."""
    near = [s for s in sites if -before_s <= t - s["t"] <= before_s]
    return near[-1] if near else None


def site_text(site):
    """A site as short Korean words: "회사 eolo_lines marseille", "페리 porto_vec"."""
    kinds = {"company": "회사", "gas_station": "주유소", "service_station": "정비소", "truck_dealer": "트럭 판매점",
             "parking": "주차장", "recruitment": "직업소개소", "weigh_station": "계량소", "garage": "차고",
             "ferry": "페리", "train": "열차", "yard": "부지"}
    if not site:
        return ""
    return (kinds.get(site["kind"], site["kind"]) + (" " + site["name"] if site["name"] else "")).strip()


def assign_walks(prefabs, statuses, truck_xy=None, cycle_gap_s=0.3, back_m=50.0, status_s=0.5):
    """Which provider walk each prefab line of follow.log came from. One cycle of the provider (lines less
    than cycle_gap_s apart) walks the followed lane first and then the lanes beside it; each walk logs its
    prefabs in order, moving away from the truck. A new walk starts when a line's entry point is back
    toward the truck by more than back_m (truck_xy(t) -> (x, y); without it only cycles split). The
    followed lane wrote a new revision in that cycle when a status line with updated true comes within
    status_s after the cycle's last line (the provider prints its status only then): its first walk is
    the main one (main True); the other walks, and every walk of a cycle without such a status, are lanes
    beside it or probes (main False). A line that names its walk's path (provider ", path N") is main when N
    is the path_id of that status line instead. Sets p["walk"], p["cycle"], p["main"] in place; returns prefabs."""
    upd = sorted(t for t, st in statuses if st.get("updated"))
    written_paths = {t: st.get("path_id") for t, st in statuses if st.get("updated")}
    walk = cycle = -1
    prev = None
    prev_d = math.nan
    cycle_lines = []
    for p in prefabs:
        if prev is None or p["t"] - prev["t"] > cycle_gap_s:
            cycle += 1
            walk += 1
            cycle_lines.append([])
            first_walk = walk
            prev_d = math.nan
        d = math.nan
        if truck_xy is not None:
            tx, ty = truck_xy(p["t"])
            if math.isfinite(tx):
                d = math.hypot(p["x"] - tx, p["y"] - ty)
        if prev is not None and p["t"] - prev["t"] <= cycle_gap_s and math.isfinite(d) and math.isfinite(prev_d) \
                and d < prev_d - back_m:
            walk += 1
        p["walk"], p["cycle"], p["first_walk"] = walk, cycle, first_walk
        cycle_lines[-1].append(p)
        prev, prev_d = p, d
    for lines in cycle_lines:
        last = lines[-1]["t"]
        i = int(np.searchsorted(upd, last - 1e-6)) if upd else 0
        wrote = bool(upd) and i < len(upd) and upd[i] - last <= status_s
        written = written_paths.get(upd[i]) if wrote else None
        for p in lines:
            p["main"] = wrote and (p["path"] == written if "path" in p else p["walk"] == p["first_walk"])
    return prefabs


def end_path(t, reason, statuses, status_s=0.5):
    """The followed lane's path id an "end <reason> at node ..." line at t belongs to: the status line
    within status_s after it that wrote a new revision with that end_reason (the followed lane's own
    end), else None (a lane beside it or a probe walk ended there)."""
    for ts, st in statuses:
        if 0 <= ts - t <= status_s and st.get("updated") and st.get("end_reason") == reason:
            return st.get("path_id")
    return None


def line_is_main(t, prefabs, statuses, gap_s=0.05, status_s=0.5):
    """Whether a "crossed without curves" line at t came from the followed lane's walk: the walk of the
    prefab line logged just before it in the same cycle, else (no such line) whether the provider wrote
    a new revision within status_s after it."""
    best = None
    for p in prefabs:
        if p["t"] <= t + 1e-6 and t - p["t"] <= gap_s:
            best = p
    if best is not None and "main" in best:
        return bool(best["main"])
    return any(st.get("updated") and 0 <= ts - t <= status_s for ts, st in statuses)


_STOP_IN_FORCE = re.compile(r"^Stop in force: (?:none \(was (\w+)\)|(\w+)(?: (\S+))? at s=(-?[\d.e+]+), (-?[\d.]+) m ahead "
                            r"at (-?[\d.]+) km/h, needs (-?[\d.]+) m/s\^2 \((.*)\))$")


def parse_stop_in_force(body):
    """The planner's "Stop in force: ..." line as a dict: kind (traffic_light, barrier, destination, yield, ...;
    "none" when the stop ended, with "was"), key ("<prefab>:<number>" or the prefab, "" without), s, ahead_m,
    kmh, needs_mps2, note (the words in parentheses: "red", "barrier state unknown"), unknown (the note says
    the state is unknown). None for other lines."""
    m = _STOP_IN_FORCE.match(body or "")
    if not m:
        return None
    if m.group(1):
        return {"kind": "none", "was": m.group(1), "key": "", "s": math.nan, "ahead_m": math.nan, "kmh": math.nan,
                "needs_mps2": math.nan, "note": "", "unknown": False}
    note = m.group(8)
    return {"kind": m.group(2), "was": "", "key": m.group(3) or "", "s": float(m.group(4)), "ahead_m": float(m.group(5)),
            "kmh": float(m.group(6)), "needs_mps2": float(m.group(7)), "note": note, "unknown": "state unknown" in note}


def stop_in_force_at(stops, t):
    """The planner's stop in force at t from parse_planner_log's "stops" ((t, dict) in time order): the last
    line at or before t, None when there is none or it ended ("none")."""
    last = None
    for ts, d in stops:
        if ts > t:
            break
        last = (ts, d)
    if last is None or last[1]["kind"] == "none":
        return None
    return last


_OBSTACLE = re.compile(r"^Obstacle on the lane: (-?[\d.]+) m ahead of the front bumper \(s=(-?[\d.]+)\), blocked for ([\d.]+) s "
                       r"within ([\d.]+) m; stop line (-?[\d.]+) m ahead at (-?[\d.]+) km/h, needs (\S+) m/s\^2"
                       r"(?:; (stopping|shown only) \((.*?)\))?(.*)$")
_OBSTACLE_ACTS = re.compile(r"^Obstacle stop acts now \((.*?)\)")


def parse_obstacle_line(body):
    """One of the planner's obstacle stop lines as (kind, dict): "start" ("Obstacle on the lane: ..."; obstacle_m,
    s, line_m, kmh, needs_mps2, acts, zone, shown_why), "acts" (zone), "ended" (why), "released", "release_ended"
    (why); None for other lines. A start line without "stopping"/"shown only" is the planner's before low-speed
    zones, which acted on every obstacle unless "[obstacle_stop off]"."""
    m = _OBSTACLE.match(body or "")
    if m:
        try:
            needs = float(m.group(7))
        except ValueError:
            needs = math.nan
        how, why, rest = m.group(8), m.group(9) or "", m.group(10) or ""
        off = "[obstacle_stop off]" in rest
        acts = how == "stopping" or (how is None and not off)
        return "start", {"obstacle_m": float(m.group(1)), "s": float(m.group(2)), "line_m": float(m.group(5)),
                         "kmh": float(m.group(6)), "needs_mps2": needs, "acts": acts and not off,
                         "zone": why if how == "stopping" else "",
                         "shown_why": why if how == "shown only" else ("obstacle_stop off" if off else "")}
    m = _OBSTACLE_ACTS.match(body or "")
    if m:
        return "acts", {"zone": m.group(1)}
    if body.startswith("Obstacle stop ended: "):
        return "ended", {"why": body[len("Obstacle stop ended: "):]}
    if body.startswith("Obstacle released by the driver's throttle"):
        return "released", {}
    if body.startswith("Obstacle release ended: "):
        return "release_ended", {"why": body[len("Obstacle release ended: "):]}
    return None


def obstacle_episodes(lines, t_end):
    """The planner's obstacle stops from its parsed lines ([(t, kind, dict)] in time order): dicts start, end (the
    "ended" line, or t_end), ended (why, "" when still on at t_end), the start line's numbers, acts_at (when it
    acted: the start, a later "acts now", or None), zone, released [t] (the driver's throttle)."""
    out = []
    cur = None
    for t, kind, d in lines:
        if kind == "start":
            if cur is not None:
                out.append(cur)
            cur = dict(d, start=t, end=t_end, ended="", acts_at=t if d["acts"] else None, released=[])
        elif cur is None:
            continue
        elif kind == "acts":
            if cur["acts_at"] is None:
                cur["acts_at"], cur["zone"] = t, d["zone"]
        elif kind == "released":
            cur["released"].append(t)
        elif kind == "ended":
            cur["end"], cur["ended"] = t, d["why"]
            out.append(cur)
            cur = None
    if cur is not None:
        out.append(cur)
    return out


def parse_planner_log(entries):
    """planner.log: decisions (t, text), stops in force (t, parse_stop_in_force dict), obstacle stop lines (t,
    kind, dict: parse_obstacle_line), policy failures (t, text), the start line, other lines."""
    out = {"decisions": [], "stops": [], "obstacles": [], "policy_errors": [], "start": "", "other": []}
    for t, body in entries:
        if "RTPS_TRANSPORT_SHM" in body:
            continue
        if body.startswith("Obstacle "):
            o = parse_obstacle_line(body)
            if o:
                out["obstacles"].append((t, o[0], dict(o[1], line=body)))
                continue
        if body.startswith("Decision: "):
            out["decisions"].append((t, body[len("Decision: "):]))
        elif body.startswith("Stop in force: "):
            d = parse_stop_in_force(body)
            if d:
                d["line"] = body
                out["stops"].append((t, d))
            out["other"].append((t, body))
        elif body.startswith("Policy unavailable"):
            out["policy_errors"].append((t, body))
        elif body.startswith("Planner ("):
            out["start"] = body
            out["other"].append((t, body))
        else:
            out["other"].append((t, body))
    return out


def parse_jsonl(text):
    out = []
    for line in text.splitlines():
        line = line.strip()
        if line:
            try:
                out.append(json.loads(line))
            except ValueError:
                pass
    return out


def parse_relay_log(entries):
    """relay.log: its periodic JSON status lines (t, dict) and the other lines."""
    out = {"status": [], "other": []}
    for t, body in entries:
        if "RTPS_TRANSPORT_SHM" in body:
            continue
        if body.startswith("{"):
            try:
                out["status"].append((t, json.loads(body)))
                continue
            except ValueError:
                pass
        out["other"].append((t, body))
    return out


def replay_arrays(rows, fsm_states=()):
    """A planner replay's outputs.jsonl rows (apps/replay: one dict per published message with "topic" and
    "t_ns") as the recording's planner groups (behavior, stop, turn_signal, activate), keyed like
    bag_reader's arrays. fsm_states: the state machine's names by index (the replay writes the index)."""
    groups = {"behavior": {}, "stop": {}, "turn_signal": {}, "activate": {}}

    def add(g, **kv):
        for k, v in kv.items():
            groups[g].setdefault(k, []).append(v)
    for r in rows:
        t = r.get("t_ns", 0) / 1e9
        topic = r.get("topic", "")
        if topic.endswith("/behavior"):
            i = int(r.get("fsm_active", 0))
            add("behavior", t=t, decision=r.get("decision", ""), fsm_active=float(i),
                fsm_state=fsm_states[i] if 0 <= i < len(fsm_states) else "", fsm_note=r.get("fsm_note", ""),
                shadow=bool(r.get("shadow", False)))
        elif topic.endswith("/stop"):
            s = r.get("s")
            add("stop", t=t, path_id=float(r.get("path_id", 0)), s=math.nan if s is None else float(s),
                reason=float(r.get("reason", 0)), prefab_uid=int(r.get("prefab_uid", 0)), number=float(r.get("number", 0)))
        elif topic.endswith("/turn_signal"):
            add("turn_signal", t=t, data=float(r.get("data", 0)))
        elif topic.endswith("/activate"):
            add("activate", t=t, data=float(r.get("data", 0)))
    out = {}
    for g, cols in groups.items():
        for k, v in cols.items():
            if k in ("decision", "fsm_state", "fsm_note"):
                out[f"{g}/{k}"] = np.asarray(v, dtype=str)
            elif k == "shadow":
                out[f"{g}/{k}"] = np.asarray(v, dtype=bool)
            elif k == "prefab_uid":
                out[f"{g}/{k}"] = np.asarray(v, dtype=np.uint64)
            else:
                out[f"{g}/{k}"] = np.asarray(v, dtype=float)
    return out


def plain_errors(entries):
    """Lines of a log that are not the DDS shared-memory notices every process prints at start."""
    return [(t, b) for t, b in entries if "RTPS_TRANSPORT_SHM" not in b]


# ---- decision words ---------------------------------------------------------------------------

def decision_parts(text):
    """The planner's decision split at "; " into its parts: main (the tree's words), light, barrier,
    toll, destination, stop_sign, junction, junction_blinker, limit, policy, other; each without its
    "[shown only]" (shown_only lists those)."""
    parts = {"main": "", "light": "", "barrier": "", "toll": "", "destination": "", "stop_sign": "", "junction": "",
             "junction_blinker": "", "limit": "", "policy": "", "other": [], "shown_only": []}
    for i, piece in enumerate((text or "").split("; ")):
        shown = piece.endswith(" [shown only]")
        if shown:
            piece = piece[:-len(" [shown only]")]
        key = None
        if piece.startswith("traffic light: "):
            key, piece = "light", piece[len("traffic light: "):]
        elif piece.startswith("barrier: stop") or piece.startswith("barrier: go"):
            key, piece = "barrier", piece[len("barrier: "):]
        elif piece.startswith("barrier: "):
            key, piece = "toll", piece[len("barrier: "):]
        elif piece.startswith("destination") or piece.startswith("arrived at the destination"):
            key = "destination"
        elif piece.startswith("stop sign: "):
            key, piece = "stop_sign", piece[len("stop sign: "):]
        elif piece.startswith("junction: "):
            key, piece = "junction", piece[len("junction: "):]
        elif piece.startswith("turn signal ") and piece.endswith(" for the junction"):
            key, piece = "junction_blinker", piece[len("turn signal "):-len(" for the junction")]
        elif re.match(r"^limit \d+ in \d+ m$", piece):
            key = "limit"
        elif piece.startswith("policy "):
            key = "policy"
        elif i == 0:
            key = "main"
        if key is None:
            parts["other"].append(piece)
            continue
        parts[key] = piece
        if shown:
            parts["shown_only"].append(key)
    return parts


def state_word(part):
    """"stop (red)" -> "stop"; "go (clear)" -> "go"; "" -> ""."""
    return part.split(" (")[0].strip() if part else ""


def main_kind(main):
    """The tree's words as a kind: standby, keep, lane_change, propose, held, emergency, other or ""."""
    if not main:
        return ""
    if main.startswith("standby"):
        return "standby"
    if main == "keep lane":
        return "keep"
    if main.startswith("lane change "):
        return "lane_change"
    if main.startswith("overtake possible") or main.startswith("keep right possible"):
        return "propose"
    if " lane change held: " in main:
        return "held"
    if main.startswith("emergency"):
        return "emergency"
    return "other"


# ---- junction waits, yard sessions, lane paths ---------------------------------------------------------

_TURN_LINE = re.compile(r"^turn ([0-9a-f]+): (.*)$")
_VEHICLE = re.compile(r"vehicle (\d+)")
_MEETS = re.compile(r"vehicle \d+ \(([^,;]+),")
_CREEP_OF = re.compile(r"creep (\d+) of (\d+)")
_CONFLICT = re.compile(r"^Speed set by conflict (-?[\d.]+) km/h")


def junction_wait(events, t0, t1):
    """drive_speed's own yield at a junction (its "turn <prefab>: wait at s ..." lines) in [t0, t1] of drive.log
    events: dict prefabs (in order), vehicles (the ids it waited for, in order), waits (wait lines), no_gap
    (the "no gap within 30 s" ones), creeps (the "creeping to s" lines), creep_of (the last "creep N of M" as
    (N, M)), conflict_kmh (the "Speed set by conflict N km/h" speeds), went (the line it went on with, "" when
    none), lines (the wait, creep and go lines). None when drive.log has no wait line there."""
    out = {"prefabs": [], "vehicles": [], "meets": [], "waits": 0, "no_gap": 0, "creeps": 0, "creep_of": None, "conflict_kmh": [],
           "went": "", "lines": []}
    for t, body in events:
        if not t0 <= t <= t1:
            continue
        m = _CONFLICT.match(body)
        if m:
            out["conflict_kmh"].append(float(m.group(1)))
            continue
        m = _TURN_LINE.match(body)
        if not m:
            continue
        uid, text = m.groups()
        waiting = text.startswith("wait at s ") or text.startswith("waiting for vehicle")
        creep = "creeping to s" in text or _CREEP_OF.search(text) is not None
        going = "it yields, going" in text or ("gone, leaving" in text)
        if not (waiting or creep or going or "at the creep's end" in text):
            continue
        if uid not in out["prefabs"]:
            out["prefabs"].append(uid)
        for v in _VEHICLE.findall(text):
            if v not in out["vehicles"]:
                out["vehicles"].append(v)
        for where in _MEETS.findall(text):
            if where not in out["meets"]:
                out["meets"].append(where)
        if text.startswith("wait at s "):
            out["waits"] += 1
            if "no gap within" in text:
                out["no_gap"] += 1
        if "creeping to s" in text:
            out["creeps"] += 1
        m2 = _CREEP_OF.search(text)
        if m2:
            out["creep_of"] = (int(m2.group(1)), int(m2.group(2)))
        if going:
            out["went"] = text
        out["lines"].append((t, body))
    return out if out["waits"] or out["creeps"] else None


_EMERGENCY = re.compile(r"^Speed set by emergency \((\w+)\)")


def emergency_cause(events, t, before_s=1.0, after_s=1.0, context_s=2.0):
    """drive.log's "Speed set by emergency (<what>)" within before_s/after_s of t: dict what (stop_line, ...),
    t (its time), line, before and after: the drive.log lines within context_s before it and after it. None
    without one."""
    for te, body in events:
        if t - before_s <= te <= t + after_s:
            m = _EMERGENCY.match(body)
            if m:
                return {"what": m.group(1), "t": te, "line": body,
                        "before": [(tb, b) for tb, b in events if te - context_s <= tb <= te and b != body],
                        "after": [(tb, b) for tb, b in events if te < tb <= te + context_s]}
    return None


_YARD_TASK = re.compile(r"^Yard mode armed;.*?; (\w+)\.")
_YARD_PLAN = re.compile(r"^Yard: plan (\d+) \((\w+)\) ready in \d+ ms: (.*?), ([\d.]+) m, (\d+) change\(s\) of direction")
_YARD_ENDED = re.compile(r"^Yard mode ended: (.*)$")
_YARD_CHECK = re.compile(r"^Yard: attach pressed .*?; (.*)$")


def yard_log(events, t0, t1):
    """The yard mode's drive.log lines in [t0, t1]: dict task (park, couple, ...; the armed line), plans (dicts
    id, kind, label, length_m, cusps, in order), check (the attach line's words on where the trailer or the
    fifth wheel stood), ended (the "Yard mode ended: ..." words), reverse_presses (the maneuver's "pressing
    gearreverse" lines), lines (the state changes and the ends)."""
    out = {"task": "", "plans": [], "check": "", "ended": "", "reverse_presses": 0, "lines": []}
    for t, body in events:
        if not t0 - 0.05 <= t <= t1 + 0.05:
            continue
        m = _YARD_TASK.match(body)
        if m:
            out["task"] = m.group(1)
            continue
        m = _YARD_PLAN.match(body)
        if m:
            out["plans"].append({"id": int(m.group(1)), "kind": m.group(2), "label": m.group(3), "length_m": float(m.group(4)),
                                 "cusps": int(m.group(5))})
        m = _YARD_CHECK.match(body)
        if m:
            out["check"] = m.group(1)
        ended = _YARD_ENDED.match(body)
        if ended:
            out["ended"] = ended.group(1)
        if body.startswith("Maneuver: gear") and "pressing gearreverse" in body:
            out["reverse_presses"] += 1
        if ended or body.startswith(("Yard park: ", "Yard couple: ", "Yard exit: ", "Maneuver done", "Maneuver cancelled")):
            out["lines"].append((t, body))
    return out


def yard_status_row(d):
    """One /ets2/planning/yard_status JSON as flat values: state, task, reason, target (its label), spot, yard
    (company and city), parking distance and yaw to the spot, in_spot, the maneuver's phase, reason and end
    errors (lateral, longitudinal m, yaw rad), its changes of direction, the parking marker's colour and the
    job's delivered_spot. Missing values are NaN or ""."""
    def num(v):
        return float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else (1.0 if v is True else (0.0 if v is False else math.nan))

    def text(v):
        return "" if v is None else str(v)
    target = d.get("target") or {}
    yard = d.get("yard") or {}
    parking = d.get("parking") or {}
    ex = d.get("exec") or {}
    runtime = d.get("runtime") or {}
    return {"state": text(d.get("state")), "task": text(d.get("task")), "reason": text(d.get("reason")),
            "target": text(target.get("label")), "spot": num(target.get("spot")),
            "yard": " ".join(x for x in (text(yard.get("company")), text(yard.get("city"))) if x),
            "park_dist_m": num(parking.get("distance_m")), "park_yaw_deg": num(parking.get("yaw_deg")),
            "in_spot": num(parking.get("in_spot")), "phase": text(ex.get("phase")), "exec_reason": text(ex.get("reason")),
            "end_lat_m": num(ex.get("end_lat_m")), "end_long_m": num(ex.get("end_long_m")), "end_yaw_rad": num(ex.get("end_yaw_rad")),
            "cusps": num(ex.get("cusps")), "marker": text(runtime.get("parking_marker")),
            "delivered_spot": num(runtime.get("delivered_spot"))}


def provider_paths(statuses, t):
    """The path ids the map provider had written by t (follow.log status lines, (t, dict) in time order): the
    followed lane's and those beside it of its last status line (a set), and that status (None before the
    first)."""
    last = None
    for ts, st in statuses:
        if ts > t:
            break
        last = st
    if last is None:
        return set(), None
    return {int(v) for v in (last.get("path_id"), last.get("left_path_id"), last.get("right_path_id")) if v is not None}, last


_DRIVE_PATH = re.compile(r"path (\d+) revision (\d+)")


def drive_path_revisions(events, t0, t1):
    """The (path, revision) pairs drive.log names in [t0, t1] ("lane end in 133 m (path 78 revision 17, ...)",
    "Lane file: took path 179 revision 74", the disengaged line's "lane path 78 revision 17"), in order, each once."""
    out = []
    for t, body in events:
        if t0 <= t <= t1:
            for p, r in _DRIVE_PATH.findall(body):
                pair = (int(p), int(r))
                if pair not in out:
                    out.append(pair)
    return out


# ---- runs and samples ---------------------------------------------------------------------------

def runs(mask, t, min_s=0.0, join_s=0.0):
    """Index ranges (first, last) of consecutive True samples of mask over times t, joined when the gap
    between two runs is at most join_s, kept when they last at least min_s (t[last] - t[first])."""
    mask = np.asarray(mask, dtype=bool)
    t = np.asarray(t, dtype=float)
    if not len(mask):
        return []
    edges = np.diff(np.concatenate([[0], mask.astype(np.int8), [0]]))
    starts, ends = np.where(edges == 1)[0], np.where(edges == -1)[0] - 1
    out = []
    for a, b in zip(starts, ends):
        if out and t[a] - t[out[-1][1]] <= join_s:
            out[-1] = (out[-1][0], b)
        else:
            out.append((a, b))
    return [(a, b) for a, b in out if t[b] - t[a] >= min_s]


def value_runs(values, t, gap_s=0.5):
    """Runs of one value in samples (values, t sorted): dicts start, end, value, first, last. A falsy value
    starts no run; a gap over gap_s ends one."""
    out = []
    cur = None
    for i, (ti, v) in enumerate(zip(t, values)):
        if cur is not None and (v != cur["value"] or ti - cur["end"] > gap_s):
            out.append(cur)
            cur = None
        if v and cur is None:
            cur = {"start": ti, "end": ti, "value": v, "first": i, "last": i}
        elif cur is not None:
            cur["end"], cur["last"] = ti, i
    if cur is not None:
        out.append(cur)
    return out


def flapping(eps, short_s=2.0, again_s=3.0):
    """Runs that look like flip-flopping: on shorter than short_s while the same value comes back within
    again_s, or the same value again within again_s of the previous one's end. (run, why) pairs."""
    out = []
    last_end = {}
    for i, e in enumerate(eps):
        why = []
        previous = last_end.get(e["value"])
        nxt = next((f for f in eps[i + 1:] if f["value"] == e["value"]), None)
        if e["end"] - e["start"] < short_s and nxt is not None and nxt["start"] - e["end"] < again_s:
            why.append(f"{e['end'] - e['start']:.1f} s만 켜졌다가 {nxt['start'] - e['end']:.1f} s 뒤 다시 켜짐")
        elif previous is not None and e["start"] - previous < again_s:
            why.append(f"꺼진 지 {e['start'] - previous:.1f} s 만에 다시 켜짐")
        if why:
            out.append((e, ", ".join(why)))
        last_end[e["value"]] = e["end"]
    return out


def last_at(times, values, t, stale_s=math.inf, default=math.nan):
    """The latest value at or before t, default when none or older than stale_s."""
    if not len(times):
        return default
    i = int(np.searchsorted(times, t, side="right")) - 1
    if i < 0 or t - times[i] > stale_s:
        return default
    return values[i]


def last_at_many(times, values, query, stale_s=math.inf, default=math.nan):
    """last_at for an array of query times (values numeric)."""
    query = np.asarray(query, dtype=float)
    if not len(times):
        return np.full(len(query), default, dtype=float)
    i = np.searchsorted(times, query, side="right") - 1
    ok = i >= 0
    ic = np.clip(i, 0, len(times) - 1)
    out = np.asarray(values, dtype=float)[ic].copy()
    out[~ok | (query - np.asarray(times)[ic] > stale_s)] = default
    return out


def motion_accel(sim_s, speed, h=0.1):
    """Acceleration along the motion (d|v|/dt, m/s^2; negative = slowing down whichever way the truck
    moves) from the speed over the game's simulation time (no log-time jitter), centred over +-h s.
    NaN where the speed or the time is not finite."""
    sim_s = np.asarray(sim_s, dtype=float)
    v = np.abs(np.asarray(speed, dtype=float))
    out = np.full(len(v), math.nan)
    ok = np.isfinite(v) & np.isfinite(sim_s)
    idx = np.where(ok)[0]
    if len(idx) < 3:
        return out
    ts, vs = sim_s[idx], v[idx]
    keep = np.concatenate([[True], np.diff(ts) > 0])
    idx, ts, vs = idx[keep], ts[keep], vs[keep]
    lo = np.clip(ts - h, ts[0], ts[-1])
    hi = np.clip(ts + h, ts[0], ts[-1])
    span = hi - lo
    a = np.where(span > 1e-6, (np.interp(hi, ts, vs) - np.interp(lo, ts, vs)) / np.maximum(span, 1e-6), math.nan)
    out[idx] = a
    return out


def path_length(x, y, jump_m=50.0):
    """Cumulative distance along points, steps over jump_m (a teleport) left out."""
    x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    if len(x) < 2:
        return np.zeros(len(x))
    step = np.hypot(np.diff(x), np.diff(y))
    step[~np.isfinite(step) | (step > jump_m)] = 0.0
    return np.concatenate([[0.0], np.cumsum(step)])


def angle_diff(a, b):
    """a - b wrapped to [-pi, pi)."""
    return (np.asarray(a) - np.asarray(b) + math.pi) % (2 * math.pi) - math.pi


# ---- geometry ---------------------------------------------------------------------------------

def box_corners(x, y, yaw, length, width):
    """Corners (N x 4 x 2) of boxes centred at (x, y) along yaw; scalars or arrays."""
    x, y, yaw, length, width = (np.atleast_1d(np.asarray(v, dtype=float)) for v in (x, y, yaw, length, width))
    c, s = np.cos(yaw), np.sin(yaw)
    hl, hw = length / 2, width / 2
    lx = np.stack([hl, hl, -hl, -hl], axis=-1)
    ly = np.stack([hw, -hw, -hw, hw], axis=-1)
    cx = x[..., None] + lx * c[..., None] - ly * s[..., None]
    cy = y[..., None] + lx * s[..., None] + ly * c[..., None]
    return np.stack([cx, cy], axis=-1)


def _seg_point_dist(p, a, b):
    """Distances from points p (..., 2) to segments a-b (..., 2), broadcasting."""
    d = b - a
    l2 = np.maximum((d * d).sum(-1), 1e-12)
    u = np.clip(((p - a) * d).sum(-1) / l2, 0.0, 1.0)
    diff = p - (a + u[..., None] * d)
    return np.sqrt((diff * diff).sum(-1))


def box_gap(one, others):
    """Smallest distance between the box `one` (4 x 2 corners) and each of `others` (N x 4 x 2): 0 when
    they overlap. Convex rectangles: separating axes for the overlap, corner-to-edge distances else."""
    others = np.asarray(others, dtype=float).reshape(-1, 4, 2)
    one = np.asarray(one, dtype=float).reshape(4, 2)
    n = len(others)
    if not n:
        return np.zeros(0)
    # Overlap: no separating axis among the four edge normals.
    axes = []
    for poly in (np.broadcast_to(one, others.shape), others):
        e = poly[:, [1, 2], :] - poly[:, [0, 1], :]
        axes.append(np.stack([-e[..., 1], e[..., 0]], axis=-1))
    axes = np.concatenate(axes, axis=1)  # N x 4 x 2
    pa = np.einsum("nkd,md->nkm", axes, one)
    pb = np.einsum("nkd,nmd->nkm", axes, others)
    separated = (pa.max(-1) < pb.min(-1)) | (pb.max(-1) < pa.min(-1))
    overlap = ~separated.any(-1)
    a1 = np.broadcast_to(one, others.shape)
    a2 = np.roll(a1, -1, axis=1)
    b1, b2 = others, np.roll(others, -1, axis=1)
    d1 = _seg_point_dist(a1[:, :, None, :], b1[:, None, :, :], b2[:, None, :, :]).min(axis=(1, 2))
    d2 = _seg_point_dist(b1[:, :, None, :], a1[:, None, :, :], a2[:, None, :, :]).min(axis=(1, 2))
    gap = np.minimum(d1, d2)
    gap[overlap] = 0.0
    return gap


# control/rig_model.hpp RigModel's defaults (the bodies the HUD, the occupancy node and the planners use), m.
RIG_FRONT_M, RIG_REAR_M, RIG_HALF_WIDTH_M = 4.658, 2.0, 1.25
RIG_FIFTH_WHEEL_BEHIND_M = 0.513
RIG_TRAILER_FRONT_M, RIG_TRAILER_REAR_M, RIG_TRAILER_HALF_WIDTH_M = 6.654 - 5.066, 5.066 + 7.045, 1.275


def truck_boxes(x, y, yaw, front_m=RIG_FRONT_M, trailer_yaw=None):
    """The truck's outline and its trailer's as hud_node.cpp draws them (perception::rig_boxes): the
    tractor from RIG_REAR_M behind the pose (base_link) to front_m ahead; the trailer from the kingpin
    RIG_FIFTH_WHEEL_BEHIND_M behind the pose, along trailer_yaw, RIG_TRAILER_FRONT_M ahead of it and
    RIG_TRAILER_REAR_M behind. Returns [(name, 4 x 2 corners)]."""
    c, s = math.cos(yaw), math.sin(yaw)
    mid = (front_m - RIG_REAR_M) / 2
    out = [("tractor", box_corners(x + mid * c, y + mid * s, yaw, front_m + RIG_REAR_M, 2 * RIG_HALF_WIDTH_M)[0])]
    if trailer_yaw is not None and math.isfinite(trailer_yaw):
        kx, ky = x - RIG_FIFTH_WHEEL_BEHIND_M * c, y - RIG_FIFTH_WHEEL_BEHIND_M * s
        tmid = (RIG_TRAILER_FRONT_M - RIG_TRAILER_REAR_M) / 2
        out.append(("trailer", box_corners(kx + tmid * math.cos(trailer_yaw), ky + tmid * math.sin(trailer_yaw), trailer_yaw,
                                           RIG_TRAILER_FRONT_M + RIG_TRAILER_REAR_M, 2 * RIG_TRAILER_HALF_WIDTH_M)[0]))
    return out


class Polyline:
    """A polyline (N x 2) with its arc length; projections of points onto it."""

    def __init__(self, points):
        self.p = np.asarray(points, dtype=float).reshape(-1, 2)
        steps = np.hypot(*np.diff(self.p, axis=0).T) if len(self.p) > 1 else np.zeros(0)
        self.s = np.concatenate([[0.0], np.cumsum(steps)])

    @property
    def length(self):
        return float(self.s[-1]) if len(self.s) else 0.0

    def project(self, x, y):
        """(s, signed lateral (left positive), inside the ends) of the nearest point."""
        if len(self.p) < 2:
            return math.nan, math.nan, False
        a, b = self.p[:-1], self.p[1:]
        d = b - a
        l2 = np.maximum((d * d).sum(1), 1e-12)
        u = ((x - a[:, 0]) * d[:, 0] + (y - a[:, 1]) * d[:, 1]) / l2
        uc = np.clip(u, 0, 1)
        px, py = a[:, 0] + uc * d[:, 0], a[:, 1] + uc * d[:, 1]
        dist2 = (x - px) ** 2 + (y - py) ** 2
        i = int(np.argmin(dist2))
        cross = d[i, 0] * (y - a[i, 1]) - d[i, 1] * (x - a[i, 0])
        lateral = math.copysign(math.sqrt(dist2[i]), cross) if cross else 0.0
        inside = not ((i == 0 and u[i] < 0) or (i == len(u) - 1 and u[i] > 1))
        return float(self.s[i] + uc[i] * math.sqrt(l2[i])), lateral, inside

    def heading_at(self, s):
        if len(self.p) < 2:
            return math.nan
        i = min(max(int(np.searchsorted(self.s, s, side="right")) - 1, 0), len(self.p) - 2)
        dx, dy = self.p[i + 1] - self.p[i]
        return math.atan2(dy, dx)

    def point_at(self, s):
        if len(self.p) < 2:
            return math.nan, math.nan
        s = min(max(s, 0.0), self.s[-1])
        return float(np.interp(s, self.s, self.p[:, 0])), float(np.interp(s, self.s, self.p[:, 1]))


def heading_change(x, y, yaw, dist, start_m, length_m):
    """Change of yaw (deg, left positive) over the stretch of a trajectory from distance start_m to
    start_m + length_m (dist: cumulative distance of the samples); NaN when it does not reach."""
    dist = np.asarray(dist, dtype=float)
    if not len(dist) or dist[-1] < start_m + length_m * 0.6:
        return math.nan
    i0 = int(np.searchsorted(dist, start_m))
    i1 = min(int(np.searchsorted(dist, start_m + length_m)), len(dist) - 1)
    if i1 <= i0:
        return math.nan
    yw = np.unwrap(np.asarray(yaw, dtype=float)[i0:i1 + 1])
    return math.degrees(yw[-1] - yw[0])


def revisits(t, x, y, yaw, min_apart_m=150.0, min_apart_s=30.0, near_m=8.0, heading_deg=45.0, jump_m=50.0):
    """Where a trajectory passes again a place it passed before, the same way: for each sample, the
    earlier samples at least min_apart_m of travel and min_apart_s back, within near_m and heading_deg.
    Returns [(i, j)] (the sample and the earliest such earlier one)."""
    t, x, y, yaw = (np.asarray(v, dtype=float) for v in (t, x, y, yaw))
    dist = path_length(x, y, jump_m)
    out = []
    for i in range(len(t)):
        back = (dist[i] - dist >= min_apart_m) & (t[i] - t >= min_apart_s)
        if not back.any():
            continue
        near = back & (np.hypot(x - x[i], y - y[i]) < near_m) & (np.abs(angle_diff(yaw, yaw[i])) < math.radians(heading_deg))
        j = np.where(near)[0]
        if len(j):
            out.append((i, int(j[0])))
    return out


def needed_decel(speed, distance, margin=2.0):
    """v^2 / (2 (d - margin)) as the planner's stop rules (front bumper to the line, stop_margin_m 2 m):
    0 standing, infinite when the line is within the margin while moving."""
    v = max(0.0, speed)
    d = distance - margin
    if v < 0.1:
        return 0.0
    return v * v / (2 * d) if d > 0 else math.inf


def turn_side_ok(side, heading_change_deg, straight_deg=15.0):
    """Whether a turn signal side (-1 left, 1 right) fits a heading change (deg, left positive):
    True same side beyond straight_deg, False the other side beyond it, None in between."""
    if heading_change_deg is None or not math.isfinite(heading_change_deg) or abs(heading_change_deg) < straight_deg:
        return None
    return (heading_change_deg > 0) == (side < 0)


# ---- what the recording adds: game damage, the planner's debug, the occupancy grid, the game route ----------

# perception/occupancy.hpp's cell value on /ets2/perception/occupancy for an obstacle no GT vehicle explains.
GRID_UNEXPLAINED = 100


def grid_cells(grid, value):
    """World (x, y) of the centres of a nav_msgs/OccupancyGrid's cells holding value (its origin may be rotated:
    the occupancy node's grid is ego-aligned)."""
    info = grid.info
    w, res = int(info.width), float(info.resolution)
    data = np.asarray(grid.data, dtype=np.int16)
    idx = np.where(data == value)[0]
    if not len(idx) or w <= 0:
        return [], []
    q = info.origin.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    lx, ly = (idx % w + 0.5) * res, (idx // w + 0.5) * res
    c, s = math.cos(yaw), math.sin(yaw)
    x = info.origin.position.x + c * lx - s * ly
    y = info.origin.position.y + s * lx + c * ly
    return x.tolist(), y.tolist()


def _num(v, default=math.nan):
    if isinstance(v, bool) or v is None:
        return default
    if isinstance(v, (int, float)):
        return float(v)
    if v == "clear":
        return math.inf
    return default


def planner_debug_row(d):
    """The fields the audit keeps of one /ets2/planning/debug JSON (planning/planner_debug.cpp): the LiDAR's
    blocked distance (inf "clear", NaN without LiDAR), the obstacle stop (on, its first tick, acting, the zone or
    why shown only, its nearest and farthest first point s, front bumper to it, the tick it ended and why,
    released by the driver's throttle, the driver's throttle), the stop in force, the followed lane's path id
    and revision, the reference point's s."""
    ob = d.get("obstacle") or {}
    st = ob.get("stop") or {}
    lane = d.get("lane") or {}
    s_pair = st.get("s") or [None, None]
    return {"blocked_m": _num(d.get("blocked_m")),
            "ob_stop": bool(st), "ob_started": bool(st) and _num(st.get("for_s"), 1.0) < 0.05,
            "ob_acts": bool(st.get("acts", False)), "ob_zone": str(st.get("zone") or ""),
            "ob_shown_why": str(st.get("shown_why") or ""), "ob_s0": _num(s_pair[0]), "ob_s1": _num(s_pair[1]),
            "ob_obstacle_m": _num(st.get("obstacle_m")), "ob_ended": str(ob.get("ended") or ""),
            "ob_released": bool(ob.get("released")), "ob_driver_throttle": bool(ob.get("driver_throttle", False)),
            "stop_in_force": str(d.get("stop_in_force") or ""), "path_id": _num(lane.get("path_id")),
            "lane_revision": _num(lane.get("revision")), "path_s": _num(d.get("path_s"))}


def route_file_row(d):
    """One /ets2/map/route message (record/map_files.hpp: {exists, file, mtime, side, size, version, content}, or a
    bare route file in the provider's --game-route format) as (row, polyline [(x, y)]); None without a route
    file. row: revision, unavailable ("" when the route is there), goal and start (x, y), points."""
    if isinstance(d, dict) and "content" in d:
        d = d["content"]
        if isinstance(d, str):
            try:
                d = json.loads(d)
            except ValueError:
                return None
    if not isinstance(d, dict) or "revision" not in d:
        return None
    line = [(float(p[0]), float(p[1])) for p in (d.get("polyline") or []) if isinstance(p, (list, tuple)) and len(p) >= 2]
    goal = d.get("goal") or [math.nan, math.nan]
    start = d.get("start") or [math.nan, math.nan]
    unavailable = str(d.get("unavailable") or "")
    if not unavailable and len(line) < 2:
        unavailable = "no polyline"
    return ({"revision": float(d.get("revision", -1)), "unavailable": unavailable, "goal_x": float(goal[0]),
             "goal_y": float(goal[1]), "start_x": float(start[0]), "start_y": float(start[1]), "points": float(len(line))},
            line)


def lane_file_row(text):
    """One /ets2/map/lane_file/main message (record/map_files.hpp wrapper around the provider's follow-lane.json)
    as a row: lost_m, the provider's distance from the nearest mapped lane while it reports the truck outside it
    ("lane_lost" while it keeps its last lane, "no_lane" when it has none), NaN when the file has a lane and no
    such report; no_lane. None when the message has no file."""
    try:
        d = json.loads(text)
    except ValueError:
        return None
    if isinstance(d, dict) and "content" in d:
        if not d.get("exists", True):
            return None
        d = d["content"]
        if isinstance(d, str):
            try:
                d = json.loads(d)
            except ValueError:
                return None
    if not isinstance(d, dict):
        return None
    lost = d.get("lane_lost") or d.get("no_lane") or {}
    dist = lost.get("distance_m") if isinstance(lost, dict) else None
    return {"lost_m": float(dist) if isinstance(dist, (int, float)) else math.nan, "no_lane": "no_lane" in d}


_OFF_LANE = re.compile(r"outside the nearest mapped lane \(distance (-?[\d.]+) ?m\)")


def follow_off_lane(status):
    """The same distance from follow.log's status lines (t, JSON): (t, metres) for every line, NaN when the line
    has no "outside the nearest mapped lane" error."""
    out = []
    for t, st in status:
        m = _OFF_LANE.search(str(st.get("error") or ""))
        out.append((t, float(m.group(1)) if m else math.nan))
    return out


WHO = ("off", "driver", "rules", "neural")


def neural_switches(events):
    """drive.log's hand-overs to and from the network: [(t, True)] at "Neural policy drives:", [(t, False)] at
    "Neural policy does not drive", "Neural policy handed back" and at every session start or end line ("... armed;", "Disengaged:")."""
    out = []
    for t, body in events:
        body = recorded_names.drive_line(body)
        if body.startswith("Neural policy drives:"):
            out.append((t, True))
        elif (body.startswith("Neural policy does not drive") or body.startswith("Neural policy handed back") or body.startswith("Disengaged:")
              or _ARMED.match(body)):
            out.append((t, False))
    return out


def who_drove(times, armed, paused, switches):
    """Per time, an index into WHO: off while the game is paused, driver while the assistance is not armed,
    neural while armed and the last line said the network drives, rules otherwise. armed and paused are sampled at
    times (bool arrays); switches from neural_switches."""
    times = np.asarray(times, dtype=float)
    code = np.where(np.asarray(armed, dtype=bool), 2, 1)
    if switches:
        st = np.array([t for t, _ in switches], dtype=float)
        on = np.array([v for _, v in switches], dtype=bool)
        k = np.searchsorted(st, times, side="right") - 1
        neural = (k >= 0) & on[np.clip(k, 0, None)]
        code = np.where((code == 2) & neural, 3, code)
    return np.where(np.asarray(paused, dtype=bool), 0, code)


def damage_steps(t, values, min_step=5e-6):
    """Where a damage counter went up between two samples by more than min_step: [(t, increase)]. The SDK's wear
    of the cabin, the chassis, the engine, the transmission, a trailer's body and chassis and the cargo damage
    grow only from hits; the wheels' wear grows with distance and is not one of them."""
    t = np.asarray(t, dtype=float)
    v = np.asarray(values, dtype=float)
    keep = np.isfinite(v)
    t, v = t[keep], v[keep]
    if len(v) < 2:
        return []
    d = np.diff(v)
    return [(float(t[i + 1]), float(d[i])) for i in np.where(d > min_step)[0]]


def group_times(items, gap_s=1.5):
    """Items [(t, ...)] in groups whose neighbours are at most gap_s apart, in time order."""
    out = []
    for it in sorted(items, key=lambda x: x[0]):
        if out and it[0] - out[-1][-1][0] <= gap_s:
            out[-1].append(it)
        else:
            out.append([it])
    return out


def box_clearance(px, py, boxes):
    """(distance, name) from (px, py) to the nearest of the boxes ([(name, 4 x 2 corners)] as truck_boxes gives;
    0 inside one), (inf, None) without boxes."""
    best = (math.inf, None)
    for name, b in boxes:
        b = np.asarray(b, dtype=float)
        o = b[0]
        u, v = b[1] - o, b[3] - o
        lu, lv = float(np.hypot(*u)), float(np.hypot(*v))
        if lu <= 0 or lv <= 0:
            continue
        a = ((px - o[0]) * u[0] + (py - o[1]) * u[1]) / lu
        c = ((px - o[0]) * v[0] + (py - o[1]) * v[1]) / lv
        d = math.hypot(max(-a, 0.0, a - lu), max(-c, 0.0, c - lv))
        if d < best[0]:
            best = (d, name)
    return best


def polyline_distance(line, x, y):
    """Distance (m) from (x, y) to a polyline [(x, y)] (NaN with fewer than 2 points)."""
    if len(line) < 2 or not math.isfinite(x):
        return math.nan
    _, lat, inside = Polyline(line).project(x, y)
    if inside:
        return abs(lat)
    p = np.asarray(line, dtype=float)
    return float(np.min(np.hypot(p[:, 0] - x, p[:, 1] - y)))


def _inside_ring(p, ring):
    """Whether points p (N x 2) lie inside the ring (M x 2, even-odd)."""
    p = np.asarray(p, dtype=float).reshape(-1, 2)
    r = np.asarray(ring, dtype=float).reshape(-1, 2)
    a, b = r, np.roll(r, -1, axis=0)
    px, py = p[:, 0:1], p[:, 1:2]
    crosses = ((a[:, 1] > py) != (b[:, 1] > py))
    with np.errstate(divide="ignore", invalid="ignore"):
        xs = a[:, 0] + (py - a[:, 1]) * (b[:, 0] - a[:, 0]) / (b[:, 1] - a[:, 1])
    return (np.sum(crosses & (px < xs), axis=1) % 2) == 1


def in_footprint(p, outer, holes=()):
    """Whether points p (N x 2) lie inside the outer ring and in none of the holes."""
    inside = _inside_ring(p, outer)
    for h in holes:
        inside &= ~_inside_ring(p, h)
    return inside


def _closest_on_segments(p, a, b):
    """For each point of p (N x 2): the distance to the nearest of the segments a-b (M x 2) and that point."""
    d = b - a
    l2 = np.maximum((d * d).sum(-1), 1e-12)
    u = np.clip(((p[:, None, :] - a[None]) * d[None]).sum(-1) / l2[None], 0.0, 1.0)
    q = a[None] + u[..., None] * d[None]
    dist = np.hypot(*(p[:, None, :] - q).transpose(2, 0, 1))
    k = np.argmin(dist, axis=1)
    i = np.arange(len(p))
    return dist[i, k], q[i, k]


def footprint_gap(box, outer, holes=()):
    """Smallest distance (m) between a box (4 x 2 corners) and a footprint (outer ring, hole rings; ROS plane),
    with the nearest point on the box and on the footprint. 0 when they overlap (a box corner inside the
    footprint, a footprint vertex inside the box, or crossing edges); the points are then a shared point. Where
    parallel edges are nearest along a stretch, the points are the middle of the tied nearest points."""
    box = np.asarray(box, dtype=float).reshape(4, 2)
    rings = [np.asarray(outer, dtype=float).reshape(-1, 2)] + [np.asarray(h, dtype=float).reshape(-1, 2) for h in holes]
    corners_in = in_footprint(box, rings[0], rings[1:])
    if corners_in.any():
        c = box[int(np.argmax(corners_in))]
        return 0.0, c, c
    verts = np.concatenate(rings)
    in_box = _inside_ring(verts, box)
    if in_box.any():
        v = verts[int(np.argmax(in_box))]
        return 0.0, v, v
    ba, bb = box, np.roll(box, -1, axis=0)
    ra = np.concatenate(rings)
    rb = np.concatenate([np.roll(r, -1, axis=0) for r in rings])
    r, s = bb - ba, rb - ra
    den = r[:, None, 0] * s[None, :, 1] - r[:, None, 1] * s[None, :, 0]
    qp = ra[None] - ba[:, None]
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (qp[..., 0] * s[None, :, 1] - qp[..., 1] * s[None, :, 0]) / den
        u = (qp[..., 0] * r[:, None, 1] - qp[..., 1] * r[:, None, 0]) / den
    cross = (np.abs(den) > 1e-12) & (t >= 0) & (t <= 1) & (u >= 0) & (u <= 1)
    if cross.any():
        i, _ = np.argwhere(cross)[0]
        p = ba[i] + t[tuple(np.argwhere(cross)[0])] * r[i]
        return 0.0, p, p
    d1, q1 = _closest_on_segments(box, ra, rb)
    d2, q2 = _closest_on_segments(verts, ba, bb)
    d = np.concatenate([d1, d2])
    on_box, on_fp = np.concatenate([box, q2]), np.concatenate([q1, verts])
    tie = d <= d.min() + 0.02
    return float(d.min()), on_box[tie].mean(axis=0), on_fp[tie].mean(axis=0)


def box_place(box, p, corner_m=0.75):
    """Where on a box (4 x 2 corners as box_corners gives: front left, front right, rear right, rear left) the
    point p lies: (place, metres behind the front). place is front_left/front_right/rear_left/rear_right (within
    corner_m of a corner along the length and within 0.5 m of the side), front, rear, left or right."""
    box = np.asarray(box, dtype=float).reshape(4, 2)
    centre = box.mean(axis=0)
    fwd = (box[0] + box[1]) / 2 - (box[2] + box[3]) / 2
    length = float(np.hypot(*fwd))
    fwd = fwd / max(length, 1e-9)
    left = np.array([-fwd[1], fwd[0]])
    width = float(np.hypot(*(box[0] - box[1])))
    d = np.asarray(p, dtype=float) - centre
    u, v = float(d @ fwd), float(d @ left)
    behind = length / 2 - u
    end = "front" if u > 0 else "rear"
    side = "left" if v > 0 else "right"
    if abs(u) >= length / 2 - corner_m and abs(v) >= width / 2 - 0.5:
        return f"{end}_{side}", behind
    if abs(u) >= length / 2 - 0.1:
        return end, behind
    return side, behind
