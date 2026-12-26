"""The timeline, summary and fidelity of a planner replay (replay.py's output folder), with the recording's
own data (the truck's pose and speed, the driver's turn signal, the GT traffic and traffic lights, the lane
drive_speed used, the planner's outputs at the time).

    pixi run python apps/replay/report.py apps/replay/out/drive1-rules [--twin apps/replay/out/drive1-rules-2]

Writes into the run folder:
- timeline.csv: one row per planner tick (10 Hz), the columns in README.md;
- neural.csv: one row per returned plan in the replay interval, if the network was running;
- summary.md: each stop, yield, turn signal, lane change wish and toll press (when, where, why, what the
  truck did), the fidelity numbers, the suspicious decisions, and with --twin the repeat comparison;
- report.json: the same numbers for scripts.
"""
import argparse
import bisect
import csv
import gzip
import json
import math
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import replay_lib as rl  # noqa: E402
sys.path.append(str(Path(__file__).resolve().parents[2] / "tools"))
import recorded_names  # noqa: E402

STOPPED_MPS = 0.5          # "stood": below this speed
DECEL_LIMIT = 2.5          # the planner's own limit for a new stop (signal_stop.hpp, junction_flow.hpp)
SIGNAL_STATES = {0: "off", 1: "amber to red", 2: "red", 4: "red-amber", 8: "green", 32: "asleep"}
MAX_LIST = 60


def clock(t_ns, digits=1):
    return rl.clock_text(t_ns, digits)


# ---- inputs ------------------------------------------------------------------------------------

class Series:
    """(t_ns, value) pairs sorted by time."""

    def __init__(self):
        self.t, self.v = [], []

    def add(self, t, v):
        self.t.append(t)
        self.v.append(v)

    def finish(self):
        self.t = np.asarray(self.t, dtype=np.int64)
        return self

    def index(self, t):
        return int(np.searchsorted(self.t, t, side="right")) - 1

    def at(self, t, stale_s=math.inf, default=None):
        i = self.index(t)
        if i < 0 or (t - self.t[i]) / 1e9 > stale_s:
            return default
        return self.v[i]

    def pairs(self):
        return list(zip(self.t.tolist(), self.v))


class Bag:
    """What the report needs from the recording."""

    def __init__(self, bag, traffic_dt=0.2, semaphores_dt=0.5):
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
        topics = {"/ets2/ground_truth/ego/pose": None, "/ets2/vehicle/state": "ets2_msgs/msg/VehicleState",
                  "/ets2/vehicle/powertrain": "ets2_msgs/msg/PowertrainState", "/ets2/drive/assist": "ets2_msgs/msg/AssistState",
                  "/ets2/planning/stop": "ets2_msgs/msg/StopPoint", "/ets2/planning/behavior": "ets2_msgs/msg/BehaviorStatus",
                  "/ets2/planning/turn_signal": "std_msgs/msg/Int8", "/ets2/drive/lane": "nav_msgs/msg/Path",
                  "/ets2/ground_truth/traffic": "ets2_msgs/msg/TrafficState", "/ets2/ground_truth/semaphores": "ets2_msgs/msg/SemaphoreState"}
        types = {topic: get_message(kind) for topic, kind in topics.items() if kind}
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
        reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
        pose_t, pose = [], []
        self.speed, self.powertrain, self.assist = Series(), Series(), Series()
        self.rec_stop, self.rec_behavior, self.rec_turn, self.drive_lane = Series(), Series(), Series(), Series()
        self.traffic, self.semaphores = Series(), Series()
        last_traffic = last_semaphores = -10**18
        traffic_upgrade = None
        while reader.has_next():
            topic, data, t = reader.read_next()
            if topic == "/ets2/ground_truth/ego/pose":
                pose_t.append(t)
                pose.append(rl.pose_from_cdr(data))
                continue
            if topic == "/ets2/ground_truth/traffic" and t - last_traffic < traffic_dt * 1e9:
                continue
            if topic == "/ets2/ground_truth/semaphores" and t - last_semaphores < semaphores_dt * 1e9:
                continue
            if topic == rl.TRAFFIC:   # a recording before ets2_msgs 0.8.0 (replay_lib.with_empty_intent)
                if traffic_upgrade is None:
                    traffic_upgrade = rl.traffic_needs_intent(data, lambda d: deserialize_message(d, types[rl.TRAFFIC]))
                if traffic_upgrade:
                    data = rl.with_empty_intent(data)
            m = deserialize_message(data, types[topic])
            if topic == "/ets2/vehicle/state":
                self.speed.add(t, m.speed_mps)
            elif topic == "/ets2/vehicle/powertrain":
                self.powertrain.add(t, (-1 if m.turn_signal_left and not m.turn_signal_right else 1 if m.turn_signal_right and not m.turn_signal_left else 0,
                                        m.speed_limit_mps))
            elif topic == "/ets2/drive/assist":
                self.assist.add(t, {"acc": m.acc_active, "lcc": int(m.lcc_state), "source": int(m.lane_source), "front": m.truck_front_m,
                                    "path_id": int(m.lane_path_id), "change": int(m.lane_change_active)})
            elif topic == "/ets2/planning/stop":
                self.rec_stop.add(t, {"reason": int(m.reason), "s": None if m.s != m.s else m.s, "path_id": int(m.path_id),
                                      "prefab_uid": int(m.prefab_uid), "number": int(m.number)})
            elif topic == "/ets2/planning/behavior":
                self.rec_behavior.add(t, m.decision)
            elif topic == "/ets2/planning/turn_signal":
                self.rec_turn.add(t, int(m.data))
            elif topic == "/ets2/drive/lane":
                self.drive_lane.add(t, np.asarray([[p.pose.position.x, p.pose.position.y] for p in m.poses], dtype=float).reshape(-1, 2))
            elif topic == "/ets2/ground_truth/traffic":
                last_traffic = t
                n = len(m.id)
                if not m.available or len(m.x) != n:
                    self.traffic.add(t, [])
                    continue
                kinds = list(m.kind) if len(m.kind) == n else [""] * n
                self.traffic.add(t, [{"id": int(m.id[i]), "x": m.x[i], "y": m.y[i], "yaw": m.yaw[i], "speed": m.speed_mps[i],
                                      "length": m.length_m[i], "kind": kinds[i]} for i in range(n)])
            elif topic == "/ets2/ground_truth/semaphores":
                last_semaphores = t
                n = len(m.prefab_uid)
                self.semaphores.add(t, {(int(m.prefab_uid[i]), int(m.number[i])): int(m.state[i]) for i in range(n)}
                                    if m.available and len(m.number) == n and len(m.state) == n else {})
        self.pose_t = np.asarray(pose_t, dtype=np.int64)
        p = np.asarray(pose, dtype=float).reshape(-1, 4)
        self.x, self.y, self.z, self.yaw = p[:, 0], p[:, 1], p[:, 2], p[:, 3]
        for s in (self.speed, self.powertrain, self.assist, self.rec_stop, self.rec_behavior, self.rec_turn, self.drive_lane,
                  self.traffic, self.semaphores):
            s.finish()
        self.speed_v = np.asarray(self.speed.v, dtype=float)

    def pose_at(self, t):
        i = max(0, int(np.searchsorted(self.pose_t, t, side="right")) - 1)
        return self.x[i], self.y[i], self.yaw[i]

    def speed_at(self, t):
        if not len(self.speed.t):
            return math.nan
        return float(np.interp(t, self.speed.t, self.speed_v))

    def front_at(self, t):
        """The front bumper ahead of the GT pose, m: drive_speed's estimate while it publishes, else the
        planner's 6 m (as the planner's gap_front_m)."""
        a = self.assist.at(t, 0.5)
        return a["front"] if a and a["front"] > 0 else 6.0

    def assist_text(self, t):
        a = self.assist.at(t, 0.5)
        if not a:
            return "off"
        return "acc+lcc" if a["acc"] and a["lcc"] == 1 else "acc" if a["acc"] else "lcc" if a["lcc"] == 1 else "armed"


class Lanes:
    """The provider's lane files as the replay copied them (lanes/index.jsonl)."""

    def __init__(self, run_dir):
        self.dir = Path(run_dir) / "lanes"
        self.entries = [json.loads(line) for line in (self.dir / "index.jsonl").read_text(encoding="utf-8").splitlines() if line]
        self.times = [e["t_ns"] for e in self.entries]
        self.cache = {}

    def load(self, name):
        if name not in self.cache:
            try:
                self.cache[name] = rl.Lane(json.loads((self.dir / name).read_text(encoding="utf-8")))
            except (OSError, ValueError):
                self.cache[name] = None
        return self.cache[name]

    def files_at(self, t):
        i = bisect.bisect_right(self.times, t) - 1
        if i < 0:
            return {}
        e = self.entries[i]
        return {side: self.load(e[side]) for side in ("main", "left", "right") if e.get(side)}

    def by_path(self, t, path_id):
        """The latest copy at or before t of the lane file with that path id (main or beside)."""
        i = bisect.bisect_right(self.times, t) - 1
        while i >= 0:
            e = self.entries[i]
            for side, key in (("main", "path_id"), ("left", "left_path_id"), ("right", "right_path_id")):
                if e.get(key) == path_id and e.get(side):
                    lane = self.load(e[side])
                    if lane is not None and lane.path_id == path_id:
                        return lane
            i -= 1
        return None


def load_outputs(run_dir):
    out = {topic: Series() for topic in rl.OUTPUT_TOPICS}
    with open(Path(run_dir) / "outputs.jsonl", encoding="utf-8") as f:
        for line in f:
            m = json.loads(line)
            out[m["topic"]].add(m["t_ns"], m)
    return {topic: s.finish() for topic, s in out.items()}


# ---- the timeline --------------------------------------------------------------------------------

def stop_key(stop):
    if not stop or not stop.get("reason") or stop.get("s") is None:
        return None
    return (int(stop["reason"]), int(stop.get("prefab_uid", 0)), int(stop.get("number", 0)))


def key_text(key):
    if not key:
        return ""
    reason, uid, number = key
    return f"{rl.STOP_REASONS[reason]}" + (f" {uid:x}/{number}" if uid else "")


def truck_s(lanes, t, path_id, x, y):
    lane = lanes.by_path(t, path_id) if path_id else None
    if lane is None:
        return None, math.nan
    s, _, _ = lane.project(x, y)
    return lane, s


def build_rows(run, bag, lanes, outputs):
    play_from, play_to = run["play_from_ns"], run["play_to_ns"]
    fsm_names = run.get("tree", {}).get("fsm_state", [])
    stops, turns, activate = outputs["/ets2/planning/stop"], outputs["/ets2/planning/turn_signal"], outputs["/ets2/planning/activate"]
    rows = []
    first_seen = {}
    previous_key = None
    for t, m in outputs["/ets2/planning/behavior"].pairs():
        if t < play_from or t > play_to + 0.2e9:
            continue
        x, y, yaw = bag.pose_at(t)
        v = bag.speed_at(t)
        parts = rl.decision_parts(m["decision"])
        kind, side, reason, note = rl.main_kind(parts["main"])
        junction_state, junction_reason = rl.state_and_reason(parts["junction"])
        stop = stops.at(t, 0.3)
        key = stop_key(stop)
        if key and key[0] == 4 and not junction_state:
            junction_state, junction_reason = "yield", "junction_wait"
        row = {"t": round((t - run["bag_start_ns"]) / 1e9, 2), "clock": clock(t), "t_ns": t, "x": round(x, 2), "y": round(y, 2),
               "yaw_deg": round(math.degrees(yaw), 1), "speed_kmh": round(v * 3.6, 1), "assist": bag.assist_text(t),
               "driver_blinker": (bag.powertrain.at(t, 0.5) or (0, 0))[0],
               "main": parts["main"], "main_kind": kind, "lane_change_side": side if kind in ("lane_change", "propose_overtake", "propose_keep_right") else 0,
               "lane_change_reason": reason if kind == "lane_change" else "", "lane_change_note": note,
               "light": parts["light"], "barrier": parts["barrier"], "toll": parts["toll"], "destination": parts["destination"],
               "stop_sign": parts["stop_sign"], "yield_state": junction_state, "yield_reason": junction_reason,
               "junction_blinker": parts["junction_blinker"], "limit_ahead": parts["limit"], "shown_only": " ".join(parts["shown_only"]),
               "stop_reason": key[0] if key else 0, "stop_reason_name": rl.STOP_REASONS[key[0]] if key else "",
               "stop_key": key_text(key), "stop_path_id": stop["path_id"] if key else "", "stop_s": round(stop["s"], 2) if key else "",
               "stop_distance_m": "", "stop_decel_mps2": "", "stop_first_t": "", "stop_first_decel_mps2": "",
               "turn_signal_cmd": turns.at(t, 0.3, {"data": 0})["data"], "activate_count": activate.at(t, 0.3, {"data": ""})["data"],
               "fsm_state": fsm_names[m["fsm_active"]] if 0 <= m["fsm_active"] < len(fsm_names) else m["fsm_active"], "fsm_note": m["fsm_note"],
               "decision": m["decision"], "_key": key, "_stop": stop}
        if key:
            lane, s_truck = truck_s(lanes, t, stop["path_id"], x, y)
            if lane is not None:
                distance = stop["s"] - (s_truck + bag.front_at(t))
                decel = rl.needed_decel(v, distance)
                row["stop_distance_m"] = round(distance, 1)
                row["stop_decel_mps2"] = round(decel, 2) if math.isfinite(decel) else "inf"
            if key != previous_key:
                first_seen[key] = (row["t"], row["stop_decel_mps2"], row["stop_distance_m"])
            row["stop_first_t"], row["stop_first_decel_mps2"] = first_seen[key][0], first_seen[key][1]
        previous_key = key
        rows.append(row)
    return rows


CSV_COLUMNS = ["t", "clock", "x", "y", "yaw_deg", "speed_kmh", "assist", "driver_blinker", "stop_reason", "stop_reason_name", "stop_key",
               "stop_path_id", "stop_s", "stop_distance_m", "stop_decel_mps2", "stop_first_t", "stop_first_decel_mps2", "yield_state",
               "yield_reason", "stop_sign", "light", "barrier", "toll", "destination", "turn_signal_cmd", "junction_blinker", "main_kind",
               "lane_change_side", "lane_change_reason", "lane_change_note", "fsm_state", "fsm_note", "activate_count", "limit_ahead",
               "shown_only", "decision"]


def write_csv(path, rows):
    with open(path, "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=CSV_COLUMNS, extrasaction="ignore", lineterminator="\n")
        w.writeheader()
        for row in rows:
            w.writerow(row)


def neural_timeline(run_dir, run):
    """Associate the network's decisions by their solver time, independently of the ROS timer.
    Use the scene's age at receipt to exclude plans made while the nodes drain at EOF."""
    log = recorded_names.result(run_dir, "neural.jsonl")
    if not log.is_file():
        return None
    plans = {}
    with log.open(encoding="utf-8") as f:
        for a in map(json.loads, f):
            if a.get("kind") != "answer" or not a.get("controls") or a.get("t_ns") is None:
                continue
            t = a["t_ns"] - round(a.get("arrive_age_ms", a["latency_ms"]) * 1e6 * run["rate"])
            if run["play_from_ns"] <= t < run["play_to_ns"]:
                plans[a["t"]] = dict(t_ns=t, clock=clock(t, 3), branch=a["branch"], latency_ms=a["latency_ms"],
                                     accel_mps2=a["controls"]["accel"][0], held=None, near_blocked=None,
                                     stop_reason=None, stop_m=None, y2_m=None, x8_m=None)
    if not plans:
        return {"answers": 0}

    def compressed(path):
        if path.exists():
            try:
                with gzip.open(path, "rt", encoding="utf-8") as f:
                    yield from map(json.loads, f)
            except EOFError:
                print(f"report: {path.name} ended early, using complete records only", file=sys.stderr)

    for path in recorded_names.decision_logs(run_dir):
        for d in compressed(path):
            if d["t"] in plans:
                row = plans[d["t"]]
                if "held" in d:
                    # Only the old MPPI planner reported these diagnostics.
                    row.update(held=int(d["held"]), near_blocked=int(bool(d.get("near_blocked"))))
                if "choice" in d:
                    row.update(architecture=d.get("architecture"), choice=d["choice"], lever=d.get("lever"))
                if option := d.get("lane_option"):
                    # A masked decision or an ongoing signal is not a fresh
                    # preference for KEEP. Report only evaluated alternatives.
                    choices = option.get("effects") or option.get("preferences")
                    names = ("keep", "left", "right")
                    row.update(tree_side=option["tree_side"], lane_option_ms=option["ms"],
                               lane_candidates=" ".join(names[int(i)] for i in choices or ()),
                               lane_suggestion=names[option["action"]] if choices else None)
    for d in compressed(run_dir / "scenes.jsonl.gz"):
        scene = d["scene"]
        if scene["t"] in plans:
            t, x, y, *_ = np.asarray(d["answer"]["traj"]).T
            stop = scene["stop"]
            plans[scene["t"]].update(stop_reason=stop["reason"], stop_m=stop["distance_m"],
                                     y2_m=float(np.interp(2, t, y)) if t[-1] >= 2 else None,
                                     x8_m=float(np.interp(8, t, x)) if t[-1] >= 8 else None)
    rows = list(plans.values())
    with (run_dir / "neural.csv").open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for row in rows for k in row)), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    diagnostics = [r for r in rows if r["held"] is not None]
    latency = [r["latency_ms"] for r in rows]
    result = dict(answers=len(rows), diagnostics=len(diagnostics), held=sum(r["held"] for r in diagnostics),
                  near_blocked=sum(r["near_blocked"] for r in diagnostics), first_ms=latency[0],
                  p99_ms=round(float(np.percentile(latency, 99)), 1), min_accel_mps2=min(r["accel_mps2"] for r in rows))
    options = [r for r in rows if "lane_option_ms" in r]
    if options:
        evaluated = [r["lane_suggestion"] for r in options if r["lane_suggestion"]]
        result["lane_options"] = dict(ticks=len(options), evaluated=len(evaluated),
                                      left=evaluated.count("left"), right=evaluated.count("right"))
    return result


# ---- what the truck did ----------------------------------------------------------------------------

def passage(bag, t0, t_limit, line_x, line_y, line_heading, front_m):
    """The truck's front bumper reaching a line (a point with the path's heading there) after t0: (time of
    reaching it or None, its speed then, the lowest speed from t0 to then, the distance to the line at that
    lowest speed)."""
    i0 = max(0, int(np.searchsorted(bag.pose_t, t0)))
    i1 = int(np.searchsorted(bag.pose_t, t_limit))
    if i1 <= i0:
        return None, math.nan, math.nan, math.nan
    ux, uy = math.cos(line_heading), math.sin(line_heading)
    fx = bag.x[i0:i1] + front_m * np.cos(bag.yaw[i0:i1])
    fy = bag.y[i0:i1] + front_m * np.sin(bag.yaw[i0:i1])
    along = (line_x - fx) * ux + (line_y - fy) * uy
    lateral = np.abs(-(line_x - fx) * uy + (line_y - fy) * ux)
    hit = np.nonzero((along <= 0) & (lateral < 15))[0]
    end = int(hit[0]) if len(hit) else len(along) - 1
    speeds = np.interp(bag.pose_t[i0:i0 + end + 1], bag.speed.t, bag.speed_v) if len(bag.speed.t) else np.full(end + 1, math.nan)
    j = int(np.nanargmin(speeds)) if len(speeds) else 0
    if not len(hit):
        return None, math.nan, float(speeds[j]), float(along[j])
    return int(bag.pose_t[i0 + end]), float(speeds[-1]), float(speeds[j]), float(along[j])


def did_text(crossed, pass_v, min_v, min_along):
    if crossed is None:
        if min_v < STOPPED_MPS:
            return f"섰음(선 {min_v * 3.6:.0f} km/h, {min_along:.0f} m 앞), 기록 안에 선을 지나지 않음"
        return f"선을 지나지 않음(다른 길로 가거나 기록 끝, 최저 {min_v * 3.6:.0f} km/h)"
    if min_v < STOPPED_MPS:
        return f"섰음({min_along:.0f} m 앞) 뒤 {pass_v * 3.6:.0f} km/h로 지남"
    return f"서지 않고 {pass_v * 3.6:.0f} km/h로 지남(최저 {min_v * 3.6:.0f} km/h)"


def heading_change(bag, t_from, t_to):
    """The truck's heading change (degrees, left positive) from t_from to t_to, unwrapped along the way."""
    i0 = max(0, int(np.searchsorted(bag.pose_t, t_from)))
    i1 = min(len(bag.pose_t) - 1, int(np.searchsorted(bag.pose_t, t_to)))
    if i1 <= i0:
        return 0.0
    return math.degrees(float(np.sum(np.angle(np.exp(1j * np.diff(bag.yaw[i0:i1 + 1]))))))


def junction_events(lane):
    return [e for e in (lane.events if lane else []) if e.get("type") == "junction"]


def conflicts_of(lane, prefab):
    return [e for e in (lane.events if lane else []) if e.get("type") == "conflict" and e.get("prefab") == prefab]


def junction_ahead(lane, front_s, prefab=None, range_m=150):
    """The junction event the truck is coming to: of that prefab when given, else the first whose stop
    position (the planner's: stop_line_s, else before the first conflict point, else s;
    replay_lib.junction_stop_s) is ahead of the front bumper within range_m and that has conflicts."""
    best = None
    for j in junction_events(lane):
        stop_s = rl.junction_stop_s(j, lane.events, lane)
        if prefab is not None:
            if j.get("prefab") == prefab and (best is None or abs(stop_s - front_s) < abs(best[0] - front_s)):
                best = (stop_s, j)
            continue
        if stop_s < front_s - 2 or stop_s > front_s + range_m or not conflicts_of(lane, j.get("prefab")):
            continue
        if best is None or stop_s < best[0]:
            best = (stop_s, j)
    return best[1] if best else None


def flow_check(bag, lane, junction, t):
    """Vehicles on the conflicting flows of a junction (those of priority not below ours) at t, nearest
    first per flow: (text, any vehicle within 80 m of a conflict point)."""
    traffic = bag.traffic.at(t, 1.0, [])
    vehicles = [v for v in traffic if not v["kind"].startswith("parked")]
    seen, near = [], False
    for c in conflicts_of(lane, junction.get("prefab")):
        if not (junction["s"] - 5 <= c["s"] <= junction["s_end"] + 5):
            continue
        for f in c.get("others", []):
            if f.get("priority", 0) < c.get("own_priority", 0):
                continue
            found = rl.flow_vehicles(f.get("approach", []), vehicles)
            if found:
                vid, dist, speed, _ = found[0]
                eta = dist / speed if speed > 0.5 else math.inf
                seen.append(f"{c['kind']} 우선 {f.get('priority')}: 차 {vid} 충돌 지점까지 {dist:.0f} m, {speed * 3.6:.0f} km/h"
                            + (f"(도착 {eta:.1f} s)" if math.isfinite(eta) else "(서 있음)"))
                near = near or bool(dist <= 80)
            else:
                seen.append(f"{c['kind']} 우선 {f.get('priority')}: 접근선 위에 차 없음")
    return "; ".join(seen) if seen else "살필 흐름 없음", near


# ---- decision lists ------------------------------------------------------------------------------

def stop_list(rows, bag, lanes, run):
    out = []
    samples = [(r["t_ns"] / 1e9, r["_key"]) for r in rows]
    for e in rl.episodes(samples, gap_s=0.5):
        first = rows[e["first"]]
        last = rows[e["last"]]
        key = e["value"]
        stop = first["_stop"]
        lane = lanes.by_path(first["t_ns"], stop["path_id"])
        line = lane.at(stop["s"]) if lane is not None else (math.nan, math.nan, math.nan)
        front = bag.front_at(first["t_ns"])
        limit = last["t_ns"] + int(60e9)
        crossed, pass_v, min_v, min_along = passage(bag, first["t_ns"], limit, *line, front) if lane is not None else (None, math.nan, math.nan, math.nan)
        why = {1: first["light"], 2: first["barrier"], 3: first["destination"], 4: first["yield_reason"], 5: first["stop_sign"]}.get(key[0], "")
        # A junction's stop (yield, stop sign): how far before its first conflict point the truck stops,
        # and the signs the lane file gives it.
        conflict_gap, signs = None, ""
        if key[0] in (4, 5) and lane is not None:
            prefab = f"{key[1]:x}"
            points = [c["s"] for c in conflicts_of(lane, prefab) if c["s"] >= stop["s"] - 1]
            if points:
                conflict_gap = round(min(points) - stop["s"], 1)
            j = junction_ahead(lane, stop["s"], prefab)
            if j:
                signs = ", ".join(n for n, on in (("정지 표지판", j.get("stop_sign")), ("양보 표지판", j.get("give_way_sign"))) if on)
                # Where the planner put it (the stop point's s): at the prefab entry (before P1-8) or
                # before the first conflict point.
                if j.get("stop_line_s") is not None:
                    line_text = "있음"
                else:
                    line_text = "없음(prefab 입구에서 정지)" if abs(stop["s"] - j["s"]) < 0.5 else "없음(첫 충돌 지점 앞에서 정지)"
                signs += f"; 정지선 {line_text}, turn {j.get('turn_deg')}°"
        game_state = ""
        if key[0] in (1, 2):
            states = [s.get((key[1], key[2])) for s in bag.semaphores.v[max(0, bag.semaphores.index(first["t_ns"])):bag.semaphores.index(last["t_ns"]) + 1]]
            seen = [s for s in states if s is not None]
            game_state = "게임 목록에 없음" if not seen else "게임 상태 " + " → ".join(dict.fromkeys(SIGNAL_STATES.get(s, str(s)) for s in seen))
        out.append({"start_ns": first["t_ns"], "end_ns": last["t_ns"], "start": first["clock"], "end": last["clock"], "t": first["t"],
                    "duration_s": round((last["t_ns"] - first["t_ns"]) / 1e9, 1), "reason": key[0], "key": key, "key_text": key_text(key),
                    "why": why, "game_state": game_state or signs, "conflict_gap_m": conflict_gap, "line_xy": (round(line[0], 1), round(line[1], 1)),
                    "first_distance_m": first["stop_distance_m"], "first_decel": first["stop_decel_mps2"], "first_speed_kmh": first["speed_kmh"],
                    "assist": first["assist"], "did": did_text(crossed, pass_v, min_v, min_along) if lane is not None else "차로 파일 없음",
                    "crossed_ns": crossed, "min_speed_kmh": round(min_v * 3.6, 1) if math.isfinite(min_v) else None})
    return out


def yield_list(rows, bag, lanes):
    """Junction decisions that are not a plain go: yields (the stop wanted) and "too close to stop" (a
    yield wanted but past the deceleration limit), one entry per run."""
    out = []
    samples = [(r["t_ns"] / 1e9, r["yield_state"] == "yield" and "yield" or (r["yield_reason"] == "too close to stop" and "too close") or None)
               for r in rows]
    for e in rl.episodes(samples, gap_s=0.5):
        first, last = rows[e["first"]], rows[e["last"]]
        reasons = list(dict.fromkeys(rows[i]["yield_reason"] for i in range(e["first"], e["last"] + 1) if rows[i]["yield_reason"]))
        t = first["t_ns"]
        # The yield's stop point (its junction): the first in the run, which can come a tick after the
        # decision (the first row's stop point is then still the one before it).
        stop = next((rows[i]["_stop"] for i in range(e["first"], e["last"] + 1)
                     if rows[i]["_stop"] and rows[i]["_stop"].get("reason") == 4), first["_stop"])
        prefab = f"{stop['prefab_uid']:x}" if stop and stop.get("reason") == 4 else None
        files = lanes.files_at(t)
        lane = files.get("main")
        if stop and stop.get("reason") == 4:
            lane = lanes.by_path(t, stop["path_id"]) or lane
        junction, check, near = None, "차로 파일 없음", False
        if lane is not None:
            s_truck, _, _ = lane.project(first["x"], first["y"])
            junction = junction_ahead(lane, s_truck + bag.front_at(t), prefab)
            if junction:
                check, near = flow_check(bag, lane, junction, t)
                if not near:   # seen later in the run?
                    for i in range(e["first"], e["last"] + 1, 5):
                        _, near = flow_check(bag, lane, junction, rows[i]["t_ns"])
                        if near:
                            check += " (뒤에 80 m 안에 들어온 차 있음)"
                            break
            else:
                check = "앞 150 m 안에 충돌 event가 있는 교차로를 못 찾음"
        place = lane.at(rl.junction_stop_s(junction, lane.events, lane)) if junction else (first["x"], first["y"], 0)
        stop_line = place if junction else None
        crossed, pass_v, min_v, min_along = (passage(bag, t, last["t_ns"] + int(60e9), *stop_line, bag.front_at(t)) if stop_line
                                             else (None, math.nan, math.nan, math.nan))
        out.append({"start_ns": t, "end_ns": last["t_ns"], "start": first["clock"], "end": last["clock"], "t": first["t"],
                    "duration_s": round((last["t_ns"] - t) / 1e9, 1), "kind": e["value"], "reasons": reasons,
                    "prefab": junction.get("prefab") if junction else prefab, "turn_deg": junction.get("turn_deg") if junction else None,
                    "give_way_sign": junction.get("give_way_sign") if junction else None, "stop_sign": junction.get("stop_sign") if junction else None,
                    "xy": (round(place[0], 1), round(place[1], 1)), "speed_kmh": first["speed_kmh"], "assist": first["assist"],
                    "flows": check, "vehicle_near": near, "stop_on": first["stop_reason"] == 4,
                    "did": did_text(crossed, pass_v, min_v, min_along) if stop_line else ""})
    return out


def part_runs(rows, column, keep=lambda value: True):
    """Runs of one decision part (e.g. the light's words) as (start clock, t, seconds, value, x, y, speed)."""
    samples = [(r["t_ns"] / 1e9, r[column] if r[column] and keep(r[column]) else None) for r in rows]
    return [{"start": rows[e["first"]]["clock"], "t": rows[e["first"]]["t"], "duration_s": round(e["end"] - e["start"], 1),
             "value": e["value"], "xy": (rows[e["first"]]["x"], rows[e["first"]]["y"]), "speed_kmh": rows[e["first"]]["speed_kmh"]}
            for e in rl.episodes(samples, gap_s=0.5)]


def blinker_list(rows, bag, lanes):
    out = []
    samples = [(r["t_ns"] / 1e9, r["turn_signal_cmd"] or None) for r in rows]
    for e in rl.episodes(samples, gap_s=0.5):
        first, last = rows[e["first"]], rows[e["last"]]
        value = e["value"]
        side = -1 if value < 0 else 1
        t = first["t_ns"]
        driver = [rows[i]["driver_blinker"] for i in range(e["first"], e["last"] + 1)]
        driver_text = ("운전자도 같은 쪽" if side in driver else "운전자 반대쪽" if -side in driver else "운전자 깜빡이 없음")
        entry = {"start_ns": t, "end_ns": last["t_ns"], "start": first["clock"], "end": last["clock"], "t": first["t"],
                 "duration_s": round((last["t_ns"] - t) / 1e9, 1), "value": value, "kind": "교차로 회전" if abs(value) == 2 else "차선 변경",
                 "side": "왼쪽" if side < 0 else "오른쪽", "xy": (first["x"], first["y"]), "driver": driver_text, "speed_kmh": first["speed_kmh"],
                 "turn_deg": None, "heading_change": None, "ok": None, "why": first["main"] if abs(value) == 1 else "",
                 "main_kind": first["main_kind"], "fsm": f"{first['fsm_state']} ({first['fsm_note']})"}
        if abs(value) == 2:
            lane = lanes.files_at(t).get("main")
            if lane is not None:
                s_truck, _, _ = lane.project(first["x"], first["y"])
                front = s_truck + bag.front_at(t)
                # The planner's window (max(30 m, 3 s at the speed)) and 10 m for the tick and the lane read.
                window = rl.blinker_lead_m((first["speed_kmh"] or 0) / 3.6) + 10
                spans = [(b["s"], b["s_end"], j) for j in junction_events(lane) for b in j.get("blinkers", [])
                         if b["s_end"] >= front - 5 and b["s"] <= front + window and (b["side"] == "left") == (side < 0)]
                if spans:
                    s0, s1, j = min(spans, key=lambda x: x[0])
                    entry["turn_deg"] = j.get("turn_deg")
                    entry["prefab"] = j.get("prefab")
                    a = lane.at(j["s"])
                    b = lane.at(j["s_end"] + 10)
                    entry["xy"] = (round(a[0], 1), round(a[1], 1))
                    # The truck's entry into the junction soon after the signal, and its exit soon after the
                    # entry (a later pass by the same point, after a loop round the block, is another drive).
                    c0, _, _, _ = passage(bag, t - int(2e9), t + int(30e9), *a, 0.0)
                    c1 = passage(bag, c0, c0 + int(30e9), *b, 0.0)[0] if c0 is not None else None
                    followed = False
                    if c1 is not None:
                        px, py, _ = bag.pose_at(c1)
                        _, lateral, _ = lane.project(px, py)
                        followed = abs(lateral) <= 2.5
                        entry["exit_offset_m"] = round(abs(lateral), 1)
                    if c0 is not None and c1 is not None:
                        entry["heading_change"] = round(heading_change(bag, c0, c1), 1)
                    entry["followed"] = followed
            entry["ok"], entry["note"] = rl.blinker_verdict(side, entry["turn_deg"], entry["heading_change"], entry.get("followed"))
        out.append(entry)
    return out


def lane_change_list(rows):
    out = []
    samples = []
    for r in rows:
        k = r["main_kind"]
        value = None
        if k == "lane_change":
            value = ("lane change", r["lane_change_side"], r["lane_change_reason"])
        elif k in ("propose_overtake", "propose_keep_right"):
            value = (k, r["lane_change_side"], "")
        elif k == "held":
            value = ("held", 0, r["main"])
        samples.append((r["t_ns"] / 1e9, value))
    for e in rl.episodes(samples, gap_s=0.5):
        first, last = rows[e["first"]], rows[e["last"]]
        notes = list(dict.fromkeys(rows[i]["lane_change_note"] for i in range(e["first"], e["last"] + 1) if rows[i]["lane_change_note"]))
        kind, side, reason = e["value"]
        out.append({"start_ns": first["t_ns"], "end_ns": last["t_ns"], "start": first["clock"], "end": last["clock"], "t": first["t"],
                    "duration_s": round((last["t_ns"] - first["t_ns"]) / 1e9, 1), "kind": kind, "side": side, "reason": reason, "notes": notes,
                    "xy": (first["x"], first["y"]), "speed_kmh": first["speed_kmh"], "assist": first["assist"]})
    return out


def toll_list(rows):
    out = []
    last = None
    for r in rows:
        count = r["activate_count"]
        if count != "" and last is not None and count != last:
            out.append({"t": r["t"], "clock": r["clock"], "count": count, "xy": (r["x"], r["y"]), "barrier": r["barrier"], "toll": r["toll"],
                        "speed_kmh": r["speed_kmh"]})
        if count != "":
            last = count
    return out


# ---- fidelity ------------------------------------------------------------------------------------

def lane_fidelity(run, bag, lanes):
    """(a) The recorded /ets2/drive/lane (drive_speed's lane: 50 m behind to 400 m ahead, once a second)
    against the offline provider's file at that time: the side drive_speed used (AssistState.lane_source)
    and the nearest of the three."""
    used, best, rows = [], [], []
    for t, points in bag.drive_lane.pairs():
        if t < run["play_from_ns"] or t > run["play_to_ns"] or len(points) < 2:
            continue
        files = lanes.files_at(t)
        a = bag.assist.at(t, 0.5)
        side = {0: "main", -1: "left", 1: "right"}.get(a["source"] if a else 0, "main")
        per = {}
        for name, lane in files.items():
            if lane is not None:
                d = rl.lateral_distances(points, lane)
                if len(d) >= max(3, len(points) // 4):
                    per[name] = d
        if not per:
            rows.append({"t": round((t - run["bag_start_ns"]) / 1e9, 1), "clock": clock(t), "side": side, "matched": None})
            continue
        chosen = per.get(side)
        nearest = min(per.items(), key=lambda kv: float(np.median(kv[1])))
        if chosen is not None:
            used.append(chosen)
        else:   # the used side has no file now (the provider restarted it): the nearest instead
            best.append(nearest[1])
        rows.append({"t": round((t - run["bag_start_ns"]) / 1e9, 1), "clock": clock(t), "side": side, "nearest": nearest[0],
                     "used_max": round(float(chosen.max()), 3) if chosen is not None else None,
                     "used_median": round(float(np.median(chosen)), 3) if chosen is not None else None,
                     "nearest_max": round(float(nearest[1].max()), 3), "nearest_median": round(float(np.median(nearest[1])), 3),
                     "points": len(points), "compared": len(nearest[1])})
    def stats(arrays):
        if not arrays:
            return None
        allv = np.concatenate(arrays)
        per_max = np.asarray([a.max() for a in arrays])
        return {"messages": len(arrays), "points": int(len(allv)), "max": round(float(allv.max()), 3),
                "median": round(float(np.median(allv)), 3), "p95": round(float(np.percentile(allv, 95)), 3),
                "messages_over_0_5m": int((per_max > 0.5).sum())}
    return {"used": stats(used), "nearest": stats(best), "unmatched": sum(1 for r in rows if r.get("matched", 1) is None), "rows": rows}


def recorded_comparison(run, bag, outputs):
    """(b) The replay's stop reason, decision words (normalized_decision) and turn signal against the
    planner's outputs in the recording, on a 0.1 s grid."""
    t0, t1 = run["play_from_ns"] / 1e9 + 0.5, run["play_to_ns"] / 1e9
    def seconds(series, f):
        return [(t / 1e9, f(v)) for t, v in series.pairs()]
    result = {}
    pairs = {
        "stop": (seconds(bag.rec_stop, lambda v: v["reason"] if v["s"] is not None else 0),
                 seconds(outputs["/ets2/planning/stop"], lambda v: v["reason"] if v["s"] is not None else 0)),
        "decision": (seconds(bag.rec_behavior, rl.normalized_decision),
                     seconds(outputs["/ets2/planning/behavior"], lambda v: rl.normalized_decision(v["decision"]))),
        "turn_signal": (seconds(bag.rec_turn, int), seconds(outputs["/ets2/planning/turn_signal"], lambda v: v["data"])),
    }
    for name, (recorded, replayed) in pairs.items():
        if not recorded:
            result[name] = {"recorded": 0}
            continue
        fraction, intervals, compared = rl.binned_differences(recorded, replayed, t0, t1)
        differences = [{"start": clock(int(a * 1e9)), "end": clock(int(b * 1e9)), "t": round(a - run["bag_start_ns"] / 1e9, 1),
                        "seconds": round(b - a + 0.1, 1), "recorded": va, "replay": vb} for a, b, va, vb in intervals]
        result[name] = {"recorded": len(recorded), "compared_s": round(compared * 0.1, 1), "equal_fraction": round(fraction, 4),
                        "short": [d for d in differences if d["seconds"] <= 0.3],
                        "differences": [d for d in differences if d["seconds"] > 0.3]}
    s = [(t, v) for t, v in bag.rec_stop.pairs() if v["s"] is not None and v["reason"]]
    result["recorded_stops"] = len(s)
    return result


# ---- repeat comparison ----------------------------------------------------------------------------

def decision_events(run, outputs):
    play_from, play_to = run["play_from_ns"], run["play_to_ns"] + 0.2e9
    def inside(series):
        return [(t / 1e9, v) for t, v in series.pairs() if play_from <= t <= play_to]
    behavior = inside(outputs["/ets2/planning/behavior"])
    kinds = {
        "stop": [(t, stop_key(v) or 0) for t, v in inside(outputs["/ets2/planning/stop"])],
        "turn_signal": [(t, v["data"]) for t, v in inside(outputs["/ets2/planning/turn_signal"])],
        "activate": [(t, v["data"]) for t, v in inside(outputs["/ets2/planning/activate"])],
        "main": [(t, rl.decision_parts(v["decision"])["main"]) for t, v in behavior],
        "light": [(t, rl.decision_parts(v["decision"])["light"]) for t, v in behavior],
        "junction": [(t, rl.decision_parts(v["decision"])["junction"]) for t, v in behavior],
        "stop_sign": [(t, rl.decision_parts(v["decision"])["stop_sign"]) for t, v in behavior],
        "barrier": [(t, rl.decision_parts(v["decision"])["barrier"] + rl.decision_parts(v["decision"])["toll"]) for t, v in behavior],
        "destination": [(t, rl.decision_parts(v["decision"])["destination"]) for t, v in behavior],
    }
    return {k: rl.change_events(v) for k, v in kinds.items()}


def repeat_comparison(run_a, out_a, run_b, out_b, tol_s=0.3):
    ea, eb = decision_events(run_a, out_a), decision_events(run_b, out_b)
    oa, ob = run_a["play_from_ns"] / 1e9, run_b["play_from_ns"] / 1e9
    result = {}
    for kind in ea:
        a = [(t - oa, v) for t, v in ea[kind]]
        b = [(t - ob, v) for t, v in eb[kind]]
        a, b = a[1:], b[1:]   # the first value at the start is no decision change
        pairs, only_a, only_b = rl.match_events(a, b, tol_s)
        def nearest(e, other):
            same = [abs(t - e[0]) for t, v in other if v == e[1]]
            return round(min(same), 2) if same else None
        result[kind] = {"a": len(a), "b": len(b), "matched": len(pairs),
                        "max_shift_s": round(max((abs(x - y) for x, y, _ in pairs), default=0.0), 3),
                        "only_a": [{"t": round(t, 2), "value": str(v), "nearest_in_b_s": nearest((t, v), b)} for t, v in only_a],
                        "only_b": [{"t": round(t, 2), "value": str(v), "nearest_in_a_s": nearest((t, v), a)} for t, v in only_b]}
    return result


# ---- suspicious decisions -------------------------------------------------------------------------

def suspicious(stops, yields, blinkers, lane_changes, rows, stalls=()):
    out = []
    def add(t_ns, clock_text, xy, what, why):
        w = rl.in_windows(t_ns, stalls)
        if w:
            why += f" [재생이 {clock(w['start_ns'])}부터 최대 {w['max_late_ms'] / 1000:.1f} s 늦던 때: 재생 탓일 수 있음]"
        out.append({"t_ns": t_ns, "clock": clock_text, "xy": xy, "what": what, "why": why})
    for w in stalls:
        if w["max_late_ms"] >= 300:
            add(w["start_ns"], clock(w["start_ns"]), None, "재생 지연",
                f"입력을 최대 {w['max_late_ms'] / 1000:.1f} s 늦게 냄({clock(w['start_ns'])}–{clock(w['end_ns'])}, 메시지 {w['messages']}개)")
    for s in stops:
        label = f"정지 {rl.STOP_REASONS_KO[s['reason']]} {s['key_text']}"
        if s["reason"] in (1, 2) and s["game_state"] == "게임 목록에 없음":
            add(s["start_ns"], s["start"], s["line_xy"], label, "게임의 신호·차단기 목록에 없는 것 때문에 정지")
        if s["reason"] == 1 and "state unknown" in s["why"]:
            add(s["start_ns"], s["start"], s["line_xy"], label, f"상태를 모르는 신호로 정지({s['why']})")
        if s["conflict_gap_m"] is not None and s["conflict_gap_m"] > 30:
            add(s["start_ns"], s["start"], s["line_xy"], label,
                f"정지 위치가 그 교차로의 첫 충돌 지점보다 {s['conflict_gap_m']} m 앞({s['game_state']})")
        decel = s["first_decel"]
        if decel == "inf" or (isinstance(decel, float) and decel > DECEL_LIMIT):
            add(s["start_ns"], s["start"], s["line_xy"], label, f"처음 낼 때 필요한 감속 {decel} m/s² > {DECEL_LIMIT} (거리 {s['first_distance_m']} m, {s['first_speed_kmh']} km/h)")
    for e, why in rl.flapping([{"start": s["start_ns"] / 1e9, "end": s["end_ns"] / 1e9, "value": s["key"]} for s in stops]):
        add(int(e["start"] * 1e9), clock(int(e["start"] * 1e9)), None, f"정지 {key_text(e['value'])}", why)
    for y in yields:
        what = f"양보 {y['kind']} ({', '.join(y['reasons'])})"
        if any("traffic unknown" in r for r in y["reasons"]):
            add(y["start_ns"], y["start"], y["xy"], what, "교통 GT가 오래됨으로 양보(재생에서는 교통이 끊기지 않아야 함)")
        if y["kind"] == "yield" and not y["vehicle_near"] and not any("traffic unknown" in r for r in y["reasons"]):
            add(y["start_ns"], y["start"], y["xy"], what, f"양보했지만 상대 흐름 접근선 80 m 안에 차가 없음: {y['flows']}")
    for e, why in rl.flapping([{"start": y["start_ns"] / 1e9, "end": y["end_ns"] / 1e9, "value": y["kind"]} for y in yields if y["kind"] == "yield"]):
        add(int(e["start"] * 1e9), clock(int(e["start"] * 1e9)), None, "교차로 양보", why)
    for b in blinkers:
        label = f"깜빡이 {b['side']} ({b['kind']})"
        if abs(b["value"]) == 2 and b["ok"] is False:
            add(b["start_ns"], b["start"], b["xy"], label, f"{b['note']} (지도 turn_deg {b['turn_deg']}, 트럭 {b['heading_change']}°)")
        if abs(b["value"]) == 2 and b["turn_deg"] is None:
            add(b["start_ns"], b["start"], b["xy"], label, "앞 깜빡이 창(30 m 또는 3 s 중 먼 쪽, +10 m) 안에서 그쪽 깜빡이 구간이 있는 교차로를 못 찾음")
        if abs(b["value"]) == 1 and b["main_kind"] != "lane_change":
            add(b["start_ns"], b["start"], b["xy"], label, f"차선 변경 판단 없이 차선 변경 깜빡이 명령(판단 '{b['why']}', 상태기계 {b['fsm']})")
    for e, why in rl.flapping([{"start": b["start_ns"] / 1e9, "end": b["end_ns"] / 1e9, "value": b["value"]} for b in blinkers]):
        add(int(e["start"] * 1e9), clock(int(e["start"] * 1e9)), None, f"깜빡이 명령 {e['value']}", why)
    # The driver's own lever (reason driver) is input, not the planner's choice: not checked.
    for e, why in rl.flapping([{"start": c["start_ns"] / 1e9, "end": c["end_ns"] / 1e9, "value": (c["kind"], c["side"], c["reason"])}
                               for c in lane_changes if c["kind"] == "lane change" and c["reason"] != "driver"]):
        add(int(e["start"] * 1e9), clock(int(e["start"] * 1e9)), None, f"차선 변경 바람 {e['value']}", why)
    return sorted(out, key=lambda o: o["t_ns"])


# ---- the summary ----------------------------------------------------------------------------------

def fmt_xy(xy):
    return f"({xy[0]:.1f}, {xy[1]:.1f})" if xy and all(isinstance(v, (int, float)) and math.isfinite(v) for v in xy) else "-"


def write_summary(path, run, rows, stops, yields, blinkers, lane_changes, tolls, lane_fid, recorded, flags, repeat=None, then_switches=None, neural=None):
    L = []
    rec = Path(run["recording"]).name
    L.append(f"# 판단 재생 요약: {rec}\n")
    L.append(f"- 재생 구간: {clock(run['play_from_ns'])} – {clock(run['play_to_ns'])} ({(run['play_to_ns'] - run['play_from_ns']) / 1e9:.0f} s), "
             f"배속 {run['rate']}, 스위치 `{run['switches_spec']}` ({', '.join(run['switches']) or '없음'}), command:=true")
    if run.get("params"):
        L.append(f"- 추가 매개변수: {', '.join(run['params'])}")
    if run.get("recorded_map"):
        L.append("- 녹화에 저장된 차로, 경로와 장면을 원래 시각에 복원했습니다.")
    elif run.get("route_schedule"):
        L.append("- 경로 파일: " + "; ".join(f"{r['clock']}부터 {Path(r['file']).name if r['file'] else '경로 없음'}" for r in run["route_schedule"]))
    else:
        L.append("- 경로 파일: 없음(provider는 기본 규칙, planner는 목적지 없음)")
    if run.get("seed"):
        L.append(f"- provider 첫 차로의 시작: 당시 provider의 첫 위치 ({run['seed']['x']:.0f}, {run['seed']['y']:.0f}), 기록 첫 위치에서 {run['seed']['back_m']} m")
    if run.get("provider_command") and Path(run["provider_command"][1]).parent.name != "provider":
        L.append(f"- provider 빌드: `{Path(run['provider_command'][1]).parent.name}`")
    if then_switches is not None:
        L.append(f"- 당시 planner의 스위치(기록 로그): {', '.join(then_switches) or '없음'}")
    late = run.get("publish_late_ms", {})
    L.append(f"- 재생 시간 정확도: 늦게 낸 메시지 p99 {late.get('p99')} ms, 최대 {late.get('max')} ms, 50 ms 넘게 늦음 {late.get('over_50ms')}개 / {run.get('published')}개"
             f", 우선순위 {run.get('priority', 'below')}")
    L.append(f"- planner 틱 {len(rows)}개, 차로 파일 사본 {run.get('lane_copies')}개\n")
    if neural and neural["answers"]:
        L.append(f"신경망 응답 {neural['answers']}개 중 첫 응답은 {neural['first_ms']} ms, 전체 지연 99백분위는 {neural['p99_ms']} ms입니다. "
                 f"가장 강한 감속 요청은 {neural['min_accel_mps2']} m/s²입니다. [시간별 계획](neural.csv)에서 첫 가속 요청과 분기를 확인할 수 있습니다.\n")
        if neural["diagnostics"]:
            L.append(f"진단과 연결된 {neural['diagnostics']}개 중 출발 보류 {neural['held']}개, 근거리 경로 막힘 {neural['near_blocked']}개입니다. "
                     "한 사건에 여러 판단이 포함될 수 있습니다.\n")
        if opts := neural.get("lane_options"):
            L.append(f"기록 전용 차로 정책을 {opts['ticks']}번 호출해 {opts['evaluated']}번 새로 비교했습니다. "
                     f"왼쪽 제안은 {opts['left']}번, 오른쪽 제안은 {opts['right']}번입니다. "
                     "반복해서 제안할 수 있고, 녹화 속 트럭에는 적용되지 않습니다.\n")

    L.append("## 정지 판단\n")
    if not stops:
        L.append("없음.\n")
    else:
        L.append("`게임 상태·지도`: 신호·차단기는 그동안 게임 신호 목록의 상태, 교차로 정지는 차로 파일의 표지판·정지선과 첫 충돌 지점까지 거리.\n")
        L.append("| 시각 | 길이 | 이유 | 대상 | 정지선 위치 | 왜 | 게임 상태·지도 | 처음 거리·필요 감속 | 그때 | 트럭이 한 것 |")
        L.append("|---|---|---|---|---|---|---|---|---|---|")
        for s in stops[:MAX_LIST]:
            where = s["game_state"] + (f"; 충돌 지점까지 {s['conflict_gap_m']} m" if s["conflict_gap_m"] is not None else "")
            L.append(f"| {s['start']} (t {s['t']:.1f}) | {s['duration_s']} s | {rl.STOP_REASONS_KO[s['reason']]} | {s['key_text']} | {fmt_xy(s['line_xy'])} | "
                     f"{s['why']} | {where} | {s['first_distance_m']} m, {s['first_decel']} m/s² | {s['first_speed_kmh']} km/h, {s['assist']} | {s['did']} |")
        if len(stops) > MAX_LIST:
            L.append(f"\n(그 밖에 {len(stops) - MAX_LIST}개는 timeline.csv)")
        L.append("")

    L.append("## 교차로 양보 판단\n")
    L.append("`yield`: 양보(정지 원함), `too close`: 양보가 필요했지만 감속 한도(2.5 m/s²)를 넘어 그냥 지나감. 상대 흐름은 판단 시작 시각의 교통 GT를 lane 파일의 접근선에 다시 투영한 것(옆 2.5 m, 방향 30°)입니다.\n")
    if not yields:
        L.append("없음.\n")
    else:
        L.append("| 시각 | 길이 | 판단 | 이유 | 교차로(prefab, turn) | 위치 | 그때 | 상대 흐름 | 트럭이 한 것 |")
        L.append("|---|---|---|---|---|---|---|---|---|")
        for y in yields[:MAX_LIST]:
            L.append(f"| {y['start']} (t {y['t']:.1f}) | {y['duration_s']} s | {y['kind']}{' (정지점)' if y['stop_on'] else ''} | {'; '.join(y['reasons'])} | "
                     f"{y['prefab']}, {y['turn_deg']}°{' 양보 표지판' if y['give_way_sign'] else ''}{' 정지 표지판' if y['stop_sign'] else ''} | {fmt_xy(y['xy'])} | "
                     f"{y['speed_kmh']} km/h, {y['assist']} | {y['flows']} | {y['did']} |")
        L.append("")
    goes = part_runs([dict(r, junction_go=rl.decision_parts(r["decision"])["junction"]) for r in rows], "junction_go", lambda v: v.startswith("go"))
    if goes:
        L.append("그 밖의 교차로 판단(go):\n")
        for g in goes[:MAX_LIST]:
            L.append(f"- {g['start']} (t {g['t']:.1f}) {g['duration_s']} s `{g['value']}` 트럭 {fmt_xy(g['xy'])} {g['speed_kmh']} km/h")
        L.append("")

    L.append("## 신호등·차단기·정지 표지판 판단 바뀜\n")
    any_part = False
    for column, label in (("light", "신호"), ("barrier", "차단기"), ("toll", "요금소"), ("stop_sign", "정지 표지판"), ("destination", "목적지")):
        runs = part_runs(rows, column)
        if not runs:
            continue
        any_part = True
        L.append(f"{label} ({len(runs)}번):\n")
        for g in runs[:MAX_LIST]:
            L.append(f"- {g['start']} (t {g['t']:.1f}) {g['duration_s']} s `{g['value']}` 트럭 {fmt_xy(g['xy'])} {g['speed_kmh']} km/h")
        L.append("")
    if not any_part:
        L.append("없음.\n")

    L.append("## 깜빡이 명령\n")
    if not blinkers:
        L.append("없음.\n")
    else:
        L.append("교차로 회전 깜빡이(±2)는 차로 파일의 `junction` event(깜빡이 구간, `turn_deg`)와 트럭이 그 교차로를 지나며 바뀐 방향으로 봅니다. "
                 "차선 변경 깜빡이(±1)는 planner의 차선 변경 상태기계에서 나옵니다.\n")
        L.append("| 시각 | 길이 | 종류 | 쪽 | 위치 | 지도 turn_deg | 트럭 방향 변화 | 판정 | 운전자 | 그때 |")
        L.append("|---|---|---|---|---|---|---|---|---|---|")
        for b in blinkers[:MAX_LIST]:
            ok = "-" if b["ok"] is None else ("맞음" if b["ok"] else "안 맞음")
            verdict = f"{ok}: {b['note']}" if b.get("note") else ok
            then = f"{b['speed_kmh']} km/h" + (f", {b['why']}, 상태기계 {b['fsm']}" if abs(b["value"]) == 1 else "")
            L.append(f"| {b['start']} (t {b['t']:.1f}) | {b['duration_s']} s | {b['kind']} | {b['side']} | {fmt_xy(b['xy'])} | {b['turn_deg']} | "
                     f"{b['heading_change']} | {verdict} | {b['driver']} | {then} |")
        L.append("")

    L.append("## 차선 변경 바람·제안\n")
    if not lane_changes:
        L.append("없음.\n")
    else:
        L.append("| 시각 | 길이 | 종류 | 쪽 | 이유 | 진행 | 위치 | 그때 |")
        L.append("|---|---|---|---|---|---|---|---|")
        for c in lane_changes[:MAX_LIST]:
            side = {-1: "왼쪽", 1: "오른쪽"}.get(c["side"], "-")
            L.append(f"| {c['start']} (t {c['t']:.1f}) | {c['duration_s']} s | {c['kind']} | {side} | {c['reason']} | {' → '.join(c['notes'])} | "
                     f"{fmt_xy(c['xy'])} | {c['speed_kmh']} km/h, {c['assist']} |")
        L.append("")

    L.append("## 요금소 결제 누름\n")
    if not tolls:
        L.append("없음.\n")
    else:
        for p in tolls:
            L.append(f"- {p['clock']} (t {p['t']:.1f}) 누름 {p['count']}번째, {fmt_xy(p['xy'])}, {p['speed_kmh']} km/h, {p['barrier']} {p['toll']}")
        L.append("")

    L.append("## 재생 충실도\n")
    L.append("### (a) 오프라인 provider 차로와 기록된 `/ets2/drive/lane`\n")
    for name, label in (("used", "drive_speed가 쓰던 쪽(AssistState.lane_source)의 오프라인 파일"),
                        ("nearest", "그쪽 파일이 그때 없던 메시지: 세 파일 중 가장 가까운 것")):
        st = lane_fid[name]
        if st:
            L.append(f"- {label}: 메시지 {st['messages']}개, 점 {st['points']}개, 가로 거리 최대 {st['max']} m, 중앙값 {st['median']} m, p95 {st['p95']} m, "
                     f"최대가 0.5 m 넘는 메시지 {st['messages_over_0_5m']}개")
        else:
            L.append(f"- {label}: 비교할 메시지 없음")
    if lane_fid["unmatched"]:
        L.append(f"- 겹치는 오프라인 차로가 없던 메시지: {lane_fid['unmatched']}개")
    bad = [r for r in lane_fid["rows"] if r.get("used_max") is not None and r["used_max"] > 0.5][:15]
    if bad:
        L.append("- 0.5 m 넘게 다른 메시지: " + "; ".join(f"{r['clock']} {r['side']} 최대 {r['used_max']} m(가장 가까운 {r['nearest']} {r['nearest_max']} m)" for r in bad))
    L.append("")
    L.append("### (b) 기록된 planner 출력과 비교\n")
    if then_switches is not None and set(then_switches) != set(run["switches"]):
        L.append(f"이 재생의 스위치({', '.join(run['switches']) or '없음'})가 당시({', '.join(then_switches) or '없음'})와 달라 차이의 일부는 스위치 때문입니다.\n")
    L.append("결정 문구는 두 빌드가 함께 쓰는 부분만 비교합니다(교차로 양보·정지 표지판·교차로 깜빡이·요금소 상태·제한속도 예고를 뺌). 0.1 s 격자, 0.5 s 넘게 오래된 값은 없음으로 봅니다. "
             "이어서 다른 시점은 한 구간으로 묶고, 적힌 기록·재생 값은 그 구간 첫 시점의 것입니다(구간 안에서 값이 바뀔 수 있음).\n")
    for name in ("stop", "decision", "turn_signal"):
        r = recorded.get(name, {})
        if not r.get("recorded"):
            L.append(f"- {name}: 기록에 메시지 없음")
            continue
        L.append(f"- {name}: 같은 시간 비율 {r['equal_fraction'] * 100:.1f}% (기록이 있는 {r['compared_s']} s 중), 0.3 s 넘게 다른 구간 {len(r['differences'])}개, "
                 f"0.3 s 이하로 어긋난 곳 {len(r['short'])}개(10 Hz 틱 위상)")
        for d in r["differences"][:25]:
            L.append(f"  - {d['start']}–{d['end']} ({d['seconds']} s): 기록 `{d['recorded']}` / 재생 `{d['replay']}`")
        if len(r["differences"]) > 25:
            L.append(f"  - … 그 밖에 {len(r['differences']) - 25}개(report.json)")
    L.append("")

    L.append("## 의심스러운 판단\n")
    if not flags:
        L.append("자동 점검에 걸린 것 없음.\n")
    else:
        for f in flags:
            L.append(f"- {f['clock']} {fmt_xy(f['xy'])} **{f['what']}**: {f['why']}")
        L.append("")

    if repeat is not None:
        L.append("## 같은 기록 두 번 재생\n")
        L.append(f"비교한 재생: `{repeat['other']}`. 판단이 바뀐 시각을 종류별로 짝지음(같은 값, ±{repeat['tol_s']} s).\n")
        L.append("| 종류 | 이 재생 | 다른 재생 | 짝 | 최대 시각 차 |")
        L.append("|---|---|---|---|---|")
        for kind, r in repeat["kinds"].items():
            L.append(f"| {kind} | {r['a']} | {r['b']} | {r['matched']} | {r['max_shift_s']} s |")
        L.append("")
        for kind, r in repeat["kinds"].items():
            for e in r["only_a"][:20]:
                L.append(f"- {kind} 이 재생에만 t {e['t']}: `{e['value']}` (다른 재생의 같은 값까지 {e['nearest_in_b_s']} s)")
            for e in r["only_b"][:20]:
                L.append(f"- {kind} 다른 재생에만 t {e['t']}: `{e['value']}` (이 재생의 같은 값까지 {e['nearest_in_a_s']} s)")
        L.append("")
    Path(path).write_text("\n".join(L) + "\n", encoding="utf-8", newline="\n")


def then_switches_of(run):
    logs = run.get("logs")
    if not logs:
        return None
    try:
        for line in (Path(logs) / "planner.log").read_text(encoding="utf-8", errors="replace").splitlines():
            if "Planner (" in line:
                return rl.switches_from_planner_log(line)
    except OSError:
        return None
    return None


def jsonable(value):
    if isinstance(value, dict):
        return {str(k): jsonable(v) for k, v in value.items() if not str(k).startswith("_")}
    if isinstance(value, (list, tuple)):
        return [jsonable(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return str(value)
    if isinstance(value, (np.floating, np.integer)):
        return value.item()
    return value


def main(argv=None):
    parser = argparse.ArgumentParser(description="timeline, summary and fidelity of a planner replay")
    parser.add_argument("run", help="replay.py's output folder")
    parser.add_argument("--twin", help="another replay of the same recording, for the repeat comparison")
    parser.add_argument("--tol", type=float, default=0.3, help="repeat comparison tolerance, s")
    args = parser.parse_args(argv)
    run_dir = Path(args.run)
    run = json.loads((run_dir / "run.json").read_text(encoding="utf-8"))
    print(f"report: reading {run['bag']} ...", flush=True)
    bag = Bag(run["bag"])
    lanes = Lanes(run_dir)
    outputs = load_outputs(run_dir)
    rows = build_rows(run, bag, lanes, outputs)
    write_csv(run_dir / "timeline.csv", rows)
    stops = stop_list(rows, bag, lanes, run)
    yields = yield_list(rows, bag, lanes)
    blinkers = blinker_list(rows, bag, lanes)
    lane_changes = lane_change_list(rows)
    tolls = toll_list(rows)
    lane_fid = lane_fidelity(run, bag, lanes)
    recorded = recorded_comparison(run, bag, outputs)
    late_file = run_dir / "late.jsonl"
    late = [json.loads(line) for line in late_file.read_text(encoding="utf-8").splitlines() if line] if late_file.is_file() else []
    stalls = rl.stall_windows(late)
    flags = suspicious(stops, yields, blinkers, lane_changes, rows, stalls)
    repeat = None
    if args.twin:
        twin_dir = Path(args.twin)
        twin_run = json.loads((twin_dir / "run.json").read_text(encoding="utf-8"))
        repeat = {"other": str(twin_dir), "tol_s": args.tol,
                  "kinds": repeat_comparison(run, outputs, twin_run, load_outputs(twin_dir), args.tol)}
    then = then_switches_of(run)
    neural = neural_timeline(run_dir, run)
    write_summary(run_dir / "summary.md", run, rows, stops, yields, blinkers, lane_changes, tolls, lane_fid, recorded, flags, repeat, then, neural)
    report = {"stops": stops, "yields": yields, "blinkers": blinkers, "lane_changes": lane_changes, "tolls": tolls, "stalls": stalls,
              "lane_fidelity": lane_fid, "recorded_comparison": recorded, "suspicious": flags, "repeat": repeat, "then_switches": then,
              "neural": neural}
    (run_dir / "report.json").write_text(json.dumps(jsonable(report), indent=1), encoding="utf-8", newline="\n")
    print(f"report: {len(rows)} ticks, {len(stops)} stops, {len(yields)} junction decisions, {len(blinkers)} turn signals, "
          f"{len(lane_changes)} lane change wishes, {len(flags)} suspicious -> {run_dir / 'summary.md'}", flush=True)


if __name__ == "__main__":
    main()
