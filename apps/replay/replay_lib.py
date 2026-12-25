"""Pure helpers of the planner replay (apps/replay): no ROS, no game, no bag reader. replay.py and
report.py use them; tests/python/test_replay_lib.py tests them.

Times are nanoseconds since the epoch where they come from the bag (its log times) and seconds from
the bag's start (its metadata starting_time) everywhere else ("t"). Positions are ROS world (x east,
y north, metres), yaw in radians counterclockwise from +x.
"""
from datetime import datetime, timedelta, timezone
import json
import math
import re
import struct

import numpy as np

KST = timezone(timedelta(hours=9))

# What the planner subscribes to (planner_node.cpp), with the bag's message types. The trailer's pose
# (a connected trailer puts the truck's rear 15 m behind, else 3 m) is in the recordings from the fourth
# drive (2026-12-01 21:06); a bag without it leaves the planner without a trailer, as before. The others
# it reads (/ets2/game/events, /ets2/perception/blocked_m) are not in the 1.62 recordings: the planner
# sees them as never received.
INPUT_TOPICS = {
    "/ets2/ground_truth/ego/pose": "geometry_msgs/msg/PoseStamped",
    "/ets2/ground_truth/trailer/pose": "geometry_msgs/msg/PoseStamped",
    "/ets2/vehicle/trailers": "ets2_msgs/msg/TrailerState",
    "/ets2/vehicle/configuration": "ets2_msgs/msg/VehicleConfiguration",
    "/ets2/ground_truth/traffic": "ets2_msgs/msg/TrafficState",
    "/ets2/ground_truth/semaphores": "ets2_msgs/msg/SemaphoreState",
    "/ets2/vehicle/state": "ets2_msgs/msg/VehicleState",
    "/ets2/vehicle/powertrain": "ets2_msgs/msg/PowertrainState",
    "/ets2/drive/assist": "ets2_msgs/msg/AssistState",
    "/ets2/drive/junction_wait": "ets2_msgs/msg/StopPoint",
}
# What it publishes, recorded by the replay.
OUTPUT_TOPICS = {
    "/ets2/planning/stop": "ets2_msgs/msg/StopPoint",
    "/ets2/planning/behavior": "ets2_msgs/msg/BehaviorStatus",
    "/ets2/planning/turn_signal": "std_msgs/msg/Int8",
    "/ets2/planning/activate": "std_msgs/msg/UInt32",
}
# What the planner reads besides for the network (its neural parameter, replay.py --neural): the axles
# (/ets2/sensors/config) and the wheels on the ground for the drive axle, the fifth wheel and the trailer's
# axles. The two configurations are latched (one message per recording): the last one before the start is
# sent first, on a transient local publisher.
NEURAL_TOPICS = {
    "/ets2/sensors/config": "std_msgs/msg/String",
    "/ets2/wheels/state": "ets2_msgs/msg/WheelState",
}
NEURAL_LATCHED = ("/ets2/sensors/config",)
# The recorded LiDAR occupancy (replay.py --perception): the obstacle stop's blocked distance and, with the
# neural policy child, the near grid (perception_neural_inputs). The occupancy node builds the near grid only for a
# subscriber, so a recording made without one has only the occupancy grid; that one is sent under the near
# grid's name (PERCEPTION_AS): the same cell values (perception/occupancy.hpp) in ego-aligned 0.5 m cells,
# which the planner's local map samples onto its own.
PERCEPTION_TOPICS = {
    "/ets2/perception/blocked_m": "std_msgs/msg/Float32",
}
NEAR_GRID = "/ets2/perception/occupancy_near"
PERCEPTION_NEURAL_TOPICS = {
    "/ets2/perception/occupancy": "nav_msgs/msg/OccupancyGrid",
}
PERCEPTION_AS = {"/ets2/perception/occupancy": NEAR_GRID}


# The occupancy node run on the bag (replay.py --occupancy) in place of the recorded perception topics: what it
# reads besides the planner's inputs (INPUT_TOPICS: the GT poses, traffic, semaphores, the assist state), the
# recordings' range images (its lidar_input range/compressed) and transforms; the beam tables and the static
# transforms are latched (one message per recording), sent like NEURAL_LATCHED.
LIDARS = ("L_F", "L_PL", "L_PR")
OCCUPANCY_TOPICS = {**{f"/ets2/lidar/{n}/range/compressed": "sensor_msgs/msg/CompressedImage" for n in LIDARS},
                    "/tf": "tf2_msgs/msg/TFMessage"}
OCCUPANCY_LATCHED = {**{f"/ets2/lidar/{n}/beams": "sensor_msgs/msg/PointCloud2" for n in LIDARS},
                     "/tf_static": "tf2_msgs/msg/TFMessage"}


def perception_neural_inputs(bag_topics):
    """The neural policy child's near grid input from a bag with these topics: the recorded near grid as it is, else the
    occupancy grid (sent as the near grid, PERCEPTION_AS). {bag topic: message type}."""
    if NEAR_GRID in bag_topics:
        return {NEAR_GRID: "nav_msgs/msg/OccupancyGrid"}
    return dict(PERCEPTION_NEURAL_TOPICS)
NEURAL_OUTPUT = "/ets2/planning/neural"
POSE = "/ets2/ground_truth/ego/pose"
TRAFFIC = "/ets2/ground_truth/traffic"

# ets2_msgs 0.8.0 (core 0.69.0, P4-2) adds 21 sequences (the AI's intent: path_*, blinker_*, slot_*) at the
# end of TrafficState. A recording from before (0.7.0) carries none, and its raw CDR does not deserialize
# as the new type (Fast CDR runs out of bytes: the planner drops every traffic message and yields for
# "traffic unknown", report.py stops). with_empty_intent appends them empty: the CDR body padded to 4
# bytes, a zero length per sequence, the encapsulation options cleared (the end is 4-aligned). Only for
# a bag whose traffic messages need it (traffic_needs_intent: the first one does not deserialize as is).
TRAFFIC_INTENT_SEQUENCES = 21


def with_empty_intent(data):
    """Raw CDR of a TrafficState without the 0.8.0 intent sequences, with them empty."""
    body = len(data) - 4
    out = bytearray(data) + b"\0" * ((-body) % 4) + b"\0\0\0\0" * TRAFFIC_INTENT_SEQUENCES
    out[2] = out[3] = 0
    return bytes(out)


def traffic_needs_intent(data, deserialize):
    """Whether this bag's TrafficState CDR needs with_empty_intent: deserialize(data) (the installed
    type's) fails and works after it. deserialize raises on a bad buffer."""
    try:
        deserialize(data)
        return False
    except Exception:  # noqa: BLE001 (rclpy raises its own RMWError)
        pass
    deserialize(with_empty_intent(data))   # raises when the appended sequences are not the difference
    return True

# The planner's bool switches that the launcher's traffic rules switch turns on (launcher.planner_command,
# choices["stops"]), in its order.
RULE_SWITCHES = ("signals", "barriers", "destination_stop", "turn_blinkers", "toll_activate",
                 "stop_signs", "scene_junction_speed_cap")
# control/stop_reason.hpp includes the LiDAR obstacle even in recordings whose StopPoint lacks that constant.
STOP_REASONS = {0: "none", 1: "traffic light", 2: "barrier", 3: "destination", 4: "yield", 5: "stop sign", 6: "obstacle"}
STOP_REASONS_KO = {0: "없음", 1: "신호", 2: "차단기", 3: "목적지", 4: "교차로 양보", 5: "정지 표지판", 6: "장애물"}


# ---- time -------------------------------------------------------------------------------------

def clock_text(t_ns, digits=1):
    """Korean local time of a bag time (ns since the epoch): "HH:MM:SS.s"."""
    text = datetime.fromtimestamp(t_ns / 1e9, KST).strftime("%H:%M:%S.%f")
    return text[:9 + digits] if digits else text[:8]


def parse_time(text, start_ns):
    """A time on the command line, as ns since the epoch: "+12.5" (seconds from the bag's start), or a
    Korean local clock "HH:MM:SS[.f]" on the bag's start date (the next day when earlier than the start
    by more than 12 h)."""
    text = text.strip()
    if text.startswith("+") or re.fullmatch(r"-?\d+(\.\d+)?", text):
        return start_ns + int(round(float(text) * 1e9))
    match = re.fullmatch(r"(\d{1,2}):(\d{2}):(\d{2}(?:\.\d+)?)", text)
    if not match:
        raise ValueError(f"not a time: {text!r} (+seconds from the start or HH:MM:SS[.f])")
    day = datetime.fromtimestamp(start_ns / 1e9, KST).replace(hour=0, minute=0, second=0, microsecond=0)
    seconds = int(match.group(1)) * 3600 + int(match.group(2)) * 60 + float(match.group(3))
    t = day + timedelta(seconds=seconds)
    ns = int(round(t.timestamp() * 1e6)) * 1000
    if ns < start_ns - 12 * 3600 * 10**9:
        ns += 24 * 3600 * 10**9
    return ns


def parse_route_at(items, start_ns):
    """--route-at entries "TIME=FILE" (FILE "none": no route from then on) in time order, as
    (ns, path or None). TIME as parse_time."""
    out = []
    for item in items:
        when, sep, path = item.partition("=")
        if not sep or not path:
            raise ValueError(f"--route-at needs TIME=FILE: {item!r}")
        out.append((parse_time(when, start_ns), None if path.strip().lower() == "none" else path.strip()))
    out.sort(key=lambda e: e[0])
    return out


def seed_from_follow_log(text):
    """Where the live provider took its first placement (ROS world x, y), from its log's first
    "map: synchronous open for (x,z)" line (game x, z = ROS x, -y, rounded to metres). None without one."""
    match = re.search(r"map: synchronous open for \((-?\d+(?:\.\d+)?),(-?\d+(?:\.\d+)?)\)", text)
    if not match:
        return None
    return float(match.group(1)), -float(match.group(2))


ARMED_OFFSET = re.compile(r"^(\d\d:\d\d:\d\d(?:\.\d+)?) Driving armed;.*? autopilot at the limit( \+(\d+(?:\.\d+)?) %)?( \+(\d+(?:\.\d+)?) km/h)?", re.M)


def offset_from_drive_log(text, clock=None):
    """The autopilot's offset (unit "percent" or "kmh", value) from drive.log's "Driving armed; ... autopilot at the
    limit +9 %, at most 90 km/h." lines (no "+" part: percent 0): the last line at or before clock ("HH:MM:SS[.f]"
    local, the log's own day), else the first. None without such a line."""
    rows = [(m.group(1), ("percent", float(m.group(3))) if m.group(3) else ("kmh", float(m.group(5))) if m.group(5) else ("percent", 0.0))
            for m in ARMED_OFFSET.finditer(text)]
    if not rows:
        return None
    before = [r for r in rows if clock is None or r[0] <= clock]
    return (before or rows)[-1 if before else 0][1]


def parse_offset(text):
    """--speed-offset "9%", "9 %" or "10km/h" as (unit, value)."""
    match = re.fullmatch(r"\s*(\d+(?:\.\d+)?)\s*(%|km/h)\s*", text)
    if not match:
        raise ValueError(f"--speed-offset needs a number with % or km/h: {text!r}")
    return ("percent" if match.group(2) == "%" else "kmh"), float(match.group(1))


def parse_seed(text):
    """--seed "x,y" (ROS world) as a pair."""
    values = [float(v) for v in text.split(",")]
    if len(values) != 2:
        raise ValueError(f"--seed needs x,y: {text!r}")
    return values[0], values[1]


def unavailable_route(reason="no route", revision=1):
    """A route file without a route, as the provider writes it when the game has none (the planner then
    has no destination, the walker its default exits)."""
    return {"frame_id": "world", "source": "game", "revision": revision, "unavailable": reason}


# ---- switches -----------------------------------------------------------------------------------

def switch_names(spec):
    """The planner switches of a combination: "rules" (the launcher's traffic rules switch: all of
    RULE_SWITCHES), "off" (none; the planner still commands the turn signal), or a comma list of
    RULE_SWITCHES names."""
    spec = spec.strip()
    if spec == "rules":
        return list(RULE_SWITCHES)
    if spec in ("off", "none", ""):
        return []
    names = [n.strip() for n in spec.split(",") if n.strip()]
    unknown = [n for n in names if n not in RULE_SWITCHES]
    if unknown:
        raise ValueError(f"unknown switch {unknown}; known: {', '.join(RULE_SWITCHES)} (or rules, off)")
    return [n for n in RULE_SWITCHES if n in names]


def switches_from_planner_log(line):
    """The stop switches a planner ran with, from its first log line ("Planner (...): ..., traffic lights
    on, barriers on, destination on, junction yields shown only, ..."). Only the kinds that line names;
    an older planner's "traffic lights shown only (signals:=false)" gives []."""
    names = []
    for words, name in (("traffic lights on", "signals"), ("barriers on", "barriers"), ("destination on", "destination_stop"),
                        ("stop signs on", "stop_signs"),
                        ("junction turn signals on", "turn_blinkers"), ("paid -> /ets2/planning/activate", "toll_activate")):
        if words in line:
            names.append(name)
    return [n for n in RULE_SWITCHES if n in names]


# ---- bag messages -----------------------------------------------------------------------------

def pose_from_cdr(data):
    """(x, y, z, yaw) of a geometry_msgs/PoseStamped in CDR (little endian): the encapsulation header,
    the stamp, the frame id, then the pose's 7 doubles aligned to 8 (from after the header)."""
    if len(data) < 12 or data[1] != 1:
        raise ValueError("not a little-endian CDR message")
    q = 4 + 8
    n = struct.unpack_from("<I", data, q)[0]
    q += 4 + n
    q = 4 + ((q - 4 + 7) // 8) * 8
    x, y, z, qx, qy, qz, qw = struct.unpack_from("<7d", data, q)
    return x, y, z, math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def snapshot_line(x, y, z, yaw):
    """One snapshot line for the provider's --snapshot - (its SDK placement): game position
    (x, height, -y) and heading in turns, 0 facing -z (ROS +y), counterclockwise."""
    heading = (math.degrees(yaw) - 90.0) / 360.0
    return json.dumps({"sdk": {"truck.world.placement": {"value": {
        "position_m": [round(x, 4), round(z, 4), round(-y, 4)], "euler_rotations": [round(heading, 8), 0, 0]}}}})


# ---- lane files -------------------------------------------------------------------------------

class Lane:
    """A provider lane file's polyline with its arc length (start_s at the first point, as the
    planner's LanePath)."""

    def __init__(self, data):
        self.data = data
        self.path_id = int(data.get("path_id", 0))
        self.start_s = float(data.get("start_s", 0.0))
        self.points = np.asarray(data.get("points", []), dtype=float).reshape(-1, 2)
        steps = np.hypot(*np.diff(self.points, axis=0).T) if len(self.points) > 1 else np.zeros(0)
        self.s = np.concatenate([[0.0], np.cumsum(steps)])
        self.events = data.get("events", [])

    @property
    def end_s(self):
        return self.start_s + (self.s[-1] if len(self.s) else 0.0)

    def project(self, x, y):
        """(s, lateral, inside): the nearest point's arc length (start_s based), the signed distance to
        it (left of the lane positive) and whether it falls between the ends (not clamped to one)."""
        if len(self.points) < 2:
            return math.nan, math.nan, False
        a, b = self.points[:-1], self.points[1:]
        d = b - a
        length2 = np.maximum((d * d).sum(axis=1), 1e-12)
        u = ((x - a[:, 0]) * d[:, 0] + (y - a[:, 1]) * d[:, 1]) / length2
        uc = np.clip(u, 0.0, 1.0)
        px, py = a[:, 0] + uc * d[:, 0], a[:, 1] + uc * d[:, 1]
        dist2 = (x - px) ** 2 + (y - py) ** 2
        i = int(np.argmin(dist2))
        cross = d[i, 0] * (y - a[i, 1]) - d[i, 1] * (x - a[i, 0])
        lateral = math.copysign(math.sqrt(dist2[i]), cross) if cross else 0.0
        inside = not ((i == 0 and u[i] < 0) or (i == len(u) - 1 and u[i] > 1))
        return self.start_s + self.s[i] + uc[i] * math.sqrt(length2[i]), lateral, inside

    def at(self, s):
        """(x, y, heading) at arc length s (start_s based), clamped to the ends."""
        if len(self.points) < 2:
            return math.nan, math.nan, math.nan
        rel = min(max(s - self.start_s, 0.0), self.s[-1])
        i = min(int(np.searchsorted(self.s, rel, side="right")) - 1, len(self.s) - 2)
        seg = self.s[i + 1] - self.s[i]
        f = (rel - self.s[i]) / seg if seg > 0 else 0.0
        (x0, y0), (x1, y1) = self.points[i], self.points[i + 1]
        return x0 + f * (x1 - x0), y0 + f * (y1 - y0), math.atan2(y1 - y0, x1 - x0)


def lateral_distances(points, lane):
    """Distances of points (N x 2) to the lane, only for those whose nearest point is between its ends."""
    out = []
    for x, y in points:
        _, lateral, inside = lane.project(x, y)
        if inside:
            out.append(abs(lateral))
    return np.asarray(out)


def needed_decel(speed_mps, distance_m, margin_m=2.0):
    """v^2 / (2 (d - margin)) as the planner's stop rules (signal_stop.hpp: d front bumper to the stop
    line, margin stop_margin_m): 0 standing, infinite when the line is within the margin while moving."""
    v = max(0.0, speed_mps)
    d = distance_m - margin_m
    if v < 0.1:
        return 0.0
    return v * v / (2 * d) if d > 0 else math.inf


def flow_vehicles(approach, vehicles, lateral_m=2.5, heading_deg=30.0, extend_m=20.0):
    """Vehicles on another flow's approach line (a conflict event's others[].approach: points toward the
    conflict point, the last one it), as the junction yield finds them (junction_flow.hpp): within
    lateral_m of the line extended extend_m past the conflict point, heading within heading_deg of it.
    vehicles: dicts with id, x, y, yaw, speed. Returns (id, distance left to the conflict point (negative
    past it), speed, lateral) sorted by distance."""
    pts = np.asarray(approach, dtype=float).reshape(-1, 2)
    if len(pts) < 2:
        return []
    end_dir = pts[-1] - pts[-2]
    end_dir = end_dir / max(np.hypot(*end_dir), 1e-9)
    pts = np.vstack([pts, pts[-1] + end_dir * extend_m])
    line = Lane({"points": pts.tolist()})
    conflict_s = line.s[-2]
    out = []
    for v in vehicles:
        s, lateral, inside = line.project(v["x"], v["y"])
        if not inside or abs(lateral) > lateral_m:
            continue
        _, _, heading = line.at(s)
        if abs(angle_diff(v["yaw"], heading)) > math.radians(heading_deg):
            continue
        out.append((v["id"], conflict_s - s, v["speed"], lateral))
    return sorted(out, key=lambda e: e[1])


def angle_diff(a, b):
    """a - b wrapped to [-pi, pi)."""
    return (a - b + math.pi) % (2 * math.pi) - math.pi


def polyline_distance(line, x, y):
    """Plan distance from (x, y) to a polyline ([[x, y], ...]); infinite for fewer than two points."""
    pts = np.asarray(line, dtype=float).reshape(-1, 2)
    if len(pts) < 2:
        return math.inf
    a, d = pts[:-1], np.diff(pts, axis=0)
    l2 = (d * d).sum(axis=1)
    t = np.clip(np.where(l2 > 0, ((x - a[:, 0]) * d[:, 0] + (y - a[:, 1]) * d[:, 1]) / np.maximum(l2, 1e-12), 0.0), 0.0, 1.0)
    return float(np.min(np.hypot(x - a[:, 0] - t * d[:, 0], y - a[:, 1] - t * d[:, 1])))


def junction_stop_s(junction, events, lane, standoff_m=3.0, side_margin_m=1.0, truck_half_width_m=1.275, heading_m=5.0,
                    step_m=0.5, match_m=1.0):
    """The planner's stop position at a junction (world.hpp Junction::stop_s with junction_conflict_stops,
    P1-8, P1-13): its stop_line_s; else the farther back of two positions, never before the prefab entry:
    the junction's first conflict point on the lane (the lane file's conflict events of that prefab within
    the junction's span, match_m either side) less its radius and standoff_m (where the game's AI waits);
    and from that point less half the zone, back in step_m steps while a front corner (truck_half_width_m
    either side of the lane point, across the chord heading_m back) is within the lane's half width
    (lane_width_m, 4.5 m without one) plus side_margin_m of another flow's approach line of the junction's
    conflicts; else the entry (s)."""
    if junction.get("stop_line_s") is not None:
        return junction["stop_line_s"]
    conflicts = [e for e in events if e.get("type") == "conflict" and e.get("prefab") == junction.get("prefab")
                 and junction["s"] - match_m <= e.get("s", math.nan) <= junction["s_end"] + match_m]
    if not conflicts or lane is None or len(lane.points) < 2:
        return junction["s"]
    first = min(conflicts, key=lambda c: c["s"])
    flows = [f.get("approach", []) for c in conflicts for f in c.get("others", []) if len(f.get("approach", [])) >= 2]
    radius = first.get("radius_m") or 0.0
    clearance = float(lane.data.get("lane_width_m") or 4.5) / 2 + side_margin_m

    def near(s):
        x, y, h = lane.at(s)
        bx, by, _ = lane.at(s - heading_m)
        if math.hypot(x - bx, y - by) > 0.1:
            h = math.atan2(y - by, x - bx)
        for side in (-1.0, 1.0):
            cx, cy = x - side * truck_half_width_m * math.sin(h), y + side * truck_half_width_m * math.cos(h)
            if any(polyline_distance(f, cx, cy) < clearance for f in flows):
                return True
        return False
    stop = first["s"] - radius / 2
    while stop > junction["s"] and near(stop):
        stop -= step_m
    return max(junction["s"], min(stop, first["s"] - radius - standoff_m))


def blinker_lead_m(speed_mps, before_m=30.0, before_s=3.0):
    """How far before a blinker span's start (front bumper) the planner's junction turn signal comes on
    (junction_flow.hpp junction_blinker, P1-8): max(before_m, before_s * speed)."""
    v = speed_mps if isinstance(speed_mps, (int, float)) and math.isfinite(speed_mps) else 0.0
    return max(before_m, before_s * max(0.0, v))


# ---- the planner's decision text ----------------------------------------------------------------

_LANE_CHANGE = re.compile(r"^lane change (left|right)(?: \(([^)]*)\))?: (.*)$")


def decision_parts(text):
    """The BehaviorStatus decision split into its parts (planning/behavior.hpp Context::end and the
    node's additions): main (the tree's words), light, barrier, toll, destination, stop_sign, junction,
    junction_blinker, limit, other. Each part without its "[shown only]"; shown_only lists the parts
    that had it."""
    parts = {"main": "", "light": "", "barrier": "", "toll": "", "destination": "", "stop_sign": "",
             "junction": "", "junction_blinker": "", "limit": "", "other": [], "shown_only": []}
    pieces = (text or "").split("; ")
    for i, piece in enumerate(pieces):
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
        elif i == 0:
            key = "main"
        if key is None:
            parts["other"].append(piece)
            continue
        parts[key] = piece
        if shown:
            parts["shown_only"].append(key)
    return parts


def main_kind(main):
    """The tree's words as (kind, side, reason, note): kind standby, keep, lane_change, propose_overtake,
    propose_keep_right, held, emergency, other or ""; side -1/0/1."""
    if not main:
        return "", 0, "", ""
    if main.startswith("standby"):
        return "standby", 0, "", ""
    if main == "keep lane":
        return "keep", 0, "", ""
    m = _LANE_CHANGE.match(main)
    if m:
        return "lane_change", -1 if m.group(1) == "left" else 1, m.group(2) or "", m.group(3)
    m = re.match(r"^overtake possible: signal (left|right) to confirm$", main)
    if m:
        return "propose_overtake", -1 if m.group(1) == "left" else 1, "", ""
    if main.startswith("keep right possible"):
        return "propose_keep_right", 1, "", ""
    if " lane change held: " in main:
        return "held", 0, main.split(" lane change held: ")[1], ""
    if main.startswith("emergency"):
        return "emergency", 0, main, ""
    return "other", 0, main, ""


def state_and_reason(part):
    """"stop (red)" -> ("stop", "red"); "yield (clear)" -> ("yield", "clear"); "" -> ("", "")."""
    if not part:
        return "", ""
    m = re.match(r"^(\w+) \((.*)\)$", part)
    return (m.group(1), m.group(2)) if m else (part, "")


def normalized_decision(text):
    """The decision without what the planner has gained since the 2026-12-01 02:30 build (junction yield,
    stop sign, junction turn signal, the toll booth's status, the speed limit ahead, the policy): the
    words both builds write, for comparing a replay with a recording of that build."""
    p = decision_parts(text)
    keep = [p["main"]]
    for key, label in (("light", "traffic light: "), ("barrier", "barrier: ")):
        if p[key]:
            keep.append(label + p[key] + (" [shown only]" if key in p["shown_only"] else ""))
    if p["destination"]:
        keep.append(p["destination"] + (" [shown only]" if "destination" in p["shown_only"] else ""))
    return "; ".join(keep)


# ---- episodes and comparisons -------------------------------------------------------------------

def episodes(samples, gap_s=0.5):
    """Runs of one value in (t, value) samples sorted by t: dicts start, end (the last sample's t),
    value, first and last (sample indexes). A falsy value ends a run and starts none; a sample gap over
    gap_s ends one too."""
    out = []
    current = None
    for i, (t, value) in enumerate(samples):
        if current is not None and (value != current["value"] or t - current["end"] > gap_s):
            out.append(current)
            current = None
        if value and current is None:
            current = {"start": t, "end": t, "value": value, "first": i, "last": i}
        elif current is not None:
            current["end"], current["last"] = t, i
    if current is not None:
        out.append(current)
    return out


def flapping(eps, short_s=2.0, again_s=3.0):
    """Episodes that look like flip-flopping: shorter than short_s, or the same value again within again_s
    of the previous one's end. Returns (episode, why) pairs."""
    out = []
    last_end = {}
    for e in eps:
        why = []
        if e["end"] - e["start"] < short_s:
            why.append(f"{e['end'] - e['start']:.1f} s만 켜짐")
        previous = last_end.get(e["value"])
        if previous is not None and e["start"] - previous < again_s:
            why.append(f"꺼진 지 {e['start'] - previous:.1f} s 만에 다시 켜짐")
        if why:
            out.append((e, ", ".join(why)))
        last_end[e["value"]] = e["end"]
    return out


def change_events(samples):
    """(t, value) at each change of value (the first sample included)."""
    out = []
    last = object()
    for t, value in samples:
        if value != last:
            out.append((t, value))
            last = value
    return out


def match_events(a, b, tol_s=0.3):
    """Pairs events (t, value) of two runs with the same value within tol_s, each used once, nearest
    first. Returns (pairs (ta, tb, value), only_a, only_b)."""
    candidates = sorted(((abs(ta - tb), i, j) for i, (ta, va) in enumerate(a) for j, (tb, vb) in enumerate(b)
                         if va == vb and abs(ta - tb) <= tol_s), key=lambda c: c[0])
    used_a, used_b, pairs = set(), set(), []
    for _, i, j in candidates:
        if i in used_a or j in used_b:
            continue
        used_a.add(i)
        used_b.add(j)
        pairs.append((a[i][0], b[j][0], a[i][1]))
    return (sorted(pairs), [e for i, e in enumerate(a) if i not in used_a],
            [e for j, e in enumerate(b) if j not in used_b])


def value_at(samples, times, t, stale_s=math.inf, default=None):
    """The latest sample value at or before t (times: the samples' t, sorted), default when none or
    older than stale_s."""
    i = int(np.searchsorted(times, t, side="right")) - 1
    if i < 0 or t - times[i] > stale_s:
        return default
    return samples[i][1]


def binned_differences(a, b, t0, t1, dt=0.1, stale_s=0.5):
    """Where run b's (t, value) samples differ from run a's (the reference, e.g. the recording), on a dt
    grid from t0 to t1: each run's latest value, None when older than stale_s. Grid points where a has
    none are not compared. Returns (fraction equal of the compared points, merged intervals (start,
    end, value a, value b) with the first differing pair of each, compared points)."""
    ta = np.asarray([t for t, _ in a]) if a else np.zeros(0)
    tb = np.asarray([t for t, _ in b]) if b else np.zeros(0)
    grid = np.arange(t0, t1, dt)
    equal = compared = 0
    intervals = []
    for t in grid:
        va = value_at(a, ta, t, stale_s)
        if va is None:
            continue
        compared += 1
        vb = value_at(b, tb, t, stale_s)
        if va == vb:
            equal += 1
            continue
        if intervals and intervals[-1][1] >= t - dt * 1.5:
            intervals[-1][1] = t
        else:
            intervals.append([t, t, va, vb])
    return (equal / compared if compared else 1.0), [tuple(i) for i in intervals], compared


def stall_windows(late, min_late_ms=100.0, join_s=0.5):
    """Where the replay published late (late.jsonl rows: t_ns, late_ms): windows of rows over min_late_ms
    whose bag times are within join_s of each other, as dicts start_ns, end_ns, max_late_ms, messages."""
    out = []
    for row in sorted((r for r in late if r["late_ms"] > min_late_ms), key=lambda r: r["t_ns"]):
        if out and row["t_ns"] - out[-1]["end_ns"] <= join_s * 1e9:
            w = out[-1]
            w["end_ns"] = row["t_ns"]
            w["max_late_ms"] = max(w["max_late_ms"], row["late_ms"])
            w["messages"] += 1
        else:
            out.append({"start_ns": row["t_ns"], "end_ns": row["t_ns"], "max_late_ms": row["late_ms"], "messages": 1})
    return out


def in_windows(t_ns, windows, after_s=1.0):
    """The stall window t_ns falls in (or within after_s after its end), else None."""
    for w in windows:
        if w["start_ns"] <= t_ns <= w["end_ns"] + after_s * 1e9:
            return w
    return None


def turn_direction_ok(side, heading_change_deg, straight_deg=15.0):
    """Whether a junction turn signal (side -1 left, 1 right) fits the truck's heading change through the
    junction (left positive): the same sign and more than straight_deg."""
    if abs(heading_change_deg) < straight_deg:
        return False
    return (heading_change_deg > 0) == (side < 0)


def blinker_verdict(side, turn_deg, heading_change_deg, followed, straight_deg=15.0):
    """A junction turn signal against the map and the truck: (ok True/False/None, note in Korean).
    followed: the truck went through the junction on the lane file's path (None: unknown). A turn of the
    map under straight_deg is a diverge or an exit (a right signal for an exit lane): it fits whatever
    the truck's small heading change. A truck that took another way says nothing about the signal."""
    if turn_deg is None:
        return None, "그 깜빡이 구간이 있는 교차로를 차로 파일에서 못 찾음"
    if not followed:
        return None, "트럭이 차로 파일의 그 길로 가지 않아 판단 못 함"
    if abs(turn_deg) < straight_deg:
        return True, "갈림길·출구(지도의 방향 변화가 작음)"
    if (turn_deg > 0) != (side < 0):
        return False, f"지도의 회전 방향({turn_deg:+.0f}°)과 반대쪽 깜빡이"
    if heading_change_deg is None:
        return None, "트럭의 방향 변화를 못 잼"
    if not turn_direction_ok(side, heading_change_deg, straight_deg):
        return False, f"트럭의 실제 방향 변화 {heading_change_deg:+.0f}°와 맞지 않음"
    return True, "회전 방향과 맞음"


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
