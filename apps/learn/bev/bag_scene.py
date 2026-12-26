"""Game drive recording (MCAP, ROS 2 CDR) -> scene samples recorded C7, read without ROS.

    .venv-cuda/Scripts/python -m bev.bag_scene ../../bridge/recordings/20261207-021022-6a40681f [...] --jobs 8

Writes <out>/<recording>/samples.jsonl and samples.meta.json (default out: runs/bev/game). A recording
whose samples.meta.json exists with the same converter version is skipped (--force redoes it); the
files are written under temporary names and renamed at the end.

Time base: the relay's header stamps (paused simulation time). Topics stamped otherwise (the map
files, the planner's) get the simulation time of the latest /clock received before them. A sample
is taken at every 0.5 s of simulation time where a traffic message lies within 0.05 s, the ego pose
covers [t - 1, t + 8] s without a jump, and the sample's own time is the stamp of that traffic message.
SDK states share the traffic frame's stamp regardless of ROS publish order. Asynchronous inputs
also have to arrive by the traffic message. Only targets interpolate across future frames.

Sources, per field (the share of samples that have each one is the meta's "coverage"):
  ego              pose (base_link), vehicle state, wheels (steerable wheels' mean angle), assist
                   (set speed; truck front/rear while armed, it sends 0 otherwise: then the last
                   armed values, before any 4.66 / 2.29 m), powertrain (limit, lever), planner debug or behavior
                   (lane change), trailers + configuration + job target (the trailer)
  route            the current lane file (main, left or right) whose path id the assist names, else
                   the side its lane_source names, else main; all revisions of that path joined,
                   -20 to +120 m around the ego every 2 m; none when the truck is over 15 m from it
  lanes            the current main/left/right lane files, cut at their junction events into road
                   and junction pieces, and the scene's junction curves that no lane file covers;
                   points inside the C10 grid widened by 5 m
  objects*         ground truth traffic within 130 m; ids are tracks (a game id seen again after 2 s
                   or after an implausible jump is a new track). The player's own job trailer standing
                   uncoupled is object id 0 (kind 4). objects_future_info: {"id": [length, width,
                   kind]} for every id of objects_future (also those that enter later)
  stop             /ets2/planning/stop (distance from the front bumper by the stop line's s on its
                   path), else the planner debug's stop in force
  lights           the followed lane file's traffic_light events with the semaphores' states;
                   light_ids / semaphore_ids: the (prefab uid, number) key of each row
  junctions        the followed lane file's junction and conflict events
  goal             the game route file's polyline and goal
  decision/teacher behavior decision; debug want_side and the yield's stop
  semaphores       ground truth semaphores within 150 m
  scene_lines      /ets2/map/scene lines inside the widened grid
  static           the yard library (C8 rule by position) when the truck is within a yard's bbox + 20 m
Extra per sample: stamp_s (simulation time), pose (world x, y, yaw of base_link), log_time / clock (traffic receipt time in the bag).
"""
import argparse
import bisect
import datetime
import json
import math
import os
import pathlib
import subprocess
import time

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

from bev import run_recordings

CONVERTER_VERSION = 7
HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[2]
DEFAULT_OUT = HERE.parent / "runs" / "bev" / "game"
YARDS = ROOT / "bridge" / "recordings" / "yards"

GRID_S = 0.5
SNAP_TOL_S = 0.05
FUTURE_STEP_S, FUTURE_S = 0.1, 8.0
PAST_STEP_S, PAST_S = 0.5, 1.0
OBJ_FUTURE_STEP_S, OBJ_FUTURE_S = 0.5, 6.0
OBJECT_RADIUS_M = 130.0
BOX = (-40.0, 120.0, -40.0, 40.0)
BOX_MARGIN_M = 5.0
SEMAPHORE_RADIUS_M = 150.0
FOLLOWED_MAX_M = 15.0
FUTURE_DROP_M = 200.0
JUNCTION_AHEAD_M = 150.0
LIGHT_RANGE_M = (-5.0, 250.0)
STATE_STALE_S = 1.0
POSE_JUMP_M = 30.0
TRACK_GAP_S = 2.0
LANE_STEP_M = 2.0

TRACTOR_WIDTH_M = 2.5
TRUCK_FRONT_M, TRUCK_REAR_M = 4.66, 2.29
TRAILER_LENGTH_M = 13.6
TRAILER_WIDTH_M = 2.55
KINGPIN_TO_REAR_M = 12.111

T_CLOCK = "/clock"
T_POSE = "/ets2/ground_truth/ego/pose"
T_VEHICLE = "/ets2/vehicle/state"
T_TRAFFIC = "/ets2/ground_truth/traffic"
T_SEMAPHORES = "/ets2/ground_truth/semaphores"
T_TRAILERS = "/ets2/vehicle/trailers"
T_TRAILER_POSE = "/ets2/ground_truth/trailer/pose"
T_CONFIG = "/ets2/vehicle/configuration"
T_SENSORS = "/ets2/sensors/config"
T_WHEELS = "/ets2/wheels/state"
T_ASSIST = "/ets2/drive/assist"
T_POWERTRAIN = "/ets2/vehicle/powertrain"
T_JOB_TARGET = "/ets2/game/job_target"
T_STOP = "/ets2/planning/stop"
T_BEHAVIOR = "/ets2/planning/behavior"
T_PDEBUG = "/ets2/planning/debug"
T_MAIN, T_LEFT, T_RIGHT = "/ets2/map/lane_file/main", "/ets2/map/lane_file/left", "/ets2/map/lane_file/right"
T_ROUTE, T_SCENE = "/ets2/map/route", "/ets2/map/scene"
LANE_TOPICS = {T_MAIN: 0, T_LEFT: -1, T_RIGHT: 1}
FRAME_TOPICS = (T_SEMAPHORES, T_WHEELS, T_POWERTRAIN)
LATEST_TOPICS = (T_STOP, T_BEHAVIOR, T_PDEBUG, T_JOB_TARGET, T_CONFIG, T_SENSORS, T_ASSIST, *FRAME_TOPICS)
JSON_TOPICS = (T_MAIN, T_LEFT, T_RIGHT, T_ROUTE, T_SCENE)

STOP_KINDS = {"traffic_light": 1, "barrier": 2, "destination": 3, "yield": 4, "stop_sign": 5, "obstacle": 6}
FSM_NAMES = {"Signal": "signal", "WaitGap": "wait_gap", "Execute": "execute"}


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def header_stamp(data):
    """The std_msgs/Header stamp at the start of a CDR message (after the 4-byte encapsulation)."""
    sec = int.from_bytes(data[4:8], "little", signed=True)
    nsec = int.from_bytes(data[8:12], "little")
    return sec + nsec * 1e-9


def cdr_string(data):
    """A std_msgs/String payload."""
    n = int.from_bytes(data[4:8], "little")
    return data[8:8 + max(0, n - 1)].decode("utf-8", errors="replace")


def r2(v, step=0.01):
    return None if v is None or not math.isfinite(v) else round(round(v / step) * step, 6)


def fnum(v, default=math.nan):
    try:
        v = float(v)
    except (TypeError, ValueError):
        return default
    return v if math.isfinite(v) else default


def hexid(v):
    return format(int(v), "x")


class Frame:
    """The ego frame at one instant: world -> ego (x forward, y left)."""

    def __init__(self, x, y, yaw):
        self.x, self.y, self.yaw = x, y, yaw
        self.c, self.s = math.cos(yaw), math.sin(yaw)

    def pts(self, xy):
        xy = np.asarray(xy, float).reshape(-1, 2)
        dx, dy = xy[:, 0] - self.x, xy[:, 1] - self.y
        return np.stack([dx * self.c + dy * self.s, -dx * self.s + dy * self.c], 1)

    def pt(self, x, y):
        dx, dy = x - self.x, y - self.y
        return dx * self.c + dy * self.s, -dx * self.s + dy * self.c

    def heading(self, yaw):
        return wrap(yaw - self.yaw)


# ---- Polylines ------------------------------------------------------------------------------------
def cumlen(p):
    return np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))]) if len(p) else np.zeros(0)


def project(p, xy, heading=None, reach=0.):
    """Arc length (along p from its first point) of the point of polyline p nearest to xy, and the distance."""
    if len(p) < 2:
        return math.nan, math.inf
    a, b = p[:-1], p[1:]
    d = b - a
    l2 = np.maximum((d * d).sum(1), 1e-18)
    u = np.clip(((xy - a) * d).sum(1) / l2, 0, 1)
    foot = a + u[:, None] * d
    dist = np.hypot(*(foot - xy).T)
    k = int(np.argmin(dist))
    if heading is not None:
        c, s = math.cos(heading), math.sin(heading)
        dx, dy = d.T
        aligned = (dx*c + dy*s > np.abs(dx*s - dy*c)) & (dist <= reach)
        if aligned.any():
            k = int(np.argmin(np.where(aligned, dist, np.inf)))
    return float(cumlen(p)[k] + u[k] * math.sqrt(l2[k])), float(dist[k])


def in_box(pts):
    """Ego-frame points inside the C10 grid widened by BOX_MARGIN_M."""
    pts = np.asarray(pts, float).reshape(-1, 2)
    m = BOX_MARGIN_M
    return (pts[:, 0] >= BOX[0] - m) & (pts[:, 0] <= BOX[1] + m) & (pts[:, 1] >= BOX[2] - m) & (pts[:, 1] <= BOX[3] + m)


def box_runs(pts):
    """The runs of at least two consecutive points of a polyline inside the widened grid."""
    pts = np.asarray(pts, float).reshape(-1, 2)
    if len(pts) < 2:
        return []
    keep = in_box(pts)
    out = []
    for run in np.split(np.arange(len(pts)), np.flatnonzero(np.diff(keep.astype(int)) != 0) + 1):
        if len(run) >= 2 and keep[run[0]]:
            out.append(pts[run])
    return out


def densify(p, step=LANE_STEP_M):
    """A polyline with points added so that no segment is longer than step (same shape)."""
    p = np.asarray(p, float).reshape(-1, 2)
    if len(p) < 2:
        return p
    n = np.maximum(1, np.ceil(np.hypot(*np.diff(p, axis=0).T) / step)).astype(int)
    if (n == 1).all():
        return p
    parts = [p[k] + (p[k + 1] - p[k]) * (np.arange(n[k]) / n[k])[:, None] for k in range(len(p) - 1)]
    return np.vstack(parts + [p[-1:]])


def resample(p, s, s_from, s_to, step=LANE_STEP_M):
    """Points of polyline p (arc lengths s) every step from s_from to s_to, clipped to p."""
    lo, hi = max(s_from, s[0]), min(s_to, s[-1])
    if hi < lo:
        return np.zeros((0, 2))
    q = np.arange(lo, hi + 1e-9, step)
    if len(q) == 0 or q[-1] < hi - 1e-6:
        q = np.append(q, hi)
    return np.stack([np.interp(q, s, p[:, 0]), np.interp(q, s, p[:, 1])], 1)


class LanePath:
    """One provider path id, its revisions joined: points by path arc length, events by s. A revision
    number that does not grow is a restarted provider reusing the id: the path starts over."""

    def __init__(self, path_id):
        self.path_id = path_id
        self.s = np.zeros(0)
        self.p = np.zeros((0, 2))
        self.events = []
        self.width = 4.5
        self.limit = -1.0
        self.revision = -1
        self.ego_s = None

    def add(self, content):
        pts = np.asarray([q[:2] for q in content.get("points") or []], float).reshape(-1, 2)
        if len(pts) < 2:
            return
        start = fnum(content.get("start_s"), 0.0)
        revision = int(fnum(content.get("revision"), 0))
        if revision <= self.revision:
            self.s, self.p, self.events = np.zeros(0), np.zeros((0, 2)), []
            self.ego_s = None
        self.revision = revision
        s = start + cumlen(pts)
        keep = self.s < start - 0.01
        self.s = np.concatenate([self.s[keep], s])
        self.p = np.concatenate([self.p[keep], pts])
        self.events = [e for e in self.events if fnum(e.get("s")) < start - 0.01] + list(content.get("events") or [])
        self.width = fnum(content.get("lane_width_m"), 4.5)
        self.limit = fnum(content.get("speed_limit_mps"), -1.0)

    def locate(self, frame):
        """Follow the same stretch of road through a crossing, as in LanePath::ego_projection."""
        if len(self.p) < 2:
            return math.nan, math.inf
        xy = np.array([frame.x, frame.y])
        pts, stations, heading = self.p, self.s, frame.yaw
        s = self.ego_s
        if s is not None and self.s[0] <= s <= self.s[-1] and np.linalg.norm(xy - self.at(s)) < 100:
            lo = max(0, self.s.searchsorted(s - 20) - 1)
            hi = self.s.searchsorted(s + 100, side="right") + 1
            pts, stations, heading = self.p[lo:hi], self.s[lo:hi], None
        local, dist = project(pts, xy, heading, 1.6 * self.width)
        station = float(np.interp(local, cumlen(pts), stations))
        self.ego_s = station if dist <= FOLLOWED_MAX_M else None
        return station, dist

    def at(self, s):
        return float(np.interp(s, self.s, self.p[:, 0])), float(np.interp(s, self.s, self.p[:, 1]))

    def limit_at(self, s):
        best, out = -math.inf, self.limit
        for e in self.events:
            if e.get("type") == "speed_limit" and best < fnum(e.get("s")) <= s:
                best, out = fnum(e.get("s")), fnum(e.get("limit_mps"), -1.0)
        return out if out > 0 else -1.0


# ---- Reading --------------------------------------------------------------------------------------
class Bag:
    """Everything a recording gives, read in one pass."""

    def __init__(self, path):
        self.path = pathlib.Path(path)
        files = list((self.path / "bag").glob("*.mcap"))
        if len(files) != 1:
            raise ValueError(f"expected one MCAP in {self.path / 'bag'}, found {len(files)}")
        self.file = files[0]
        self.counts = {}
        self.factory = DecoderFactory()
        self.decoders = {}
        self.read()

    def decode(self, schema, channel, data):
        topic = channel.topic
        if topic not in self.decoders:
            self.decoders[topic] = self.factory.decoder_for(channel.message_encoding, schema)
        return self.decoders[topic](data)

    def read(self):
        pose, vehicle, trailers = [], [], []
        grid = {}
        latest = {t: [] for t in LATEST_TOPICS}
        json_msgs = {t: [] for t in JSON_TOPICS}
        clock_sim = None
        with open(self.file, "rb") as fh:
            reader = make_reader(fh)
            summary = reader.get_summary()
            self.start_ns = summary.statistics.message_start_time
            self.end_ns = summary.statistics.message_end_time
            counts = summary.statistics.channel_message_counts
            self.counts = {ch.topic: counts.get(cid, 0) for cid, ch in summary.channels.items()}
            for schema, channel, msg in reader.iter_messages():
                topic, data = channel.topic, msg.data
                log = msg.log_time / 1e9
                if topic == T_CLOCK:
                    clock_sim = int.from_bytes(data[4:8], "little", signed=True) + int.from_bytes(data[8:12], "little") * 1e-9
                elif topic == T_POSE:
                    m = self.decode(schema, channel, data)
                    p = m.pose
                    pose.append((header_stamp(data), p.position.x, p.position.y, yaw_of(p.orientation)))
                elif topic == T_VEHICLE:
                    m = self.decode(schema, channel, data)
                    vehicle.append((header_stamp(data), m.speed_mps, m.acceleration_base_mps2[0], m.angular_velocity_base_radps[2]))
                elif topic == T_TRAILERS:
                    m = self.decode(schema, channel, data)
                    row = [header_stamp(data), 0.0, math.nan, math.nan, math.nan, math.nan]
                    for tr in m.trailers:
                        if tr.connected_available and tr.connected and tr.pose_available:
                            if tr.index == 0:
                                row[1:5] = 1.0, tr.yaw_rad, tr.position_m[0], tr.position_m[1]
                            elif tr.index == 1:
                                row[5] = tr.yaw_rad
                    trailers.append(row)
                elif topic == T_TRAFFIC:
                    stamp = header_stamp(data)
                    g = round(stamp / GRID_S)
                    err = abs(stamp - g * GRID_S)
                    if err <= SNAP_TOL_S and (g not in grid or err < grid[g][0]):
                        grid[g] = (err, stamp, log, schema, channel, data)
                elif topic in latest or topic in json_msgs:
                    sim = clock_sim
                    if topic in FRAME_TOPICS:
                        sim = header_stamp(data)
                        # Frames can only be used within one tolerance before a traffic stamp,
                        # itself at most one tolerance either side of the regular grid.
                        offset = sim - round(sim / GRID_S) * GRID_S
                        if not -2 * SNAP_TOL_S <= offset <= SNAP_TOL_S or (latest[topic] and latest[topic][-1][0] == sim):
                            continue
                    elif topic == T_ASSIST:
                        sim = header_stamp(data)
                    if topic in latest:
                        latest[topic].append((sim, log, schema, channel, data))
                    else:
                        json_msgs[topic].append((sim, log, data))
        self.pose = frame_series(pose, 4)
        self.pose[:, 3] = np.unwrap(self.pose[:, 3])
        self.vehicle = frame_series(vehicle, 4)
        self.trailers = frame_series(trailers, 6)
        self.grid = grid
        self.received = {stamp: log for _, stamp, log, *_ in grid.values()}
        fill = self.pose[0, 0] if len(self.pose) else 0.0
        for topic, rows in latest.items():
            latest[topic] = [((s if s is not None else fill),) + tuple(r) for s, *r in rows]
            if topic in FRAME_TOPICS or topic == T_ASSIST:
                latest[topic].sort(key=lambda r: r[0])
        for topic, rows in json_msgs.items():
            json_msgs[topic] = [((s if s is not None else fill),) + tuple(r) for s, *r in rows]
        self.latest = latest
        self.json = json_msgs

    def traffic_frame(self, g):
        hit = self.grid.get(g)
        if hit is None:
            return None, None
        _, stamp, _, schema, channel, data = hit
        return self.decode(schema, channel, data), stamp


def frame_series(rows, width):
    # During a pause the relay repeats the last game stamp with unavailable trailer
    # poses. The first sample at each stamp belongs to the moving game clock.
    values = np.asarray(rows, float).reshape(-1, width)
    _, first = np.unique(values[:, 0], return_index=True)
    return np.asfortranarray(values[first])


class Latest:
    """The newest message of a topic at or before a simulation time (decoded once)."""

    def __init__(self, bag, topic, decode=True):
        self.bag, self.rows, self.decode = bag, bag.latest.get(topic, []), decode
        self.same_frame = topic in FRAME_TOPICS
        self.times = [r[0] for r in self.rows]
        self.cache = {}

    def at(self, t, stale=None):
        k = bisect.bisect_right(self.times, t) - 1
        if not self.same_frame:
            cutoff = self.bag.received.get(t, math.inf)
            while k >= 0 and self.rows[k][1] > cutoff:
                k -= 1
        if k < 0 or (stale is not None and t - self.times[k] > stale):
            return None
        if k not in self.cache:
            sim, log, schema, channel, data = self.rows[k]
            self.cache = {k: self.bag.decode(schema, channel, data) if self.decode else cdr_string(data)}
        return self.cache[k]


class JsonStream:
    """A JSON file topic: the content at or before a simulation time, every version applied in order."""

    def __init__(self, rows):
        self.rows = rows
        self.k = 0
        self.current = None

    def advance(self, t, received, on_version=None):
        while self.k < len(self.rows) and self.rows[self.k][0] <= t and self.rows[self.k][1] <= received:
            d = json.loads(cdr_string(self.rows[self.k][2]))
            self.current = d.get("content") if d.get("exists") else None
            if on_version is not None:
                on_version(self.current)
            self.k += 1
        return self.current


# ---- Traffic -------------------------------------------------------------------------------------
def classify(kinds, ids, towed, lengths):
    """C7 kinds: 0 car, 1 heavy (trucks, buses, trams and train cars), 2 trailer (also a car's
    caravan or boat trailer), 3 parked vehicle, 4 parked trailer."""
    index = {int(i): k for k, i in enumerate(ids)}
    out = []
    for k in range(len(ids)):
        r, seen = k, 0
        while int(towed[r]) and int(towed[r]) in index and seen < 16:
            r = index[int(towed[r])]
            seen += 1
        kind, root = kinds[k], kinds[r]
        if root.startswith(("train", "tram")) or kind.startswith(("train", "tram")):
            out.append(1)
        elif kind == "parked_vehicle":
            out.append(3)
        elif kind == "parked_trailer":
            out.append(4)
        elif kind.startswith("trailer"):
            out.append(4 if root.startswith("parked") else 2)
        elif "truck" in kind or lengths[k] >= 8.0:
            out.append(1)
        else:
            out.append(0)
    return out


class Tracks:
    """Game traffic ids -> episode track ids (a new track after a gap or an implausible jump)."""

    def __init__(self):
        self.last = {}
        self.next = 1

    def assign(self, t, ids, x, y, v):
        out = np.zeros(len(ids), np.int64)
        for k, raw in enumerate(ids):
            raw = int(raw)
            prev = self.last.get(raw)
            if prev is not None:
                track, t0, x0, y0 = prev
                gap = t - t0
                jump = math.hypot(x[k] - x0, y[k] - y0)
                if gap > TRACK_GAP_S or jump > 5.0 + 3.0 * abs(v[k]) * max(gap, 0.05) + 40.0 * max(gap, 0.05):
                    prev = None
            if prev is None:
                track = self.next
                self.next += 1
            out[k] = track
            self.last[raw] = (track, t, x[k], y[k])
        return out


def traffic_arrays(m):
    n = len(m.id)
    def arr(name, default=math.nan):
        v = getattr(m, name, ())
        return np.asarray(v, float) if len(v) == n else np.full(n, default)
    kinds = list(m.kind) if len(getattr(m, "kind", ())) == n else [""] * n
    towed = np.asarray(m.towed_by, np.uint64) if len(getattr(m, "towed_by", ())) == n else np.zeros(n, np.uint64)
    out = {"id": np.asarray(m.id, np.uint64), "x": arr("x"), "y": arr("y"), "yaw": arr("yaw"), "v": arr("speed_mps", 0.0),
           "length": arr("length_m"), "width": arr("width_m"), "a": arr("accel_mps2")}
    out["kind"] = np.asarray(classify(kinds, out["id"], towed, out["length"]), np.int64)
    return out


# ---- Yards ---------------------------------------------------------------------------------------
class Yards:
    def __init__(self, root=YARDS):
        self.folder = None
        self.items = []
        if not root.is_dir():
            return
        folders = sorted(p for p in root.iterdir() if p.is_dir() and ".old-" not in p.name and ".tmp-" not in p.name)
        if not folders:
            return
        self.folder = folders[-1]
        index = json.loads((self.folder / "index.json").read_text(encoding="utf-8"))
        self.items = index.get("yards", [])
        self.cache = {}

    def find(self, x, y, margin=20.0):
        best, best_d = None, math.inf
        for item in self.items:
            b = item.get("bbox")
            if not b or not (b[0] - margin <= x <= b[2] + margin and b[1] - margin <= y <= b[3] + margin):
                continue
            cp = item.get("company_point") or [x, y]
            d = math.hypot(cp[0] - x, cp[1] - y)
            if d < best_d:
                best, best_d = item, d
        if best is None:
            return None
        name = best["file"]
        if name not in self.cache:
            self.cache[name] = json.loads((self.folder / name).read_text(encoding="utf-8"))
        return self.cache[name]


# ---- Converter -----------------------------------------------------------------------------------
def double_trailer(trailers, c, hitch):
    """SDK axle centres and the scs_box asset shapes used by control::configured_rig."""
    first, last = sorted(trailers, key=lambda tr: tr.index)
    if not (first.index == 0 and last.index == 1 and first.id.startswith("scs_box.")
            and first.chain_type == "b_double" and last.id == "scs_box.insulated"):
        return None
    links = []
    for tr in (first, last):
        pin = float(tr.hook_position_m[0])
        wheels = [x for x, sim, steer in zip(tr.wheel_x_m, tr.wheel_simulated, tr.wheel_steerable)
                  if sim and not steer and math.isfinite(x)]
        if not tr.hook_available or not math.isfinite(pin) or not wheels or pin <= np.mean(wheels):
            return None
        links.append((pin, pin - float(np.mean(wheels))))
    (p, l2), (q, l3) = links
    return dict(c_m=c, l2_m=l2, length_m=7.82, width_m=2.5, half_width_m=1.25,
                front_m=3.91585-p, rear_m=3.90415+p,
                chassis=dict(front_m=6.61279-p, rear_m=4.21338+p, half_width_m=.70),
                second=dict(c_m=p-l2+3.447366, l2_m=l3, hitch=hitch, front_m=6.65385-q,
                            rear_m=7.00615+q, half_width_m=1.25))


def observed(rows, t):
    k = np.searchsorted(rows[:, 0], t, side="right") - 1
    return rows[k] if k >= 0 else None


class Converter:
    def __init__(self, bag, yards, *, object_horizon=OBJ_FUTURE_S):
        self.object_horizon = object_horizon
        self.bag, self.yards = bag, yards
        b = bag
        self.paths = {}
        self.side_path = {0: None, -1: None, 1: None}
        self.lane_streams = {topic: JsonStream(b.json[topic]) for topic in LANE_TOPICS}
        self.route_stream = JsonStream(b.json[T_ROUTE])
        self.scene_stream = JsonStream(b.json[T_SCENE])
        self.stop = Latest(b, T_STOP)
        self.behavior = Latest(b, T_BEHAVIOR)
        self.pdebug = Latest(b, T_PDEBUG, decode=False)
        self.job_target = Latest(b, T_JOB_TARGET)
        self.config = Latest(b, T_CONFIG)
        self.sensors = Latest(b, T_SENSORS, decode=False)
        self.assist = Latest(b, T_ASSIST)
        self.power = Latest(b, T_POWERTRAIN)
        self.wheels = Latest(b, T_WHEELS)
        self.semaphores = Latest(b, T_SEMAPHORES)
        self.sensor_config = None
        self.steerable = [0, 1]
        self.tracks = Tracks()
        self.front, self.rear = TRUCK_FRONT_M, TRUCK_REAR_M
        self.snaps = {}
        self.stats = {"skipped_no_traffic": 0, "skipped_pose": 0, "missing_future_snapshots": 0, "objects": 0,
                      "objects_by_kind": {}}
        self.coverage = {}

    def steerable_wheels(self, t):
        config = self.sensors.at(t)
        if config != self.sensor_config:
            self.sensor_config = config
            try:
                wheels = json.loads(config)["vehicle"]["wheels"]
                self.steerable = [w["index"] for w in wheels if w.get("steerable")]
            except (ValueError, KeyError, TypeError):
                self.steerable = [0, 1]
        return self.steerable

    # Interpolation is for future labels, including trailer articulation between recorded frames.
    def ego_at(self, t):
        p = self.bag.pose
        x = float(np.interp(t, p[:, 0], p[:, 1]))
        y = float(np.interp(t, p[:, 0], p[:, 2]))
        yaw = float(np.interp(t, p[:, 0], p[:, 3]))
        return x, y, yaw

    def vehicle_at(self, t):
        v = self.bag.vehicle
        if not len(v):
            return math.nan, math.nan, math.nan
        return tuple(float(np.interp(t, v[:, 0], v[:, k])) for k in (1, 2, 3))

    def trailer_at(self, t, second=False, *, future=False):
        col = 5 if second else 2
        if not future:
            row = observed(self.bag.trailers, t)
            if row is None or t - row[0] > 0.2 or row[1] < 0.5 or not math.isfinite(row[col]):
                return None
            return float(row[col])
        tr = self.bag.trailers
        if not len(tr):
            return None
        k = int(np.clip(np.searchsorted(tr[:, 0], t), 0, len(tr) - 1))
        if k > 0 and abs(tr[k - 1, 0] - t) < abs(tr[k, 0] - t):
            k -= 1
        if abs(tr[k, 0] - t) > 0.2 or tr[k, 1] < 0.5 or not math.isfinite(tr[k, col]):
            return None
        lo = max(0, k - 1)
        hi = min(len(tr) - 1, k + 1)
        if math.isfinite(tr[lo, col]) and math.isfinite(tr[hi, col]) and tr[hi, 0] > tr[lo, 0]:
            yaw = tr[lo, col] + wrap(tr[hi, col] - tr[lo, col]) * (t - tr[lo, 0]) / (tr[hi, 0] - tr[lo, 0])
        else:
            yaw = tr[k, col]
        return float(yaw)

    def pose_ok(self, t0, t1):
        p = self.bag.pose
        if not len(p) or t0 < p[0, 0] or t1 > p[-1, 0]:
            return False
        a, b = np.searchsorted(p[:, 0], t0), np.searchsorted(p[:, 0], t1, side="right")
        seg = p[max(0, a - 1):min(len(p), b + 1)]
        if len(seg) < 2:
            return False
        if np.diff(seg[:, 0]).max() > 0.5:
            return False
        return bool(np.hypot(*np.diff(seg[:, 1:3], axis=0).T).max() < POSE_JUMP_M)

    # Traffic snapshots (decoded once, tracks assigned in time order).
    def traffic(self, g):
        if g in self.snaps:
            return self.snaps[g]
        m, stamp = self.bag.traffic_frame(g)
        snap = None
        if m is not None and m.available:
            a = traffic_arrays(m)
            a["track"] = self.tracks.assign(stamp, a["id"], a["x"], a["y"], a["v"])
            a["stamp"] = stamp
            a["by_track"] = {int(k): i for i, k in enumerate(a["track"])}
            snap = a
        self.snaps[g] = snap
        return snap

    def prefetch(self, g_last):
        for g in range(self.done_g + 1, g_last + 1):
            self.traffic(g)
        self.done_g = max(self.done_g, g_last)
        for old in [k for k in self.snaps if k < g_last - 20]:
            del self.snaps[old]

    # Lane files.
    def on_lane_version(self, side):
        def apply(content):
            if not content or content.get("path_id") is None:
                self.side_path[side] = None
                return
            pid = int(content.get("path_id", -1))
            path = self.paths.setdefault(pid, LanePath(pid))
            path.add(content)
            self.side_path[side] = pid
        return apply

    def samples(self, *, stride=1, history_steps=0):
        """Yield retained grid ticks and their requested context in chronological order."""
        if stride < 1:
            raise ValueError("stride must be positive")
        b = self.bag
        if not len(b.pose):
            return 0
        t_first, t_last = b.pose[0, 0], b.pose[-1, 0]
        g0 = math.ceil((t_first + PAST_S) / GRID_S)
        g1 = math.floor((t_last - FUTURE_S) / GRID_S)
        self.done_g = g0 - 3
        self.t0 = t_first
        for g in range(g0, g1 + 1):
            self.prefetch(g + int(round(self.object_horizon / GRID_S)))
            snap = self.traffic(g)
            if snap is None:
                self.stats["skipped_no_traffic"] += 1
                continue
            t = snap["stamp"]
            received = b.received[t]
            for topic, stream in self.lane_streams.items():
                stream.advance(t, received, self.on_lane_version(LANE_TOPICS[topic]))
            route_file = self.route_stream.advance(t, received)
            scene = self.scene_stream.advance(t, received)
            if (g0-g) % stride > history_steps:
                continue
            if not self.pose_ok(t - PAST_S - 0.1, t + FUTURE_S + 0.05):
                self.stats["skipped_pose"] += 1
                continue
            yield g-g0, self.sample(g, t, snap, route_file, scene)

    def run(self, out_lines, *, stride=1):
        n = 0
        for _, sample in self.samples(stride=stride):
            for key, filled in coverage(sample).items():
                self.coverage[key] = self.coverage.get(key, 0) + int(filled)
            out_lines.append(json.dumps(sample, separators=(",", ":")))
            n += 1
        return n

    def sample(self, g, t, snap, route_file, scene):
        b = self.bag
        ex, ey, eyaw = observed(b.pose, t)[1:4]
        F = Frame(ex, ey, eyaw)
        vehicle = observed(b.vehicle, t)
        v, a, yaw_rate = vehicle[1:4] if vehicle is not None else (math.nan,) * 3
        assist = self.assist.at(t, stale=STATE_STALE_S / 2)
        power = self.power.at(t, stale=SNAP_TOL_S)
        wheels = self.wheels.at(t, stale=SNAP_TOL_S)
        if fnum(getattr(assist, "truck_front_m", math.nan), 0.0) > 0 and fnum(getattr(assist, "truck_rear_m", math.nan), 0.0) < 0:
            self.front, self.rear = float(assist.truck_front_m), -float(assist.truck_rear_m)
        front, rear = self.front, self.rear
        log = b.received[t]
        d = {"v": 3, "t": r2(t - self.t0), "stamp_s": r2(t, 0.001), "pose": [r2(ex), r2(ey), r2(wrap(eyaw), 0.0001)],
             "log_time": r2(log, 0.001),
             "clock": datetime.datetime.fromtimestamp(log).strftime("%H:%M:%S.%f")[:-4] if log else None}

        # Ego.
        trailer_yaw = self.trailer_at(t)
        hitch = wrap(eyaw - trailer_yaw) if trailer_yaw is not None else 0.0
        steer = math.nan
        if wheels is not None:
            idx = list(wheels.index)
            angles = [wheels.steering_angle_rad[idx.index(k)] for k in self.steerable_wheels(t) if k in idx]
            if angles:
                steer = float(np.mean(angles))
        lever = 0
        if power is not None:
            lever = -1 if power.turn_signal_left and not power.turn_signal_right else 1 if power.turn_signal_right and not power.turn_signal_left else 0
        limit = fnum(getattr(power, "speed_limit_mps", math.nan), -1.0)
        debug = None
        raw = self.pdebug.at(t, stale=STATE_STALE_S)
        if raw:
            try:
                debug = json.loads(raw)
            except ValueError:
                debug = None
        lane_change = {"state": "none", "side": 0}
        if debug and isinstance(debug.get("lane_change"), dict):
            fsm = debug["lane_change"].get("fsm") or {}
            state = FSM_NAMES.get(fsm.get("state"), "none")
            lane_change = {"state": state, "side": int(fsm.get("side") or 0) if state != "none" else 0}
        else:
            beh = self.behavior.at(t, stale=STATE_STALE_S)
            if beh is not None and 0 <= beh.fsm_active < len(beh.fsm_state):
                state = FSM_NAMES.get(beh.fsm_state[beh.fsm_active], "none")
                side = 0
                if assist is not None and state != "none":
                    side = int(np.sign(assist.lane_change_active or assist.lane_change_request))
                lane_change = {"state": state, "side": side}
        ego = {"v": r2(v), "a": r2(a), "yaw_rate": r2(yaw_rate, 0.0001), "hitch": r2(hitch, 0.0001), "steer": r2(steer, 0.0001),
               "set_speed": r2(assist.set_speed_mps) if assist is not None and math.isfinite(assist.set_speed_mps) else -1.0,
               "speed_limit": r2(limit) if limit > 0 else -1.0, "lever": lever, "lane_change": lane_change,
               "trailer": self.trailer_fields(t, trailer_yaw) if trailer_yaw is not None else None,
               "size": {"length_m": r2(front + rear), "width_m": TRACTOR_WIDTH_M, "front_m": r2(front), "rear_m": r2(rear)}}
        d["ego"] = ego

        # The followed lane: one of the provider's current files only. drive_speed can hold on to a
        # path id of an earlier provider run (its lane file left on disk), which then is no route.
        followed_side = self.followed_side(assist)
        followed = self.paths.get(self.side_path[followed_side]) if followed_side is not None else None
        ego_s = math.nan
        if followed is not None and len(followed.p) >= 2:
            ego_s, dist = followed.locate(F)
            if dist > FOLLOWED_MAX_M:
                followed, followed_side, ego_s = None, None, math.nan
        else:
            followed, followed_side = None, None
        route = []
        if followed is not None:
            route = F.pts(resample(followed.p, followed.s, ego_s - 20, ego_s + 120)).round(2).tolist()
        d["route"] = route
        d["lanes"] = self.lanes(F, followed, followed_side, scene)

        # Objects.
        objects, listed = [], {}
        for k in range(len(snap["id"])):
            x, y = snap["x"][k], snap["y"][k]
            if not (math.isfinite(x) and math.isfinite(y)) or math.hypot(x - ex, y - ey) > OBJECT_RADIUS_M:
                continue
            lx, ly = F.pt(x, y)
            kind = int(snap["kind"][k])
            self.stats["objects"] += 1
            by_kind = self.stats["objects_by_kind"]
            by_kind[str(kind)] = by_kind.get(str(kind), 0) + 1
            tid = int(snap["track"][k])
            objects.append([r2(lx), r2(ly), r2(F.heading(snap["yaw"][k]), 0.001), r2(snap["v"][k]), r2(snap["length"][k]),
                            r2(snap["width"][k]), r2(snap["a"][k]), kind, tid])
            listed[tid] = k
        objects.extend(self.player_trailer(F, t, trailer_yaw))
        d["objects"] = objects
        past = {}
        for j in range(1, int(round(PAST_S / PAST_STEP_S)) + 1):
            s = self.traffic(g - j)
            if s is None:
                continue
            for tid in listed:
                i = s["by_track"].get(tid)
                if i is None:
                    continue
                lx, ly = F.pt(s["x"][i], s["y"][i])
                past.setdefault(str(tid), []).append([-j * PAST_STEP_S, r2(lx), r2(ly), r2(F.heading(s["yaw"][i]), 0.001), r2(s["v"][i])])
        for rows in past.values():
            rows.sort(key=lambda r: r[0])
        d["objects_past"] = past
        d["objects_future"], d["objects_future_info"] = self.object_future(g, F, ex, ey, listed, snap)
        if any(o[8] == 0 for o in objects):
            rows = []
            for j in range(1, int(round(self.object_horizon / OBJ_FUTURE_STEP_S)) + 1):
                tj = t + j * OBJ_FUTURE_STEP_S
                at = self.player_trailer(F, tj, self.trailer_at(tj, future=True))
                if not at:
                    break
                rows.append([j * OBJ_FUTURE_STEP_S] + at[0][:4])
            d["objects_future"]["0"] = rows
            d["objects_future_info"]["0"] = [TRAILER_LENGTH_M, TRAILER_WIDTH_M, 4]

        # Stops, lights, junctions, goal.
        d["stop"] = self.stop_field(t, F, debug, front)
        lights, light_ids, sem_rows, sem_ids = self.lights_and_semaphores(t, F, followed, ego_s, front, ex, ey)
        d["lights"], d["light_ids"] = lights, light_ids
        d["junctions"] = self.junction_field(F, followed, ego_s)
        d["goal"] = self.goal_field(route_file, F, ex, ey)
        beh = self.behavior.at(t, stale=STATE_STALE_S)
        d["decision"] = beh.decision if beh is not None else ""
        if debug:
            yield_wait = any(s.get("kind") == "yield" and s.get("stop") for s in debug.get("stops") or [])
            d["teacher"] = {"want_side": int((debug.get("lane_change") or {}).get("want_side") or 0), "yield_wait": bool(yield_wait)}
        d["semaphores"], d["semaphore_ids"] = sem_rows, sem_ids
        if scene is not None:
            d["scene_lines"] = self.scene_lines(F, scene, ex, ey)
        d["static"] = self.static_field(F, ex, ey)
        d["future"] = self.ego_future(t, F)
        return d

    def trailer_fields(self, t, trailer_yaw):
        cfg = self.config.at(t)
        c, l2, kp = 0.508, 7.92, 5.066
        if cfg is not None:
            if cfg.hook_available and math.isfinite(cfg.hook_base_m[0]):
                c = -float(cfg.hook_base_m[0])
            if len(cfg.trailers) == 2:
                tail_yaw = self.trailer_at(t, second=True)
                if tail_yaw is not None:
                    pair = double_trailer(cfg.trailers, c, wrap(trailer_yaw - tail_yaw))
                    if pair is not None:
                        return pair
            for tr in cfg.trailers:
                if tr.index == 0 and tr.hook_available and len(tr.wheel_x_m):
                    kp = float(tr.hook_position_m[0])
                    xs = [x for x, lift in zip(tr.wheel_x_m, tr.wheel_liftable) if not lift] or list(tr.wheel_x_m)
                    l2 = kp - float(np.mean(xs))
        rear = KINGPIN_TO_REAR_M
        jt = self.job_target.at(t)
        if jt is not None and jt.trailer_present and jt.trailer_coupled and math.isfinite(jt.parking_reference_local_z_m):
            rear = kp + float(jt.parking_reference_local_z_m)
        return {"c_m": r2(c, 0.001), "l2_m": r2(l2, 0.001), "length_m": TRAILER_LENGTH_M, "width_m": TRAILER_WIDTH_M,
                "front_m": r2(TRAILER_LENGTH_M - rear, 0.001)}

    def player_trailer(self, F, t, coupled_yaw):
        """The player's own job trailer standing uncoupled (job target), as a parked trailer object (id 0)."""
        jt = self.job_target.at(t)
        if jt is None or not jt.trailer_present or jt.trailer_coupled or coupled_yaw is not None:
            return []
        x, y, yaw = jt.trailer_x_m, jt.trailer_y_m, jt.trailer_yaw_rad
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            return []
        kp = 5.066
        rear_from_kp = kp + fnum(jt.parking_reference_local_z_m, KINGPIN_TO_REAR_M - kp)
        centre_x = kp + (TRAILER_LENGTH_M - rear_from_kp) - TRAILER_LENGTH_M / 2
        cx, cy = x + centre_x * math.cos(yaw), y + centre_x * math.sin(yaw)
        if math.hypot(cx - F.x, cy - F.y) > OBJECT_RADIUS_M:
            return []
        lx, ly = F.pt(cx, cy)
        return [[r2(lx), r2(ly), r2(F.heading(yaw), 0.001), 0.0, TRAILER_LENGTH_M, TRAILER_WIDTH_M, 0.0, 4, 0]]

    def followed_side(self, assist):
        """Which current lane file (0 main, -1 left, 1 right) drive_speed follows: the one with the
        assist's path id, else the side its lane_source names, else the main file; None without files."""
        if assist is not None:
            pid = int(assist.lane_path_id)
            for side, current in self.side_path.items():
                if current is not None and current == pid:
                    return side
            source = int(assist.lane_source)
            if source in (-1, 1) and self.side_path.get(source) is not None:
                return source
        return 0 if self.side_path[0] is not None else None

    def lanes(self, F, followed, followed_side, scene):
        out = []
        covered = []
        for side, pid in self.side_path.items():
            path = self.paths.get(pid) if pid is not None else None
            if path is None or len(path.p) < 2:
                continue
            if not in_box(F.pts(path.p)).any():
                continue
            rel = side - followed_side if followed_side is not None else None
            rel = rel if rel in (-1, 0, 1) else None
            pieces = []
            spans = sorted((fnum(e.get("s")), fnum(e.get("s_end"))) for e in path.events if e.get("type") == "junction")
            cuts = [(path.s[0], "road")]
            for s0, s1 in spans:
                if math.isfinite(s0) and math.isfinite(s1) and s1 > s0:
                    cuts.append((s0, "junction"))
                    cuts.append((s1, "road"))
            cuts.sort()
            bounds = [c[0] for c in cuts] + [path.s[-1]]
            for k, (s_from, kind) in enumerate(cuts):
                s_to = bounds[k + 1]
                if s_to <= s_from + 0.5:
                    continue
                for run in box_runs(F.pts(resample(path.p, path.s, s_from, s_to))):
                    pieces.append((kind, run, s_from))
            for n, (kind, pts, s_from) in enumerate(pieces):
                covered.append(pts)
                out.append({"id": f"lf:{path.path_id}:{n}", "rel": rel,
                            "on_route": path is followed, "kind": kind, "width_m": r2(path.width),
                            "speed_limit": r2(path.limit_at(s_from)) if path.limit_at(s_from) > 0 else -1.0,
                            "pts": pts.round(2).tolist()})
        if scene is not None:
            cov = np.concatenate(covered) if covered else np.zeros((0, 2))
            width = followed.width if followed is not None else 4.5
            for line in scene.get("lines") or []:
                if line.get("kind") != "junction":
                    continue
                p = np.asarray([q[:2] for q in line.get("points") or []], float).reshape(-1, 2)
                if len(p) < 2:
                    continue
                for n, pts in enumerate(box_runs(F.pts(densify(p)))):
                    if len(cov):
                        dmin = np.min(np.hypot(pts[:, None, 0] - cov[None, :, 0], pts[:, None, 1] - cov[None, :, 1]), axis=1)
                        if np.mean(dmin < 0.75) >= 0.8:
                            continue
                    out.append({"id": f"j:{line.get('prefab')}:{line.get('curve')}:{n}", "rel": None, "on_route": False,
                                "kind": "junction", "width_m": r2(width), "speed_limit": -1.0, "pts": pts.round(2).tolist()})
        return out

    def object_future(self, g, F, ex, ey, listed, snap):
        steps = int(round(self.object_horizon / OBJ_FUTURE_STEP_S))
        rows, started, ended, info = {}, set(listed), set(), {}
        for tid, k in listed.items():
            rows[tid] = []
            info[tid] = [r2(snap["length"][k]), r2(snap["width"][k]), int(snap["kind"][k])]
        for j in range(1, steps + 1):
            s = self.traffic(g + j)
            if s is None:
                self.stats["missing_future_snapshots"] += 1
                ended |= started
                continue
            present = s["by_track"]
            for tid in list(started - ended):
                if tid not in present:
                    ended.add(tid)
            for tid, i in present.items():
                if tid in ended:
                    continue
                x, y = s["x"][i], s["y"][i]
                if not (math.isfinite(x) and math.isfinite(y)):
                    continue
                r = math.hypot(x - ex, y - ey)
                if tid not in started:
                    if r > OBJECT_RADIUS_M:
                        continue
                    started.add(tid)
                    rows[tid] = []
                    info[tid] = [r2(s["length"][i]), r2(s["width"][i]), int(s["kind"][i])]
                elif r > FUTURE_DROP_M:
                    ended.add(tid)
                    continue
                lx, ly = F.pt(x, y)
                rows[tid].append([j * OBJ_FUTURE_STEP_S, r2(lx), r2(ly), r2(F.heading(s["yaw"][i]), 0.001), r2(s["v"][i])])
        return {str(k): v for k, v in rows.items()}, {str(k): v for k, v in info.items()}

    def stop_field(self, t, F, debug, front):
        if self.stop.rows:
            m = self.stop.at(t, stale=STATE_STALE_S)
            if m is None or not math.isfinite(m.s) or m.reason == 0:
                return {"reason": 0, "distance_m": -1.0}
            for pid, s in [(int(m.path_id), m.s)] + list(zip((int(p) for p in m.other_path_id), m.other_s)):
                path = self.paths.get(pid)
                if path is None or len(path.p) < 2:
                    continue
                ego_s, dist = path.locate(F)
                if dist <= 6.0:
                    return {"reason": int(m.reason), "distance_m": r2(s - ego_s - front, 0.1)}
            if debug:
                for s in debug.get("stops") or []:
                    if s.get("verdict") == "in force":
                        return {"reason": int(m.reason), "distance_m": r2(fnum(s.get("distance_m"), -1.0), 0.1)}
            return {"reason": int(m.reason), "distance_m": -1.0}
        if debug:
            for s in debug.get("stops") or []:
                if s.get("verdict") == "in force":
                    return {"reason": STOP_KINDS.get(s.get("kind"), 0), "distance_m": r2(fnum(s.get("distance_m"), -1.0), 0.1)}
            return {"reason": 0, "distance_m": -1.0}
        return None

    def lights_and_semaphores(self, t, F, followed, ego_s, front, ex, ey):
        sem = self.semaphores.at(t, stale=SNAP_TOL_S)
        states = {}
        rows, ids = [], []
        if sem is not None and sem.available:
            kinds = list(sem.kind)
            for k in range(len(sem.x)):
                key = (hexid(sem.prefab_uid[k]), int(sem.number[k]))
                remaining = sem.time_remaining_s[k] if k < len(sem.time_remaining_s) else math.nan
                states.setdefault(key, (int(sem.state[k]), remaining))
                x, y = sem.x[k], sem.y[k]
                if math.hypot(x - ex, y - ey) > SEMAPHORE_RADIUS_M:
                    continue
                lx, ly = F.pt(x, y)
                rows.append([r2(lx), r2(ly), r2(F.heading(sem.yaw[k]), 0.001), int(kinds[k]), int(sem.state[k]),
                             r2(remaining, 0.1) if math.isfinite(remaining) else -1.0])
                ids.append([key[0], key[1]])
        lights, light_ids = [], []
        if followed is not None and math.isfinite(ego_s):
            for e in followed.events:
                if e.get("type") != "traffic_light":
                    continue
                dist = fnum(e.get("s")) - (ego_s + front)
                if not LIGHT_RANGE_M[0] <= dist <= LIGHT_RANGE_M[1]:
                    continue
                key = (str(e.get("prefab")), int(e.get("semaphore", -1)))
                state, remaining = states.get(key, (-1, math.nan))
                lights.append([r2(dist, 0.1), state, r2(remaining, 0.1) if math.isfinite(remaining) else -1.0])
                light_ids.append([key[0], key[1]])
        return lights, light_ids, (rows if sem is not None else []), ids

    def junction_field(self, F, followed, ego_s):
        if followed is None or not math.isfinite(ego_s):
            return []
        out = []
        conflicts = [e for e in followed.events if e.get("type") == "conflict"]
        for j in followed.events:
            if j.get("type") != "junction":
                continue
            s0, s1 = fnum(j.get("s")), fnum(j.get("s_end"), fnum(j.get("s")))
            if s1 < ego_s or s0 - ego_s > JUNCTION_AHEAD_M:
                continue
            turn = fnum(j.get("turn_deg"), 0.0)
            rows = []
            for k in conflicts:
                ks = fnum(k.get("s"))
                if k.get("prefab") != j.get("prefab") or ks < s0 - 5 or ks > s1 + 5:
                    continue
                x, y = followed.at(min(max(ks, followed.s[0]), followed.s[-1]))
                lx, ly = F.pt(x, y)
                theirs = max([int(o.get("priority", 0)) for o in k.get("others") or []] or [0])
                rows.append([r2(ks - ego_s, 0.1), r2(lx), r2(ly), int(k.get("own_priority", 0)), theirs])
            out.append({"d_m": r2(s0 - ego_s, 0.1), "turn": "left" if turn > 30 else "right" if turn < -30 else "straight",
                        "stop_sign": bool(j.get("stop_sign", False)), "give_way_sign": bool(j.get("give_way_sign", False)),
                        "conflicts": rows, "prefab": j.get("prefab")})
        return out

    def goal_field(self, route_file, F, ex, ey):
        if not route_file or not route_file.get("polyline") or route_file.get("goal") is None:
            return None
        line = np.asarray([p[:2] for p in route_file["polyline"]], float)
        if len(line) < 2:
            return None
        along, _ = project(line, np.array([ex, ey]))
        d_m = cumlen(line)[-1] - along
        gx, gy = F.pt(*route_file["goal"][:2])
        return {"d_m": r2(d_m, 0.1), "x": r2(gx), "y": r2(gy)}

    def scene_lines(self, F, scene, ex, ey):
        out = []
        for line in scene.get("lines") or []:
            p = np.asarray([q[:2] for q in line.get("points") or []], float).reshape(-1, 2)
            if len(p) < 2:
                continue
            for run in box_runs(F.pts(densify(p))):
                item = {"kind": line.get("kind"), "pts": run.round(2).tolist()}
                if line.get("kind") == "junction":
                    item["prefab"], item["curve"] = line.get("prefab"), line.get("curve")
                out.append(item)
        return out

    def static_field(self, F, ex, ey):
        yard = self.yards.find(ex, ey) if self.yards.items else None
        if yard is None:
            return []
        out = []
        for kind, polys in (("yard_outline", yard.get("outlines") or []), ("yard_obstacle", yard.get("obstacles") or [])):
            for poly in polys:
                p = np.asarray([q[:2] for q in poly], float).reshape(-1, 2)
                if len(p) < 2:
                    continue
                local = F.pts(p)
                lo, hi = local.min(0), local.max(0)
                m = BOX_MARGIN_M
                if hi[0] < BOX[0] - m or lo[0] > BOX[1] + m or hi[1] < BOX[2] - m or lo[1] > BOX[3] + m:
                    continue
                out.append({"kind": kind, "pts": local.round(2).tolist()})
        self.stats["yard_samples"] = self.stats.get("yard_samples", 0) + 1
        self.stats.setdefault("yards", set()).add(yard.get("company", "") + "_" + yard.get("city", ""))
        return out

    def ego_future(self, t, F):
        rows = []
        p = self.bag.pose
        n = int(round(FUTURE_S / FUTURE_STEP_S))
        for k in range(1, n + 1):
            tk = t + k * FUTURE_STEP_S
            x, y, yaw = self.ego_at(tk)
            v, _, _ = self.vehicle_at(tk)
            tyaw = self.trailer_at(tk, future=True)
            hitch = wrap(yaw - tyaw) if tyaw is not None else 0.0
            lx, ly = F.pt(x, y)
            rows.append([r2(k * FUTURE_STEP_S), r2(lx), r2(ly), r2(wrap(yaw - F.yaw), 0.0001), r2(v), r2(hitch, 0.0001)])
        return rows


def coverage(d):
    """Per field, whether this sample has it filled (or, for event fields, whether one is present)."""
    ego = d.get("ego") or {}
    lanes = d.get("lanes") or []
    stop = d.get("stop")
    return {
        "ego.trailer": ego.get("trailer") is not None, "ego.steer": ego.get("steer") is not None,
        "ego.set_speed": (ego.get("set_speed") or -1) >= 0, "ego.speed_limit": (ego.get("speed_limit") or -1) > 0,
        "ego.lane_change.active": (ego.get("lane_change") or {}).get("state") not in (None, "none"),
        "route": len(d.get("route") or []) >= 2, "lanes": bool(lanes),
        "lanes.side": any(lane.get("rel") in (-1, 1) for lane in lanes),
        "lanes.junction": any(lane.get("kind") == "junction" for lane in lanes),
        "lanes.speed_limit": any((lane.get("speed_limit") or -1) > 0 for lane in lanes),
        "objects": bool(d.get("objects")), "objects_past": bool(d.get("objects_past")),
        "objects_future": bool(d.get("objects_future")), "stop": stop is not None,
        "stop.active": bool(stop) and stop.get("reason", 0) != 0, "lights": bool(d.get("lights")),
        "junctions": bool(d.get("junctions")),
        "junctions.conflicts": any(j.get("conflicts") for j in d.get("junctions") or []),
        "goal": d.get("goal") is not None, "decision": bool(d.get("decision")), "teacher": d.get("teacher") is not None,
        "semaphores": bool(d.get("semaphores")),
        "semaphores.barrier": any(len(r) > 3 and r[3] == 2 for r in d.get("semaphores") or []),
        "scene_lines": bool(d.get("scene_lines")), "static": bool(d.get("static")),
        "future": len(d.get("future") or []) == int(round(FUTURE_S / FUTURE_STEP_S)),
    }


def git_commit():
    try:
        sha = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True, text=True, check=True).stdout.strip()
        dirty = bool(subprocess.run(["git", "status", "--porcelain", "apps/learn/bev"], cwd=ROOT, capture_output=True, text=True).stdout.strip())
        return sha, dirty
    except (OSError, subprocess.CalledProcessError):
        return None, None


def convert(recording, out_root, force=False):
    recording = pathlib.Path(recording)
    out = pathlib.Path(out_root) / recording.name
    meta_path = out / "samples.meta.json"
    if not force and meta_path.is_file() and (out / "samples.jsonl").is_file():
        try:
            if json.loads(meta_path.read_text(encoding="utf-8")).get("converter_version") == CONVERTER_VERSION:
                return f"{recording.name}: up to date"
        except ValueError:
            pass
    t_wall = time.time()
    bag = Bag(recording)
    t_read = time.time() - t_wall
    conv = Converter(bag, Yards())
    lines = []
    n = conv.run(lines)
    out.mkdir(parents=True, exist_ok=True)
    tmp = out / f"samples.jsonl.tmp-{os.getpid()}"
    tmp.write_text("".join(line + "\n" for line in lines), encoding="utf-8")
    tmp.replace(out / "samples.jsonl")
    sha, dirty = git_commit()
    stats = dict(conv.stats)
    if "yards" in stats:
        stats["yards"] = sorted(stats["yards"])
    start = datetime.datetime.fromtimestamp(bag.start_ns / 1e9)
    meta = {"format": "ets2-scene-samples", "version": 3, "source": "game", "recording": recording.name,
            "bag_start": start.isoformat(timespec="milliseconds"), "bag_start_unix_s": bag.start_ns / 1e9,
            "bag_end": datetime.datetime.fromtimestamp(bag.end_ns / 1e9).isoformat(timespec="milliseconds"),
            "map": recording.name, "seed": None, "commit": sha, "commit_dirty": dirty, "converter_version": CONVERTER_VERSION,
            "sample_every_s": GRID_S, "future_step_s": FUTURE_STEP_S, "future_s": FUTURE_S, "past_step_s": PAST_STEP_S, "past_s": PAST_S,
            "future_obj_step_s": OBJ_FUTURE_STEP_S, "future_obj_s": OBJ_FUTURE_S, "bev_version": 1,
            "object_radius_m": OBJECT_RADIUS_M, "semaphore_radius_m": SEMAPHORE_RADIUS_M,
            "map_box_m": {"x": [BOX[0] - BOX_MARGIN_M, BOX[1] + BOX_MARGIN_M], "y": [BOX[2] - BOX_MARGIN_M, BOX[3] + BOX_MARGIN_M]},
            "coverage": {k: round(v / max(1, n), 4) for k, v in sorted(conv.coverage.items())},
            "time_base": "relay header stamps (paused simulation time); t is seconds since the first ego pose; clock is the local receipt time of the traffic message",
            "yard_library": str(conv.yards.folder.relative_to(ROOT)) if conv.yards.folder else None,
            "topics": {k: bag.counts.get(k, 0) for k in sorted(bag.counts)},
            "samples": n, "stats": stats, "read_s": round(t_read, 1), "convert_s": round(time.time() - t_wall, 1),
            "teacher": None, "lateral": "game"}
    tmpm = out / f"samples.meta.json.tmp-{os.getpid()}"
    tmpm.write_text(json.dumps(meta, indent=1), encoding="utf-8")
    tmpm.replace(meta_path)
    size = (out / "samples.jsonl").stat().st_size
    return f"{recording.name}: {n} samples, {size / 1e6:.1f} MB, {time.time() - t_wall:.0f} s"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recordings", nargs="+", help="recording folders (each with one bag/*.mcap)")
    ap.add_argument("--out", default=str(DEFAULT_OUT))
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--force", action="store_true")
    args = ap.parse_args(argv)
    jobs = [(r, args.out, args.force) for r in args.recordings]
    return run_recordings(convert, jobs, args.jobs)


if __name__ == "__main__":
    raise SystemExit(main())
