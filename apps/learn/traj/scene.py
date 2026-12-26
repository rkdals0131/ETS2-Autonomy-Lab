"""Scene samples (contract C7, docs/42) as padded tensors with masks, and the cache that holds them.

Reading (read_episode): a samples.jsonl line with "v": 2 is annotated; a line without "v" is basic and has
only basic's fields (the rest is masked). A larger "v" is read as annotated (readers ignore fields they do
not know, C7). samples.meta.json next to the file gives the grids; without it (basic) the defaults
are basic's: a sample every 1 s, the future every 0.5 s for 8 s, no object past.

One sample (ego frame: origin base_link, x forward, y left; POS, SPEED, ACC, DIST scale the values):
  map_pts   [MAP, PTS, 4]  polyline points x/POS, y/POS and the unit direction to the next point.
                           The route (2 m points, -20 to +120 m) first, cut into chunks of PTS
                           points that share their end points (stride PTS - 1); then the lane
                           centrelines (annotated), chunked the same way, nearest and most relevant first
                           (the ego's lane, lanes on the route, the lanes beside, the rest)
  map_attr  [MAP, 11]      route, lane, rel 0 / -1 / +1 / other, on_route, junction, width/4,
                           speed limit/SPEED, speed limit known
  map_mask  [MAP, PTS]     1 where the point exists
  obj_pts   [OBJ, 1+PAST, 6 or 12]  each object's track: now, then the past grid (annotated objects_past
                           resampled; basic none): x/POS, y/POS, cos yaw, sin yaw, v/SPEED, dt (s);
                           with Grid.obj_route each point also relative to the route
                           (route_relative): s ahead of base_link's projection /POS, lateral
                           offset (left +) /ROUTE_LAT_M clipped to +-ROUTE_LAT_CLIP, cos and sin of
                           its yaw against the nearest route segment, on the route (|offset| <
                           LEAD_LATERAL_M), route known; all 0 without a route of two points
  obj_attr  [OBJ, 11]      length/10, width/3, a/ACC, a known, kind car / truck / trailer / parked
                           car / parked trailer / unknown (all 0 in basic), past known (annotated)
  obj_mask  [OBJ, 1+PAST]  objects sorted by distance, the nearest OBJ kept
  light     [LIGHTS, 11]   d/DIST, remaining/30, remaining known, state one-hot (unknown, off,
                           amber to red, red, amber to green, green, asleep, other)
  junction  [JUNCTIONS, 7] d/DIST, straight, left, right, stop sign, give-way sign, conflicts/8 (annotated)
  conflict  [CONFLICTS, 7] d/DIST, x/POS, y/POS, our priority/16, theirs/16, theirs > ours,
                           theirs == ours (annotated; every junction's conflicts, nearest first)
  stop      [8]            reason one-hot 0-5 (none, light, barrier, destination, yield, stop
                           sign), distance/DIST, distance known. For a LiDAR obstacle the six
                           legacy flags are zero. stop_reason carries 6 for scoring.
  goal      [3]            d/DIST, x/DIST, y/DIST (clipped to +-10; annotated, masked when null or basic)
  ego       [21]           v/SPEED, a/ACC, yaw rate, hitch, steer, set speed/SPEED, speed
                           limit/SPEED, speed limit known, lever -1/0/+1, lane change none /
                           signal / wait_gap / execute, lane change side, trailer, c/10, l2/10,
                           length/20, annotated (the fields after the lever are known)
  *_mask    1 = the token counts.
The target: future resampled to the output grid (step, horizon) by linear interpolation from the
ego's state now (0, 0, 0, v); yaw unwrapped first. A grid time past the last future point is
masked (never extrapolated). Auxiliary arrays (not model inputs): the ego speed, the raw route,
the stop in force, the situations (SITUATIONS), the teacher labels, version, episode and time.

The cache (build_cache, load_cache): one directory, arrays/*.npy (memory-mappable),
cache.json (grid, limits, the episodes) and timing.json (seconds per file: read and hash, JSON
parse, tensorize; and the arrays' stack and save). Episodes are samples.jsonl files; a file whose bytes
equal an earlier one is the same episode (kept once), and a line equal to a line already read is
dropped (an episode that starts like another). Episodes are grouped for the split: annotated by the meta's
(map, seed); basic (no meta) by the folder name's first token and seed suffix ("rb-new-s3" and
"rb-off-s3" are one group: the same map and seed under different stack versions).
"""
import dataclasses
import hashlib
import json
import math
import pathlib
import re
import time

import numpy as np

FORMAT = "ets2-traj-cache"
CACHE_VERSION = 2               # 2: Grid.obj_route; a version 1 cache reads as obj_route False

POS, SPEED, ACC, DIST = 50.0, 10.0, 3.0, 100.0

MAP_PT, MAP_ATTR = 4, 11
OBJ_PT, OBJ_ATTR = 6, 11
OBJ_ROUTE_F = 6                 # route_relative's columns after OBJ_PT's
ROUTE_LAT_M, ROUTE_LAT_CLIP = 4.0, 5.0
LIGHT_F, JUNCTION_F, CONFLICT_F, STOP_F, GOAL_F, EGO_F = 11, 7, 7, 8, 3, 21

# Model inputs in the order of TrajNet.forward and the ONNX graph.
INPUT_NAMES = ("map_pts", "map_attr", "map_mask", "obj_pts", "obj_attr", "obj_mask", "light", "light_mask",
               "junction", "junction_mask", "conflict", "conflict_mask", "stop", "goal", "goal_mask", "ego")
OUTPUT_NAMES = ("traj", "mode_logits")
TARGET_NAMES = ("target", "target_mask")
AUX_NAMES = ("ego_v", "route", "route_n", "stop_reason", "stop_distance", "situation", "teacher_side",
             "teacher_yield", "version", "episode", "t", "stack_s")

SITUATIONS = ("light_stop", "yield_wait", "following", "free", "junction_turn", "lane_change")
STOP_FEATURE_REASONS = ("none", "light", "barrier", "destination", "yield", "stop_sign")
STOP_REASONS = STOP_FEATURE_REASONS + ("obstacle",)  # control/stop_reason.hpp
LIGHT_STATES = (-1, 0, 1, 2, 4, 8, 32)          # signal_stop.hpp; anything else is "other"
OBJECT_KINDS = (0, 1, 2, 3, 4, 9)               # C7: car, truck, trailer, parked car, parked trailer, unknown
LANE_CHANGE_STATES = ("none", "signal", "wait_gap", "execute")
ROUTE_POINTS = 71                               # -20 to +120 m every 2 m

V1_META = {"format": "ets2-scene-samples", "version": 1, "sample_every_s": 1.0, "future_step_s": 0.5,
           "future_s": 8.0, "past_step_s": None, "past_s": 0.0}

# Situation thresholds (from the scene alone; overlapping).
LEAD_LATERAL_M = 2.0        # an object within this of the route line is on it
LEAD_HEADING_RAD = math.radians(45)
FOLLOW_RANGE_M = 50.0       # following: a lead on the route within this (from base_link)
FREE_RANGE_M = 100.0        # free: no lead and no stop in force within this
JUNCTION_TURN_M = 40.0      # junction_turn (annotated): a left or right junction entry within this


@dataclasses.dataclass
class Grid:
    """Output and object-past grids and the token limits of a cache."""
    step: float = 0.5            # output step, s
    horizon: float = 8.0         # output horizon, s
    past_step: float = 0.5       # object past step, s
    past: float = 1.0            # object past, s
    route_chunks: int = 8
    lane_chunks: int = 48
    pts: int = 10
    objects: int = 32
    lights: int = 4
    junctions: int = 4
    conflicts: int = 12
    obj_route: bool = False      # the route-relative object columns (module docstring)

    @property
    def obj_pt(self):
        return OBJ_PT + (OBJ_ROUTE_F if self.obj_route else 0)

    @property
    def steps(self):
        return int(round(self.horizon / self.step))

    @property
    def past_points(self):
        return int(round(self.past / self.past_step)) if self.past > 0 else 0

    @property
    def times(self):
        return self.step * np.arange(1, self.steps + 1)

    @property
    def map_tokens(self):
        return self.route_chunks + self.lane_chunks


def shapes(grid):
    """Per-sample shape and dtype of every cached array."""
    g = grid
    track = 1 + g.past_points
    return {
        "map_pts": ((g.map_tokens, g.pts, MAP_PT), np.float32), "map_attr": ((g.map_tokens, MAP_ATTR), np.float32),
        "map_mask": ((g.map_tokens, g.pts), np.float32),
        "obj_pts": ((g.objects, track, g.obj_pt), np.float32), "obj_attr": ((g.objects, OBJ_ATTR), np.float32),
        "obj_mask": ((g.objects, track), np.float32),
        "light": ((g.lights, LIGHT_F), np.float32), "light_mask": ((g.lights,), np.float32),
        "junction": ((g.junctions, JUNCTION_F), np.float32), "junction_mask": ((g.junctions,), np.float32),
        "conflict": ((g.conflicts, CONFLICT_F), np.float32), "conflict_mask": ((g.conflicts,), np.float32),
        "stop": ((STOP_F,), np.float32), "goal": ((GOAL_F,), np.float32), "goal_mask": ((), np.float32),
        "ego": ((EGO_F,), np.float32),
        "target": ((g.steps, 4), np.float32), "target_mask": ((g.steps,), np.float32),
        "ego_v": ((), np.float32), "route": ((ROUTE_POINTS, 2), np.float32), "route_n": ((), np.int16),
        "stop_reason": ((), np.int8), "stop_distance": ((), np.float32), "situation": ((len(SITUATIONS),), np.bool_),
        "teacher_side": ((), np.int8), "teacher_yield": ((), np.int8), "version": ((), np.int8),
        "episode": ((), np.int32), "t": ((), np.float32), "stack_s": ((), np.float32),
    }


# Arrays newer than some caches: their value for a cache built without them.
LATER_ARRAYS = {"stack_s": -1.0}


# ---- A scene's numbers --------------------------------------------------------------------------
EGO_NUMBERS = ("v", "a", "yaw_rate", "hitch", "steer", "set_speed", "speed_limit")
TRAILER_NUMBERS = ("c_m", "l2_m", "length_m")


def _finite(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def tracking_answer(scene, path):
    v = float(scene["ego"]["v"])
    traj = [[-.2, -max(.5, .2*v), 0., 0., v], [0., 0., 0., 0., v]]
    traj.extend([[(j+1)*.1, *path[j].tolist()] for j in range(1, len(path), 2)])
    return {"traj": traj}


def finite_scene(scene):
    """A copy of a policy scene (planning/neural_scene.hpp) whose numbers are all finite. JSON has no NaN:
    a producer's NaN or infinity arrives as null. A null ego, trailer, stop or time field is left out, so
    the reader's default for a missing field applies; a null lane width too (unknown width); an object
    row with a null position, heading, speed or size is left out (a null acceleration reads 0), as are a
    past point, a light without its distance, a junction without its distance, a conflict row, a speed
    limit row, a curve row and a route or lane point with a null; a light's null state or time reads -1 (unknown); a goal with a
    null is no goal."""
    out = dict(scene)
    if "t" in out and not _finite(out["t"]):
        del out["t"]
    if isinstance(out.get("pose"), list) and not all(_finite(v) for v in out["pose"]):
        del out["pose"]
    ego = {k: v for k, v in (out.get("ego") or {}).items() if k not in EGO_NUMBERS or _finite(v)}
    if isinstance(ego.get("trailer"), dict):
        ego["trailer"] = {k: v for k, v in ego["trailer"].items() if k not in TRAILER_NUMBERS or _finite(v)}
    out["ego"] = ego
    if isinstance(out.get("stop"), dict):
        out["stop"] = {k: v for k, v in out["stop"].items() if _finite(v) or k not in ("reason", "distance_m")}
    points = lambda pts: [p for p in pts or [] if len(p) >= 2 and _finite(p[0]) and _finite(p[1])]  # noqa: E731
    if "route" in out:
        out["route"] = points(out["route"])
    lanes = []
    for lane in out.get("lanes") or []:
        lane = dict(lane, pts=points(lane.get("pts")))
        if "width_m" in lane and not _finite(lane["width_m"]):
            del lane["width_m"]
        lanes.append(lane)
    if "lanes" in out:
        out["lanes"] = lanes
    if "objects" in out:
        out["objects"] = [list(r[:6]) + [r[6] if _finite(r[6]) else 0.0] + list(r[7:]) for r in out["objects"] or []
                          if len(r) >= 7 and all(_finite(r[i]) for i in range(6))]
    if isinstance(out.get("objects_past"), dict):
        out["objects_past"] = {k: [p for p in v or [] if all(_finite(x) for x in p)] for k, v in out["objects_past"].items()}
    if "lights" in out:
        out["lights"] = [[r[0]] + [r[i] if i < len(r) and _finite(r[i]) else -1 for i in (1, 2)] for r in out["lights"] or [] if len(r) >= 1 and _finite(r[0])]
    if "junctions" in out:
        junctions = []
        for j in out["junctions"] or []:
            if not _finite(j.get("d_m")):
                continue
            junctions.append(dict(j, conflicts=[c for c in j.get("conflicts") or [] if all(_finite(x) for x in c)]))
        out["junctions"] = junctions
    if "speed_limits" in out:
        out["speed_limits"] = [r for r in out["speed_limits"] or [] if len(r) >= 2 and _finite(r[0]) and _finite(r[1])]
    for name in ("curves", "exit_curves"):
        if name in out:
            out[name] = [r for r in out[name] or [] if len(r) >= 2 and _finite(r[0]) and _finite(r[1])]
    goal = out.get("goal")
    if isinstance(goal, dict) and not all(_finite(goal.get(k)) for k in ("d_m", "x", "y")):
        out["goal"] = None
    return out


# ---- Geometry -----------------------------------------------------------------------------------
def wrap(a):
    """Angles to (-pi, pi]."""
    a = np.asarray(a, dtype=np.float64)
    return np.pi - np.mod(np.pi - a, 2 * np.pi)


def route_project(points, route):
    """Points [M, 2] onto a polyline route [R, 2] (R >= 2): (s along the route from its first
    point, signed lateral offset, left +, heading of the nearest segment), each [M]. Beyond the ends
    s continues along the end segments (no clamping), so a point past the route's end gets an s
    past its length."""
    p = np.asarray(points, dtype=np.float64).reshape(-1, 2)
    r = np.asarray(route, dtype=np.float64)
    a, b = r[:-1], r[1:]
    ab = b - a
    seg = np.linalg.norm(ab, axis=1)
    ok = seg > 1e-9
    a, ab, seg = a[ok], ab[ok], seg[ok]
    if len(seg) == 0:
        return np.zeros(len(p)), np.zeros(len(p)), np.zeros(len(p))
    cum = np.concatenate([[0.0], np.cumsum(seg)[:-1]])
    ap = p[:, None, :] - a[None]                                       # [M, S, 2]
    u = (ap * ab[None]).sum(-1) / (seg[None] ** 2)                      # [M, S]
    lo = np.zeros_like(u)
    hi = np.ones_like(u)
    lo[:, 0] = -np.inf                                                  # extend before the first segment
    hi[:, -1] = np.inf                                                  # and past the last
    uc = np.clip(u, lo, hi)
    near = a[None] + uc[..., None] * ab[None]
    dist = np.linalg.norm(p[:, None, :] - near, axis=-1)
    k = dist.argmin(1)
    rows = np.arange(len(p))
    s = cum[k] + uc[rows, k] * seg[k]
    cross = ab[k, 0] * ap[rows, k, 1] - ab[k, 1] * ap[rows, k, 0]
    lateral = cross / seg[k]
    heading = np.arctan2(ab[k, 1], ab[k, 0])
    return s, lateral, heading


def lead_on_route(route, objects):
    """Distance along the route from base_link to the nearest object ahead on it (within
    LEAD_LATERAL_M of the line, heading within LEAD_HEADING_RAD of it), inf when none. objects:
    rows [x, y, yaw, ...] in the ego frame."""
    route = np.asarray(route, dtype=np.float64).reshape(-1, 2)
    if len(route) < 2 or not len(objects):
        return math.inf
    obj = np.asarray([o[:3] for o in objects], dtype=np.float64)
    s, lat, head = route_project(obj[:, :2], route)
    s0, _, _ = route_project(np.zeros((1, 2)), route)
    ahead = s - s0[0]
    ok = (np.abs(lat) < LEAD_LATERAL_M) & (ahead > 0.5) & (np.abs(wrap(obj[:, 2] - head)) < LEAD_HEADING_RAD)
    return float(ahead[ok].min()) if ok.any() else math.inf


def route_relative(route, xy, yaw):
    """[M, OBJ_ROUTE_F] of points xy [M, 2] with headings yaw [M] (ego frame) against the route
    polyline (module docstring: obj_pts); all 0 when the route is shorter than two distinct points."""
    xy = np.asarray(xy, dtype=np.float64).reshape(-1, 2)
    out = np.zeros((len(xy), OBJ_ROUTE_F))
    route = np.asarray(route, dtype=np.float64).reshape(-1, 2)
    if len(route) < 2 or not len(xy) or np.linalg.norm(np.diff(route, axis=0), axis=1).max() <= 1e-9:
        return out
    s, lateral, heading = route_project(xy, route)
    s0, _, _ = route_project(np.zeros((1, 2)), route)
    rel = wrap(np.asarray(yaw, dtype=np.float64) - heading)
    out[:, 0] = (s - s0[0]) / POS
    out[:, 1] = np.clip(lateral / ROUTE_LAT_M, -ROUTE_LAT_CLIP, ROUTE_LAT_CLIP)
    out[:, 2], out[:, 3] = np.cos(rel), np.sin(rel)
    out[:, 4] = np.abs(lateral) < LEAD_LATERAL_M
    out[:, 5] = 1
    return out


# ---- One sample -------------------------------------------------------------------------------
def _poly_features(pts):
    """[n, 4]: x/POS, y/POS and the unit direction to the next point (the last point repeats its
    predecessor's)."""
    p = np.asarray(pts, dtype=np.float64).reshape(-1, 2)
    if len(p) == 0:
        return np.zeros((0, MAP_PT))
    if len(p) == 1:
        d = np.zeros((1, 2))
    else:
        d = np.diff(p, axis=0)
        d = np.vstack([d, d[-1:]])
    n = np.linalg.norm(d, axis=1, keepdims=True)
    u = np.where(n > 1e-6, d / np.maximum(n, 1e-6), 0.0)
    return np.hstack([p / POS, u])


def _chunks(n, pts):
    """(start, stop) of the chunks of a polyline of n points: pts points each, sharing end points."""
    stride = max(1, pts - 1)
    out, start = [], 0
    while start < n:
        out.append((start, min(n, start + pts)))
        if start + pts >= n:
            break
        start += stride
    return out


def _onehot(value, choices):
    v = np.zeros(len(choices) + 1)
    v[choices.index(value) if value in choices else len(choices)] = 1
    return v


def _num(x, default=0.0):
    try:
        x = float(x)
    except (TypeError, ValueError):
        return default
    return x if math.isfinite(x) else default


def resample_future(future, v_now, times):
    """future rows [dt, x, y, yaw, v, ...] (dt > 0) to the times (s): ([T, 4] x, y, yaw, v; [T]
    mask). Linear from the state now (0, 0, 0, v_now); no extrapolation past the last point."""
    rows = [r for r in future if len(r) >= 5 and _num(r[0], -1) > 0]
    rows.sort(key=lambda r: r[0])
    out = np.zeros((len(times), 4), dtype=np.float32)
    mask = np.zeros(len(times), dtype=np.float32)
    if not rows:
        return out, mask
    f = np.array([[0.0, 0.0, 0.0, 0.0, v_now]] + [[_num(x) for x in r[:5]] for r in rows])
    t = f[:, 0]
    yaw = np.unwrap(f[:, 3])
    ok = times <= t[-1] + 1e-6
    tt = np.asarray(times)[ok]
    out[ok, 0] = np.interp(tt, t, f[:, 1])
    out[ok, 1] = np.interp(tt, t, f[:, 2])
    out[ok, 2] = wrap(np.interp(tt, t, yaw))
    out[ok, 3] = np.interp(tt, t, f[:, 4])
    mask[ok] = 1
    return out, mask


def resample_past(past, now, grid):
    """An object's past rows [dt, x, y, yaw, v] (dt < 0) on the past grid: ([P, 5] dt, x, y, yaw,
    v; [P] mask), linear between the past points and the state now (x, y, yaw, v); none past the
    oldest point."""
    n = grid.past_points
    out = np.zeros((n, 5))
    mask = np.zeros(n)
    rows = [r for r in (past or []) if len(r) >= 5 and _num(r[0], 1) < 0]
    if not rows or n == 0:
        return out, mask
    rows.sort(key=lambda r: r[0])
    f = np.array([[_num(x) for x in r[:5]] for r in rows] + [[0.0, *now]])
    t = f[:, 0]
    yaw = np.unwrap(f[:, 3])
    for k in range(n):
        tau = -grid.past_step * (k + 1)
        if tau < t[0] - 1e-6:
            break
        out[k] = [tau, np.interp(tau, t, f[:, 1]), np.interp(tau, t, f[:, 2]), wrap(np.interp(tau, t, yaw)), np.interp(tau, t, f[:, 4])]
        mask[k] = 1
    return out, mask


def situations(d, version, route, stop_reason, stop_distance):
    """The SITUATIONS flags of one raw sample (overlapping):
      light_stop     a traffic-light stop in force (stop.reason 1)
      yield_wait     a junction yield or stop-sign stop in force (reason 4 or 5), or the teacher's
                     yield_wait label (annotated)
      following      an object on the route ahead within FOLLOW_RANGE_M (lead_on_route)
      free           no object on the route and no stop in force within FREE_RANGE_M
      junction_turn  the planner's turn signal for a junction ("for the junction" in decision), or
                     (annotated) a left or right junction entry within JUNCTION_TURN_M
      lane_change    the planner's lane change state machine not idle (decision begins "lane
                     change"), or (annotated) ego.lane_change.state other than none"""
    decision = str(d.get("decision") or "")
    teacher = d.get("teacher") or {}
    lead = lead_on_route(route, d.get("objects") or [])
    stop_near = stop_reason > 0 and 0 <= stop_distance <= FREE_RANGE_M
    turn = "for the junction" in decision
    lane_change = decision.startswith("lane change")
    if version >= 2:
        for j in d.get("junctions") or []:
            if j.get("turn") in ("left", "right") and _num(j.get("d_m"), 1e9) <= JUNCTION_TURN_M:
                turn = True
        lc = (d.get("ego") or {}).get("lane_change") or {}
        lane_change = lane_change or (lc.get("state") not in (None, "none"))
    return np.array([stop_reason == 1, stop_reason in (4, 5) or bool(teacher.get("yield_wait")), lead <= FOLLOW_RANGE_M,
                     lead > FREE_RANGE_M and not stop_near, turn, lane_change], dtype=bool)


def tensorize(d, grid, meta=None):
    """One parsed samples.jsonl line -> dict of per-sample arrays (shapes(grid)), without episode
    and t (the caller sets them)."""
    g = grid
    version = int(d.get("v", 1)) if isinstance(d.get("v", 1), (int, float)) else 1
    annotated = version >= 2
    out = {k: np.zeros(s, dtype=t) for k, (s, t) in shapes(g).items()}
    ego = d.get("ego") or {}
    v_now = _num(ego.get("v"))

    # Map: the route, then the lanes.
    route = np.asarray(d.get("route") or [], dtype=np.float64).reshape(-1, 2)
    feats = _poly_features(route)
    for k, (a, b) in enumerate(_chunks(len(route), g.pts)[:g.route_chunks]):
        out["map_pts"][k, :b - a] = feats[a:b]
        out["map_mask"][k, :b - a] = 1
        out["map_attr"][k, 0] = 1                 # route
        out["map_attr"][k, 5] = 1                 # rel: other
        out["map_attr"][k, 6] = 1                 # on the route
    if annotated:
        chunks = []
        for lane in d.get("lanes") or []:
            pts = np.asarray(lane.get("pts") or [], dtype=np.float64).reshape(-1, 2)
            if not len(pts):
                continue
            rel = lane.get("rel")
            on_route = bool(lane.get("on_route"))
            rank = 0 if rel == 0 else 1 if on_route else 2 if rel in (-1, 1) else 3
            attr = np.zeros(MAP_ATTR)
            attr[1] = 1
            attr[2 + {0: 0, -1: 1, 1: 2}.get(rel, 3)] = 1
            attr[6] = on_route
            attr[7] = lane.get("kind") == "junction"
            attr[8] = _num(lane.get("width_m")) / 4.0
            limit = _num(lane.get("speed_limit"), -1)
            attr[9], attr[10] = (limit / SPEED, 1) if limit >= 0 else (0, 0)
            f = _poly_features(pts)
            for a, b in _chunks(len(pts), g.pts):
                chunks.append((rank, float(np.linalg.norm(pts[a:b], axis=1).min()), f[a:b], attr))
        chunks.sort(key=lambda c: (c[0], c[1]))
        for k, (_, _, f, attr) in enumerate(chunks[:g.lane_chunks]):
            i = g.route_chunks + k
            out["map_pts"][i, :len(f)] = f
            out["map_mask"][i, :len(f)] = 1
            out["map_attr"][i] = attr
    n = min(len(route), ROUTE_POINTS)
    out["route"][:n] = route[:n]
    out["route_n"] = n

    # Objects: the nearest first.
    objects = [o for o in (d.get("objects") or []) if len(o) >= 6]
    objects.sort(key=lambda o: math.hypot(_num(o[0]), _num(o[1])))
    pasts = d.get("objects_past") or {}
    points = []                                   # (k, track index, x, y, yaw) for route_relative
    for k, o in enumerate(objects[:g.objects]):
        x, y, yaw, v, length, width = (_num(z) for z in o[:6])
        out["obj_pts"][k, 0, :OBJ_PT] = [x / POS, y / POS, math.cos(yaw), math.sin(yaw), v / SPEED, 0.0]
        out["obj_mask"][k, 0] = 1
        points.append((k, 0, x, y, yaw))
        attr = out["obj_attr"][k]
        attr[0], attr[1] = length / 10.0, width / 3.0
        if annotated and len(o) >= 9:
            attr[2], attr[3] = _num(o[6]) / ACC, 1
            kind = int(_num(o[7], 9))
            attr[4 + (OBJECT_KINDS.index(kind) if kind in OBJECT_KINDS else 5)] = 1
            attr[10] = 1
            past, pmask = resample_past(pasts.get(str(int(_num(o[8], -1)))), (x, y, yaw, v), g)
            for j in range(len(past)):
                if pmask[j]:
                    dt, px, py, pyaw, pv = past[j]
                    out["obj_pts"][k, 1 + j, :OBJ_PT] = [px / POS, py / POS, math.cos(pyaw), math.sin(pyaw), pv / SPEED, dt]
                    out["obj_mask"][k, 1 + j] = 1
                    points.append((k, 1 + j, px, py, pyaw))
    if g.obj_route and points:
        p = np.asarray(points, dtype=np.float64)
        rows, cols = p[:, 0].astype(int), p[:, 1].astype(int)
        out["obj_pts"][rows, cols, OBJ_PT:] = route_relative(route, p[:, 2:4], p[:, 4])

    # Lights, junctions, conflicts.
    lights = sorted([l for l in (d.get("lights") or []) if len(l) >= 3], key=lambda l: _num(l[0]))
    for k, (dist, state, remaining, *_) in enumerate(lights[:g.lights]):
        rem = _num(remaining, -1)
        out["light"][k] = np.concatenate([[_num(dist) / DIST, max(rem, 0) / 30.0, rem >= 0],
                                          _onehot(int(_num(state, -1)), LIGHT_STATES)])
        out["light_mask"][k] = 1
    if annotated:
        junctions = sorted(d.get("junctions") or [], key=lambda j: _num(j.get("d_m"), 1e9))
        conflicts = []
        for k, j in enumerate(junctions):
            cs = [c for c in (j.get("conflicts") or []) if len(c) >= 5]
            conflicts += cs
            if k < g.junctions:
                turn = j.get("turn")
                out["junction"][k] = [_num(j.get("d_m")) / DIST, turn == "straight", turn == "left", turn == "right",
                                      bool(j.get("stop_sign")), bool(j.get("give_way_sign")), min(len(cs), 8) / 8.0]
                out["junction_mask"][k] = 1
        conflicts.sort(key=lambda c: _num(c[0], 1e9))
        for k, c in enumerate(conflicts[:g.conflicts]):
            dist, x, y, ours, theirs = (_num(z) for z in c[:5])
            out["conflict"][k] = [dist / DIST, x / POS, y / POS, ours / 16.0, theirs / 16.0, theirs > ours, theirs == ours]
            out["conflict_mask"][k] = 1

    # Stop and goal.
    stop = d.get("stop") or {}
    reason = int(_num(stop.get("reason"), 0))
    reason = reason if 0 <= reason < len(STOP_REASONS) else 0
    distance = _num(stop.get("distance_m"), -1)
    if reason < len(STOP_FEATURE_REASONS):
        out["stop"][reason] = 1
    out["stop"][6], out["stop"][7] = (distance / DIST, 1) if distance >= 0 else (0, 0)
    out["stop_reason"], out["stop_distance"] = reason, distance
    goal = d.get("goal") if annotated else None
    if isinstance(goal, dict):
        out["goal"][:] = [np.clip(_num(goal.get(k)) / DIST, -10, 10) for k in ("d_m", "x", "y")]
        out["goal_mask"] = 1

    # Ego.
    e = out["ego"]
    e[0], e[1] = v_now / SPEED, _num(ego.get("a")) / ACC
    e[3] = _num(ego.get("hitch"))
    e[5] = _num(ego.get("set_speed")) / SPEED
    limit = _num(ego.get("speed_limit"), -1)
    e[6], e[7] = (limit / SPEED, 1) if limit >= 0 else (0, 0)
    lever = int(_num(ego.get("lever")))
    e[8 + {-1: 0, 0: 1, 1: 2}.get(lever, 1)] = 1
    if annotated:
        e[2], e[4] = _num(ego.get("yaw_rate")), _num(ego.get("steer"))
        lc = ego.get("lane_change") or {}
        state = lc.get("state", "none")
        e[11 + (LANE_CHANGE_STATES.index(state) if state in LANE_CHANGE_STATES else 0)] = 1
        e[15] = _num(lc.get("side"))
        trailer = ego.get("trailer")
        if isinstance(trailer, dict):
            e[16], e[17], e[18], e[19] = 1, _num(trailer.get("c_m")) / 10, _num(trailer.get("l2_m")) / 10, _num(trailer.get("length_m")) / 20
        e[20] = 1
    out["ego_v"] = v_now

    # Target and labels.
    out["target"], out["target_mask"] = resample_future(d.get("future") or [], v_now, g.times)
    out["situation"] = situations(d, version, route, reason, distance)
    teacher = d.get("teacher") if annotated else None
    if isinstance(teacher, dict):
        out["teacher_side"] = int(_num(teacher.get("want_side"), -2)) if "want_side" in teacher else -2
        out["teacher_yield"] = int(bool(teacher.get("yield_wait"))) if "yield_wait" in teacher else -1
    else:
        out["teacher_side"], out["teacher_yield"] = -2, -1
    out["version"] = min(version, 127)
    out["stack_s"] = _num(d.get("stack_s"), -1)
    return out


# ---- Episodes ----------------------------------------------------------------------------------
def read_meta(folder):
    """samples.meta.json of a folder, or basic's defaults; "found" says which."""
    path = pathlib.Path(folder) / "samples.meta.json"
    if path.exists():
        meta = json.loads(path.read_text(encoding="utf-8"))
        meta["found"] = True
        return meta
    return dict(V1_META, found=False)


def group_key(folder, meta):
    """The split group of an episode: annotated's (map, seed) from the meta; otherwise the folder name's
    first token and its "-s<seed>" suffix."""
    if meta.get("found") and meta.get("map") is not None and meta.get("seed") is not None:
        return f"{meta['map']}|seed {meta['seed']}", "meta"
    leaf = pathlib.Path(folder).name
    m = re.match(r"^(.*?)-s(\d+)$", leaf)
    if m:
        return f"{leaf.split('-')[0]}|seed {m.group(2)}", "folder-name"
    return leaf, "folder-name"


def discover(roots):
    """Every samples.jsonl under the roots (a root may be the file itself), sorted."""
    found = set()
    for root in roots:
        root = pathlib.Path(root)
        if root.is_file():
            found.add(root.resolve())
        elif root.exists():
            found.update(p.resolve() for p in root.rglob("samples.jsonl"))
    return sorted(found)


def build_cache(roots, out, grid=None, log=print, limit_episodes=None):
    """Read every episode under the roots into out/ (arrays/*.npy and cache.json); returns the
    cache info. Duplicate files are kept once and duplicate lines dropped (module docstring)."""
    grid = grid or Grid()
    out = pathlib.Path(out)
    start = time.perf_counter()
    files = discover(roots)
    seen_files, seen_lines = {}, set()
    episodes, columns = [], {k: [] for k in shapes(grid)}
    unknown_versions = set()
    dropped_lines = 0
    timing = []
    for path in files:
        t0 = time.perf_counter()
        data = path.read_bytes()
        sha = hashlib.sha256(data).hexdigest()
        t_read = time.perf_counter()
        timing.append({"path": str(path), "bytes": len(data), "read_s": round(t_read - t0, 4)})
        if sha in seen_files:
            episodes[seen_files[sha]]["same_as"].append(str(path))
            continue
        if limit_episodes is not None and len(episodes) >= limit_episodes:
            break
        meta = read_meta(path.parent)
        group, rule = group_key(path.parent, meta)
        index = len(episodes)
        seen_files[sha] = index
        kept = dup = 0
        versions = set()
        parse_s = tensorize_s = 0.0
        for raw in data.splitlines():
            raw = raw.strip()
            if not raw:
                continue
            key = hashlib.sha1(raw).digest()
            if key in seen_lines:
                dup += 1
                continue
            seen_lines.add(key)
            t_line = time.perf_counter()
            d = json.loads(raw)
            t_parsed = time.perf_counter()
            sample = tensorize(d, grid, meta)
            parse_s += t_parsed - t_line
            tensorize_s += time.perf_counter() - t_parsed
            versions.add(int(sample["version"]))
            if sample["version"] > 2:
                unknown_versions.add(int(sample["version"]))
            sample["episode"], sample["t"] = index, _num(d.get("t"))
            for k, v in sample.items():
                columns[k].append(v)
            kept += 1
        dropped_lines += dup
        timing[-1].update(samples=kept, parse_s=round(parse_s, 4), tensorize_s=round(tensorize_s, 4),
                          file_s=round(time.perf_counter() - t0, 4))
        episodes.append({"index": index, "path": str(path), "sha256": sha, "group": group, "group_rule": rule,
                         "versions": sorted(versions), "samples": kept, "duplicate_lines": dup,
                         "meta": {k: v for k, v in meta.items() if k != "teacher"}, "teacher": meta.get("teacher"),
                         "same_as": []})
    if unknown_versions:
        log(f"lines with v {sorted(unknown_versions)} read as annotated (unknown fields ignored)")
    n = len(columns["episode"])
    t_save = time.perf_counter()
    (out / "arrays").mkdir(parents=True, exist_ok=True)
    for old in (out / "arrays").glob("*.npy"):        # one cache per folder: a rebuild replaces it
        old.unlink()
    for k, (shape, dtype) in shapes(grid).items():
        arr = np.stack(columns[k]).astype(dtype) if n else np.zeros((0, *shape), dtype=dtype)
        np.save(out / "arrays" / f"{k}.npy", arr)
    with open(out / "timing.json", "w", newline="\n", encoding="utf-8") as f:
        json.dump({"files_s": round(t_save - start, 3), "save_s": round(time.perf_counter() - t_save, 3), "files": timing}, f, indent=1)
    coarse = sorted({e["meta"].get("future_step_s") for e in episodes if (e["meta"].get("future_step_s") or 0) > grid.step + 1e-9})
    info = {"format": FORMAT, "version": CACHE_VERSION, "created": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "roots": [str(pathlib.Path(r).resolve()) for r in roots], "grid": dataclasses.asdict(grid),
            "samples": n, "files": len(files), "episodes": len(episodes), "groups": len({e["group"] for e in episodes}),
            "duplicate_files": len(files) - len(episodes) if limit_episodes is None else None,
            "duplicate_lines": dropped_lines, "versions": {str(v): int(sum(1 for x in columns["version"] if int(x) == v))
                                                         for v in sorted({int(x) for x in columns["version"]})},
            "future_upsampled_from": coarse, "situations": list(SITUATIONS),
            "situation_counts": {s: int(np.sum([x[i] for x in columns["situation"]])) for i, s in enumerate(SITUATIONS)},
            "wall_s": time.perf_counter() - start, "episode_list": episodes}
    with open(out / "cache.json", "w", newline="\n", encoding="utf-8") as f:
        json.dump(info, f, indent=1)
    log(f"cache {out}: {n} samples from {len(episodes)} episodes in {info['groups']} groups "
        f"({len(files)} files, {info['duplicate_files']} duplicate files, {dropped_lines} duplicate lines dropped), "
        f"versions {info['versions']}, {info['wall_s']:.1f} s")
    if coarse:
        log(f"  futures every {coarse} s resampled to {grid.step} s by linear interpolation")
    return info


def load_cache(path, mmap=True):
    """(arrays dict, info) of a cache directory; arrays memory-mapped unless mmap is False."""
    path = pathlib.Path(path)
    info = json.loads((path / "cache.json").read_text(encoding="utf-8"))
    if info.get("format") != FORMAT:
        raise ValueError(f"{path}: not a {FORMAT}")
    grid = Grid(**info["grid"])
    arrays = {}
    for k, (shape, dtype) in shapes(grid).items():
        f = path / "arrays" / f"{k}.npy"
        if not f.exists() and k in LATER_ARRAYS:
            arrays[k] = np.full((info["samples"], *shape), LATER_ARRAYS[k], dtype=dtype)
            continue
        arrays[k] = np.load(f, mmap_mode="r" if mmap else None)
    return arrays, info


def grid_of(info):
    return Grid(**info["grid"])


def split_groups(info, test_share=0.2, val_share=0.1, seed=1):
    """{"test": [...], "val": [...], "train": [...]} episode indices, whole groups each: a seeded
    share of the groups for the test, then a share of the rest for validation (early stopping).
    With fewer than three groups the split falls back to episodes; with a single episode there is
    nothing to hold out, so the test is the training episode itself ("note" says so)."""
    eps = info["episode_list"]
    groups = sorted({e["group"] for e in eps})
    unit = (lambda e: e["group"]) if len(groups) >= 3 else (lambda e: str(e["index"]))
    units = sorted({unit(e) for e in eps})
    rng = np.random.default_rng(seed)
    order = [units[i] for i in rng.permutation(len(units))]
    n_test = min(len(units) - 1, max(1, int(round(len(units) * test_share)))) if len(units) > 1 else 0
    rest = order[n_test:]
    n_val = min(len(rest) - 1, max(1, int(round(len(rest) * val_share)))) if len(rest) > 1 else 0
    test, val = set(order[:n_test]), set(rest[:n_val])
    out = {"test": [], "val": [], "train": []}
    for e in eps:
        u = unit(e)
        out["test" if u in test else "val" if u in val else "train"].append(e["index"])
    out["unit"] = "group" if len(groups) >= 3 else "episode"
    out["seed"] = seed
    if not out["test"]:
        out["test"] = list(out["train"])
        out["note"] = "one episode: the test is the training episode (nothing held out)"
    return out


def indices(arrays, episodes):
    """Sample indices of the given episodes."""
    return np.flatnonzero(np.isin(np.asarray(arrays["episode"]), np.asarray(sorted(episodes), dtype=np.int64)))


V2_FIELDS = ("v", "t", "ego", "route", "lanes", "objects", "objects_past", "stop", "lights", "junctions", "goal",
             "decision", "future")
V2_OPTIONAL = ("teacher",)
V2_EGO = ("v", "a", "yaw_rate", "hitch", "steer", "set_speed", "speed_limit", "lever", "lane_change", "trailer")
META_FIELDS = ("format", "version", "map", "seed", "commit", "sample_every_s", "future_step_s", "future_s", "past_step_s",
               "past_s", "teacher", "lateral")


def inspect(roots, grid=None, log=print):
    """Read every samples.jsonl under the roots without caching and count what the reader sees:
    versions, missing C7 annotated fields, extra fields, the meta, token use and truncation, target
    coverage. A conformance check for a new writer (S36's annotated)."""
    grid = grid or Grid()
    files = discover(roots)
    count = {"files": len(files), "lines": 0, "versions": {}, "missing_annotated": {}, "missing_annotated_ego": {}, "extra": {},
             "meta_missing": {}, "meta_found": 0, "lanes_per_line": [], "lane_chunks_dropped": 0, "objects_per_line": [],
             "objects_with_past": 0, "objects_annotated": 0, "junctions": 0, "conflicts": 0, "goals": 0, "teacher": 0,
             "target_points_valid": [], "future_steps": set(), "situations": dict.fromkeys(SITUATIONS, 0), "errors": []}
    for path in files:
        meta = read_meta(path.parent)
        if meta.get("found"):
            count["meta_found"] += 1
            for k in META_FIELDS:
                if k not in meta:
                    count["meta_missing"][k] = count["meta_missing"].get(k, 0) + 1
        for n, raw in enumerate(path.read_bytes().splitlines()):
            if not raw.strip():
                continue
            try:
                d = json.loads(raw)
                s = tensorize(d, grid, meta)
            except Exception as exc:
                count["errors"].append(f"{path}:{n + 1}: {type(exc).__name__}: {exc}")
                continue
            count["lines"] += 1
            v = int(s["version"])
            count["versions"][v] = count["versions"].get(v, 0) + 1
            known = set(V2_FIELDS) | set(V2_OPTIONAL)
            for k in d:
                if k not in known:
                    count["extra"][k] = count["extra"].get(k, 0) + 1
            if v >= 2:
                for k in V2_FIELDS:
                    if k not in d:
                        count["missing_annotated"][k] = count["missing_annotated"].get(k, 0) + 1
                for k in V2_EGO:
                    if k not in (d.get("ego") or {}):
                        count["missing_annotated_ego"][k] = count["missing_annotated_ego"].get(k, 0) + 1
                lanes = d.get("lanes") or []
                count["lanes_per_line"].append(len(lanes))
                chunks = sum(len(_chunks(len(l.get("pts") or []), grid.pts)) for l in lanes)
                count["lane_chunks_dropped"] += max(0, chunks - grid.lane_chunks)
                objs = d.get("objects") or []
                count["objects_annotated"] += len(objs)
                past = d.get("objects_past") or {}
                count["objects_with_past"] += sum(1 for o in objs if len(o) >= 9 and str(int(_num(o[8], -1))) in past)
                count["junctions"] += len(d.get("junctions") or [])
                count["conflicts"] += sum(len(j.get("conflicts") or []) for j in d.get("junctions") or [])
                count["goals"] += isinstance(d.get("goal"), dict)
                count["teacher"] += isinstance(d.get("teacher"), dict)
            count["objects_per_line"].append(len(d.get("objects") or []))
            fut = [r[0] for r in d.get("future") or [] if r]
            if len(fut) >= 2:
                count["future_steps"].add(round(float(np.median(np.diff(fut))), 3))
            count["target_points_valid"].append(int(s["target_mask"].sum()))
            for i, name in enumerate(SITUATIONS):
                count["situations"][name] += bool(s["situation"][i])

    def stats(x):
        x = np.asarray(x)
        return {"min": int(x.min()), "median": float(np.median(x)), "max": int(x.max())} if len(x) else None

    for k in ("lanes_per_line", "objects_per_line", "target_points_valid"):
        count[k] = stats(count[k])
    count["future_steps"] = sorted(count["future_steps"])
    count["errors"] = count["errors"][:20]
    log(json.dumps(count, indent=1, default=str))
    return count
