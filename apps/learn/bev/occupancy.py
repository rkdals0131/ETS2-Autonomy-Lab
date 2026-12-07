"""Future occupancy (C10 target frames) measures and the two reference predictors, numpy only.

Measures, per future frame k (time 0.5 (k + 1) s), on the cells where known is 1:
  IoU        |pred & truth| / |pred | truth|, summed over samples before dividing
  new IoU    the same on the cells no object occupies at t (input planes 8-11): the motion part,
             where holding every box where it is scores 0
  corridor   the cells within half the tractor's width of the ego's actual path over the first
             corridor_s of `future` (from base_link at t, through every future point, on by front_m
             along the last heading); occupied = truth there, missed = truth and not pred there,
             false = pred and not truth there

Predictors (both draw boxes with the target's own rule, grid._object_layers with the target
channels, so a perfect box lands on the same cells as the truth):
  constant_velocity  every object of `objects` moves along its yaw at its speed
  line               the ego stack's turn predictor (prediction/predict.hpp, predictor "line") on
                     the sample's scene junction lines; the union of its hypotheses
"""
import math

import numpy as np

from bev import grid as G

HORIZONS_S = (0.5, 1.0, 2.0, 3.0, 4.0, 6.0)
STEP_TIMES = tuple(G.FUTURE_STEP_S * (k + 1) for k in range(G.FUTURE_STEPS))
CORRIDOR_S = 6.0
MOVING_KINDS = (0, 1, 2)
PARKED_KINDS = (3, 4)


def horizon_index(seconds):
    k = round(seconds / G.FUTURE_STEP_S) - 1
    assert 0 <= k < G.FUTURE_STEPS and abs(STEP_TIMES[k] - seconds) < 1e-9
    return k


# ---- Measures -------------------------------------------------------------------------------------
def iou_counts(pred, truth, known):
    """pred, truth, known: [..., S, R, C] (bool or 0/1). Returns (intersection, union), each [..., S]."""
    p, t, m = np.asarray(pred) > 0.5, np.asarray(truth) > 0.5, np.asarray(known) > 0.5
    return (p & t & m).sum((-2, -1)), ((p | t) & m).sum((-2, -1))


def occupied_now(inputs):
    """Cells some object (any kind) occupies at t, from the [28, R, C] input grid."""
    return np.asarray(inputs)[8:12].max(0) > 0.5


def corridor_counts(pred, truth, known, corridor):
    """corridor [R, C] (or broadcastable). Returns (occupied, missed, false) cells, each [..., S]."""
    p, t, m = np.asarray(pred) > 0.5, np.asarray(truth) > 0.5, np.asarray(known) > 0.5
    inside = m & (np.asarray(corridor) > 0.5)
    return (t & inside).sum((-2, -1)), (t & ~p & inside).sum((-2, -1)), (p & ~t & inside).sum((-2, -1))


def corridor_mask(sample, corridor_s=CORRIDOR_S):
    """The ego's actual path band (see the module text) as bool [R, C]."""
    ego = sample.get("ego") or {}
    size = ego.get("size") or {}
    width = G._num(size.get("width_m"), G.DEFAULT_TRACTOR_WIDTH_M)
    front = G._num(size.get("front_m"), G.DEFAULT_FRONT_M)
    pts = [(0.0, 0.0)]
    yaw = 0.0
    for p in sample.get("future") or []:
        if len(p) >= 4 and G._num(p[0]) <= corridor_s + 1e-6:
            pts.append((G._num(p[1]), G._num(p[2])))
            yaw = G._num(p[3], yaw)
    pts.append((pts[-1][0] + front * math.cos(yaw), pts[-1][1] + front * math.sin(yaw)))
    p = np.asarray([q for q in pts if all(math.isfinite(v) for v in q)], float)
    out = np.zeros((G.ROWS, G.COLS), bool)
    ii, jj, _ = G.segment_cells(p[:-1], p[1:], width / 2)
    out[ii, jj] = True
    return out


# ---- Situations -----------------------------------------------------------------------------------
SITUATIONS = ("junction", "following", "lane_change", "yard", "ego_standing")
NEAR_JUNCTION_M = 30.0
FOLLOW_M = 60.0


def situations(sample, inputs):
    """Tags of one sample (several may hold): inputs is its rasterized [28, R, C] grid."""
    ego = sample.get("ego") or {}
    tags = set()
    if sample.get("static"):
        tags.add("yard")
    if (ego.get("lane_change") or {}).get("state", "none") != "none":
        tags.add("lane_change")
    if G._num(ego.get("v"), 0.0) < 0.5:
        tags.add("ego_standing")
    near = (G.XC >= -10) & (G.XC <= NEAR_JUNCTION_M)
    side = np.abs(G.YC) <= 4.0
    if inputs[2][np.ix_(near, side)].any():
        tags.add("junction")
    route = inputs[1]
    for o in sample.get("objects") or []:
        if len(o) < 8 or int(G._num(o[7], 9)) not in MOVING_KINDS:
            continue
        x, y = G._num(o[0]), G._num(o[1])
        cell = G.cell_of(x, y) if math.isfinite(x) and math.isfinite(y) else None
        if cell is not None and 3.0 <= x <= FOLLOW_M and route[cell] > 0.5:
            tags.add("following")
            break
    return tags


# ---- Predictors -----------------------------------------------------------------------------------
def _rows(sample):
    out = []
    for o in sample.get("objects") or []:
        if len(o) < 8:
            continue
        x, y, yaw, v, length, width = (G._num(o[k]) for k in range(6))
        if not all(math.isfinite(q) for q in (x, y, yaw, length, width)):
            continue
        out.append({"x": x, "y": y, "yaw": yaw, "v": max(0.0, G._num(v, 0.0)), "length": length, "width": width,
                    "a": G._num(o[6]), "kind": int(G._num(o[7], 9))})
    return out


def draw_frames(frames):
    """frames: per future step a list of (x, y, yaw, v, length, width, kind). Returns [S, 2, R, C] float32."""
    out = np.zeros((len(frames), 2, G.ROWS, G.COLS), np.float32)
    for k, boxes in enumerate(frames):
        out[k] = G._object_layers(boxes, G._target_channels, 2)[0]
    return out


def constant_velocity(sample, times=STEP_TIMES):
    rows = _rows(sample)
    frames = []
    for t in times:
        frames.append([(r["x"] + r["v"] * t * math.cos(r["yaw"]), r["y"] + r["v"] * t * math.sin(r["yaw"]),
                        r["yaw"], r["v"], r["length"], r["width"], r["kind"]) for r in rows])
    return draw_frames(frames)


def current_occupancy(sample, times=STEP_TIMES):
    """Every object stays where it is (a floor for the other two)."""
    rows = _rows(sample)
    boxes = [(r["x"], r["y"], r["yaw"], 0.0, r["length"], r["width"], r["kind"]) for r in rows]
    return draw_frames([boxes for _ in times])


class LineSettings:
    """predict.hpp PredictSettings' defaults that the line predictor reads."""
    stopped_mps = 0.5
    launch_mps2 = 1.5
    launch_max_mps = 13.9
    line_match_m = 2.5
    line_heading_deg = 30.0
    line_ahead_m = 40.0
    max_branches = 6
    braking_mps2 = 1.0
    held_gap_m = 10.0


class Route:
    """A path to move a box along: points with arc length, straight on past the end."""

    def __init__(self):
        self.p, self.s = [], []

    def add(self, q):
        if self.p and math.hypot(q[0] - self.p[-1][0], q[1] - self.p[-1][1]) < 1e-6:
            return
        self.s.append(0.0 if not self.p else self.s[-1] + math.hypot(q[0] - self.p[-1][0], q[1] - self.p[-1][1]))
        self.p.append((float(q[0]), float(q[1])))

    def at(self, d):
        if len(self.p) < 2:
            return (self.p[0][0], self.p[0][1], 0.0) if self.p else (0.0, 0.0, 0.0)
        if d >= self.s[-1]:
            i = len(self.p) - 2
        elif d > 0:
            i = int(np.searchsorted(self.s, d, side="right")) - 1
        else:
            i = 0
        length = self.s[i + 1] - self.s[i]
        u = (d - self.s[i]) / length
        (x0, y0), (x1, y1) = self.p[i], self.p[i + 1]
        return x0 + u * (x1 - x0), y0 + u * (y1 - y0), math.atan2(y1 - y0, x1 - x0)


def straight(x, y, yaw):
    r = Route()
    r.add((x, y))
    r.add((x + math.cos(yaw) * 1000, y + math.sin(yaw) * 1000))
    return r


def branches(a, lines, s=LineSettings):
    """predict.hpp detail::branches: the lines the vehicle is on or heads into."""
    out = []
    cos_max = math.cos(math.radians(s.line_heading_deg))
    c, sn = math.cos(a["yaw"]), math.sin(a["yaw"])
    for line in lines:
        if len(out) >= s.max_branches:
            break
        if len(line) < 2:
            continue
        best, seg, u = math.inf, 0, 0.0
        for i in range(len(line) - 1):
            dx, dy = line[i + 1][0] - line[i][0], line[i + 1][1] - line[i][1]
            l2 = dx * dx + dy * dy
            t = min(1.0, max(0.0, ((a["x"] - line[i][0]) * dx + (a["y"] - line[i][1]) * dy) / l2)) if l2 > 0 else 0.0
            d = math.hypot(a["x"] - line[i][0] - t * dx, a["y"] - line[i][1] - t * dy)
            if d < best:
                best, seg, u = d, i, t

        def direction(i):
            return math.atan2(line[i + 1][1] - line[i][1], line[i + 1][0] - line[i][0])

        at_start = seg == 0 and u <= 0
        at_end = seg + 2 == len(line) and u >= 1
        h = direction(len(line) - 2)
        tail = (line[-1][0] + math.cos(h) * 1000, line[-1][1] + math.sin(h) * 1000)
        if best <= s.line_match_m and not at_start and not at_end and math.cos(direction(seg) - a["yaw"]) >= cos_max:
            r = Route()
            r.add((a["x"], a["y"]))
            for q in line[seg + 1:]:
                r.add(q)
            r.add(tail)
            out.append(r)
            continue
        ex, ey = line[0][0] - a["x"], line[0][1] - a["y"]
        ahead, lateral = ex * c + ey * sn, abs(-ex * sn + ey * c)
        if 0 <= ahead <= s.line_ahead_m and lateral <= s.line_match_m and math.cos(direction(0) - a["yaw"]) >= cos_max:
            r = Route()
            r.add((a["x"], a["y"]))
            for q in line:
                r.add(q)
            r.add(tail)
            out.append(r)
    return out


def line_hypotheses(rows, lines, times=STEP_TIMES, s=LineSettings):
    """predict.hpp predict() with predictor "line", no zone, no level test and no yielding vehicles.
    Returns per hypothesis (row index, [(x, y, yaw) per time])."""
    out = []

    def launch_s(t):
        tv = s.launch_max_mps / s.launch_mps2
        return 0.5 * s.launch_mps2 * t * t if t <= tv else 0.5 * s.launch_mps2 * tv * tv + s.launch_max_mps * (t - tv)

    def held(k, a):
        if not s.held_gap_m > 0:
            return False
        c0, s0 = math.cos(a["yaw"]), math.sin(a["yaw"])
        for j, b in enumerate(rows):
            if j == k or b["v"] >= s.stopped_mps:
                continue
            dx, dy = b["x"] - a["x"], b["y"] - a["y"]
            ahead, side = dx * c0 + dy * s0, abs(-dx * s0 + dy * c0)
            if ahead > 0 and ahead - a["length"] / 2 - b["length"] / 2 <= s.held_gap_m and side <= max(a["width"], b["width"]):
                return True
        return False

    for k, a in enumerate(rows):
        if a["kind"] not in MOVING_KINDS + PARKED_KINDS:
            continue
        speed = a["v"]
        stopped = speed < s.stopped_mps
        parked = a["kind"] in PARKED_KINDS
        launch = stopped and not parked and not held(k, a)
        if stopped or parked:
            out.append((k, [(a["x"], a["y"], a["yaw"])] * len(times)))
            if not launch:
                continue
        brake = -a["a"] if not stopped and s.braking_mps2 > 0 and math.isfinite(a["a"]) and a["a"] < -s.braking_mps2 else 0.0

        def distance(t):
            return launch_s(t) if stopped else speed * t

        def braking(t):
            ts = speed / brake
            return speed * t - 0.5 * brake * t * t if t < ts else 0.5 * speed * ts

        paths = branches(a, lines, s) if lines and a["kind"] != 2 else []
        if not paths:
            paths = [straight(a["x"], a["y"], a["yaw"])]
        for r in paths:
            out.append((k, [r.at(distance(t)) for t in times]))
            if brake > 0:
                out.append((k, [r.at(braking(t)) for t in times]))
    return out


def junction_lines(sample):
    return [[(G._num(q[0]), G._num(q[1])) for q in line.get("pts") or []]
            for line in sample.get("scene_lines") or [] if isinstance(line, dict) and line.get("kind") == "junction"]


def line_predictor(sample, times=STEP_TIMES):
    rows = _rows(sample)
    hyps = line_hypotheses(rows, junction_lines(sample), times)
    frames = [[] for _ in times]
    for k, poses in hyps:
        r = rows[k]
        for f, (x, y, yaw) in enumerate(poses):
            frames[f].append((x, y, yaw, 0.0, r["length"], r["width"], r["kind"]))
    return draw_frames(frames)


PREDICTORS = {"constant_velocity": constant_velocity, "line": line_predictor, "current": current_occupancy}
