"""Choosing one of a multi-candidate head's trajectories (flow, multi) by cost, for one scene (numpy).

Inputs: candidates [K, T, 4] (ego frame: x, y, yaw, v of base_link), the mode logits [K], the grid
times [T] (s) and the scene's tensorized arrays (scene.tensorize, or one sample of a cache): KEYS.

The world the candidates are judged in (prepare, once per scene):
  objects   every object's boxes over the grid times. On a lane (within LANE_MATCH_M of a lane
            centreline of the map tokens, heading within LANE_HEADING_RAD): along it at its offset
            now, the chunks joined end to start, every branch at a fork (up to BRANCHES); a parked
            object stands; any other along its heading. Distance: the speed now with the
            acceleration now held (a known), within 0 and the larger of the speed now and
            SPEED_CAP_MPS.
  lights    the light tokens ahead: the stop line's distance from the front bumper, the state and
            the time left in it; the one at the stop in force's distance (stop_reason 1, within
            LIGHT_PAIR_M) is the light the planner stops for.
  ego       the tractor (EGO_REAR_M behind base_link to EGO_FRONT_M ahead, EGO_WIDTH_M wide) and,
            with a trailer in the scene (ego hitch, c, l2, length), the trailer: its axle follows
            the kingpin (c behind base_link) as a tractrix of length l2 from the hitch angle now,
            its body from TRAILER_FRONT_M ahead of the kingpin to length behind that, TRAILER_WIDTH_M
            wide.

Cost of a candidate (lower is better; Weights):
  prior     -log of the mode probability (softmax of the logits)
  stop      a stop in force other than a light (barrier, destination, yield, stop sign; and a light
            stop without its light token) whose line is stop_distance ahead of the front bumper: the
            candidate's progress along the route (the largest arc length past base_link's
            projection, as metrics.progress; the bumper moves as far as base_link) passing it by
            more than STOP_TOLERANCE_M costs `stop_hit`, plus `stop_over` per metre past the line.
            A light: the same cost when the candidate's front bumper reaches the line
            (the time linear between grid points) while the light is red, or amber turning red with
            the stop possible at the amber's start (the light stopped for; otherwise at most
            AMBER_DECEL_MPS2 to STOP_MARGIN_M short of the line after STOP_REACTION_S at the
            candidate's speed and place then, no reaction below 1 m/s). The phases: red until the time left ends, then RED_AMBER_S of red-amber,
            both red (signal_stop.hpp stops for either), then green; red-amber until its time left ends; amber until
            it ends, then red; green until it ends, then AMBER_S of amber, then red. A time left not
            known keeps red and amber for the horizon; the light stopped for with no time left known
            (or no known state) is red for the horizon.
  collide   the first grid time at which an ego box overlaps an object box (separating axes) costs
            `collide` x (horizon - t + step) / horizon (an earlier contact costs more)
  headway   an object box ahead of the tractor and overlapping its width (in the candidate's frame
            at that time) nearer than GAP_M + GAP_S x v: `headway` x the mean squared shortfall (m^2)
  route     |lateral offset from the route line| beyond ROUTE_FREE_M: `route` x mean squared excess
  comfort   from the speeds (starting at ego_v) and yaw: `accel` x mean a^2, `jerk` x mean j^2,
            `lat` x mean (v x yaw rate)^2
Candidates below min_prob are not chosen (the top mode always may be). With no cost but the prior
the most likely mode wins.
"""
import dataclasses
import math

import numpy as np

from . import scene as S

# The city simulator's rig about base_link, the drive axle (apps/sim EgoGeometry).
EGO_FRONT_M = 5.2
EGO_REAR_M = 1.0
EGO_WIDTH_M = 2.5
TRAILER_FRONT_M = 1.2       # kingpin to the trailer body's front
TRAILER_WIDTH_M = 2.55
OBJ_DEFAULT_M = (4.6, 1.9)  # an object without a size
GAP_M, GAP_S = 2.0, 1.0
ROUTE_FREE_M = 1.0
STOP_TOLERANCE_M = 1.0
STOP_RANGE_M = 80.0

LIGHT_REMAINING_S = 30.0    # the light token's remaining time scale (scene.tensorize)
LIGHT_PAIR_M = 0.5
AMBER_S = 3.0               # ETS2's signal plans (recorded): amber 3 s
RED_AMBER_S = 1.0           # ETS2's signal plans (recorded): red-amber 1 s
AMBER_DECEL_MPS2, STOP_MARGIN_M = 2.5, 2.0
STOP_REACTION_S = 0.6
UNKNOWN, OFF, AMBER_TO_RED, RED, RED_AMBER, GREEN, ASLEEP = S.LIGHT_STATES

LANE_MATCH_M = 2.0
LANE_HEADING_RAD = math.radians(30)
LANE_JOIN_M = 0.5
LANE_TURN_RAD = math.radians(60)
BRANCHES = 3
SPEED_CAP_MPS = 14.0
TRAILER_SUBSTEPS = 4
KIND_TRAILER, KIND_PARKED = 6, (7, 8)       # obj_attr columns of the kinds (scene.py)



def total_score(safety, quality, value=0., value_weight=0.):
    """Shared by teacher and RAW heads. Last axis is in spec 3.1 order."""
    q = (3 * quality[..., 0] + 2.5 * quality[..., 1] + 1.5 * quality[..., 2]
         + .5 * quality[..., 3] + value_weight * value) / (7.5 + value_weight)
    return safety.prod(-1) * (.1 + .9 * q)


def multi_exit(delta, deadline):
    return (abs(delta) >= 2) & (deadline >= 0) & (deadline <= 260)


def exit_credit(where, toward, inside, progress, deadline):
    return where(toward, 1., where(inside, .5, 0.)) * (progress <= deadline)


@dataclasses.dataclass
class Weights:
    prior: float = 1.0
    stop_hit: float = 100.0
    stop_over: float = 5.0
    collide: float = 200.0
    headway: float = 1.0
    route: float = 2.0
    accel: float = 0.05
    jerk: float = 0.01
    lat: float = 0.05
    min_prob: float = 1e-3


TERMS = ("prior", "stop", "collide", "headway", "route", "comfort")
KEYS = ("route", "route_n", "stop_reason", "stop_distance", "obj_pts", "obj_attr", "obj_mask", "ego_v", "ego",
        "light", "light_mask", "map_pts", "map_attr", "map_mask")


def _progress(xy, route):
    """(arc length along the route past base_link's projection, signed lateral offset) of points
    [..., 2]."""
    s, lat, _ = S.route_project(np.vstack([[0.0, 0.0], xy.reshape(-1, 2)]), route)
    return (s[1:] - s[0]).reshape(xy.shape[:-1]), lat[1:].reshape(xy.shape[:-1])


# ---- Objects ------------------------------------------------------------------------------------
def objects_of(arrays):
    """Objects now: (x, y, yaw, v, length, width, a, kind column or -1) rows [O, 8]."""
    mask = np.asarray(arrays["obj_mask"])[:, 0] > 0.5
    p = np.asarray(arrays["obj_pts"], dtype=np.float64)[mask, 0]
    attr = np.asarray(arrays["obj_attr"], dtype=np.float64)[mask]
    length, width = attr[:, 0] * 10.0, attr[:, 1] * 3.0
    length = np.where(length > 0.1, length, OBJ_DEFAULT_M[0])
    width = np.where(width > 0.1, width, OBJ_DEFAULT_M[1])
    acc = np.where(attr[:, 3] > 0.5, attr[:, 2] * S.ACC, 0.0)
    kinds = attr[:, 4:10]
    kind = np.where(kinds.max(1) > 0.5, 4 + kinds.argmax(1), -1) if len(attr) else np.zeros(0)
    return np.stack([p[:, 0] * S.POS, p[:, 1] * S.POS, np.arctan2(p[:, 3], p[:, 2]), p[:, 4] * S.SPEED, length, width,
                     acc, kind], 1)


def lanes_of(arrays):
    """The lane centreline chunks of the map tokens ([n, 2] points each) and each chunk's successors
    (chunks starting within LANE_JOIN_M of its end, turning less than LANE_TURN_RAD; straightest
    first)."""
    attr = np.asarray(arrays["map_attr"])
    mask = np.asarray(arrays["map_mask"]) > 0.5
    pts = np.asarray(arrays["map_pts"], dtype=np.float64)
    chunks = [pts[i, mask[i], :2] * S.POS for i in range(len(attr)) if attr[i, 1] > 0.5 and mask[i].sum() >= 2]
    return chunks, lane_successors(chunks)


def lane_successors(chunks):
    """Branch order shared by motion prediction and recorded traffic analysis."""
    if not chunks:
        return []
    first = np.array([c[0] for c in chunks])
    last = np.array([c[-1] for c in chunks])
    h_in = np.array([math.atan2(*(c[1] - c[0])[::-1]) for c in chunks])
    h_out = np.array([math.atan2(*(c[-1] - c[-2])[::-1]) for c in chunks])
    gap = np.linalg.norm(last[:, None] - first[None], axis=-1)
    turn = np.abs(S.wrap(h_in[None] - h_out[:, None]))
    np.fill_diagonal(gap, np.inf)
    succ = [sorted(np.flatnonzero((gap[i] < LANE_JOIN_M) & (turn[i] < LANE_TURN_RAD)), key=lambda j, i=i: turn[i, j])
            for i in range(len(chunks))]
    return succ


def _segments(chunks):
    """Every chunk's segments: start [S, 2], vector [S, 2], chunk [S], index in the chunk [S]."""
    a = np.concatenate([p[:-1] for p in chunks])
    ab = np.concatenate([np.diff(p, axis=0) for p in chunks])
    chunk = np.concatenate([np.full(len(p) - 1, c) for c, p in enumerate(chunks)])
    index = np.concatenate([np.arange(len(p) - 1) for p in chunks])
    return a, ab, chunk, index


def _match(segments, x, y, yaw, keep=None):
    """(chunk, segment, the point's projection [2], its signed offset left +) of the lane segment
    nearest the point within LANE_MATCH_M and heading within LANE_HEADING_RAD, the point not past the chunk's
    ends by more than LANE_JOIN_M, or None. keep: (chunk,
    half width) of the lane matched before: while the point is within that half width of the chunk and
    heads within LANE_HEADING_RAD of it, the match stays on that chunk."""
    a, ab, chunk, index = segments
    seg = (ab ** 2).sum(1)
    u = np.clip(((x - a[:, 0]) * ab[:, 0] + (y - a[:, 1]) * ab[:, 1]) / np.maximum(seg, 1e-9), 0.0, 1.0)
    d = np.hypot(a[:, 0] + u * ab[:, 0] - x, a[:, 1] + u * ab[:, 1] - y)
    t =((x - a[:, 0]) * ab[:, 0] + (y - a[:, 1]) * ab[:, 1]) / np.maximum(seg, 1e-9)
    last = np.append(index[1:] == 0, True)
    past = ((index == 0) & (-t * np.sqrt(seg) > LANE_JOIN_M)) | (last & ((t - 1.0) * np.sqrt(seg) > LANE_JOIN_M))
    heads = (np.cos(np.arctan2(ab[:, 1], ab[:, 0]) - yaw) >= math.cos(LANE_HEADING_RAD)) & (seg > 1e-9) & ~past
    ok = heads & (d <= LANE_MATCH_M)
    if keep is not None:
        on = heads & (chunk == keep[0]) & (d <= keep[1])
        if on.any():
            ok = on
    if not ok.any():
        return None
    i = int(np.argmin(np.where(ok, d, np.inf)))
    lat = (ab[i, 0] * (y - a[i, 1]) - ab[i, 1] * (x - a[i, 0])) / math.sqrt(seg[i])
    return int(chunk[i]), int(index[i]), a[i] + u[i] * ab[i], lat


def _branches(chunks, succ, start, need):
    """Centrelines from the matched projection on, one per branch at a fork (up to BRANCHES), each
    until it is need metres long or its chunks end; none of no length (the projection at a lane's end)."""
    c0, i0, q, _ = start
    head = np.vstack([q, chunks[c0][i0 + 1:]])
    out, stack = [], [(head, c0, float(np.linalg.norm(np.diff(head, axis=0), axis=1).sum()), {c0})]
    while stack and len(out) < BRANCHES:
        pts, c, length, seen = stack.pop()
        nxt = [j for j in succ[c] if j not in seen] if length < need else []
        if not nxt:
            if length > 1e-9:
                out.append(pts)
            continue
        for j in reversed(nxt):
            more = chunks[j][1:]
            step = float(np.linalg.norm(np.diff(np.vstack([pts[-1:], more]), axis=0), axis=1).sum())
            stack.append((np.vstack([pts, more]), j, length + step, seen | {j}))
    return out


def _along(line, s):
    """Points [T, 2] and headings [T] at arc lengths s on a polyline, straight on past its end."""
    seg = np.diff(line, axis=0)
    n = np.linalg.norm(seg, axis=1)
    keep = n > 1e-9
    if not keep.any():
        return np.repeat(line[:1], len(s), 0), np.zeros(len(s))
    line = np.vstack([line[:1], line[1:][keep]])
    seg, n = seg[keep], n[keep]
    cum = np.concatenate([[0.0], np.cumsum(n)])
    k = np.clip(np.searchsorted(cum, s, side="right") - 1, 0, len(n) - 1)
    u = (s - cum[k]) / n[k]
    return line[k] + u[:, None] * seg[k], np.arctan2(seg[k, 1], seg[k, 0])


def travel(v, a, times):
    """Distance [T] at the times with the speed v and the acceleration a held, the speed within 0 and
    max(v, SPEED_CAP_MPS)."""
    v = max(float(v), 0.0)
    t = np.asarray(times, dtype=np.float64)
    if a < 0:
        ts = v / -a
        return np.where(t < ts, v * t + 0.5 * a * t * t, 0.5 * v * ts)
    cap = max(v, SPEED_CAP_MPS)
    if a <= 0 or v >= cap:
        return v * t
    tc = (cap - v) / a
    return np.where(t < tc, v * t + 0.5 * a * t * t, v * tc + 0.5 * a * tc * tc + cap * (t - tc))


def predict_objects(arrays, times):
    """Every object's hypotheses: (centres [H, T, 2], yaw [H, T], half sizes [H, 2] along and across,
    the object row of each [H], on a lane [H] bool)."""
    obj = objects_of(arrays)
    times = np.asarray(times, dtype=np.float64)
    chunks, succ = lanes_of(arrays)
    segments = _segments(chunks) if chunks else None
    cen, yaw, half, owner, lane = [], [], [], [], []
    for o, (x, y, h, v, length, width, a, kind) in enumerate(obj):
        parked = int(kind) in KIND_PARKED
        s = np.zeros(len(times)) if parked else travel(v, a, times)
        start = _match(segments, x, y, h) if chunks and not parked and int(kind) != KIND_TRAILER else None
        lines = _branches(chunks, succ, start, float(s[-1]) if len(s) else 0.0) if start else []
        if not lines:
            start = None
            lines = [np.array([[x, y], [x + math.cos(h), y + math.sin(h)]])]
        for line in lines:
            p, hh = _along(line, s)
            if start is None:
                hh = np.full(len(times), h)
            else:
                p = p + start[3] * np.stack([-np.sin(hh), np.cos(hh)], -1)
            cen.append(p)
            yaw.append(hh)
            half.append((0.5 * length, 0.5 * width))
            owner.append(o)
            lane.append(start is not None)
    if not cen:
        return np.zeros((0, len(times), 2)), np.zeros((0, len(times))), np.zeros((0, 2)), np.zeros(0, int), np.zeros(0, bool)
    return np.array(cen), np.array(yaw), np.array(half), np.array(owner), np.array(lane)


# ---- Ego ----------------------------------------------------------------------------------------
def scoring_inputs(scene, grid):
    """Score the full observed route and rig independently of the fixed-size model inputs."""
    arrays = S.tensorize({**scene, "future": []}, grid)
    route = scene.get("route") or []
    if len(route) > arrays["route_n"]:
        arrays["route"] = np.asarray(route, dtype=np.float32)
        arrays["route_n"] = len(route)
    trailer = scene.get("ego", {}).get("trailer")
    if trailer and trailer.get("second"):
        arrays["rig"] = trailer
    return arrays


def trailer_of(arrays):
    """(hitch angle now, c, l2, length) of the ego's trailer, or None."""
    e = np.asarray(arrays["ego"], dtype=np.float64)
    if e[16] < 0.5 or e[18] <= 0 or e[19] <= 0:
        return None
    return float(e[3]), float(e[17] * 10.0), float(e[18] * 10.0), float(e[19] * 20.0)


def trailer_yaw(cands, times, hitch, c, l2):
    """The trailer's heading [K, T] along candidates [K, T, >=3] from the hitch angle now (tractor yaw -
    trailer yaw): the kingpin (c behind base_link, the pose linear between grid points) moves in
    TRAILER_SUBSTEPS chords per grid step; along a chord of length s the angle b between the chord and
    the trailer (axle l2 behind the kingpin, without slip) follows the tractrix,
    tan(b / 2) -> tan(b / 2) exp(-s / l2)."""
    return _trailer_headings(cands, hitch, c, l2)[0]


def _trailer_headings(cands, hitch, c, l2, second=None):
    cands = np.asarray(cands, dtype=np.float64)
    k_n = len(cands)
    x = np.concatenate([np.zeros((k_n, 1)), cands[..., 0]], 1)
    y = np.concatenate([np.zeros((k_n, 1)), cands[..., 1]], 1)
    h = np.unwrap(np.concatenate([np.zeros((k_n, 1)), cands[..., 2]], 1), axis=1)
    u = (np.arange(TRAILER_SUBSTEPS + 1) / TRAILER_SUBSTEPS)[1:]
    hf = np.concatenate([h[:, :1], (h[:, :-1, None] + u * np.diff(h, axis=1)[..., None]).reshape(k_n, -1)], 1)
    # Between grid points the cubic Hermite curve with the poses' headings as tangents.
    chord = np.hypot(np.diff(x, axis=1), np.diff(y, axis=1))[..., None]
    h00, h10, h01, h11 = 2 * u ** 3 - 3 * u ** 2 + 1, u ** 3 - 2 * u ** 2 + u, -2 * u ** 3 + 3 * u ** 2, u ** 3 - u ** 2

    def curve(p, f):
        fine = h00 * p[:, :-1, None] + h01 * p[:, 1:, None] + chord * (h10 * f(h[:, :-1, None]) + h11 * f(h[:, 1:, None]))
        return np.concatenate([p[:, :1], fine.reshape(k_n, -1)], 1)

    kx, ky = curve(x, np.cos) - c * np.cos(hf), curve(y, np.sin) - c * np.sin(hf)

    def follow(px, py, initial, wheelbase):
        dx, dy = np.diff(px, axis=1), np.diff(py, axis=1)
        length = np.hypot(dx, dy)
        angle, decay = np.arctan2(dy, dx), np.exp(-length / wheelbase)
        yaw = np.empty_like(px)
        yaw[:, 0] = initial
        for j in range(length.shape[1]):
            b = S.wrap(angle[:, j] - yaw[:, j])
            next_yaw = angle[:, j] - 2 * np.arctan(np.tan(0.5 * b) * decay[:, j])
            yaw[:, j + 1] = np.where(length[:, j] > 1e-9, next_yaw, yaw[:, j])
        return yaw

    lead = follow(kx, ky, -hitch, l2)
    headings = [lead[:, TRAILER_SUBSTEPS::TRAILER_SUBSTEPS]]
    if second is not None:
        offset = l2 + second["c_m"]
        tail = follow(kx - offset * np.cos(lead), ky - offset * np.sin(lead),
                      -hitch - second["hitch"], second["l2_m"])
        headings.append(tail[:, TRAILER_SUBSTEPS::TRAILER_SUBSTEPS])
    return headings


def ego_boxes(cands, times, arrays):
    """The ego's boxes along candidates [K, T, 4]: centres [K, T, B, 2], yaw [K, T, B], half sizes
    [B, 2]; each body has a separate box, including the B-double's exposed chassis."""
    c = np.asarray(cands, dtype=np.float64)
    yaw = c[..., 2]
    off = 0.5 * (EGO_FRONT_M - EGO_REAR_M)
    cen = [np.stack([c[..., 0] + off * np.cos(yaw), c[..., 1] + off * np.sin(yaw)], -1)]
    yaws = [yaw]
    half = [(0.5 * (EGO_FRONT_M + EGO_REAR_M), 0.5 * EGO_WIDTH_M)]
    tr = trailer_of(arrays)
    if tr is not None:
        hitch, hc, l2, length = tr
        rig = arrays.get("rig")
        second = rig.get("second") if rig else None
        headings = _trailer_headings(c, hitch, hc, l2, second)
        ty = headings[0]
        kx, ky = c[..., 0] - hc * np.cos(yaw), c[..., 1] - hc * np.sin(yaw)

        def add(px, py, psi, box):
            back = 0.5 * (box["rear_m"] - box["front_m"])
            cen.append(np.stack([px - back * np.cos(psi), py - back * np.sin(psi)], -1))
            yaws.append(psi)
            half.append((0.5 * (box["rear_m"] + box["front_m"]), box["half_width_m"]))

        if second is None:
            add(kx, ky, ty, dict(front_m=TRAILER_FRONT_M, rear_m=length - TRAILER_FRONT_M,
                                 half_width_m=0.5 * TRAILER_WIDTH_M))
        else:
            add(kx, ky, ty, rig)
            if rig.get("chassis"):
                add(kx, ky, ty, rig["chassis"])
            offset = l2 + second["c_m"]
            add(kx - offset * np.cos(ty), ky - offset * np.sin(ty), headings[1], second)
    return np.stack(cen, 2), np.stack(yaws, 2), np.array(half)


# ---- Lights -------------------------------------------------------------------------------------
def lights_of(arrays):
    """The light tokens ahead of the front bumper: (distance m, state code or None, time left s or
    nan, stopped for) each."""
    tok = np.asarray(arrays["light"], dtype=np.float64)
    mask = np.asarray(arrays["light_mask"]) > 0.5
    reason, dist = int(arrays["stop_reason"]), float(arrays["stop_distance"])
    out = []
    for row in tok[mask]:
        d = row[0] * S.DIST
        if d < 0:
            continue
        hot = row[3:3 + len(S.LIGHT_STATES)]
        state = S.LIGHT_STATES[int(hot.argmax())] if hot.max() > 0.5 else None
        rem = row[1] * LIGHT_REMAINING_S if row[2] > 0.5 else math.nan
        out.append((d, state, rem, reason == 1 and abs(d - dist) <= LIGHT_PAIR_M))
    return out


def light_windows(state, rem, stopped_for):
    """[(start, end, "red" | "amber")] times (s from now) in which passing the light's line breaks it."""
    known = math.isfinite(rem)
    if state in (OFF, ASLEEP):
        return []
    if state not in (RED, AMBER_TO_RED, GREEN, RED_AMBER) or (stopped_for and not known and state != GREEN):
        return [(0.0, math.inf, "red")] if stopped_for else []
    if state == RED:
        return [(0.0, rem + RED_AMBER_S if known else math.inf, "red")]
    if state == RED_AMBER:
        return [(0.0, rem if known else math.inf, "red")]
    if state == AMBER_TO_RED:
        return [(0.0, rem, "amber"), (rem, math.inf, "red")] if known else [(0.0, math.inf, "amber")]
    if state == GREEN and known:
        return [(rem, rem + AMBER_S, "amber"), (rem + AMBER_S, math.inf, "red")]
    return []


def signal_reached(progress, distance):
    """A bumper approaching the line reaches it at equality. Standing on it is not a new crossing."""
    return (progress > 0) & (progress >= distance)


def _first_pass(p, t, line):
    """[K] first time the progress p [K, T+1] (at the times t [T+1], linear between) reaches the signal line;
    nan when it never does."""
    over = signal_reached(p, line)
    hit = over.any(1)
    i = np.where(hit, over.argmax(1), 0)
    out = np.where(hit, 0.0, np.nan)
    k = np.flatnonzero(hit & (i > 0))
    p0, p1 = p[k, i[k] - 1], p[k, i[k]]
    out[k] = t[i[k] - 1] + (line - p0) / (p1 - p0) * (t[i[k]] - t[i[k] - 1])
    return out


def _at(x, t, when):
    """Per row of x [K, T+1] at the times t, its value at when[K] (linear)."""
    return np.array([np.interp(w, t, row) for row, w in zip(x, when)])


def amber_stoppable(distance, speed):
    room = np.where(speed < 1., distance, distance - STOP_REACTION_S * speed - STOP_MARGIN_M)
    return ((room > 0) & (speed**2 <= 2 * AMBER_DECEL_MPS2 * room)) | (speed < .1)


def light_breaks(prog, speeds, times, v0, lights):
    """[K] whether each candidate reaches a light's line in a red window, or in an
    amber window with the stop possible at its start; and [K] the largest overshoot of such a line."""
    k_n = prog.shape[0]
    p = np.concatenate([np.zeros((k_n, 1)), prog], 1)
    v = np.concatenate([np.full((k_n, 1), v0), speeds], 1)
    t = np.concatenate([[0.0], times])
    broke = np.zeros(k_n, dtype=bool)
    over = np.zeros(k_n)
    if not lights:
        return broke, over
    token_progress = (p / S.DIST).astype(np.float32)
    for d, state, rem, stopped_for in lights:
        tc = _first_pass(token_progress, t, np.float32(d / S.DIST))
        if np.isnan(tc).all():
            continue
        bad = np.zeros(k_n, dtype=bool)
        for start, end, kind in light_windows(state, rem, stopped_for):
            inside = (tc >= start) & (tc < end)
            if kind == "amber" and not stopped_for and inside.any():
                ts = np.full(k_n, start)
                room = d - _at(p, t, ts)
                vs = np.maximum(_at(v, t, ts), 0.0)
                inside &= amber_stoppable(room, vs)
            bad |= inside
        broke |= bad
        over = np.where(bad, np.maximum(over, p.max(1) - d), over)
    return broke, over


# ---- Costs --------------------------------------------------------------------------------------
def prepare(arrays, times):
    """The scene's world for costs (module docstring), at the grid times."""
    cen, yaw, half, owner, lane = predict_objects(arrays, times)
    return {"obj_c": cen, "obj_yaw": yaw, "obj_half": half, "obj_owner": owner, "obj_lane": lane,
            "lights": lights_of(arrays)}


def _boxes_overlap(c1, h1, a1, c2, h2, a2):
    """Separating axes of oriented rectangles (centres [..., 2], half sizes [..., 2] along and across,
    headings [...]); broadcast; True where they overlap."""
    u1 = np.stack([np.cos(a1), np.sin(a1)], -1)
    v1 = np.stack([-np.sin(a1), np.cos(a1)], -1)
    u2 = np.stack([np.cos(a2), np.sin(a2)], -1)
    v2 = np.stack([-np.sin(a2), np.cos(a2)], -1)
    d = c2 - c1
    apart = np.zeros(np.broadcast_shapes(d.shape[:-1], u1.shape[:-1], u2.shape[:-1]), dtype=bool)
    for ax in (u1, v1, u2, v2):
        dot = lambda w: np.abs((w * ax).sum(-1))  # noqa: E731
        reach = h1[..., 0] * dot(u1) + h1[..., 1] * dot(v1) + h2[..., 0] * dot(u2) + h2[..., 1] * dot(v2)
        apart |= dot(d) > reach
    return ~apart


def costs(cands, logits, times, arrays, w=None, world=None):
    """Per-candidate costs: dict of TERMS -> [K] and the details (collide_t: first contact time or
    nan, overshoot_m: progress past the stop in force's line or nan, light_cross: 1 where a light
    is broken (light_breaks; a light stop without its token: reaching the line),
    stop_cross: 1 where another stop in force is overshot past STOP_TOLERANCE_M, headway_short_m:
    the largest shortfall, progress_m). world: prepare(arrays, times) (made here when None; it may
    hold more times than the candidates)."""
    w = w or Weights()
    c = np.asarray(cands, dtype=np.float64)
    k_n, t_n = c.shape[:2]
    times = np.asarray(times, dtype=np.float64)[:t_n]
    world = world if world is not None else prepare(arrays, times)
    lg = np.asarray(logits, dtype=np.float64)
    logp = lg - lg.max() - math.log(np.exp(lg - lg.max()).sum())
    out = {"prior": -w.prior * logp}

    n = int(arrays["route_n"])
    route = np.asarray(arrays["route"], dtype=np.float64)[:n] if n >= 2 else None
    if route is not None:
        prog, lat = _progress(c[..., :2], route)
    else:
        prog, lat = c[..., 0], np.zeros((k_n, t_n))
    reach = prog.max(1)
    reason, dist = int(arrays["stop_reason"]), float(arrays["stop_distance"])
    over = np.full(k_n, np.nan)
    stop = np.zeros(k_n)
    stop_cross = np.zeros(k_n)
    lights = world["lights"]
    paired = any(x[3] for x in lights)
    light_cross, light_over = light_breaks(prog, c[..., 3], times, float(arrays["ego_v"]), lights)
    light_cost = np.where(light_cross, w.stop_hit + w.stop_over * light_over, 0.0)
    if reason > 0 and 0 <= dist <= STOP_RANGE_M:
        over = reach - dist
        if not (reason == 1 and paired):
            crossed = signal_reached(reach, dist) if reason == 1 else over > STOP_TOLERANCE_M
            stop = np.where(crossed, w.stop_hit, 0.0) + w.stop_over * np.maximum(over, 0.0)
            if reason == 1:
                light_cross = light_cross | crossed
            else:
                stop_cross = crossed.astype(float)
    out["stop"] = np.maximum(stop, light_cost)
    out["route"] = w.route * (np.maximum(np.abs(lat) - ROUTE_FREE_M, 0.0) ** 2).mean(1)

    collide_t = np.full(k_n, np.nan)
    short = np.zeros(k_n)
    head = np.zeros(k_n)
    collide = np.zeros(k_n)
    if np.size(world["obj_c"]):
        ec, eyaw, eh = ego_boxes(c, times, arrays)                                              # [K, T, B, ...]
        centers = world["obj_c"]
        oc = np.swapaxes(centers[..., :t_n, :], -3, -2)
        if oc.ndim == 3:
            oc = oc[None]
        oyaw = world["obj_yaw"][:, :t_n].T[None]                                                # [1, T, H]
        oh = world["obj_half"][None, None]                                                      # [1, 1, H, 2]
        present = world.get("present")
        hit = np.zeros((k_n, t_n), dtype=bool)
        for b in range(ec.shape[2]):
            overlap = _boxes_overlap(ec[:, :, b, None], eh[b], eyaw[:, :, b, None], oc, oh, oyaw)
            if present is not None:
                overlap &= present[:, :t_n].T
            hit |= overlap.any(-1)
        first = np.where(hit.any(1), hit.argmax(1), -1)
        horizon = times[-1]
        step = times[0]
        for k in range(k_n):
            if first[k] >= 0:
                collide_t[k] = times[first[k]]
                collide[k] = w.collide * (horizon - collide_t[k] + step) / horizon
        # Headway in the candidate's frame at each time.
        ego_yaw = c[..., 2][:, :, None]
        dx = oc[..., 0] - c[..., 0][:, :, None]
        dy = oc[..., 1] - c[..., 1][:, :, None]
        cy, sy = np.cos(ego_yaw), np.sin(ego_yaw)
        fx, fy = dx * cy + dy * sy, -dx * sy + dy * cy                                          # [K, T, H]
        rel = oyaw - ego_yaw
        half_len = np.abs(np.cos(rel)) * oh[..., 0] + np.abs(np.sin(rel)) * oh[..., 1]
        half_wid = np.abs(np.sin(rel)) * oh[..., 0] + np.abs(np.cos(rel)) * oh[..., 1]
        ahead = (np.abs(fy) < 0.5 * EGO_WIDTH_M + half_wid) & (fx > 0)
        if present is not None:
            ahead &= present[:, :t_n].T
        gap = fx - half_len - EGO_FRONT_M
        need = GAP_M + GAP_S * np.maximum(c[..., 3], 0.0)[:, :, None]
        shortfall = np.where(ahead, np.maximum(need - gap, 0.0), 0.0).max(-1)                  # [K, T]
        short = shortfall.max(1)
        head = w.headway * (shortfall ** 2).mean(1)
    out["collide"] = collide
    out["headway"] = head

    v0 = float(arrays["ego_v"])
    dt = np.diff(np.concatenate([[0.0], times]))
    acc = np.diff(np.concatenate([np.full((k_n, 1), v0), c[..., 3]], 1), axis=1) / dt
    jerk = np.diff(acc, axis=1) / dt[1:] if t_n > 1 else np.zeros((k_n, 0))
    yaw = np.unwrap(np.concatenate([np.zeros((k_n, 1)), c[..., 2]], 1), axis=1)
    a_lat = c[..., 3] * np.diff(yaw, axis=1) / dt
    out["comfort"] = (w.accel * (acc ** 2).mean(1) + w.jerk * ((jerk ** 2).mean(1) if t_n > 1 else 0.0)
                      + w.lat * (a_lat ** 2).mean(1))
    details = {"collide_t": collide_t, "overshoot_m": over, "light_cross": light_cross.astype(float), "stop_cross": stop_cross,
               "headway_short_m": short, "progress_m": reach}
    return out, details


def pick(cands, logits, times, arrays, w=None, world=None):
    """{"index": the chosen candidate, "top": the most likely mode, "total": [K], "costs", "details"}."""
    w = w or Weights()
    terms, details = costs(cands, logits, times, arrays, w, world)
    total = sum(terms[t] for t in TERMS)
    lg = np.asarray(logits, dtype=np.float64)
    top = int(np.argmax(lg))
    prob = np.exp(lg - lg.max())
    prob /= prob.sum()
    allowed = prob >= w.min_prob
    allowed[top] = True
    index = int(np.argmin(np.where(allowed, total, np.inf)))
    return {"index": index, "top": top, "total": total, "costs": terms, "details": details}


def check(traj, times, arrays, w=None, world=None):
    """The details of one trajectory [T, 4] (only its first len(times) points)."""
    t = np.asarray(traj)[None, :len(times)]
    _, details = costs(t, np.zeros(1), times, arrays, w, world)
    return {k: float(v[0]) for k, v in details.items()}


def evaluate(traj, logits, data, times, w=None):
    """Over a split: traj [N, K, T, 4], logits [N, K], data the KEYS arrays plus target,
    target_mask and situation [N, ...]. Returns {"pick": [N] chosen candidates (the top mode when
    K is 1), "summary": per trajectory kind (top: the most likely mode, scored: the pick, target:
    the stack's, on its valid points) the shares of samples whose trajectory meets a predicted object
    box (collide; collide_following among the "following" samples), falls short of the headway
    (headway_short, following samples), breaks a light (light_cross: among the samples with a light
    stop in force within STOP_RANGE_M; light_cross_any: among the samples with a light token ahead),
    overshoots another stop in force within STOP_RANGE_M (stop_cross, among those samples); and
    changed: the share where the pick is not the top mode}."""
    traj, logits = np.asarray(traj), np.asarray(logits)
    times = np.asarray(times)
    n, k_n = traj.shape[:2]
    follow = np.asarray(data["situation"])[:, S.SITUATIONS.index("following")]
    picks = np.zeros(n, dtype=np.int64)
    rows = {"top": [], "scored": [], "target": []}
    any_light = np.zeros(n, dtype=bool)
    for i in range(n):
        arrays = {k: data[k][i] for k in KEYS}
        world = prepare(arrays, times)
        any_light[i] = bool(world["lights"])
        top = int(np.argmax(logits[i]))
        if k_n > 1:
            choice = pick(traj[i], logits[i], times, arrays, w, world)
            picks[i] = choice["index"]
            det = choice["details"]
            rows["top"].append({k: float(v[top]) for k, v in det.items()})
            rows["scored"].append({k: float(v[picks[i]]) for k, v in det.items()})
        else:
            rows["top"].append(check(traj[i, 0], times, arrays, w, world))
            rows["scored"].append(rows["top"][-1])
        valid = int(np.asarray(data["target_mask"][i]).sum())
        rows["target"].append(check(data["target"][i], times[:valid], arrays, w, world) if valid else None)
    reason, dist = np.asarray(data["stop_reason"]), np.asarray(data["stop_distance"])
    in_range = (dist >= 0) & (dist <= STOP_RANGE_M)
    light = (reason == 1) & in_range
    other_stop = (reason > 1) & in_range

    def share(flags, sel):
        sel = sel & np.array([f is not None for f in flags])
        return {"n": int(sel.sum()), "share": float(np.mean([flags[j] for j in np.flatnonzero(sel)])) if sel.any() else float("nan")}

    summary = {}
    for kind, r in rows.items():
        ok = np.array([x is not None for x in r])
        collide = [None if x is None else bool(np.isfinite(x["collide_t"])) for x in r]
        short = [None if x is None else x["headway_short_m"] > 0 for x in r]
        cross = [None if x is None else x["light_cross"] > 0 for x in r]
        stop = [None if x is None else x["stop_cross"] > 0 for x in r]
        summary[kind] = {"collide": share(collide, ok), "collide_following": share(collide, ok & follow),
                         "headway_short": share(short, ok & follow), "light_cross": share(cross, ok & light),
                         "light_cross_any": share(cross, ok & any_light), "stop_cross": share(stop, ok & other_stop)}
    summary["changed"] = float(np.mean(picks != np.asarray(logits).argmax(1))) if n else float("nan")
    return {"pick": picks, "summary": summary}
