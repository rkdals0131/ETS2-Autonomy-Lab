"""The semantic BEV grid C10 v1, drawn from one scene sample (recorded C7) with numpy.

    inputs, info = rasterize(sample)           # float32 [28, 320, 160]
    target, known = rasterize_target(sample)   # float32 [12, 4, 320, 160], [12, 320, 160]

Frame: the ego frame of the sample (origin base_link, x forward, y left). Cell (i, j) covers
x in [-40 + 0.5 i, -40 + 0.5 (i + 1)) and y in [-40 + 0.5 j, -40 + 0.5 (j + 1)); j = 0 is the right
edge. Every rule tests the cell centre (-40 + 0.5 (i + 0.5), -40 + 0.5 (j + 0.5)):
  polygon   the centre is inside or on the boundary (EPS)
  line      the centre is within 0.25 m (+ EPS) of a segment
  lane band the union of the rectangles centre +- width / 2 between consecutive centreline points
  velocity  the occupying object's (v cos yaw, v sin yaw) / 20 m/s in the ego frame; where objects
            overlap the one whose centre is nearest to the ego wins; 0 elsewhere

Stop lines (channels 5 must / 6 go): a light on the route (its id in light_ids matched by
semaphore_ids) is drawn from `lights` at its route distance d, measured from the front bumper
(front_m of ego.size, else DEFAULT_FRONT_M) along `route`; every other light or barrier of
`semaphores` is projected onto the nearest lane centreline (within 5 m) as a segment across the
lane of the lane's width, else drawn as a disc of radius 1 m around its position. Without ids every
semaphore is drawn at its own position and every route light from `lights` as well. A stop sign
in force (stop.reason 5) is a must line at stop.distance_m from the front bumper on the route.
  must: light red (2) or amber to red (1); barrier closing (0), closed (1), opening (2), unknown (4)
  go:   light green (8); barrier open (3)
  other light states (off 0, amber to green 4, asleep 32, unknown -1) are not drawn.

Objects: kinds 0 car, 1 heavy, 2 trailer, 3 and 4 parked; kind 9 (unknown) is drawn nowhere. The
past frames (t - 0.5 s, t - 1.0 s) take the object's size and kind from `objects`. Future frames
take size and kind from `objects_future_info` ({"id": [length, width, kind]}) or else from
`objects`; an id with neither is skipped. known (per future frame): 0 on the cells of the last box
of every object whose record ends before that frame's time, 1 elsewhere.

The ego trailer: kingpin at (-c_m, 0), heading -hitch in the ego frame, the box from front_m ahead
of the kingpin (trailer.front_m, else DEFAULT_TRAILER_FRONT_M) to length_m behind that front.
"""
import math

import numpy as np

BEV_VERSION = 1
X_MIN, X_MAX, Y_MIN, Y_MAX, CELL = -40.0, 120.0, -40.0, 40.0, 0.5
ROWS, COLS = 320, 160
EPS = 1e-6
LINE_HALF_M = 0.25
SPEED_SCALE = 20.0
STOP_LANE_NEAR_M = 5.0
STOP_DISC_M = 1.0
FUTURE_STEP_S, FUTURE_STEPS = 0.5, 12
PAST_DT = (0.5, 1.0)

DEFAULT_FRONT_M = 4.66
DEFAULT_REAR_M = 2.29
DEFAULT_TRACTOR_WIDTH_M = 2.5
DEFAULT_TRAILER_FRONT_M = 1.489
DEFAULT_TRAILER_WIDTH_M = 2.55
DEFAULT_LANE_WIDTH_M = 3.5

CHANNELS = (
    "drivable", "route", "junction", "lane_centre", "road_edge", "stop_must", "stop_go", "static_obstacle",
    "car_t", "heavy_t", "trailer_t", "parked_t", "vx_t", "vy_t",
    "car_t-0.5", "heavy_t-0.5", "trailer_t-0.5", "parked_t-0.5", "vx_t-0.5", "vy_t-0.5",
    "car_t-1.0", "heavy_t-1.0", "trailer_t-1.0", "parked_t-1.0", "vx_t-1.0", "vy_t-1.0",
    "ego_tractor", "ego_trailer",
)
TARGET_CHANNELS = ("all", "heavy_trailer", "vx", "vy")
OBJECT_CHANNEL = {0: 0, 1: 1, 2: 2, 3: 3, 4: 3}
LIGHT_MUST, LIGHT_GO = (1, 2), (8,)
BARRIER_GO = (3,)

XC = (X_MIN + CELL * (np.arange(ROWS) + 0.5)).astype(np.float64)
YC = (Y_MIN + CELL * (np.arange(COLS) + 0.5)).astype(np.float64)


def cell_of(x, y):
    """The cell (i, j) holding a point, or None outside the grid."""
    i, j = math.floor((x - X_MIN) / CELL), math.floor((y - Y_MIN) / CELL)
    return (i, j) if 0 <= i < ROWS and 0 <= j < COLS else None


def _num(x, default=math.nan):
    try:
        x = float(x)
    except (TypeError, ValueError):
        return default
    return x if math.isfinite(x) else default


def _row_range(lo, hi, origin, n):
    """Indices whose cell centre lies in [lo, hi] (inclusive with EPS)."""
    a = max(0, math.ceil((lo - EPS - origin) / CELL - 0.5))
    b = min(n - 1, math.floor((hi + EPS - origin) / CELL - 0.5))
    return a, b


# ---- Batched primitives ---------------------------------------------------------------------------
CHUNK = 512


def _evaluate(lo, hi, test):
    """Run test(item indices, px, py, valid) over a window of cells around each item's box [lo, hi]
    (clipped to the grid); items are batched by window size. Returns (rows, cols, item) of the hits."""
    lo = np.maximum(np.asarray(lo, float), [X_MIN, Y_MIN])
    hi = np.minimum(np.asarray(hi, float), [X_MAX, Y_MAX])
    live = np.flatnonzero((lo <= hi + EPS).all(1))
    out_i, out_j, out_n = [], [], []
    if not len(live):
        z = np.zeros(0, np.int64)
        return z, z, z
    span = np.ceil((hi[live] - lo[live]) / CELL).astype(np.int64) + 2
    order = live[np.lexsort((span[:, 1], span[:, 0]))]
    for c in range(0, len(order), CHUNK):
        idx = order[c:c + CHUNK]
        ni = int(np.ceil((hi[idx, 0] - lo[idx, 0]).max() / CELL)) + 2
        nj = int(np.ceil((hi[idx, 1] - lo[idx, 1]).max() / CELL)) + 2
        i0 = np.clip(np.ceil((lo[idx, 0] - EPS - X_MIN) / CELL - 0.5), 0, ROWS - 1).astype(np.int64)
        j0 = np.clip(np.ceil((lo[idx, 1] - EPS - Y_MIN) / CELL - 0.5), 0, COLS - 1).astype(np.int64)
        ii = i0[:, None, None] + np.arange(ni)[None, :, None]
        jj = j0[:, None, None] + np.arange(nj)[None, None, :]
        ii, jj = np.broadcast_arrays(ii, jj)
        valid = (ii < ROWS) & (jj < COLS)
        ii, jj = np.minimum(ii, ROWS - 1), np.minimum(jj, COLS - 1)
        px, py = XC[ii], YC[jj]
        hit = valid & test(idx, px, py)
        hit &= (px >= lo[idx, 0, None, None] - EPS) & (px <= hi[idx, 0, None, None] + EPS)
        hit &= (py >= lo[idx, 1, None, None] - EPS) & (py <= hi[idx, 1, None, None] + EPS)
        n = np.broadcast_to(idx[:, None, None], hit.shape)
        out_i.append(ii[hit])
        out_j.append(jj[hit])
        out_n.append(n[hit])
    return np.concatenate(out_i), np.concatenate(out_j), np.concatenate(out_n)


def _split(a, b, max_len):
    """Segments a->b [N, 2] cut into collinear pieces at most max_len long (same union)."""
    a, b = np.asarray(a, float).reshape(-1, 2), np.asarray(b, float).reshape(-1, 2)
    if not len(a):
        return a, b, np.zeros(0, np.int64)
    n = np.maximum(1, np.ceil(np.hypot(*(b - a).T) / max_len)).astype(np.int64)
    owner = np.repeat(np.arange(len(a)), n)
    k = np.arange(len(owner)) - np.repeat(np.cumsum(n) - n, n)
    m = n[owner].astype(float)
    pa = a[owner] + (b[owner] - a[owner]) * (k / m)[:, None]
    pb = a[owner] + (b[owner] - a[owner]) * ((k + 1) / m)[:, None]
    return pa, pb, owner


def segment_cells(a, b, half):
    """Cells whose centre is within half (+ EPS) of a segment: (rows, cols, segment) of each hit."""
    a, b = np.asarray(a, float).reshape(-1, 2), np.asarray(b, float).reshape(-1, 2)
    half = np.broadcast_to(np.asarray(half, float), (len(a),))
    a, b, owner = _split(a, b, 2.0)
    if not len(a):
        z = np.zeros(0, np.int64)
        return z, z, z
    h = half[owner]
    d = b - a
    l2 = np.maximum((d * d).sum(1), 1e-18)

    def test(idx, px, py):
        ax, ay = a[idx, 0, None, None], a[idx, 1, None, None]
        dx, dy = d[idx, 0, None, None], d[idx, 1, None, None]
        u = np.clip(((px - ax) * dx + (py - ay) * dy) / l2[idx, None, None], 0, 1)
        return np.hypot(px - ax - u * dx, py - ay - u * dy) <= h[idx, None, None] + EPS

    ii, jj, n = _evaluate(np.minimum(a, b) - h[:, None], np.maximum(a, b) + h[:, None], test)
    return ii, jj, owner[n]


def quad_cells(quads):
    """Cells whose centre is inside or on a convex quadrilateral [N, 4, 2] (any winding)."""
    q = np.asarray(quads, float).reshape(-1, 4, 2)
    if not len(q):
        z = np.zeros(0, np.int64)
        return z, z, z
    area2 = np.zeros(len(q))
    for k in range(4):
        a, b = q[:, k], q[:, (k + 1) % 4]
        area2 += a[:, 0] * b[:, 1] - b[:, 0] * a[:, 1]
    sign = np.where(area2 < 0, -1.0, 1.0)

    def test(idx, px, py):
        inside = np.ones(px.shape, bool)
        for k in range(4):
            a, b = q[idx, k], q[idx, (k + 1) % 4]
            ex, ey = b[:, 0] - a[:, 0], b[:, 1] - a[:, 1]
            length = np.maximum(np.hypot(ex, ey), 1e-12)
            cross = (ex[:, None, None] * (py - a[:, 1, None, None]) - ey[:, None, None] * (px - a[:, 0, None, None]))
            inside &= cross * sign[idx, None, None] >= -EPS * length[:, None, None]
        return inside

    return _evaluate(q.min(1), q.max(1), test)


def polygon_mask(pts):
    """A general (possibly concave) polygon: cells whose centre is inside (even-odd) or on an edge."""
    p = np.asarray(pts, float).reshape(-1, 2)
    out = np.zeros((ROWS, COLS), bool)
    if len(p) < 3:
        return out
    i_lo, i_hi = _row_range(p[:, 0].min(), p[:, 0].max(), X_MIN, ROWS)
    j_lo, j_hi = _row_range(p[:, 1].min(), p[:, 1].max(), Y_MIN, COLS)
    if i_lo > i_hi or j_lo > j_hi:
        return out
    px, py = np.meshgrid(XC[i_lo:i_hi + 1], YC[j_lo:j_hi + 1], indexing="ij")
    inside = np.zeros(px.shape, bool)
    on_edge = np.zeros(px.shape, bool)
    for k in range(len(p)):
        a, b = p[k], p[(k + 1) % len(p)]
        if (a[1] > py).any() or (b[1] > py).any():
            cond = (a[1] > py) != (b[1] > py)
            with np.errstate(divide="ignore", invalid="ignore"):
                xint = a[0] + (py - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
            inside ^= cond & (px < xint)
        d = b - a
        l2 = max(float(d @ d), 1e-18)
        u = np.clip(((px - a[0]) * d[0] + (py - a[1]) * d[1]) / l2, 0, 1)
        on_edge |= np.hypot(px - a[0] - u * d[0], py - a[1] - u * d[1]) <= EPS
    out[i_lo:i_hi + 1, j_lo:j_hi + 1] = inside | on_edge
    return out


def box_corners(x, y, yaw, length, width):
    """Corners [N, 4, 2] of boxes centred at (x, y) with heading yaw."""
    x, y, yaw, length, width = (np.asarray(v, float).reshape(-1) for v in (x, y, yaw, length, width))
    c, s = np.cos(yaw), np.sin(yaw)
    hl, hw = length / 2, width / 2
    out = np.empty((len(x), 4, 2))
    for k, (a, b) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        out[:, k, 0] = x + a * hl * c - b * hw * s
        out[:, k, 1] = y + a * hl * s + b * hw * c
    return out


# ---- Map layers -----------------------------------------------------------------------------------
def _pts(line):
    if line is None:
        return np.zeros((0, 2), float)
    p = np.asarray([q[:2] for q in line if len(q) >= 2], float).reshape(-1, 2)
    return p[np.isfinite(p).all(1)]


def band_quads(pts, width):
    """The rectangles centre +- width / 2 between consecutive centreline points."""
    p = _pts(pts)
    if len(p) < 2 or not width > 0:
        return np.zeros((0, 4, 2))
    a, b = p[:-1], p[1:]
    d = b - a
    length = np.hypot(d[:, 0], d[:, 1])
    keep = length > 1e-9
    a, b, d, length = a[keep], b[keep], d[keep], length[keep]
    n = np.stack([-d[:, 1], d[:, 0]], 1) / length[:, None] * (width / 2)
    return np.stack([a + n, b + n, b - n, a - n], 1)


def _fill(channel, cells):
    i, j = cells[0], cells[1]
    channel[i, j] = 1.0


def _lines(lines):
    a, b = [], []
    for line in lines:
        p = _pts(line)
        if len(p) >= 2:
            a.append(p[:-1])
            b.append(p[1:])
        elif len(p) == 1:
            a.append(p)
            b.append(p)
    if not a:
        return np.zeros((0, 2)), np.zeros((0, 2))
    return np.concatenate(a), np.concatenate(b)


def draw_lines(channel, lines, half=LINE_HALF_M):
    a, b = _lines(lines)
    _fill(channel, segment_cells(a, b, half))


def draw_bands(channel, lanes):
    quads = [band_quads(lane.get("pts"), _num(lane.get("width_m"), DEFAULT_LANE_WIDTH_M)) for lane in lanes]
    quads = [q for q in quads if len(q)]
    if quads:
        _fill(channel, quad_cells(np.concatenate(quads)))


def _project(p, lanes):
    """Nearest lane centreline point to p: (point, unit direction, lane width, distance) or None."""
    best = None
    for lane in lanes:
        q = _pts(lane.get("pts"))
        if len(q) < 2:
            continue
        a, b = q[:-1], q[1:]
        d = b - a
        l2 = (d * d).sum(1)
        ok = l2 > 1e-12
        if not ok.any():
            continue
        a, d, l2 = a[ok], d[ok], l2[ok]
        u = np.clip(((p - a) * d).sum(1) / l2, 0, 1)
        foot = a + u[:, None] * d
        dist = np.hypot(*(foot - p).T)
        k = int(np.argmin(dist))
        if best is None or dist[k] < best[3]:
            best = (foot[k], d[k] / math.sqrt(l2[k]), _num(lane.get("width_m"), DEFAULT_LANE_WIDTH_M), float(dist[k]))
    return best


def _stop_segment(point, direction, width):
    n = np.array([-direction[1], direction[0]]) * (width / 2)
    return point - n, point + n


def route_point(route, s):
    """Point and unit direction at arc length s along a polyline, or None outside it."""
    p = _pts(route)
    if len(p) < 2:
        return None
    seg = np.hypot(*np.diff(p, axis=0).T)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    if s < -EPS or s > cum[-1] + EPS:
        return None
    k = int(np.clip(np.searchsorted(cum, s, side="right") - 1, 0, len(seg) - 1))
    while seg[k] <= 1e-9 and k + 1 < len(seg):
        k += 1
    u = (s - cum[k]) / seg[k] if seg[k] > 1e-9 else 0.0
    d = (p[k + 1] - p[k]) / max(seg[k], 1e-9)
    return p[k] + u * (p[k + 1] - p[k]), d


def route_origin_s(route):
    """Arc length along the route polyline of the point nearest to the origin (base_link)."""
    p = _pts(route)
    if len(p) < 2:
        return None
    a, b = p[:-1], p[1:]
    d = b - a
    l2 = np.maximum((d * d).sum(1), 1e-18)
    u = np.clip((-(a * d).sum(1)) / l2, 0, 1)
    foot = a + u[:, None] * d
    k = int(np.argmin(np.hypot(*foot.T)))
    seg = np.sqrt((d * d).sum(1))
    return float(np.concatenate([[0.0], np.cumsum(seg)])[k] + u[k] * seg[k])


def stop_lines(sample):
    """Stop lines and discs: ([(a, b) segments], [centres]) for must and for go."""
    must, go = ([], []), ([], [])
    lanes = [lane for lane in (sample.get("lanes") or []) if isinstance(lane, dict)]
    route = sample.get("route") or []
    size = (sample.get("ego") or {}).get("size") or {}
    front = _num(size.get("front_m"), DEFAULT_FRONT_M)
    s0 = route_origin_s(route)
    light_ids = sample.get("light_ids")
    sem_ids = sample.get("semaphore_ids")
    keyed = isinstance(light_ids, list) and isinstance(sem_ids, list)
    route_keys = {tuple(k) for k in light_ids if k} if keyed else set()

    def on_route(distance, into):
        if s0 is None:
            return
        at = route_point(route, s0 + front + distance)
        if at is None:
            return
        near = _project(at[0], lanes)
        width = near[2] if near is not None and near[3] <= STOP_LANE_NEAR_M else DEFAULT_LANE_WIDTH_M
        into[0].append(_stop_segment(at[0], at[1], width))

    for row in sample.get("lights") or []:
        if len(row) < 2:
            continue
        d, state = _num(row[0]), int(_num(row[1], -1))
        target = must if state in LIGHT_MUST else go if state in LIGHT_GO else None
        if target is not None and math.isfinite(d):
            on_route(d, target)
    stop = sample.get("stop") or {}
    if int(_num(stop.get("reason"), 0)) == 5 and math.isfinite(_num(stop.get("distance_m"))):
        on_route(_num(stop.get("distance_m")), must)
    for k, row in enumerate(sample.get("semaphores") or []):
        if len(row) < 5:
            continue
        x, y, kind, state = _num(row[0]), _num(row[1]), int(_num(row[3], 0)), int(_num(row[4], -1))
        if not (math.isfinite(x) and math.isfinite(y)):
            continue
        if kind == 1:
            if keyed and k < len(sem_ids) and sem_ids[k] and tuple(sem_ids[k]) in route_keys:
                continue
            target = must if state in LIGHT_MUST else go if state in LIGHT_GO else None
        elif kind == 2:
            target = go if state in BARRIER_GO else must
        else:
            target = None
        if target is None:
            continue
        p = np.array([x, y])
        near = _project(p, lanes)
        if near is not None and near[3] <= STOP_LANE_NEAR_M:
            target[0].append(_stop_segment(near[0], near[1], near[2]))
        else:
            target[1].append(p)
    return must, go


def _draw_stops(channel, segments, discs):
    if segments:
        a = np.array([s[0] for s in segments])
        b = np.array([s[1] for s in segments])
        _fill(channel, segment_cells(a, b, LINE_HALF_M))
    if discs:
        c = np.array(discs)
        _fill(channel, segment_cells(c, c, STOP_DISC_M))


# ---- Objects --------------------------------------------------------------------------------------
def _object_layers(boxes, occupancy_index, n_occ):
    """boxes: list of (x, y, yaw, v, length, width, occupancy channel or channels). Returns occupancy
    [n_occ, R, C] and velocity [2, R, C] (nearest box centre to the ego wins)."""
    occ = np.zeros((n_occ, ROWS, COLS), np.float32)
    vel = np.zeros((2, ROWS, COLS), np.float32)
    boxes = [b for b in boxes if occupancy_index(b[6]) and all(math.isfinite(v) for v in b[:6])]
    if not boxes:
        return occ, vel
    arr = np.array([b[:6] for b in boxes], float)
    order = np.argsort(np.hypot(arr[:, 0], arr[:, 1]), kind="stable")
    arr = arr[order]
    chans = [occupancy_index(boxes[k][6]) for k in order]
    ii, jj, n = quad_cells(box_corners(arr[:, 0], arr[:, 1], arr[:, 2], arr[:, 4], arr[:, 5]))
    for c in range(n_occ):
        sel = np.array([c in chans[k] for k in range(len(chans))])
        hit = sel[n]
        occ[c, ii[hit], jj[hit]] = 1.0
    rank = np.full((ROWS, COLS), len(arr), np.int64)
    np.minimum.at(rank, (ii, jj), n)
    filled = rank < len(arr)
    v = arr[:, 3]
    vx = np.append(v * np.cos(arr[:, 2]), 0.0) / SPEED_SCALE
    vy = np.append(v * np.sin(arr[:, 2]), 0.0) / SPEED_SCALE
    vel[0][filled] = vx[rank[filled]]
    vel[1][filled] = vy[rank[filled]]
    return occ, vel


def _objects(sample):
    out = {}
    for o in sample.get("objects") or []:
        if len(o) >= 9:
            out[str(int(_num(o[8], -1)))] = o
    return out


def _past_boxes(sample, dt):
    boxes = []
    objects = _objects(sample)
    for key, track in (sample.get("objects_past") or {}).items():
        o = objects.get(str(key))
        if o is None:
            continue
        for p in track:
            if len(p) >= 5 and abs(_num(p[0]) + dt) < 1e-3:
                kind = int(_num(o[7], 9))
                boxes.append((_num(p[1]), _num(p[2]), _num(p[3]), _num(p[4], 0.0), _num(o[4]), _num(o[5]), kind))
                break
    return boxes


def _now_boxes(sample):
    boxes = []
    for o in sample.get("objects") or []:
        if len(o) >= 8:
            boxes.append((_num(o[0]), _num(o[1]), _num(o[2]), _num(o[3], 0.0), _num(o[4]), _num(o[5]), int(_num(o[7], 9))))
    return [b for b in boxes if all(math.isfinite(v) for v in b[:3] + b[4:6])]


def _input_channels(kind):
    c = OBJECT_CHANNEL.get(kind)
    return () if c is None else (c,)


def _target_channels(kind):
    if kind not in OBJECT_CHANNEL:
        return ()
    return (0, 1) if kind in (1, 2) else (0,)


def ego_boxes(sample):
    """The tractor and trailer boxes (x, y, yaw, length, width) in the ego frame; trailer None without one."""
    ego = sample.get("ego") or {}
    size = ego.get("size") or {}
    front = _num(size.get("front_m"), DEFAULT_FRONT_M)
    rear = _num(size.get("rear_m"), DEFAULT_REAR_M)
    width = _num(size.get("width_m"), DEFAULT_TRACTOR_WIDTH_M)
    tractor = ((front - rear) / 2, 0.0, 0.0, front + rear, width)
    trailer = ego.get("trailer")
    if not isinstance(trailer, dict):
        return tractor, None
    c, length = _num(trailer.get("c_m")), _num(trailer.get("length_m"))
    hitch = _num(ego.get("hitch"), 0.0)
    if not (math.isfinite(c) and length > 0):
        return tractor, None
    t_front = _num(trailer.get("front_m"), DEFAULT_TRAILER_FRONT_M)
    t_width = _num(trailer.get("width_m"), DEFAULT_TRAILER_WIDTH_M)
    yaw = -hitch
    centre = t_front - length / 2
    return tractor, (-c + centre * math.cos(yaw), centre * math.sin(yaw), yaw, length, t_width)


# ---- Entry points ---------------------------------------------------------------------------------
def rasterize(sample):
    """The 28 input channels of a recorded C7 sample and what was missing (info)."""
    g = np.zeros((len(CHANNELS), ROWS, COLS), np.float32)
    info = {"scene_lines": "scene_lines" in sample, "lanes": len(sample.get("lanes") or [])}
    lanes = [lane for lane in (sample.get("lanes") or []) if isinstance(lane, dict)]
    draw_bands(g[0], lanes)
    draw_bands(g[1], [lane for lane in lanes if lane.get("on_route")])
    draw_bands(g[2], [lane for lane in lanes if lane.get("kind") == "junction"])
    draw_lines(g[3], [lane.get("pts") for lane in lanes])
    draw_lines(g[4], [line.get("pts") for line in (sample.get("scene_lines") or [])
                      if isinstance(line, dict) and line.get("kind") in ("edge", "centre")])
    must, go = stop_lines(sample)
    _draw_stops(g[5], *must)
    _draw_stops(g[6], *go)
    for item in sample.get("static") or []:
        if isinstance(item, dict) and item.get("kind") in ("yard_obstacle", "yard_outline", "wall"):
            p = _pts(item.get("pts"))
            if item.get("kind") == "yard_obstacle" and len(p) >= 3:
                g[7][polygon_mask(p)] = 1.0
            elif item.get("kind") == "yard_outline" and len(p) >= 3:
                draw_lines(g[7], [np.vstack([p, p[:1]])])
            else:
                draw_lines(g[7], [p])
    frames = [_now_boxes(sample)] + [_past_boxes(sample, dt) for dt in PAST_DT]
    for k, boxes in enumerate(frames):
        occ, vel = _object_layers(boxes, _input_channels, 4)
        g[8 + 6 * k:12 + 6 * k] = occ
        g[12 + 6 * k:14 + 6 * k] = vel
    tractor, trailer = ego_boxes(sample)
    _fill(g[26], quad_cells(box_corners(*tractor)))
    if trailer is not None:
        _fill(g[27], quad_cells(box_corners(*trailer)))
    return g, info


def rasterize_target(sample, steps=FUTURE_STEPS, step_s=FUTURE_STEP_S):
    """Future occupancy [steps, 4, R, C] (all vehicles, heavy and trailers, vx, vy) and known [steps, R, C]."""
    target = np.zeros((steps, len(TARGET_CHANNELS), ROWS, COLS), np.float32)
    known = np.ones((steps, ROWS, COLS), np.float32)
    objects = _objects(sample)
    info = sample.get("objects_future_info") or {}
    futures = dict(sample.get("objects_future") or {})
    if "objects_future" in sample:
        for key in objects:
            futures.setdefault(key, [])
    tracks = []
    for key, track in futures.items():
        attr = info.get(str(key))
        if attr is not None and len(attr) >= 3:
            length, width, kind = _num(attr[0]), _num(attr[1]), int(_num(attr[2], 9))
        elif str(key) in objects:
            o = objects[str(key)]
            length, width, kind = _num(o[4]), _num(o[5]), int(_num(o[7], 9))
        else:
            continue
        rows = sorted((p for p in track if len(p) >= 5 and math.isfinite(_num(p[0]))), key=lambda p: _num(p[0]))
        last = None
        if rows:
            last = rows[-1]
        elif str(key) in objects:
            o = objects[str(key)]
            last = [0.0, o[0], o[1], o[2], o[3]]
        tracks.append((key, rows, length, width, kind, last))
    for k in range(steps):
        t = step_s * (k + 1)
        boxes, ended = [], []
        for key, rows, length, width, kind, last in tracks:
            hit = next((p for p in rows if abs(_num(p[0]) - t) < 1e-3), None)
            if hit is not None:
                boxes.append((_num(hit[1]), _num(hit[2]), _num(hit[3]), _num(hit[4], 0.0), length, width, kind))
            elif last is not None and _num(last[0]) < t - 1e-3:
                ended.append((_num(last[1]), _num(last[2]), _num(last[3]), length, width))
        occ, vel = _object_layers(boxes, _target_channels, 2)
        target[k, :2] = occ
        target[k, 2:] = vel
        if ended:
            e = np.array(ended, float)
            ii, jj, _ = quad_cells(box_corners(e[:, 0], e[:, 1], e[:, 2], e[:, 3], e[:, 4]))
            known[k, ii, jj] = 0.0
    return target, known
