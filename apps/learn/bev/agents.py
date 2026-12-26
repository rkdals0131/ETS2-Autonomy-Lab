"""Per-vehicle future trajectories from recorded C7 scenes: tensors, the reference predictors, the measures
and the rasteriser onto the C10 target grid, numpy only.

tensorize(sample) -> dict of fixed-size arrays (A_MAX agent slots, M_MAX map tokens), all in the
sample's ego frame (x forward, y left, base_link at t):
  agents   slot 0 is the ego (context only, never a prediction target); then every object of kind
           0-4 (kind 9 is drawn nowhere in C10), nearest to the grid's box first. Features in the
           agent's own frame at t: the past poses at t - 1.0 and t - 0.5 s (x, y, cos and sin of the
           heading change, speed, valid), speed, acceleration, yaw rate (ego: its own; others: the
           heading change over the last 0.5 s), length, width, kind one-hot (car, heavy, trailer,
           parked 3, parked 4, ego). Truth: objects_future positions at 0.5 .. 6.0 s with a mask.
  map      lanes (road, junction; on_route, width), scene_lines (edge, centre, junction, lane) cut
           into chunks of up to MAP_POINTS consecutive points (each chunk starts on the previous
           chunk's last point), and semaphores (light, barrier; must / go / other state) as one-point
           tokens. Each token has a pose (centroid of its points, heading first -> last point; a
           semaphore's own yaw) and its points in that frame. Lanes and semaphores come first, then
           junction and lane lines, centre lines, edges; nearer ones first within each.
  line     the minimum ADE / FDE over the hypotheses of the ego stack's turn predictor (occupancy.line_hypotheses)
recorded C7 has no blinker or AI intent field, so none is an input.

Measures (per agent, over the valid future steps): ADE = mean displacement, FDE = displacement at
6.0 s (agents whose 6.0 s point exists), miss = min-over-modes FDE > MISS_M.

rasterize_modes draws each agent's K boxes per future frame with the target's rule
(grid.quad_cells of grid.box_corners, cell centre inside or on the box): an agent's value in a cell
is the sum of the probabilities of its modes covering it (at most 1), the grid's value the largest
over agents. A box's heading is the direction of travel since the previous point (the current yaw
until the box has moved HEADING_MIN_M).
"""
import math

import numpy as np

from bev import grid as G
from bev import occupancy as O

A_MAX = 64
M_MAX = 256
MAP_POINTS = 10
STEPS = G.FUTURE_STEPS
STEP_S = G.FUTURE_STEP_S
TIMES = np.array(O.STEP_TIMES, np.float64)
PAST_DT = (1.0, 0.5)
AGENT_KINDS = (0, 1, 2, 3, 4)
EGO_KIND = -1
KIND_SLOT = {0: 0, 1: 1, 2: 2, 3: 3, 4: 4, EGO_KIND: 5}
AGENT_F = 6 * len(PAST_DT) + 5 + len(KIND_SLOT)
MAP_TYPES = ("lane_road", "lane_junction", "edge", "centre", "junction", "lane", "light", "barrier")
SCENE_TYPE = {"edge": 2, "centre": 3, "junction": 4, "lane": 5}
TYPE_PRIORITY = (0, 0, 3, 2, 1, 1, 0, 0)
PRIORITY_M = 30.0
STATES = ("must", "go", "other")
MAP_PT_F = 4
MAP_ATTR_F = len(MAP_TYPES) + 2 + len(STATES) + 1
MISS_M = 2.0
HEADING_MIN_M = 0.25
POS_SCALE = 10.0


def _box_distance(x, y):
    """Distance from a point to the C10 grid's box (0 inside)."""
    dx = max(G.X_MIN - x, 0.0, x - G.X_MAX)
    dy = max(G.Y_MIN - y, 0.0, y - G.Y_MAX)
    return math.hypot(dx, dy)


def to_local(pts, pose):
    """Points [..., 2] (ego frame) into the frame of pose (x, y, yaw)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    d = np.asarray(pts, np.float64) - np.array([pose[0], pose[1]])
    return np.stack([c * d[..., 0] + s * d[..., 1], -s * d[..., 0] + c * d[..., 1]], -1)


def to_ego(local, pose):
    """Points [..., 2] in the frame of pose (x, y, yaw) back into the ego frame (numpy or broadcastable arrays)."""
    x, y, yaw = (np.asarray(v, np.float64) for v in pose)
    c, s = np.cos(yaw)[..., None], np.sin(yaw)[..., None]
    lx, ly = local[..., 0], local[..., 1]
    return np.stack([x[..., None] + c * lx - s * ly, y[..., None] + s * lx + c * ly], -1)


def object_rows(sample):
    """occupancy._rows with each row's object id (same filter, same order)."""
    rows, ids = [], []
    for o in sample.get("objects") or []:
        if len(o) < 8:
            continue
        x, y, yaw, v, length, width = (G._num(o[k]) for k in range(6))
        if not all(math.isfinite(q) for q in (x, y, yaw, length, width)):
            continue
        rows.append({"x": x, "y": y, "yaw": yaw, "v": max(0.0, G._num(v, 0.0)), "length": length, "width": width,
                     "a": G._num(o[6]), "kind": int(G._num(o[7], 9))})
        ids.append(str(int(G._num(o[8], -1))) if len(o) >= 9 else None)
    return rows, ids


def displacement(pred, truth, mask):
    """pred [..., K, T, 2], truth [..., T, 2], mask [..., T] -> (ADE [..., K], FDE [..., K]); ADE nan
    without a valid step, FDE nan when the last step is not valid."""
    pred, truth = np.asarray(pred, np.float64), np.asarray(truth, np.float64)
    m = np.asarray(mask, bool)
    d = np.linalg.norm(pred - truth[..., None, :, :], axis=-1)
    n = m.sum(-1)[..., None]
    with np.errstate(invalid="ignore", divide="ignore"):
        ade = np.where(n > 0, (d * m[..., None, :]).sum(-1) / np.maximum(n, 1), np.nan)
    fde = np.where(m[..., None, -1], d[..., -1], np.nan)
    return ade, fde


def _poses(track):
    out = np.full((STEPS, 2), np.nan)
    for p in track or []:
        if len(p) < 3:
            continue
        t = G._num(p[0])
        k = round(t / STEP_S) - 1 if math.isfinite(t) else -1
        if 0 <= k < STEPS and abs(t - STEP_S * (k + 1)) < 1e-3:
            out[k] = (G._num(p[1]), G._num(p[2]))
    return out


def _chunks(pts, n):
    pts = [p for p in pts if all(math.isfinite(v) for v in p)]
    if len(pts) < 2:
        return [pts] if pts else []
    return [pts[i:i + n] for i in range(0, len(pts) - 1, n - 1)]


def _map_tokens(sample):
    tokens = []

    def add(pts, type_, on_route=0.0, width=0.0, state=None, yaw=None):
        p = np.asarray(pts, np.float64).reshape(-1, 2)
        centre = p.mean(0)
        if yaw is None:
            d = p[-1] - p[0]
            yaw = math.atan2(d[1], d[0]) if np.hypot(*d) > 1e-6 else 0.0
        pose = (float(centre[0]), float(centre[1]), float(yaw))
        local = to_local(p, pose)
        step = np.zeros_like(local)
        step[:-1] = local[1:] - local[:-1]
        attr = np.zeros(MAP_ATTR_F, np.float32)
        attr[type_] = 1.0
        attr[len(MAP_TYPES)] = on_route
        attr[len(MAP_TYPES) + 1] = width / 4.0
        if state is not None:
            attr[len(MAP_TYPES) + 2 + STATES.index(state)] = 1.0
        attr[-1] = float(np.linalg.norm(p[-1] - p[0])) / 20.0
        near = min(_box_distance(*q) for q in p)
        tokens.append((near + PRIORITY_M * TYPE_PRIORITY[type_], pose, local, step, attr))

    for lane in sample.get("lanes") or []:
        if not isinstance(lane, dict):
            continue
        type_ = 1 if lane.get("kind") == "junction" else 0
        width = G._num(lane.get("width_m"), G.DEFAULT_LANE_WIDTH_M)
        for c in _chunks([(G._num(q[0]), G._num(q[1])) for q in lane.get("pts") or [] if len(q) >= 2], MAP_POINTS):
            add(c, type_, float(bool(lane.get("on_route"))), width)
    for line in sample.get("scene_lines") or []:
        if not isinstance(line, dict) or line.get("kind") not in SCENE_TYPE:
            continue
        for c in _chunks([(G._num(q[0]), G._num(q[1])) for q in line.get("pts") or [] if len(q) >= 2], MAP_POINTS):
            add(c, SCENE_TYPE[line["kind"]])
    for row in sample.get("semaphores") or []:
        if len(row) < 5:
            continue
        x, y, yaw, kind, state = G._num(row[0]), G._num(row[1]), G._num(row[2], 0.0), int(G._num(row[3], 0)), int(G._num(row[4], -1))
        if not (math.isfinite(x) and math.isfinite(y)) or kind not in (1, 2):
            continue
        if kind == 1:
            s = "must" if state in G.LIGHT_MUST else "go" if state in G.LIGHT_GO else "other"
        else:
            s = "go" if state in G.BARRIER_GO else "must"
        add([(x, y)], 6 if kind == 1 else 7, state=s, yaw=yaw)
    tokens.sort(key=lambda t: t[0])
    return tokens


def tensorize(sample, line=True):
    """Arrays, truncation counts and track IDs in slot order starting at slot 1."""
    out = {"a_feat": np.zeros((A_MAX, AGENT_F), np.float32), "a_pose": np.zeros((A_MAX, 3), np.float32),
           "a_box": np.zeros((A_MAX, 3), np.float32), "a_mask": np.zeros(A_MAX, bool),
           "fut": np.zeros((A_MAX, STEPS, 2), np.float32), "fmask": np.zeros((A_MAX, STEPS), bool),
           "m_pts": np.zeros((M_MAX, MAP_POINTS, MAP_PT_F), np.float32), "m_pmask": np.zeros((M_MAX, MAP_POINTS), bool),
           "m_attr": np.zeros((M_MAX, MAP_ATTR_F), np.float32), "m_pose": np.zeros((M_MAX, 3), np.float32),
           "m_mask": np.zeros(M_MAX, bool),
           "line_ade": np.full(A_MAX, np.nan, np.float32), "line_fde": np.full(A_MAX, np.nan, np.float32)}
    ego = sample.get("ego") or {}
    size = ego.get("size") or {}
    out["a_feat"][0, 12:17] = (G._num(ego.get("v"), 0.0) / 10.0, G._num(ego.get("a"), 0.0) / 3.0, G._num(ego.get("yaw_rate"), 0.0),
                               G._num(size.get("length_m"), G.DEFAULT_FRONT_M + G.DEFAULT_REAR_M) / 10.0,
                               G._num(size.get("width_m"), G.DEFAULT_TRACTOR_WIDTH_M) / 3.0)
    out["a_feat"][0, 17 + KIND_SLOT[EGO_KIND]] = 1.0
    out["a_box"][0] = (G._num(size.get("length_m"), G.DEFAULT_FRONT_M + G.DEFAULT_REAR_M),
                       G._num(size.get("width_m"), G.DEFAULT_TRACTOR_WIDTH_M), EGO_KIND)
    out["a_mask"][0] = True

    rows, ids = object_rows(sample)
    cand = [i for i, r in enumerate(rows) if r["kind"] in AGENT_KINDS and ids[i] is not None]
    cand.sort(key=lambda i: (_box_distance(rows[i]["x"], rows[i]["y"]), math.hypot(rows[i]["x"], rows[i]["y"])))
    dropped = max(0, len(cand) - (A_MAX - 1))
    cand = cand[:A_MAX - 1]
    past = sample.get("objects_past") or {}
    future = sample.get("objects_future") or {}
    slot_of = {}
    for s, i in enumerate(cand, start=1):
        r = rows[i]
        pose = (r["x"], r["y"], r["yaw"])
        f = out["a_feat"][s]
        yaw_rate = 0.0
        for j, dt in enumerate(PAST_DT):
            p = next((q for q in past.get(ids[i]) or [] if len(q) >= 5 and abs(G._num(q[0]) + dt) < 1e-3), None)
            if p is None or not all(math.isfinite(G._num(p[k])) for k in (1, 2, 3)):
                continue
            lx, ly = to_local([G._num(p[1]), G._num(p[2])], pose)
            dyaw = G._num(p[3]) - r["yaw"]
            f[6 * j:6 * j + 6] = (lx / POS_SCALE, ly / POS_SCALE, math.cos(dyaw), math.sin(dyaw), G._num(p[4], 0.0) / 10.0, 1.0)
            if dt == STEP_S:
                yaw_rate = -math.atan2(math.sin(dyaw), math.cos(dyaw)) / dt
        a = r["a"] if math.isfinite(r["a"]) else 0.0
        f[12:17] = (r["v"] / 10.0, a / 3.0, yaw_rate, r["length"] / 10.0, r["width"] / 3.0)
        f[17 + KIND_SLOT[r["kind"]]] = 1.0
        out["a_pose"][s] = pose
        out["a_box"][s] = (r["length"], r["width"], r["kind"])
        out["a_mask"][s] = True
        fut = _poses(future.get(ids[i]))
        ok = np.isfinite(fut).all(1)
        out["fut"][s][ok] = fut[ok]
        out["fmask"][s] = ok
        slot_of[i] = s

    if line and slot_of:
        hyps = {}
        for i, poses in O.line_hypotheses(rows, O.junction_lines(sample)):
            if i in slot_of:
                hyps.setdefault(slot_of[i], []).append([(p[0], p[1]) for p in poses])
        for s, h in hyps.items():
            if out["fmask"][s].any():
                ade, fde = displacement(np.array(h), out["fut"][s], out["fmask"][s])
                out["line_ade"][s] = np.nanmin(ade)
                out["line_fde"][s] = np.nanmin(fde) if np.isfinite(fde).any() else np.nan

    tokens = _map_tokens(sample)
    for m, (_, pose, local, step, attr) in enumerate(tokens[:M_MAX]):
        n = min(len(local), MAP_POINTS)
        out["m_pts"][m, :n, :2] = local[:n] / POS_SCALE
        out["m_pts"][m, :n, 2:] = step[:n] / 2.0
        out["m_pmask"][m, :n] = True
        out["m_attr"][m] = attr
        out["m_pose"][m] = pose
        out["m_mask"][m] = True
    return out, {"agents_dropped": dropped, "map_dropped": max(0, len(tokens) - M_MAX), "map_tokens": len(tokens),
                 "agents": len(cand), "slot_ids": [ids[i] for i in cand]}


# ---- Reference predictors on the tensors ----------------------------------------------------------
def constant_velocity(a_pose, a_feat):
    """[..., A, 1, T, 2]: each agent along its yaw at its speed now (occupancy.constant_velocity's motion)."""
    v = np.maximum(0.0, np.asarray(a_feat)[..., 12] * 10.0)
    local = np.zeros(v.shape + (STEPS, 2))
    local[..., 0] = v[..., None] * TIMES
    pose = np.asarray(a_pose, np.float64)
    return to_ego(local, (pose[..., 0], pose[..., 1], pose[..., 2]))[..., None, :, :]


# ---- Rasteriser -----------------------------------------------------------------------------------
def headings(path, yaw0, min_m=HEADING_MIN_M):
    """path [..., T + 1, 2] (index 0: the position now), yaw0 [...] -> [..., T + 1]: each point's
    heading is the direction from the last point where the heading changed (index 0 at first) when
    that is at least min_m away, else the previous heading; index 0 is yaw0."""
    path = np.asarray(path, np.float64)
    out = np.empty(path.shape[:-1])
    yaw = np.array(yaw0, np.float64, copy=True)
    ref = path[..., 0, :].copy()
    out[..., 0] = yaw
    for k in range(1, path.shape[-2]):
        d = path[..., k, :] - ref
        moved = np.hypot(d[..., 0], d[..., 1]) >= min_m
        yaw = np.where(moved, np.arctan2(d[..., 1], d[..., 0]), yaw)
        ref = np.where(moved[..., None], path[..., k, :], ref)
        out[..., k] = yaw
    return out


def rasterize_modes(traj, prob, a_pose, a_box, a_valid):
    """traj [A, K, T, 2] ego frame, prob [A, K], a_pose [A, 3], a_box [A, 3] (length, width, kind),
    a_valid [A] -> float32 [T, R, C] (see the module text)."""
    traj = np.asarray(traj, np.float64)
    n_a, n_k, n_t, _ = traj.shape
    out = np.zeros((n_t, G.ROWS * G.COLS), np.float32)
    keep = np.asarray(a_valid, bool) & np.isin(np.asarray(a_box)[:, 2].astype(int), tuple(G.OBJECT_CHANNEL))
    if not keep.any():
        return out.reshape(n_t, G.ROWS, G.COLS)
    idx = np.flatnonzero(keep)
    start = np.asarray(a_pose, np.float64)[idx, None, None, :2].repeat(n_k, 1)
    path = np.concatenate([start, traj[idx]], 2)
    yaw = headings(path, np.repeat(np.asarray(a_pose, np.float64)[idx, 2:3], n_k, 1))[..., 1:]
    length = np.repeat(np.asarray(a_box, np.float64)[idx, 0:1], n_k, 1)
    width = np.repeat(np.asarray(a_box, np.float64)[idx, 1:2], n_k, 1)
    p = np.asarray(prob, np.float64)[idx]
    agent = np.repeat(np.arange(len(idx))[:, None], n_k, 1).reshape(-1)
    for k in range(n_t):
        x, y = traj[idx, :, k, 0].reshape(-1), traj[idx, :, k, 1].reshape(-1)
        ii, jj, n = G.quad_cells(G.box_corners(x, y, yaw[..., k].reshape(-1), length.reshape(-1), width.reshape(-1)))
        if len(ii) == 0:
            continue
        cell = ii * G.COLS + jj
        key = agent[n] * (G.ROWS * G.COLS) + cell
        uniq, inv = np.unique(key, return_inverse=True)
        mass = np.minimum(np.bincount(inv, weights=p.reshape(-1)[n]), 1.0)
        np.maximum.at(out[k], uniq % (G.ROWS * G.COLS), mass.astype(np.float32))
    return out.reshape(n_t, G.ROWS, G.COLS)
