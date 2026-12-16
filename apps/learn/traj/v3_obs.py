"""One causal observation contract for C7 and mppi_scene. SI units in current base_link."""
import math
from threading import local

import numpy as np

from bev import agents as tracks
from bev.bag_scene import Frame
from . import scene, scorer

TIMES = np.arange(1, 17) * .5
P0_SHAPES = dict(ego_hist=(5, 10), prev_plan=(16, 5), prev_valid=(16,), rig_bodies=(4, 10),
              map=(96, 10, 11), map_attr=(96, 10), signals=(24, 12), signal_type=(24,),
              agents=(32, 5, 11), agent_attr=(32, 12), poses=(157, 3))
# Preserve the metre grid, including the rear overhang and the entire 260 m horizon.
SHAPES = dict(P0_SHAPES, corridor=(291, 16), corridor_meta=(5,))
_local = local()
# Signal types: padding, controlled line, road sign, conflict, destination, ambient semaphore.
LIGHT, SIGN, CONFLICT, GOAL, AMBIENT = range(1, 6)


def bodies(ego, out):
    size = ego.get("size", {})
    front = size.get("front_m", scorer.EGO_FRONT_M)
    rear = size.get("rear_m", scorer.EGO_REAR_M)
    out[0] = ((front-rear)/2, 0, 1, 0, (front+rear)/2, size.get("width_m", 2.5)/2, 0, 0, 0, 1)
    axle, direction, yaw = np.zeros(2), np.array([1., 0.]), 0.
    link = ego.get("trailer")
    for i in (1, 3):
        if not link or not link["l2_m"] > 0:
            break
        c, l = link["c_m"], link["l2_m"]
        h = link.get("hitch", ego.get("hitch")) or 0.
        pin = axle - c * direction
        yaw -= h
        direction = np.array([math.cos(yaw), math.sin(yaw)])
        for j, box in ((i, link), (2, link.get("chassis"))):
            if not box:
                continue
            f = box.get("front_m", scorer.TRAILER_FRONT_M)
            r = box["rear_m"] if "rear_m" in box else box["length_m"] - f
            w = box.get("half_width_m", box.get("width_m", scorer.TRAILER_WIDTH_M)/2)
            out[j] = (*(pin + (f-r)/2 * direction), *direction, (f+r)/2, w, c, l, h, 1)
        axle, link = pin - l*direction, link.get("second")


def neighbours(raw, history, frame, obs):
    # Same order as bev.agents.tensorize. Its slot zero was the tractor, outside this array.
    rows, ids = tracks.object_rows(raw)
    order = [i for i, r in enumerate(rows) if r["kind"] in tracks.AGENT_KINDS and ids[i] is not None]
    order.sort(key=lambda i: (tracks._box_distance(rows[i]["x"], rows[i]["y"]),
                              math.hypot(rows[i]["x"], rows[i]["y"])))
    # Preserve C7 slot order. Only break the box cutoff for a crowded driving corridor.
    if len(order) > 32 and "corridor" in obs:
        ref = obs["corridor"]
        xy = np.array([(rows[i]["x"], rows[i]["y"]) for i in order])
        at = ref[np.square(xy[:, None]-ref[None, :, :2]).sum(-1).argmin(1)]
        dx, dy = (xy-at[:, :2]).T
        c, s = at[:, 2:4].T
        station = at[:, 4]+dx*c+dy*s
        near = (station >= -15) & (station <= 200) & (abs(dy*c-dx*s) <= 6)
        order = [order[i] for i in np.argsort(~near, kind="stable")]
    keys = [ids[i] for i in order[:32]]
    hist = obs["agents"]
    for j, old in history.items():
        # C7 objects_past only covers one second. Reproject the older tracked observations.
        for row in old.get("objects", ()):
            if len(row) < 9 or str(row[8]) not in keys:
                continue
            i = keys.index(str(row[8]))
            x, y = transform(old["pose"], frame, row[:2])
            a = frame.heading(old["pose"][2] + row[2])
            hist[i, j, :7] = x, y, math.cos(a), math.sin(a), row[3] or 0., row[6] or 0., 1.
    for i, key in enumerate(keys):
        r = rows[order[i]]
        for dt, x, y, yaw, v in raw.get("objects_past", {}).get(key, ()):
            j = round(2 * dt) + 4
            if 0 <= j < 4 and abs(2*dt - (j-4)) < .01 and v is not None:
                hist[i, j, :5] = x, y, math.cos(yaw), math.sin(yaw), v
                hist[i, j, 6] = 1.
        a = r["a"] if math.isfinite(r["a"]) else 0.
        hist[i, 4, :7] = r["x"], r["y"], math.cos(r["yaw"]), math.sin(r["yaw"]), r["v"], a, 1.
        attr = obs["agent_attr"][i]
        attr[:2] = r["length"], r["width"]
        attr[2+r["kind"]] = 1
        blink = raw.get("blinker_state", {}).get(key, 128)
        # unknown, off, left, right (hazards activate both bits)
        attr[8:] = (blink == 128, blink == 0, bool(blink & 1), bool(blink & 2))
        obs["poses"][5+i] = r["x"], r["y"], r["yaw"]
    # Remaining four channels encode past velocity and heading vectors scaled by turn rate.
    hist[..., 7:9] = hist[..., 2:4] * hist[..., 4:5]
    hist[:, 1:, 9:] = np.diff(hist[..., 2:4], axis=1) * 2 * hist[:, :-1, 6:7] * hist[:, 1:, 6:7]
    return keys


def transform(pose, frame, xy):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    x, y = xy
    return frame.pt(pose[0]+c*x-s*y, pose[1]+s*x+c*y)


def roads(raw, obs):
    ego = raw["ego"]
    line = np.asarray(raw.get("route") or [[0., 0.], [260., 0.]])[:, :2]
    station = np.r_[0., np.linalg.norm(np.diff(line, axis=0), axis=-1).cumsum()]
    station -= station[np.square(line).sum(1).argmin()]
    goal = raw.get("goal") or {}
    lanes = []
    for lane in raw.get("lanes", ()):
        pts = lane["pts"]
        for j in range(0, len(pts)-1, 9):
            part = pts[j:j+10]
            lanes.append((math.hypot(*part[len(part)//2][:2]), part, lane))
    lanes.sort(key=lambda p: p[0])
    count = min(96, len(lanes))
    if count:
        m = obs["map"][:count]
        for i, (_, part, lane) in enumerate(lanes[:count]):
            p = np.asarray(part)[:, :2]
            u = np.linspace(0., len(p)-1, 10)
            j = u.astype(int).clip(max=len(p)-2)
            m[i, :, :2] = p[j] + (p[j+1]-p[j])*(u-j)[:, None]
            m[i, :, 4] = lane.get("width_m") or 3.5
            posted = lane.get("speed_limit") or 0.
            m[i, :, 5] = posted if posted > 0 else max(ego.get("speed_limit") or 0., 0.)
            m[i, :, 9] = lane.get("on_route", False)
            attr = obs["map_attr"][i]
            rel = lane.get("rel")
            if rel is not None and -2 <= rel <= 2:
                attr[rel+2] = 1
            attr[5:] = (lane.get("kind") == "junction", lane.get("is_exit", False),
                        lane.get("is_blocked", False), lane.get("on_route", False),
                        (lane.get("dist_to_mandatory_exit") or 0)/260)
        xy = m[..., :2]
        delta = np.gradient(xy, axis=1)
        ds = np.linalg.norm(delta, axis=-1, keepdims=True).clip(min=.01)
        m[..., 2:4] = delta / ds
        yaw = np.unwrap(np.arctan2(delta[..., 1], delta[..., 0]), axis=1)
        obs["poses"][37:37+count, :2] = xy.mean(1)
        obs["poses"][37:37+count, 2] = yaw[:, 5]
        curvature = np.abs(np.gradient(yaw, axis=1))/ds[..., 0]
        m[..., 6] = np.sqrt(1.5/curvature.clip(min=.00015)).clip(max=100.)
        m[..., 8] = ego.get("set_speed") or 0.
        s = np.linalg.norm(xy, axis=-1)
        if raw.get("curves") or raw.get("speed_limits") or any(j.get("cap_mps") for j in raw.get("junctions", ())):
            idx = ((xy[..., None, 0]-line[:, 0])**2 + (xy[..., None, 1]-line[:, 1])**2).argmin(-1)
            s = station[idx]
            for d, cap, *_ in sorted(raw.get("speed_limits", ())):
                m[..., 5][s >= d] = max(0., cap)
            for d, k in raw.get("curves", ()):
                if k > 0:
                    use = abs(s-d) <= 2.5
                    m[..., 6][use] = np.minimum(m[..., 6][use], math.sqrt(1.5/k))
            for j in raw.get("junctions", ()):
                if j.get("cap_mps"):
                    m[..., 7][(s >= j["d_m"]) & (s <= j.get("end_m", j["d_m"]+10))] = j["cap_mps"]
        if "d_m" in goal:
            m[..., 10] = np.clip((goal["d_m"]-s)/260, 0, 1)

    def at(d):
        return [np.interp(d, station, axis) for axis in line.T]

    items = []
    if "d_m" in goal:
        xy = [goal["x"], goal["y"]] if "x" in goal and "y" in goal else at(goal["d_m"])
        items.append((GOAL, [*xy, goal["d_m"]]))
    def light(kind, x, y, d, state):
        bits = [0.] * 7
        bits[scene.LIGHT_STATES.index(state) if state in scene.LIGHT_STATES else 0] = 1.
        items.append((kind, [x, y, d, *bits]))
    for d, state, *_ in raw.get("lights", ()):
        if d >= 0:
            light(LIGHT, *at(d + scorer.EGO_FRONT_M), d, state)
    for j in raw.get("junctions", ()):
        d = j["d_m"]
        if j.get("stop_sign") or j.get("give_way_sign"):
            items.append((SIGN, [*at(d), d, *([0.]*7), j.get("stop_sign", False), j.get("give_way_sign", False)]))
        for _, x, y, own, other in j.get("conflicts", ()):
            items.append((CONFLICT, [x, y, own, other]))
    for x, y, _, _, state, *_ in raw.get("semaphores", ()):
        light(AMBIENT, x, y, 0., state)
    for i, (kind, data) in enumerate(items[:24]):
        obs["signal_type"][i] = kind
        obs["signals"][i, :len(data)] = data
        obs["poses"][133+i, :2] = data[:2]


def corridor(raw):
    """Reuse the frozen road rules on a current-frame allowlist, without traffic labels."""
    from mppi import road
    from . import v3_teacher as teacher
    if not hasattr(_local, "decoder"):
        _local.decoder = teacher.CoupledDecoder()
    decoder = _local.decoder
    ego = raw["ego"]
    speed = ego.get("v") or 0.
    e = dict(v=speed, set_speed=ego.get("set_speed") or 0., speed_limit=ego.get("speed_limit") or -1.,
             style=ego.get("style") or {}, limit_rule=ego.get("limit_rule") or {})
    frame = {k: raw[k] for k in ("lanes", "curves", "speed_limits", "junctions", "goal") if raw.get(k)}
    route = raw.get("route") or []
    frame.update(ego=e, route=route if len(route) >= 2 else [[0., 0.], [1., 0.]], objects=[],
                 lights=[[d, state] for d, state, *_ in raw.get("lights", ())])
    stop = raw.get("stop") or {}
    reason, d = stop.get("reason"), stop.get("distance_m", -1.)
    if reason in (1, 2, 3, 5, 6) and d >= 0:
        frame["stop"] = dict(reason=reason, distance_m=d)
    w = teacher.observe(decoder, frame)
    pf, st = w.pf, w.st
    allowed = w.cap
    if speed > np.interp(0., pf.s, allowed):
        allowed, _ = road.decel_floor(w.cap, pf.s, 0., speed, frame, w.stop_decel)
    left, right = [np.where(np.isfinite(x), x, 0.) for x in (st.left, st.right)]
    # Keep the unrelaxed cap too. It normalises progress even when recovering from overspeed.
    data = np.column_stack((pf.xy, np.cos(pf.heading), np.sin(pf.heading), pf.s, st.width,
                            st.edge_left, st.edge_right, left, right, st.own_on, st.left_on,
                            st.right_on, allowed, st.covered, w.cap)).astype(np.float32)
    # A goal allows one metre overshoot. A simultaneous red line has no such allowance.
    line = min((dist for dist, state, *_ in w.lights if state in (scorer.RED, scorer.RED_AMBER)
                or (state == scorer.AMBER_TO_RED and scorer.amber_stoppable(dist, speed))), default=np.inf)
    if reason in (1, 2, 5, 6) and d >= 0:
        line = min(line, d)
    goal = min(w.goal, d) if reason == 3 and d >= 0 else w.goal
    meta = [w.end if len(route) >= 2 else 0., w.line, goal, speed, line]
    return data, np.minimum(meta, 1e4).astype(np.float32)


def observe(raw, previous=(), plan=None, *, road_input=True):
    """Previous scenes oldest first. plan=(old scene, selected [t,x,y,yaw,v] rows). No future labels."""
    obs = {k: np.zeros(shape, np.float32) for k, shape in P0_SHAPES.items()}
    frame = Frame(*raw.get("pose", (0., 0., 0.)))
    history = {}
    for old in previous:
        age = ((round(raw["stamp_s"]*2)-round(old["stamp_s"]*2))*.5 if "stamp_s" in raw
               else raw["t"]-old["t"])
        j = 4-round(age*2)
        if 0 <= j < 4 and abs(age*2-(4-j)) < .1:
            history[j] = old
    for i, r in [*history.items(), (4, raw)]:
        e = r["ego"]
        x, y, yaw = r.get("pose", (0., 0., 0.))
        obs["ego_hist"][i] = (*frame.pt(x, y), frame.heading(yaw), e["v"] or 0, e.get("a") or 0,
                              e.get("yaw_rate") or 0, e.get("steer") or 0, e.get("accel_cmd") or 0,
                              e.get("lever") or 0, 1.)
    if plan is not None:
        old, traj = plan
        tau = TIMES + raw["t"]-old["t"]
        t, x, y, yaw, v = np.asarray(traj).T[:5]
        valid = (tau >= t[0]) & (tau <= t[-1])
        sx, sy, h, sv = [np.interp(tau[valid], t, z) for z in (x, y, np.unwrap(yaw), v)]
        x, y = transform(old["pose"], frame, (sx, sy))
        h += old["pose"][2]-frame.yaw
        obs["prev_plan"][valid] = np.stack((x, y, np.cos(h), np.sin(h), sv), -1)
        obs["prev_valid"][:] = valid
    rig = obs["rig_bodies"]
    bodies(raw["ego"], rig)
    obs["poses"][1:5, :2] = rig[:, :2]
    obs["poses"][1:5, 2] = np.arctan2(rig[:, 3], rig[:, 2])
    if road_input:
        obs["corridor"], obs["corridor_meta"] = corridor(raw)
    ids = neighbours(raw, history, frame, obs)
    roads(raw, obs)
    return obs, ids
