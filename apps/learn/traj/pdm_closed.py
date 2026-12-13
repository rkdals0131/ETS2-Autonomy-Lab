"""ETS2 adaptation of PDM-Closed for live C7 scenes."""

from dataclasses import dataclass

import numpy as np

from mppi.planner import Config, STEER_RATE_MAX, WHEEL_PER_APPLIED
from mppi.rig import RigModel

from . import scene as S
from . import scorer as SC


DT = 0.1
STEPS = 80
RANK_STEPS = 40
SAMPLE_EVERY = 5
TIMES = DT * np.arange(STEPS + 1)
OFFSETS = (0., -1., 1.)
SPEED_FRACTIONS = np.array([.2, .4, .6, .8, 1.])
IDM_GAP, IDM_HEADWAY, IDM_DECEL = 1., 1.5, 3.
CURVE_LAT_ACCEL = 1.2
ROAD_WIDTH = 3.5
SCENE_POSITION_RESOLUTION_M = .01
TRUCK = Config()


def unit(yaw):
    return np.stack((np.cos(yaw), np.sin(yaw)), axis=-1)


class Centerline:
    def __init__(self, points):
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        if len(points):
            points = points[np.r_[True, np.any(np.diff(points, axis=0) != 0, axis=1)]]
        self.known = len(points) >= 2
        if not self.known:
            points = np.array([[-20., 0.], [120., 0.]])
        self.xy = points
        self.delta = np.diff(points, axis=0)
        self.length = np.linalg.norm(self.delta, axis=1)
        self.tangent = self.delta / self.length[:, None]
        self.yaw = np.unwrap(np.arctan2(self.tangent[:, 1], self.tangent[:, 0]))
        self.s = np.r_[0., np.cumsum(self.length)]
        self.s -= self.project(np.zeros(2))[0]

    def project(self, xy):
        d = np.asarray(xy)[..., None, :] - self.xy[:-1]
        along = np.sum(d * self.tangent, axis=-1)
        lo, hi = np.zeros_like(self.length), self.length.copy()
        lo[0], hi[-1] = -np.inf, np.inf
        along = np.clip(along, lo, hi)
        error = d - along[..., None] * self.tangent
        i = np.argmin(np.sum(error * error, axis=-1), axis=-1)
        j = i[..., None]
        station = self.s[i] + np.take_along_axis(along, j, axis=-1)[..., 0]
        cross = d[..., 1] * self.tangent[:, 0] - d[..., 0] * self.tangent[:, 1]
        return station, np.take_along_axis(cross, j, axis=-1)[..., 0], self.yaw[i]

    def sample(self, s, offset=0.):
        i = np.clip(np.searchsorted(self.s, s, side="right") - 1, 0, len(self.length) - 1)
        point = self.xy[i] + (s - self.s[i])[..., None] * self.tangent[i]
        mid = self.s[:-1] + self.length / 2
        yaw = np.interp(s, mid, self.yaw)
        return point + np.asarray(offset)[..., None] * unit(yaw + np.pi / 2)

    def curve_limits(self):
        mid = self.s[:-1] + self.length / 2
        left = np.interp(mid - 4., mid, self.yaw)
        right = np.interp(mid + 4., mid, self.yaw)
        span = np.minimum(mid + 4., mid[-1]) - np.maximum(mid - 4., mid[0])
        squared_cap = np.divide(CURVE_LAT_ACCEL * span, np.abs(right - left),
                                out=np.full_like(mid, np.inf), where=right != left)
        bend = np.isfinite(squared_cap)
        return mid[bend], squared_cap[bend]


def forecast(scene):
    objects = np.asarray([row[:6] for row in scene.get("objects", [])], dtype=float).reshape(-1, 6)
    parked = np.array([len(row) > 7 and row[7] in (3, 4) for row in scene.get("objects", [])], dtype=bool)
    v = np.where(parked, 0., objects[:, 3])
    heading = objects[:, 2]
    centers = objects[:, :2] + TIMES[:, None, None] * (v[:, None] * unit(heading))
    half = np.where(objects[:, 4:6] > 0., objects[:, 4:6], SC.OBJ_DEFAULT_M) / 2
    return centers, v, heading, half


def traffic_lines(scene):
    stop = scene.get("stop") or {}
    reason, distance = stop.get("reason", 0), stop.get("distance_m", -1.)
    lights = [(d, state, np.nan if rem < 0 else rem, reason == 1 and abs(d - distance) <= SC.LIGHT_PAIR_M)
              for d, state, rem in scene.get("lights", []) if d >= 0.]
    if reason == 1 and distance >= 0. and not any(light[3] for light in lights):
        lights.append((distance, None, np.nan, True))
    hard_stop = max(0., distance) if reason > 1 and distance != -1. else np.inf
    return lights, hard_stop


def proposals(ego, road, traffic, lights, hard_stop, offsets):
    centers, obj_v, obj_yaw, half = traffic
    obj_s, obj_d, heading = road.project(centers)
    rel = obj_yaw - heading
    c, s = np.cos(rel), np.abs(np.sin(rel))
    size = ego.get("size") or {}
    rear = obj_s - np.abs(c) * half[:, 0] - s * half[:, 1] - size.get("front_m", SC.EGO_FRONT_M)
    width = np.abs(c) * half[:, 1] + s * half[:, 0] + size.get("width_m", SC.EGO_WIDTH_M) / 2
    overlaps = np.abs(obj_d[:, None] - offsets[:, None]) < width[:, None]
    forward_v = obj_v * c
    stop_at = np.full(STEPS, hard_stop)
    for distance, state, remaining, held in lights:
        for start, end, _ in SC.light_windows(state, remaining, held):
            active = (TIMES[:-1] >= start) & (TIMES[:-1] < end)
            stop_at[active] = np.minimum(stop_at[active], distance)

    limits = [ego.get(key, -1.) for key in ("speed_limit", "set_speed")]
    limit = min((v for v in limits if v > 0), default=15.)
    target = np.tile(SPEED_FRACTIONS * limit, len(offsets) // len(SPEED_FRACTIONS))
    curve_s, curve_v2 = road.curve_limits()
    if not road.known:
        stop_at[:] = 0.
    progress = np.zeros((len(offsets), STEPS + 1))
    speed = np.full_like(progress, max(0., ego.get("v", 0.)))
    for step in range(STEPS):
        p, v = progress[:, step], speed[:, step]
        gap = stop_at[step] - p
        lead_v = np.zeros_like(p)
        if len(obj_v):
            valid = overlaps[step] & (obj_s[step] > p[:, None])
            leads = np.where(valid, rear[step] - p[:, None], np.inf)
            leader = leads.argmin(1)
            distance = leads[np.arange(len(p)), leader]
            nearer = distance < gap
            gap[nearer] = distance[nearer]
            lead_v[nearer] = forward_v[step, leader[nearer]]
        cap = target
        if len(curve_s):
            to_bend = curve_s - p[:, None]
            cap_v2 = curve_v2 + 2 * CURVE_LAT_ACCEL * np.maximum(to_bend, 0.)
            cap = np.minimum(cap, np.sqrt(np.where(to_bend >= -2., cap_v2, np.inf).min(1)))
        desired = IDM_GAP + v * IDM_HEADWAY + v * (v - lead_v) / (2 * np.sqrt(TRUCK.accel_max * IDM_DECEL))
        accel = TRUCK.accel_max * (1. - (v / cap) ** 10 - (desired / np.maximum(gap, IDM_GAP)) ** 2)
        speed[:, step + 1] = np.maximum(0., v + DT * np.clip(accel, -IDM_DECEL, TRUCK.accel_max))
        progress[:, step + 1] = p + DT * v
    return speed


def track(ego, road, offsets, reference, brake=False):
    rig = RigModel.tag_axle_lowered() if ego.get("tag_axle") == "lowered" else RigModel.raised()
    trailer = ego.get("trailer") or {}
    l2 = trailer.get("l2_m", 0.)
    c = trailer.get("c_m", rig.hitch_offset_m)
    o = rig.rear_point_behind_base_m
    pose = np.zeros((len(offsets), STEPS + 1, 4))
    pose[:, 0, 3] = speed = max(0., ego.get("v", 0.))
    hitch = np.full(pose.shape[:2], ego.get("hitch", 0.) if l2 > 0. else 0.)
    acc = np.full(pose.shape[:2], ego.get("a", 0.))
    delta = np.full(len(offsets), ego.get("steer", 0.))
    xy = np.broadcast_to([-o, 0.], (len(offsets), 2)).copy()
    yaw = np.zeros(len(offsets))
    for step in range(STEPS):
        station, _, _ = road.project(pose[:, step, :2])
        look = np.maximum(6., 1.2 * speed)
        aim = road.sample(station + look, offsets) - xy
        lateral = np.sum(aim * unit(yaw + np.pi / 2), axis=1)
        demand = np.arctan2(2 * rig.wheelbase_m * lateral, (aim * aim).sum(1))
        if step * DT >= TRUCK.steer_delay_s:
            change = np.clip((demand - delta) * DT / .3, -DT * STEER_RATE_MAX, DT * STEER_RATE_MAX)
            delta = np.clip(delta + change, -WHEEL_PER_APPLIED, WHEEL_PER_APPLIED)
        if brake:
            command = TRUCK.accel_min
        else:
            future = min(step + 3, STEPS)
            command = (reference[:, future] - speed) / ((future - step) * DT)
            command = np.clip(command, TRUCK.accel_min, TRUCK.accel_max)
        acc[:, step + 1] = a = acc[:, step] + (command - acc[:, step]) * DT / TRUCK.accel_lag_s
        next_v = np.maximum(0., speed + a * DT)
        ds = (speed + next_v) * DT / 2
        curvature = np.tan(delta) / (rig.wheelbase_m + rig.wheelbase_per_rad2 * delta**2)
        dyaw = curvature * ds
        xy += ds[:, None] * unit(yaw + dyaw / 2)
        yaw += dyaw
        if l2 > 0.:
            h = hitch[:, step]
            d1 = curvature * (1. + c / l2 * np.cos(h)) - np.sin(h) / l2
            mid = h + ds * d1 / 2
            d2 = curvature * (1. + c / l2 * np.cos(mid)) - np.sin(mid) / l2
            hitch[:, step + 1] = h + ds * d2
        pose[:, step + 1, :2] = xy + o * unit(yaw)
        pose[:, step + 1, 2] = yaw
        pose[:, step + 1, 3] = speed = next_v
    return pose, hitch, acc


def footprints(ego, pose, hitch):
    pos, yaw = pose[..., :2], pose[..., 2]
    size = ego.get("size") or {}
    front = size.get("front_m", SC.EGO_FRONT_M)
    rear = size.get("rear_m", SC.EGO_REAR_M)
    tractor_center = pos + (front - rear) / 2 * unit(yaw)
    tractor_half = np.array([(front + rear) / 2, size.get("width_m", SC.EGO_WIDTH_M) / 2])
    trailer = ego.get("trailer") or {}
    boxes = [(tractor_center, yaw, tractor_half)]
    if trailer.get("l2_m", 0.) > 0.:
        length = trailer.get("length_m") or 13.6
        pin = pos - trailer.get("c_m", RigModel().hitch_offset_m) * unit(yaw)
        heading = yaw - hitch
        center = pin + (trailer.get("front_m", SC.TRAILER_FRONT_M) - length / 2) * unit(heading)
        boxes.append((center, heading, np.array([length / 2, trailer.get("width_m", SC.TRAILER_WIDTH_M) / 2])))
    return boxes


def contact(boxes, obj_c, obj_yaw, obj_half, project=0.):
    shape = (*boxes[0][1].shape, len(obj_yaw))
    hits = np.zeros(shape, dtype=bool)
    for center, yaw, half in boxes:
        shifted = center + project
        diff = shifted[:, :, None, :] - obj_c
        radius2 = (np.hypot(*half) + np.hypot(*obj_half.T)) ** 2
        i, j, k = np.nonzero(np.sum(diff**2, axis=-1) <= radius2)
        hits[i, j, k] |= SC._boxes_overlap(shifted[i, j], half, yaw[i, j], obj_c[j, k], obj_half[k], obj_yaw[k])
    return hits


def road_edges(road, lanes):
    station = np.arange(np.floor(road.s[0]), np.ceil(road.s[-1]) + 1.)
    left, right = np.full((2, len(station)), ROAD_WIDTH / 2)
    closest = np.full(len(station), np.inf)
    for lane in lanes:
        if not lane.get("on_route") or len(lane.get("pts") or []) < 2:
            continue
        p = np.asarray(lane["pts"], dtype=float)[:, :2]
        s, d, yaw = road.project(p)
        chord = np.gradient(p, axis=0)
        on = (np.abs(d) < ROAD_WIDTH) & (np.sum(chord * unit(yaw), axis=1) > 0)
        if on.sum() < 2:
            continue
        s, d = s[on], d[on]
        order = np.argsort(s)
        center = np.interp(station, s[order], d[order], left=np.inf, right=np.inf)
        use = np.abs(center) < closest
        width = lane.get("width_m", 0.)
        half = (width if width > 0. else ROAD_WIDTH) / 2
        left[use], right[use] = half + center[use], half - center[use]
        closest[use] = np.abs(center[use])
    known = np.isfinite(closest)
    if known.any():
        left = np.interp(station, station[known], left[known])
        right = np.interp(station, station[known], right[known])
    return station, left, right


def offroad(boxes, road, lanes):
    station, left, right = road_edges(road, lanes)
    excesses = []
    for center, yaw, half in boxes:
        length, width = half
        forward, side = unit(yaw), unit(yaw + np.pi / 2)
        corners = center[..., None, :] + np.array([-length, -length, length, length])[:, None] * forward[..., None, :]
        corners += np.array([-width, width, -width, width])[:, None] * side[..., None, :]
        progress, lateral, _ = road.project(corners)
        excesses.append(np.maximum(lateral - np.interp(progress, station, left),
                                   -lateral - np.interp(progress, station, right)).max(-1))
    excess = np.maximum.reduce(excesses)
    return (excess[:, 1:] > np.maximum(excess[:, :1], 0.) + SCENE_POSITION_RESOLUTION_M).any(1)


def scores(ego, lanes, road, traffic, lights, hard_stop, pose, hitch, acc):
    end = RANK_STEPS + 1
    pose, hitch, acc = pose[:, :end], hitch[:, :end], acc[:, :end]
    boxes = footprints(ego, pose, hitch)
    obj_c, _, obj_yaw, obj_half = traffic
    hits = contact(boxes, obj_c[:end], obj_yaw, obj_half)
    initial_contact = np.logical_and.accumulate(hits, axis=1)
    hit = (hits & ~initial_contact).any(-1)
    collision_time = np.where(hit.any(1), TIMES[hit.argmax(1)], np.inf)
    progress, _, tangent = road.project(pose[..., :2])
    progress -= progress[:, :1]
    speed = pose[..., 3]
    yaw = pose[..., 2]
    red, _ = SC.light_breaks(progress[:, 1:], speed[:, 1:], TIMES[1:end], speed[0, 0], lights)
    beyond_stop = progress.max(1) > hard_stop + SC.STOP_TOLERANCE_M
    wrong_way = np.sum(np.where(np.cos(yaw[:, 1:] - tangent[:, 1:]) < 0., speed[:, 1:] * DT, 0.), axis=1)
    direction = np.where(wrong_way < 2., 1., np.where(wrong_way < 6., .5, 0.))
    valid = ~(hit.any(1) | red | beyond_stop | offroad(boxes, road, lanes))
    valid &= (np.abs(hitch) <= np.maximum(np.abs(hitch[:, :1]), TRUCK.hitch_max)).all(1)
    feasible = valid & (direction > 0.)

    safe_ttc = np.ones(len(pose), dtype=bool)
    if len(obj_yaw):
        velocity = speed[..., None] * unit(yaw)
        for future in (3, 6, 9):
            future_c = obj_c[future:end + future]
            ttc_hit = contact(boxes, future_c, obj_yaw, obj_half, future * DT * velocity)
            ahead = np.sum((future_c - pose[:, :, None, :2]) * unit(yaw)[:, :, None, :], axis=-1) >= 0.
            safe_ttc &= ~(ttc_hit & ahead & ~initial_contact & (speed[:, :, None] > .005)).any(axis=(1, 2))

    yaw_rate = np.gradient(yaw, DT, axis=1)
    lateral_a = yaw_rate * speed
    comfortable = (np.abs(acc).max(1) <= 4.05) & (np.abs(lateral_a).max(1) <= 4.89)
    for value, bound in ((yaw_rate, .95), (np.gradient(yaw_rate, DT, axis=1), 1.93),
                         (np.gradient(acc, DT, axis=1), 4.13),
                         (np.hypot(np.gradient(acc, DT, axis=1), np.gradient(lateral_a, DT, axis=1)), 8.37)):
        comfortable &= np.abs(value).max(1) <= bound
    distance = np.maximum(progress[:, -1], 0.)
    best = np.where(feasible, distance, 0.).max()
    advance = np.minimum(distance / best, 1.) if best > .1 else np.ones_like(distance)
    return valid * direction * (5 * advance + 5 * safe_ttc + 2 * comfortable) / 12, collision_time, feasible


@dataclass(frozen=True)
class Selection:
    trajectory: np.ndarray
    offset: float
    speed_fraction: float
    score: float
    feasible: int
    emergency: bool


def select(scene, lateral=OFFSETS):
    """Return the best simulated trajectory and the proposal selected from the live scene."""
    ego = scene.get("ego") or {}
    road = Centerline(scene.get("route") or [])
    traffic = forecast(scene)
    lights, hard_stop = traffic_lines(scene)
    offsets = np.repeat(lateral, len(SPEED_FRACTIONS))
    reference = proposals(ego, road, traffic, lights, hard_stop, offsets)
    pose, hitch, acc = track(ego, road, offsets, reference)
    rank, collision_time, feasible = scores(ego, scene.get("lanes") or [], road, traffic, lights, hard_stop, pose, hitch, acc)
    i = int(rank.argmax())
    emergency = not feasible[i] or collision_time[i] <= 2. or not road.known
    if emergency:
        pose, _, _ = track(ego, road, np.zeros(1), None, brake=True)
        return Selection(pose[0, SAMPLE_EVERY::SAMPLE_EVERY], 0., 0., 0., int(feasible.sum()), True)
    result = pose[i, SAMPLE_EVERY::SAMPLE_EVERY].copy()
    result[:, 2] = S.wrap(result[:, 2])
    return Selection(result, float(offsets[i]), float(SPEED_FRACTIONS[i % len(SPEED_FRACTIONS)]), float(rank[i]),
                     int(feasible.sum()), False)


def plan(scene):
    """Plan positions, headings and speeds at 0.5–8 seconds in the current C7 ego frame."""
    return select(scene).trajectory
