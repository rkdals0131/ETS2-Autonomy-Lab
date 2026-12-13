"""Compare recorded traffic and route-following IDM on C7 scenes."""
import argparse
from collections import Counter
from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np

from . import interactive, scene as S, scorer as SC


STEP = 0.5
STEPS, TRACK_STEPS = 8, 12
ACCEL_MIN, ACCEL_MAX = -4.0, 1.2


def idm(speed, gap, leader, target=30.0):
    desired = 2.0 + np.maximum(0.0, 2.0 * speed + speed * (speed - leader) / (2.0 * math.sqrt(8.0)))
    return np.clip(2.0 * (1.0 - (speed / target) ** 4 - (desired / np.maximum(gap, 0.1)) ** 2), -9.0, 2.0)


def arc_length(xy):
    return np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]


def nearest_leads(rows, half, followers):
    gap, speed, _ = leader_match(rows, half, followers)
    return gap, speed


def leader_match(rows, half, followers):
    """Waymax experiment's lead association, including its row for measuring follower response."""
    yaw = rows[followers, 2, None]
    dx = rows[None, :, 0] - rows[followers, 0, None]
    dy = rows[None, :, 1] - rows[followers, 1, None]
    c, s = np.cos(yaw), np.sin(yaw)
    forward = dx * c + dy * s
    lateral = dy * c - dx * s
    angle = rows[None, :, 2] - yaw
    aligned, across = np.cos(angle), np.abs(np.sin(angle))
    reach = half[:, 0] * np.abs(aligned) + half[:, 1] * across
    width = half[:, 0] * across + half[:, 1] * np.abs(aligned)
    matches = (aligned > math.sqrt(0.5)) & (forward > 0) & (np.abs(lateral) < half[followers, 1, None] + width)
    gaps = np.where(matches, forward - half[followers, 0, None] - reach, np.inf)
    lead = gaps.argmin(axis=1)
    gap = gaps[np.arange(len(followers)), lead]
    return gap, np.where(np.isfinite(gap), aligned[np.arange(len(followers)), lead] * rows[lead, 3], 0.0), np.where(np.isfinite(gap), lead, -1)


@dataclass
class Episode:
    time: float
    speed: float
    limit: float
    arc: np.ndarray
    ego_boxes: np.ndarray
    ego_half: np.ndarray
    log: np.ndarray
    present: np.ndarray
    half: np.ndarray
    reactive: np.ndarray
    traffic_arc: np.ndarray
    lights: tuple
    stop: float

    @property
    def length(self):
        return self.arc[-1]


def episode(sample):
    route = np.asarray(sample["route"], dtype=float)
    v = sample["ego"].get("v")
    if len(route) < 2 or v is None or v < 0:
        return None
    s = arc_length(route) - S.route_project([[0.0, 0.0]], route)[0][0]
    if s[-1] <= 0:
        return None
    arrays = SC.scoring_inputs(sample, S.Grid())
    arc = np.r_[0.0, np.arange(0.25, s[-1], 0.25), s[-1]]
    roots = interactive.on_route(route, s, arc[None, 1:], np.ones((1, len(arc) - 1)))
    roots = np.concatenate((np.zeros((1, 1, 4)), roots), axis=1)
    centers, yaws, ego_half = SC.ego_boxes(roots, arc, arrays)
    boxes = np.concatenate((centers[0], np.unwrap(yaws[0], axis=0)[..., None]), axis=-1)

    current = {str(int(o[8])): o for o in sample["objects"]}
    future = sample["objects_future"]
    info = sample["objects_future_info"]
    ids = list(dict.fromkeys((*current, *future)))
    log = np.zeros((TRACK_STEPS + 1, len(ids), 4))
    present = np.zeros(log.shape[:2], dtype=bool)
    half = np.empty((len(ids), 2))
    kinds = np.empty(len(ids), dtype=int)
    for i, key in enumerate(ids):
        sizes = current[key][4:6] if key in current else info[key][:2]
        sizes = np.asarray(sizes, dtype=float)
        half[i] = np.where(sizes > 0, sizes, SC.OBJ_DEFAULT_M) / 2.0
        kinds[i] = current[key][7] if key in current else info[key][2]
        if key in current:
            log[0, i] = current[key][:4]
            present[0, i] = True
        for dt, *row in future.get(key, ()):
            step = round(dt / STEP)
            if 0 < step <= TRACK_STEPS:
                log[step, i] = row
                present[step, i] = True
    present &= np.isfinite(log).all(axis=2)
    reactive = np.flatnonzero(present.all(0) & np.isin(kinds, (0, 1)) & (log[..., 3].max(0) > 1.0))
    traffic_arc = (np.stack([arc_length(log[:, i, :2]) for i in reactive])
                   if len(reactive) else np.empty((0, TRACK_STEPS + 1)))
    moving = traffic_arc[:, -1] > 0
    reactive, traffic_arc = reactive[moving], traffic_arc[moving]

    lights = SC.lights_of(arrays)
    red = tuple((distance + SC.STOP_TOLERANCE_M, start, end)
                for distance, state, remaining, stopped in lights
                for start, end, kind in SC.light_windows(state, remaining, stopped) if kind == "red")
    reason, distance = int(arrays["stop_reason"]), float(arrays["stop_distance"])
    if reason == 1 and distance >= 0 and not any(light[3] for light in lights):
        red += ((distance + SC.STOP_TOLERANCE_M, 0.0, math.inf),)
    stop = distance + SC.STOP_TOLERANCE_M if reason == 5 and distance >= 0 else math.inf
    return Episode(sample["t"], v, sample["ego"].get("speed_limit") or -1.0, arc, boxes, ego_half,
                   log, present, half, reactive, traffic_arc, red, stop)


def read_episodes(file, spacing):
    last = -math.inf
    with file.open(encoding="utf-8") as stream:
        for line in stream:
            sample = json.loads(line)
            if sample["t"] < last + spacing:
                continue
            model = episode(sample)
            if model is not None:
                last = model.time
                yield model


class World:
    def __init__(self, model, traffic):
        self.model, self.traffic = model, traffic
        self.tick = 0
        self.s, self.v, self.last_accel = 0.0, model.speed, 0.0
        self.rows = model.log[0].copy()
        self.traffic_s = np.zeros(len(model.reactive))
        self.ego = self.ego_at(0.0)
        self.stop_served = False
        self.failure = None

    def ego_at(self, s):
        m = self.model
        j = min(np.searchsorted(m.arc, s, side="right") - 1, len(m.arc) - 2)
        weight = (s - m.arc[j]) / (m.arc[j + 1] - m.arc[j])
        return m.ego_boxes[j] + weight * (m.ego_boxes[j + 1] - m.ego_boxes[j])

    def update_traffic(self):
        m = self.model
        upcoming = m.log[self.tick + 1].copy()
        if self.traffic == "idm" and len(m.reactive):
            present = np.flatnonzero(m.present[self.tick])
            ego = np.column_stack((self.ego, np.full(len(self.ego), self.v)))
            rows = np.concatenate((self.rows[present], ego))
            half = np.concatenate((m.half[present], m.ego_half))
            gap, lead = nearest_leads(rows, half, np.searchsorted(present, m.reactive))
            speed = self.rows[m.reactive, 3]
            after = np.maximum(0.0, speed + STEP * idm(speed, gap, lead))
            end = m.traffic_arc[:, -1]
            self.traffic_s = np.minimum(end, self.traffic_s + STEP * (speed + after) / 2.0)
            slot = np.clip((m.traffic_arc <= self.traffic_s[:, None]).sum(1), 1, TRACK_STEPS)
            i = np.arange(len(slot))
            left, right = m.traffic_arc[i, slot - 1], m.traffic_arc[i, slot]
            weight = np.divide(self.traffic_s - left, right - left, out=np.ones_like(end), where=right > left)
            a, b = m.log[slot - 1, m.reactive], m.log[slot, m.reactive]
            upcoming[m.reactive, :2] = a[:, :2] + weight[:, None] * (b[:, :2] - a[:, :2])
            upcoming[m.reactive, 2] = a[:, 2] + weight * S.wrap(b[:, 2] - a[:, 2])
            upcoming[m.reactive, 3] = np.where(self.traffic_s < end, after, 0.0)
        self.rows = upcoming

    def gap(self):
        m = self.model
        present = m.present[self.tick]
        rows = np.vstack((np.r_[self.ego[0], self.v], self.rows[present]))
        gap, lead = nearest_leads(rows, np.vstack((m.ego_half[:1], m.half[present])), np.array([0]))
        return gap[0], lead[0]

    def stop_gap(self):
        time = STEP * self.tick
        active = [line for line, start, end in self.model.lights if start <= time < end and line >= self.s]
        if not self.stop_served:
            active.append(self.model.stop)
        return min(active, default=math.inf) - self.s

    def step(self, acceleration):
        m = self.model
        self.update_traffic()
        acceleration = float(np.clip(acceleration, ACCEL_MIN, ACCEL_MAX))
        after = max(0.0, self.v + STEP * acceleration)
        duration = self.v / -acceleration if after == 0.0 and acceleration < 0.0 else STEP
        ds = min(m.length - self.s, duration * (self.v + after) / 2.0)
        self.stop_served |= self.v < 0.2 and 0.0 <= m.stop - self.s < 3.0
        new_s = self.s + ds
        for line, start, end in m.lights:
            if self.s <= line < new_s:
                crossing = STEP * (self.tick + (line - self.s) / ds)
                if start <= crossing < end:
                    self.failure = self.failure or "red"
        if self.s <= m.stop < new_s and not self.stop_served:
            self.failure = self.failure or "stop_sign"
        self.tick += 1
        self.s, self.v, self.last_accel = new_s, after, acceleration
        self.ego = self.ego_at(new_s)
        present = m.present[self.tick]
        rows = self.rows[present]
        overlap = SC._boxes_overlap(self.ego[:, None, :2], m.ego_half[:, None], self.ego[:, None, 2],
                                    rows[None, :, :2], m.half[present][None], rows[None, :, 2])
        if overlap.any():
            self.failure = "collision"
        soft = np.clip(1.0 - max(0.0, after - m.limit) / (8.0 / 3.6), 0.0, 1.0) if m.limit > 0 else 1.0
        reward = 100.0 * ds / m.length * soft - float(self.failure in ("collision", "red"))
        return reward, bool(self.failure or self.tick == STEPS or self.s >= m.length)


def compare(file, spacing):
    summary = Counter()
    effects = []
    for model in read_episodes(file, spacing):
        summary["scenes"] += 1
        summary["with_idm_vehicles"] += bool(len(model.reactive))
        for mode in ("replay", "idm"):
            coast, brake = World(model, mode), World(model, mode)
            difference = np.zeros(len(model.reactive))
            for t in range(STEPS):
                coast.step(0.0)
                brake.step(-2.0 if t < 4 else 0.0)
                difference = np.maximum(difference, np.linalg.norm(coast.rows[model.reactive, :2]
                                                                  - brake.rows[model.reactive, :2], axis=1))
            summary[f"{mode}_coast_collision"] += coast.failure == "collision"
            summary[f"{mode}_brake_collision"] += brake.failure == "collision"
            response = float(difference.max(initial=0.0))
            summary[f"{mode}_scenes_npc_delta_over_1m"] += response > 1.0
            if mode == "idm":
                effects.append((response, model.time))
                summary["idm_scenes_npc_at_path_end"] += bool((coast.traffic_s >= model.traffic_arc[:, -1]).any()
                                                             or (brake.traffic_s >= model.traffic_arc[:, -1]).any())
    if effects:
        summary["idm_max_npc_delta_m"], summary["idm_max_effect_scene_s"] = max(effects)
    return {"recording": file.parent.name, "sample_spacing_s": spacing, **summary}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("samples", nargs="+", type=Path)
    parser.add_argument("--spacing", type=float, default=2.0)
    args = parser.parse_args()
    for file in args.samples:
        print(json.dumps(compare(file, args.spacing)), flush=True)
