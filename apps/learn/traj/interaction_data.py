"""C7 recordings to scene histories and separate traffic targets, one file per drive."""
from __future__ import annotations

import argparse
import json
import math
from collections import deque
from pathlib import Path

import numpy as np

from bev import agents, run_recordings
from bev.bag_scene import Frame, FUTURE_STEP_S
from . import response, scene, traffic_fit

ACTORS = 32
MAP = 48
STEPS = 8
OBS = ("a_feat", "a_pose", "a_mask", "rig", "bodies", "m_pose", "m_feat", "m_mask")


def trailer_bodies(ego):
    """C7 poses are relative to the tractor drive axle, lengths relative to the kingpin."""
    result = np.zeros((2, 8), np.float32)
    link = ego.get("trailer")
    axle = np.zeros(2)
    yaw = 0.
    for row in result:
        if not link:
            break
        hitch = link.get("hitch", ego["hitch"])
        pin = axle - link["c_m"] * np.array([math.cos(yaw), math.sin(yaw)])
        yaw -= hitch
        direction = np.array([math.cos(yaw), math.sin(yaw)])
        front = link["front_m"]
        rear = link["rear_m"] if "rear_m" in link else link["length_m"] - front
        center = pin + (front - rear) / 2 * direction
        row[:] = (*center, yaw, hitch, link["c_m"]/10, link["l2_m"]/10, front/10, rear/10)
        axle = pin - link["l2_m"] * direction
        link = link.get("second")
    return result


def history(raw, previous):
    ego = raw["ego"]
    frame = Frame(*raw["pose"])
    tick = response.sample_tick(raw)
    # C7 stores the tractor pose in world coordinates and the other tracks in the current tractor frame.
    past = {response.sample_tick(p): p for p in previous}
    context = {k: raw[k] for k in ("ego", "objects", "objects_past", "lanes", "semaphores")}
    data, info = agents.tensorize(context, line=False)
    for j, dt in enumerate(agents.PAST_DT):
        p = past.get(tick - round(dt / agents.STEP_S))
        if p is not None:
            x, y, heading = p["pose"]
            x, y = frame.pt(x, y)
            yaw = frame.heading(heading)
            data["a_feat"][0, 6*j:6*j+6] = (x/10, y/10, math.cos(yaw), math.sin(yaw), p["ego"]["v"]/10, 1)

    rig = [ego["speed_limit"]/30, ego["lever"], ego["steer"] or 0., ego["size"]["rear_m"]/10]
    obs = {k: data[k][:ACTORS].copy() for k in ("a_feat", "a_pose", "a_mask")}
    obs["rig"] = np.asarray(rig, np.float32)
    obs["bodies"] = trailer_bodies(ego)
    dist = np.linalg.norm(data["m_pose"][:, :2], axis=1)
    order = np.argsort(np.where(data["m_mask"], dist, np.inf), kind="stable")[:MAP]
    obs["m_pose"] = data["m_pose"][order]
    obs["m_mask"] = data["m_mask"][order]
    obs["m_feat"] = np.concatenate((data["m_pts"][order].reshape(MAP, -1),
                                    data["m_pmask"][order], data["m_attr"][order]), axis=-1)
    return obs, info["slot_ids"][:ACTORS-1]


def labels(raw, ids):
    truth = np.zeros((ACTORS, STEPS, 3), np.float32)
    valid = np.zeros((ACTORS, STEPS), bool)
    for n, key in enumerate(ids, 1):
        for dt, x, y, _, v in raw["objects_future"].get(key, ()):
            j = round(dt / agents.STEP_S) - 1
            if 0 <= j < STEPS and v is not None:
                truth[n, j] = x, y, v
                valid[n, j] = True
    return truth, valid


def example(raw, previous, state):
    obs, ids = history(raw, previous)
    truth, valid = labels(raw, ids)
    followers, length, gap, lead, behind = state
    slots = {key: i for i, key in enumerate(ids, 1)}
    # Keep the matching geometry and the small follower baseline outside the encoder.
    follower = np.zeros((ACTORS, 7), np.float32)
    tracked = np.zeros(ACTORS, bool)
    for i, row in enumerate(followers):
        slot = slots.get(str(int(row[8])))
        if slot is None:
            continue
        prev = response.past_acceleration(raw, row)
        a = row[6] if np.isfinite(row[6]) else prev
        follower[slot] = row[3], a, prev, length[i], gap[i], lead[i], behind[i]
        tracked[slot] = True
    valid &= tracked[:, None]
    if valid.any():
        stride = round(agents.STEP_S / FUTURE_STEP_S)
        driven = np.array([p[4] for p in raw["future"][stride-1::stride][:4]], np.float32)
        return dict(**obs, truth=truth, valid=valid, follower=follower, driven=driven,
                    arrival=raw["log_time"]), slots


def prepare(folder, out):
    meta = scene.read_meta(folder)
    if meta.get("converter_version", 0) < 7:
        raise ValueError(f"{folder}: reconvert with the traffic-frame observation cutoff")
    previous = deque(maxlen=len(agents.PAST_DT))
    rows, by_time, index = [], {}, {}
    with (folder / "samples.jsonl").open(encoding="utf8") as stream:
        for line in stream:
            raw = json.loads(line)
            state = response.observations(raw)
            if state is not None:
                tick = response.sample_tick(raw)
                by_time[tick] = traffic_fit.following(raw, state)
                item = example(raw, previous, state)
                if item is not None:
                    row, slots = item
                    for track in by_time[tick]:
                        slot = slots.get(str(track))
                        if slot and row["valid"][slot, 3]:
                            index[tick, track] = (len(rows), slot)
                    rows.append(row)
            previous.append(raw)
    if not rows:
        return f"{folder.name}: no tracked traffic"
    arrays = {k: np.stack([r[k] for r in rows]) for k in rows[0]}
    windows = [[*index[t, track], *window] for t, track, window, _ in traffic_fit.matched(by_time)
               if (t, track) in index]
    arrays["replay"] = np.asarray(windows, float).reshape(-1, 15)
    path = out / (meta["recording"] + ".npz")
    np.savez_compressed(path, **arrays, recording=meta["recording"])
    return f"{path.stem}: {len(rows)} scenes, {arrays['valid'][:, :, 3].sum()} tracks at 2 s"


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("recordings", type=Path, nargs="+")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=1)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    return run_recordings(prepare, [(p, args.out) for p in args.recordings], args.jobs)


if __name__ == "__main__":
    raise SystemExit(main())
