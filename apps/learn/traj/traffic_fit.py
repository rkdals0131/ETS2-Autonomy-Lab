"""Conditional follower replay. Supply the recorded truck speed, predict its follower.

The same tracked car must have the truck or one of its trailers as its lead
throughout the two seconds. Future samples are for this offline fit only.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import torch

from . import counterfactual, response


def following(scene, state):
    followers, length, gap, lead, behind = state
    limit = scene["ego"]["speed_limit"] or 0.
    return {int(followers[i, 8]): (gap[i], lead[i], followers[i, 3], followers[i, 7], limit,
                                  followers[i, 6], response.past_acceleration(scene, followers[i]), length[i])
            for i in np.flatnonzero(behind & (gap >= 0))}


def matched(by_time):
    for t, current in by_time.items():
        for key, (gap, speed, v, kind, limit, accel, past, length) in current.items():
            if limit <= 0:
                continue
            later = [by_time.get(t + step, {}).get(key) for step in range(1, 5)]
            if all(later):
                replay_row = [kind, limit, gap, v, speed, *(r[1] for r in later), *(r[2] for r in later)]
                features = [v, accel if np.isfinite(accel) else past, past, length, gap, speed]
                yield t, key, replay_row, features


def windows(path):
    by_time = {}
    with path.open(encoding="utf8") as stream:
        for line in stream:
            scene = json.loads(line)
            state = response.observations(scene)
            if state is not None:
                by_time[response.sample_tick(scene)] = following(scene, state)
    samples, current_inputs = [], []
    for _, _, row, features in matched(by_time):
        samples.append(row)
        current_inputs.append(features)
    return np.asarray(samples).reshape(-1, 13), np.asarray(current_inputs).reshape(-1, 6)


def replay(data, factor, desired=(115., 75.)):
    """Traffic::step, on a straight road. 20 ms steps, observed leader at 2 Hz.

    The two speeds are the population means of the randomized car and truck
    desired speeds at an 80 km/h truck limit. Individual intentions are unknown.
    """
    return follow(data[:, 0:1], data[:, 1:2], data[:, 2:3], data[:, 3:4],
                  data[:, None, 4:9], factor, desired)[0]


def follow(kind, limit, gap, v, leader_speed, factor=1., desired=(115., 75.)):
    """Broadcast the same initial conditions over leader plans or headway factors."""
    truck = kind == 1
    v0 = limit * np.where(truck, desired[1], desired[0]) / 80.
    headway = np.where(truck, 2.1, 1.3) * np.atleast_1d(factor)
    s0 = np.where(truck, 3., 2.)
    a, b = np.where(truck, .6, 1.5), np.where(truck, 1.5, 2.)
    closing = 2 * np.sqrt(a * b)
    minimum = gap
    speeds = []
    for i in range(4):
        start = leader_speed[..., i]
        dv = (leader_speed[..., i+1] - start) / 25
        for j in range(25):
            leader = start + j * dv
            target = s0 + np.maximum(0., v * headway + v * (v - leader) / closing)
            accel = a * (1. - (v / v0)**4 - (target / np.maximum(.1, gap))**2)
            v = np.maximum(0., v + .02 * np.maximum(-9., accel))
            gap = gap + .02 * (leader + dv - v)
            minimum = np.minimum(minimum, gap)
        speeds.append(v)
    return np.stack(speeds, axis=-1), minimum


def merge_approaches(scene):
    """Potential same-direction merges before reading how the actors reacted.

    Project cars onto their own lanes at constant speed. The 3 s horizon,
    headway and 30 degree alignment come from CityTraffic's swept-box model.
    This screen uses lane centres and actual widths instead of its padded
    rectangles. It can include unused branches at a fork.
    """
    from . import scorer
    from .scene import route_project

    ego = scene["ego"]
    v = ego["v"] or 0.
    if v <= 0 or len(scene["route"]) < 2 or (ego.get("lane_change") or {}).get("state", "none") != "none":
        return
    route = np.asarray(scene["route"], float)
    front, width = ego["size"]["front_m"], ego["size"]["width_m"]
    horizon = 3.
    ahead = [obj for obj in scene["objects"] if obj[7] in (0, 1) and obj[3] > 0
             and 0 < obj[0] < v*horizon + front + obj[4] and abs(obj[2]) < np.pi/2]
    if not ahead:
        return
    obs = np.asarray(ahead, float)
    s0 = route_project([[0., 0.]], route)[0][0]
    length = np.linalg.norm(np.diff(route, axis=0), axis=1).sum()
    start, lateral, heading = route_project(obs[:, :2], route)
    headway = (start - s0 - front - .5*obs[:, 4]) / v
    aligned = np.cos(np.pi/6)
    candidates = ((headway > 0) & (headway < horizon) & (start <= length)
                  & (np.abs(lateral) > .5*(width + obs[:, 5])) & (np.cos(heading-obs[:, 2]) > aligned))
    if not candidates.any():
        return
    chunks = [np.asarray(lane["pts"], float) for lane in scene["lanes"] if len(lane["pts"]) > 1]
    if not chunks:
        return
    segments = scorer._segments(chunks)
    successors = scorer.lane_successors(chunks)
    times = np.arange(1, int(horizon*10)+1)/10.
    for i in np.flatnonzero(candidates):
        o = obs[i]
        match = scorer._match(segments, *o[:3])
        if match is None:
            continue
        span = o[3]*times
        for path in scorer._branches(chunks, successors, match, span[-1]):
            p, h = scorer._along(path, span)
            p += match[3]*np.stack([-np.sin(h), np.cos(h)], axis=-1)
            s, offset, theta = route_project(p, route)
            delay = (s - s0 - front - o[4]*.5)/v - times
            overlap = ((span <= np.linalg.norm(np.diff(path, axis=0), axis=1).sum()) & (s < length)
                       & (np.cos(theta-h) > aligned) & (abs(offset) < .5*(width+o[5]))
                       & (delay > 0) & (delay < horizon))
            if overlap.any():
                j = overlap.argmax()
                yield ahead[i], times[j], delay[j]
                break


def merge_responses(path):
    """First forecast per actor, including actors which later give way."""
    seen = set()
    with path.open(encoding="utf8") as stream:
        for line in stream:
            scene = json.loads(line)
            for actor, eta, headway in merge_approaches(scene):
                track = int(actor[8])
                if track in seen:
                    continue
                seen.add(track)
                row = dict(run=path.parent.name, id=track, t=scene["t"], pose=scene["pose"],
                           v=scene["ego"]["v"], obj=actor[:6], kind=actor[7],
                           entry_s=eta, lead_s=headway, dv=None, amin=None)
                seq = np.asarray(scene["objects_future"].get(str(track), [])[:4], float)
                if len(seq) == 4 and np.allclose(seq[:, 0], [.5, 1., 1.5, 2.]):
                    row.update(dv=seq[-1, 4]-actor[3], amin=np.diff(np.r_[actor[3], seq[:, 4]]).min()/.5)
                yield row


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--train", nargs="+", type=Path, required=True)
    ap.add_argument("--val", nargs="+", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--response", type=Path, help="evaluate a trained follower using only the initial observation")
    ap.add_argument("--merges", action="store_true", help="export candidate merge states and measured responses instead of fitting followers")
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    if args.merges:
        with (args.out / "merges.jsonl").open("w", encoding="utf8") as dest:
            for path in args.train + args.val:
                rows = list(merge_responses(path))
                dest.writelines(json.dumps(row)+"\n" for row in rows)
                print(path.parent.name, len(rows), "merge forecasts", flush=True)
        return
    torch.set_num_threads(1)
    model = counterfactual.load(args.response) if args.response else None
    samples = {}
    for p in args.train + args.val:
        data, current = windows(p)
        samples[p] = data
        np.save(args.out / (p.parent.name + ".npy"), samples[p])
        print(p.parent.name, len(samples[p]), "windows", flush=True)
        if p in args.val and len(data) and model is not None:
            x = response.features(*current.T)
            with torch.inference_mode():
                accel = model(torch.tensor(x, dtype=torch.float32)).numpy()
            for name, a in (("current acceleration", current[:, 1:2]), ("learned", accel)):
                predicted = np.maximum(0., current[:, :1] + a * np.array([.5, 2.]))
                err = predicted - data[:, [9, 12]]
                print(name, "v MAE", abs(err).mean(0).round(3).tolist(),
                      "v bias (2 s)", round(err[:, 1].mean(), 3), flush=True)
    train = np.concatenate([samples[p] for p in args.train])
    factors = np.arange(201) / 100.
    # Fit by trajectory velocity error at all four lead times. Show the
    # sensitivity to the unobserved desired speed over the simulator's range.
    for desired in ((115., 75.), (90., 65.), (150., 89.)):
        err = replay(train, factors, desired) - train[:, None, 9:]
        factor = factors[np.mean(err**2, axis=(0, 2)).argmin()]
        print("desired", desired, "headway multiplier", factor, flush=True)
        for p in args.val:
            data = samples[p]
            if not len(data):
                continue
            pred = replay(data, [1., factor], desired)
            err = pred - data[:, None, 9:]
            print(p.parent.name, "v MAE (0.5, 2 s)", abs(err).mean(0)[:, ::3].round(3).tolist(),
                  "v bias (2 s)", err[:, :, -1].mean(0).round(3).tolist(),
                  "constant speed MAE", abs(data[:, 3:4] - data[:, 9:]).mean(0)[::3].round(3).tolist(), flush=True)


if __name__ == "__main__":
    main()
