"""Offline search in recorded city traffic. Future poses are available to the evaluator only."""
import argparse
import gzip
import json
from collections import deque
from pathlib import Path

import numpy as np
import torch

from . import counterfactual, scene as S, scorer
from .integrated import COSTS, Decoder, GRID, KNOTS


def windows(path, stride, past=None):
    history = deque()
    next_time = 0.
    with gzip.open(path, "rt", encoding="utf8") as stream:
        for line in stream:
            entry = json.loads(line)
            scene = entry["scene"]
            history.append(entry)
            while history and scene["t"]-history[0]["scene"]["t"] >= GRID.horizon-1e-6:
                start = history.popleft()
                t = start["scene"]["t"]
                if past is not None:
                    past.append(start["scene"])
                if t < next_time-1e-6 or len(start["scene"]["route"]) < 2:
                    continue
                samples = {round((x["scene"]["t"]-t), 4): x["scene"] for x in history}
                if all(step in samples for step in GRID.times):
                    next_time = t+stride
                    yield S.finite_scene(start["scene"]), start["answer"], [samples[step] for step in GRID.times]


def future(scene, later):
    x, y, yaw = scene["pose"]
    c, s = np.cos(yaw), np.sin(yaw)
    tracks, sizes, ego = {}, {}, []
    for dt, frame in zip(GRID.times, later):
        px, py, h = frame["pose"]
        dx, dy = px-x, py-y
        ux, uy = c*dx+s*dy, c*dy-s*dx
        ego.append([dt, ux, uy, h-yaw, frame["ego"]["v"]])
        ch, sh = np.cos(h-yaw), np.sin(h-yaw)
        for ox, oy, heading, speed, length, width, _, kind, key, *_ in frame["objects"]:
            key = str(int(key))
            sizes[key] = [length, width, kind]
            tracks.setdefault(key, []).append([dt, ux+ch*ox-sh*oy, uy+sh*ox+ch*oy, heading+h-yaw, speed])
    return dict(scene, future=ego, objects_future=tracks, objects_future_info=sizes)


def search(scene, answer, cfg, rng, count):
    traj = np.array(answer["traj"])
    xy = np.column_stack([np.interp(np.arange(1, KNOTS+1), traj[:, 0], axis) for axis in traj[:, 1:3].T])
    lateral = S.route_project(xy, scene["route"])[1]
    commands = answer["controls"]
    acc = np.asarray(commands["accel"])[::round(1/commands["dt"])][:KNOTS]
    center = np.column_stack((lateral, acc))
    noise = rng.normal(size=(count, 2, 2))
    t = np.linspace(0., 1., KNOTS)[None, :, None]
    perturb = (1-t)*noise[:, :1] + t*noise[:, 1:]
    perturb *= [S.ROUTE_LAT_M/2, cfg.sigma_jerk]
    perturb[..., 0] *= np.linspace(1/KNOTS, 1., KNOTS)
    actions = center + perturb
    actions[0] = center
    actions[1] = 0.
    actions[..., 1] = np.clip(actions[..., 1], cfg.accel_min, cfg.accel_max)
    return actions


def assess(sample, arrays, paths, follower):
    _, world, lost, brake = counterfactual.traffic(sample, paths, GRID, arrays, follower)
    terms, facts = scorer.costs(paths, np.zeros(len(paths)), GRID.times, arrays, world=world)
    return np.column_stack((facts["progress_m"], *(terms[k] for k in COSTS), lost, brake))


def collect(path, args):
    torch.set_num_threads(1)
    rng = np.random.default_rng(args.seed)
    follower = counterfactual.load(args.follower)
    decoder = Decoder()
    rows = []
    for scene, answer, later in windows(path / "policy_scenes.jsonl.gz", args.stride):
        obs = scorer.scoring_inputs(scene, GRID)
        controls = search(scene, answer, decoder.cfg, rng, args.candidates)
        paths = decoder.rollout(scene, decoder(scene, controls))[:, 4::5]
        targets = assess(future(scene, later), obs, paths, follower)
        rows.append(dict(**{k: obs[k] for k in S.INPUT_NAMES}, action=controls,
                         paths=paths, outcome=targets, time=scene["t"]))
    if rows:
        np.savez_compressed(args.out / (path.name+".npz"),
                            **{k: np.asarray([r[k] for r in rows], np.float32) for k in rows[0]})
    return path.name, len(rows)


def main():
    from concurrent.futures import ProcessPoolExecutor
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", type=Path, nargs="+")
    ap.add_argument("--follower", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--candidates", type=int, default=24)
    ap.add_argument("--stride", type=float, default=1.)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()
    args.out.mkdir(parents=True)
    with ProcessPoolExecutor(args.jobs) as pool:
        for name, count in pool.map(collect, args.runs, [args]*len(args.runs)):
            print(name, count, flush=True)


if __name__ == "__main__":
    main()
