"""Score the same action lattice with online information, recorded and reactive traffic."""
from __future__ import annotations

import argparse
import json
import multiprocessing
from pathlib import Path

import numpy as np
import torch

from . import actions as A, counterfactual


def label(task):
    path, weights, out, relative = task
    torch.set_num_threads(1)
    model = counterfactual.load(weights)
    frames, obs, live, replay, reaction = [], [], [], [], []
    with path.open(encoding="utf8") as stream:
        for line in stream:
            raw = json.loads(line)
            options = A.observe(raw, relative=relative)
            if options is None or not raw.get("future"):
                continue
            paths, times, arrays = options.paths, options.times, options.arrays
            past, changed, lost, brake = counterfactual.traffic(raw, paths, A.GRID, arrays, model)
            logged = A.outcomes(paths, times, arrays, past)
            reactive = A.outcomes(paths, times, arrays, changed, lost, brake)
            stop = raw.get("stop") or {}
            frames.append([raw["t"], len(paths), raw["ego"]["v"], times[-1], stop.get("reason", 0)])
            obs.append(options.obs)
            live.append(options.live)
            replay.append(logged)
            reaction.append(reactive)
    name = path.parent.name
    np.savez(out / (name + ".npz"), frames=np.array(frames), obs=np.concatenate(obs), relative=relative,
             live=np.concatenate(live).astype(np.float32), replay=np.concatenate(replay).astype(np.float32),
             reaction=np.concatenate(reaction).astype(np.float32))
    return name, len(frames), sum(map(len, obs))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("files", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--response", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=1)
    parser.add_argument("--relative", action="store_true", help="use actor-relative motion for the effects model")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    jobs = [(path, args.response, args.out, args.relative) for path in args.files]
    with multiprocessing.Pool(args.jobs) as pool:
        for name, count, actions in pool.imap_unordered(label, jobs):
            print(name, count, actions, flush=True)
