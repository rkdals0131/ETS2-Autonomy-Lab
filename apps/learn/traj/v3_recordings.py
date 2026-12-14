"""Join C7 to the existing TrafficNet evaluation population by receipt time and agent slot."""
import argparse
from collections import deque
import json
from pathlib import Path

import numpy as np

from bev import run_recordings
from . import scene, v3_obs

REGRESSION = "20261213-014145-c8320b7b"
ROOT = Path("runs/interaction-v1")
OUT = Path("runs/v3-p0")


def split(name):
    if name == REGRESSION:
        return "regression"
    if name.startswith(("20261208-", "20261209-")):
        return "train"
    if name.startswith("20261210-023651-"):
        return "val"
    if name.startswith(("20261207-145353-", "20261207-161436-", "20261207-213520-",
                        "20261210-235039-", "20261211-")):
        return "dev"
    raise ValueError(name)


def convert(folder, linked, out):
    meta = scene.read_meta(folder)
    if meta.get("converter_version", 0) < 7:
        raise ValueError(f"Requires C7 or newer: {folder}")
    name = meta["recording"]
    path = out/split(name)
    path.mkdir(parents=True, exist_ok=True)
    with np.load(linked/(name+".npz")) as source:
        arrival = source["arrival"]
        pose = source["a_pose"][:, 1:]
        valid = source["valid"][:, 1:]
        truth = source["truth"][:, 1:]
        follower = source["follower"][:, 1:, 6]
    lookup = {t:i for i, t in enumerate(arrival)}
    n = len(arrival)
    shapes = dict(v3_obs.P0_SHAPES, condition=(16, 4), truth=(31, 16, 3), valid=(31, 16), behind=(31,))
    arrays = {k: np.zeros((n, *shape), np.float32) for k, shape in shapes.items()}
    arrays["behind"][:] = follower
    arrays["valid"][:, :, :8] = valid
    arrays["truth"][:, :, :8] = truth
    previous = deque(maxlen=4)
    with (folder/"samples.jsonl").open(encoding="utf8") as f:
        for line in f:
            s = json.loads(line)
            idx = lookup.pop(s["log_time"], None)
            if idx is not None:
                obs, ids = v3_obs.observe(s, previous, road_input=False)
                for key, value in obs.items():
                    arrays[key][idx] = value
                # Only the decoder sees the observed future of the tractor.
                future = np.asarray(s["future"])
                arrays["condition"][idx] = np.stack([np.interp(v3_obs.TIMES, future[:, 0], col)
                                                      for col in future[:, 1:5].T], -1)
                for j, key in enumerate(ids[:31]):
                    if not obs["agent_attr"][j, 2:4].any():
                        continue
                    for dt, x, y, _, v in s["objects_future"].get(key, ()):
                        step = round(2*dt)-1
                        if 8 <= step < 16 and v is not None:
                            arrays["truth"][idx, j, step] = x, y, v
                            arrays["valid"][idx, j, step] = 1.
            previous.append(s)
    if lookup or not np.allclose(arrays["poses"][:, 5:36], pose, atol=1e-4):
        raise ValueError(f"TrafficNet sample alignment failed for {name}")
    if not all(np.isfinite(v).all() for v in arrays.values()):
        raise ValueError(f"Nonfinite C7 values for {name}")
    np.savez(path/(name+".npz"), **arrays, arrival=arrival)
    return f"{name} {n} scenes, {valid[..., 7].sum()} targets at 4 s"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--regression", action="store_true")
    parser.add_argument("--root", type=Path, default=ROOT)
    parser.add_argument("--out", type=Path, default=OUT)
    parser.add_argument("--jobs", type=int, default=3)
    args = parser.parse_args()
    drives = ([Path("runs/regression")/REGRESSION] if args.regression else
              sorted(p for p in (args.root/"game").glob("202612*-*") if "20261207" <= p.name[:8] <= "20261211"))
    jobs = [(d, args.root/"paired-input", args.out) for d in drives if
            args.regression == (split(d.name) == "regression")]
    raise SystemExit(run_recordings(convert, jobs, args.jobs))
