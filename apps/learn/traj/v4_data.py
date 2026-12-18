"""C7 scene packing, aligned 8 s actor targets and held-out entry calibration."""
import argparse
from collections import deque
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import numpy as np

from . import v3_obs


def example(scene, history):
    obs, ids = v3_obs.observe(scene, history)
    truth = np.zeros((32, 16, 2), np.float32)
    valid = np.zeros((32, 16), bool)
    for i, key in enumerate(ids):
        for dt, x, y, *_ in scene["objects_future"].get(key, ()):
            j = round(2*dt)-1
            if 0 <= j < 16 and x is not None and y is not None:
                truth[i, j] = x, y
                valid[i, j] = True
    condition = np.asarray(scene["future"], np.float32)[4::5, 1:5]
    return dict(**obs, truth=truth, valid=valid, condition=condition)


def convert(job):
    from bev.bag_scene import Bag, Converter, Yards
    recording, out, stride = job
    lines = []
    Converter(Bag(recording), Yards(), object_horizon=8.).run(lines, stride=stride)
    previous = deque(maxlen=4)
    rows = []
    for line in lines:
        scene = json.loads(line)
        item = example(scene, previous)
        previous.append(scene)
        if item["valid"].any():
            rows.append(item)
    if not rows:
        return recording.name, 0, 0, 0
    out.mkdir(exist_ok=True, parents=True)
    np.savez_compressed(out/recording.name, **{k: np.stack([x[k] for x in rows]) for k in rows[0]})
    return (recording.name, len(rows), sum(bool(x["map"][..., 4].any()) for x in rows),
            sum(bool(x["signal_type"].any()) for x in rows))


def split(paths):
    ordered = sorted(paths, key=lambda p: p.name)
    cut = len(ordered)*4//5
    return ordered[:cut], ordered[cut:]


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("manifest", type=Path, help="승인된 실주행 폴더 경로의 JSON 목록")
    parser.add_argument("out", type=Path)
    parser.add_argument("--stride", type=int, default=1)
    parser.add_argument("--jobs", type=int, default=2)
    args = parser.parse_args()
    train, holdout = split(set(map(Path, json.loads(args.manifest.read_text(encoding="utf8")))))
    jobs = [(p, args.out/role, args.stride) for role, paths in (("train", train), ("holdout", holdout)) for p in paths]
    with ProcessPoolExecutor(args.jobs) as pool:
        for result in pool.map(convert, jobs):
            print(*result, flush=True)
