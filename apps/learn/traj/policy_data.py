"""C7 scene packing, aligned 8 s actor targets and held-out entry calibration."""
import argparse
from collections import deque
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import numpy as np

from . import observation


def example(scene, history):
    obs, ids = observation.observe(scene, history)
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


# Approved by the recording parity screen. Unknown drives need a new screen.
RECORDINGS = Path(__file__).resolve().parents[3]/"bridge"/"recordings"
APPROVED = {
    "20261201-010731-6e11b4e7",
    "20261201-023026-702b3e07",
    "20261201-110804-0631f3b5",
    "20261201-210613-c745c98a",
    "20261201-234054-3723b586",
    "20261207-021022-6a40681f",
    "20261207-025741-3ede7dc0",
    "20261207-145158-d3706e69",
    "20261207-145353-a583db94",
    "20261207-161436-4174c783",
    "20261208-130432-065552ed",
    "20261208-132816-b7063dfc",
    "20261208-153754-6833c65e",
    "20261209-175915-3af5eed2",
    "20261209-182849-70b92e3c",
    "20261209-233258-06530093",
    "20261209-235433-aeb393ad",
    "20261210-023651-7050b5aa",
    "20261210-235039-68a003b6",
    "20261211-010236-4a1fdefe",
    "20261217-021436-d4019244",
    "20261217-023144-f3305dad",
    "20261217-033429-7f617e6d",
}


def recordings(entries):
    """Reject the entire manifest before any bag is opened or a worker is started."""
    selected = set()
    for entry in entries:
        path = Path(entry)
        if path.name not in APPROVED or ".." in path.parts:
            raise ValueError("Recording not approved for PolicyModel")
        canonical = RECORDINGS/path.name
        if path.absolute() != canonical or canonical.resolve() != canonical:
            raise ValueError("Recording outside the approved root")
        selected.add(canonical)
    return split(selected)


def examples(converter, stride):
    previous = deque(maxlen=4)
    for tick, scene in converter.samples(stride=stride, history_steps=4):
        if tick % stride == 0:
            yield tick, example(scene, previous)
        previous.append(scene)


def convert(job):
    from bev.bag_scene import Bag, Converter, Yards
    recording, out, stride = job
    converter = Converter(Bag(recording), Yards(), object_horizon=8.)
    rows = [item for _, item in examples(converter, stride) if item["valid"].any()]
    if not rows:
        return recording.name, 0, 0, 0
    out.mkdir(exist_ok=True, parents=True)
    np.savez_compressed(out/recording.name, **{k: np.stack([x[k] for x in rows]) for k in rows[0]})
    return (recording.name, len(rows), sum(bool(x["map"][..., 4].any()) for x in rows),
            sum(bool(x["signal_type"].any()) for x in rows))


def split(paths):
    # A partial re-export must never move a held-out recording into training.
    names = sorted(APPROVED)
    paths = {p.name: p for p in paths}
    return {role: [paths[name] for name in group if name in paths]
            for role, group in (("train", names[:-8]), ("cal", names[-8:-5]), ("holdout", names[-5:]))}


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("manifest", type=Path, help="승인된 실주행 폴더 경로의 JSON 목록")
    parser.add_argument("out", type=Path)
    parser.add_argument("--stride", type=int, default=1)
    parser.add_argument("--jobs", type=int, default=2)
    args = parser.parse_args()
    splits = recordings(json.loads(args.manifest.read_text(encoding="utf8")))
    args.out.mkdir(parents=True, exist_ok=False)
    jobs = [(p, args.out/role, args.stride) for role, paths in splits.items() for p in paths]
    with ProcessPoolExecutor(args.jobs) as pool:
        for result in pool.map(convert, jobs):
            print(*result, flush=True)
