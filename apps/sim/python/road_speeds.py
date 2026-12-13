"""Compare ETS2 and simulated traffic on the same road segments, by C1 road class.

Input: C1 graph, C7 samples.jsonl and one or more CitySim episode.jsonl[.gz].
Aggregate observations per track on a road before aggregating tracks. This
keeps long stops and the different recording frequencies from dominating.
"""
from __future__ import annotations

import argparse
from collections import defaultdict
import gzip
import json
import math
from pathlib import Path

import numpy as np

CELL = 20.  # Spatial lookup only. Include every cell touched by the lane.
RADIUS = 130.  # bev.bag_scene.OBJECT_RADIUS_M


def grid(graph):
    segments = defaultdict(list)
    for lane in graph["lanes"]:
        if lane["kind"] != "road" or not lane["route_item"]:
            continue
        half = lane["width_m"] / 2
        xy = np.array(lane["points"])[:, :2]
        for a, b in zip(xy, xy[1:]):
            dx, dy = b-a
            if not (dx or dy):
                continue
            low = np.floor((np.minimum(a, b) - half) / CELL).astype(int)
            high = np.floor((np.maximum(a, b) + half) / CELL).astype(int)
            for i in range(low[0], high[0] + 1):
                for j in range(low[1], high[1] + 1):
                    segments[i, j].append((*a, dx, dy, half, lane["item"], lane["class"]))
    return segments


def vehicles(path, recorded):
    with (gzip.open if path.suffix == ".gz" else open)(path, "rt", encoding="utf8") as f:
        for line in f:
            r = json.loads(line)
            if recorded:
                x, y, h = r["pose"]
                c, s = math.cos(h), math.sin(h)
                for u, v, yaw, speed, _, _, _, kind, track, *_ in r["objects"]:
                    if kind in (0, 1):
                        yield x+u*c-v*s, y+u*s+v*c, h+yaw, speed, track
            else:
                x, y = r["ego"][:2]
                for track, a, b, yaw, _, _, speed, *_ in r["ai"]:
                    if math.hypot(a-x, b-y) <= RADIUS:
                        yield a, b, yaw, speed, track


def match(segments, stream):
    cells = defaultdict(list)
    for x, y, h, speed, track in stream:
        key = math.floor(x/CELL), math.floor(y/CELL)
        if key in segments:
            cells[key].append((x, y, h, speed, track))

    samples = defaultdict(list)
    for key, rows in cells.items():
        lanes = segments[key]
        a, b, dx, dy, half = np.array([r[:5] for r in lanes]).T
        norm = dx*dx + dy*dy
        for start in range(0, len(rows), 512):
            chunk = rows[start:start+512]
            x, y, h = np.array([r[:3] for r in chunk]).T[..., None]
            t = np.clip(((x-a)*dx + (y-b)*dy)/norm, 0., 1.)
            distance2 = ((x-a)-t*dx)**2 + ((y-b)-t*dy)**2
            # Prefer a lane along the vehicle's direction (within 45 degrees).
            distance2[np.cos(h)*dx + np.sin(h)*dy < np.sqrt(.5*norm)] = np.inf
            nearest = distance2.argmin(1)
            for i in np.flatnonzero(distance2[np.arange(len(chunk)), nearest] <= half[nearest]**2):
                road, kind = lanes[nearest[i]][-2:]
                speed, track = chunk[i][-2:]
                samples[kind, road, track].append(speed * 3.6)
    tracks = defaultdict(list)
    for (kind, road, _), speeds in samples.items():
        tracks[kind, road].append(np.median(speeds))
    return {key: np.median(values) for key, values in tracks.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("graph", type=Path)
    parser.add_argument("recorded", type=Path)
    parser.add_argument("episodes", type=Path, nargs="+")
    args = parser.parse_args()
    segments = grid(json.loads(args.graph.read_text("utf8")))
    paths = [args.recorded, *args.episodes]
    data = [match(segments, vehicles(path, i == 0)) for i, path in enumerate(paths)]
    common = set.intersection(*(set(d) for d in data))
    print("road class, common links, mean speed km/h, MAE vs recording km/h, source")
    for kind in sorted({k for k, _ in common}):
        keys = sorted(key for key in common if key[0] == kind)
        baseline = np.array([data[0][key] for key in keys])
        for path, speeds in zip(paths, data):
            v = np.array([speeds[key] for key in keys])
            print(kind, len(v), round(v.mean(), 2), round(abs(v-baseline).mean(), 2), path)


if __name__ == "__main__":
    main()
