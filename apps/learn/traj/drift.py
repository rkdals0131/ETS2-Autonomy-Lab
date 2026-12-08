"""Does a trajectory model steer back to the route line from beside it? (README "되돌아오기 점검")

    .venv-cuda/Scripts/python -m traj.drift --model runs/traj/s91/entries/single-100k/model.pt \
        --src ../sim/out/s91-train --groups-of runs/traj/s91/split.json:test --n 1500 --out <report.json>

Teacher scenes (samples.jsonl) as they are and with the ego moved sideways by each --shifts (m, left +)
and turned by each --turns (rad, left +), or with the ego's yaw rate raised by each --rates (rad/s,
the wheel angle to match, the scene unmoved): every point of the scene (route, lanes, objects and their
past, conflicts, goal) goes into the moved ego's frame; the ego's own state stays. For each the
model's most likely trajectory is projected on the route line (scene.route_project): its signed
offset at 2, 4 and 8 s against the start offset. A model that returns to the route halves the offset
in a few seconds; the teacher's own futures from such states are not in the samples (they never
left the lane centre), so the unmoved rows show the label's offset for comparison.
"""
import argparse
import json
import math
import pathlib
import sys

import numpy as np
import torch

from . import scene as S
from . import train as T

PROBE_S = (2.0, 4.0, 8.0)


def spin(d, rate, wheelbase=4.5):
    """The scene d with the ego's yaw rate raised by rate (rad/s) and its wheel angle to match."""
    ego = dict(d.get("ego") or {})
    v = max(1.0, S._num(ego.get("v")))
    ego["yaw_rate"] = S._num(ego.get("yaw_rate")) + rate
    ego["steer"] = S._num(ego.get("steer")) + math.atan(wheelbase * rate / v)
    out = dict(d, ego=ego)
    out.pop("future", None)
    return out


def move(d, dy, dyaw):
    """The scene d seen from the ego moved by dy to its left and turned by dyaw."""
    c, s = math.cos(dyaw), math.sin(dyaw)

    def pt(x, y):
        y = y - dy
        return [x * c + y * s, -x * s + y * c]

    out = dict(d)
    out["route"] = [pt(*p[:2]) for p in d.get("route") or []]
    out["lanes"] = [dict(l, pts=[pt(*p[:2]) for p in l.get("pts") or []]) for l in d.get("lanes") or []]
    out["objects"] = [pt(*o[:2]) + [S.wrap(o[2] - dyaw).item()] + list(o[3:]) for o in d.get("objects") or []]
    out["objects_past"] = {k: [[r[0]] + pt(*r[1:3]) + [S.wrap(r[3] - dyaw).item()] + list(r[4:]) for r in rows]
                           for k, rows in (d.get("objects_past") or {}).items()}
    out["junctions"] = [dict(j, conflicts=[[k[0]] + pt(*k[1:3]) + list(k[3:]) for k in j.get("conflicts") or []])
                        for j in d.get("junctions") or []]
    if isinstance(d.get("goal"), dict):
        g = d["goal"]
        out["goal"] = dict(g, **dict(zip(("x", "y"), pt(g.get("x", 0.0), g.get("y", 0.0)))))
    out.pop("future", None)
    return out


def read_scenes(src, groups, n, seed):
    """Up to n samples (seeded pick) from the samples.jsonl under src whose meta group is in groups."""
    files = []
    for path in S.discover([src]):
        meta = S.read_meta(path.parent)
        if groups is None or S.group_key(path.parent, meta)[0] in groups:
            files.append(path)
    rows = []
    for path in files:
        with open(path, encoding="utf-8") as f:
            rows += [line for line in f if line.strip()]
    rng = np.random.default_rng(seed)
    pick = rng.choice(len(rows), size=min(n, len(rows)), replace=False)
    return [json.loads(rows[i]) for i in sorted(pick)], len(files)


def offsets(points, route):
    """Signed offsets of points [M, 2] from the route line (left +)."""
    _, lat, _ = S.route_project(points, route)
    return lat


def run(model, scenes, shifts, turns, device, rates=()):
    net, data = T.load_model(model)
    net.to(device)
    grid = S.Grid(**data["grid"])
    idx = [int(round(t / grid.step)) - 1 for t in PROBE_S]
    cases = [(0.0, 0.0, 0.0)] + [(dy, 0.0, 0.0) for dy in shifts] + [(0.0, a, 0.0) for a in turns] + [(0.0, 0.0, r) for r in rates]
    out = {}
    for dy, dyaw, rate in cases:
        arrays, start, label = [], [], []
        for d in scenes:
            m = spin(d, rate) if rate else move(d, dy, dyaw)
            route = np.asarray(m["route"], dtype=np.float64).reshape(-1, 2)
            if len(route) < 2:
                continue
            a = S.tensorize(m, grid)
            arrays.append(a)
            start.append(offsets(np.zeros((1, 2)), route)[0])
            if dy == 0 and dyaw == 0 and rate == 0:
                fut, mask = S.resample_future(d.get("future") or [], S._num((d.get("ego") or {}).get("v")), grid.times)
                label.append(offsets(fut[idx, :2], route) if mask[idx].all() else np.full(len(idx), np.nan))
            arrays[-1]["_route"] = route
        preds = []
        with torch.no_grad():
            for i in range(0, len(arrays), 512):
                chunk = arrays[i:i + 512]
                inputs = [torch.from_numpy(np.stack([c[k] for c in chunk]).astype(np.float32)).to(device) for k in S.INPUT_NAMES]
                traj, logits = net(*inputs)
                best = logits.argmax(1)
                preds.append(traj[torch.arange(len(chunk)), best].cpu().numpy())
        pred = np.concatenate(preds)
        lat = np.stack([offsets(pred[j, idx, :2], arrays[j]["_route"]) for j in range(len(arrays))])
        start = np.asarray(start)
        key = (f"shift {dy:+.1f} m" if dy else f"turn {dyaw:+.2f} rad" if dyaw else f"yaw rate {rate:+.2f} rad/s" if rate
               else "as recorded")
        row = {"n": len(arrays), "start_offset_mean": float(start.mean())}
        for k, t in enumerate(PROBE_S):
            row[f"offset_{t:g}s_mean"] = float(lat[:, k].mean())
            row[f"offset_{t:g}s_abs_median"] = float(np.median(np.abs(lat[:, k])))
            if dy:
                row[f"kept_{t:g}s"] = float(np.median(lat[:, k] / start))        # 1: parallel, 0: back on the route
        if label:
            lab = np.stack(label)
            for k, t in enumerate(PROBE_S):
                row[f"label_{t:g}s_abs_median"] = float(np.nanmedian(np.abs(lab[:, k])))
        out[key] = row
    return out


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--model", required=True, action="append", help="model.pt (several: one report each)")
    p.add_argument("--src", required=True)
    p.add_argument("--groups-of", default=None, help="<split.json>:<part>: only the episodes of those groups")
    p.add_argument("--n", type=int, default=1500)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--shifts", default="-2,-1,-0.5,0.5,1,2")
    p.add_argument("--turns", default="-0.1,0.1")
    p.add_argument("--rates", default="-0.05,0.05", help="yaw rate added to the ego's state (rad/s), the scene unmoved")
    p.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    p.add_argument("--out", default=None)
    args = p.parse_args(argv)
    groups = None
    if args.groups_of:
        path, _, part = args.groups_of.rpartition(":")
        groups = set(json.loads(pathlib.Path(path).read_text(encoding="utf-8"))["groups"][part])
    scenes, files = read_scenes(args.src, groups, args.n, args.seed)
    print(f"{len(scenes)} scenes from {files} episodes", file=sys.stderr)
    shifts = [float(x) for x in args.shifts.split(",") if x]
    turns = [float(x) for x in args.turns.split(",") if x]
    report = {}
    for model in args.model:
        report[model] = run(model, scenes, shifts, turns, args.device, [float(x) for x in args.rates.split(",") if x])
        print(model)
        for key, row in report[model].items():
            cells = " ".join(f"{k} {v:+.2f}" for k, v in row.items() if k != "n")
            print(f"  {key:>14}: {cells}")
    if args.out:
        T.write_json(args.out, report)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
