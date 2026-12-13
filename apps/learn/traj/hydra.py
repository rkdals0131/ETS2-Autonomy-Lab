"""Distill separate ETS2 trajectory scores from recorded traffic on CPU."""
import argparse
import json
from pathlib import Path

import numpy as np
import torch
from torch import nn

from mppi.planner import Config
from . import interactive, scene, scorer


GRID = scene.Grid(horizon=6., past=0.)
METRICS = ("no_contact", "rule_compliant", "progress", "headway", "comfort")
VALUE_WEIGHTS = (.60, .30, .10)
CURRENT_FIELDS = ("ego", "route", "lanes", "objects", "stop", "lights")


def scores(costs, details):
    return np.column_stack((
        np.isnan(details["collide_t"]),
        (details["light_cross"] == 0) & (details["stop_cross"] == 0),
        -np.expm1(-np.maximum(details["progress_m"], 0.) / 40.),
        1. / (1. + np.sqrt(costs["headway"]) / 5.),
        1. / (1. + costs["comfort"]),
    )).astype(np.float32)


def value(subscores):
    return subscores[..., 0] * subscores[..., 1] * (subscores[..., 2:] @ np.asarray(VALUE_WEIGHTS))


def observation(raw, cfg):
    current = {key: raw[key] for key in CURRENT_FIELDS if key in raw}
    current["v"] = 2
    if len(current.get("route") or []) < 2 or (current.get("ego") or {}).get("v") is None:
        return None
    paths = interactive.candidates(current, GRID.times, cfg.accel_min, cfg.accel_max)
    if paths is None:
        return None
    now = scorer.scoring_inputs(current, GRID)
    times = GRID.times[:paths.shape[1]]
    costs, details = scorer.costs(paths, np.zeros(len(paths)), times, now)
    live = scores(costs, details)
    x, y, yaw, speed = paths.transpose(2, 0, 1)
    points = np.stack((x / scene.POS, y / scene.POS, np.sin(yaw), np.cos(yaw), speed / scene.SPEED), axis=-1)
    points = np.pad(points, ((0, 0), (0, GRID.steps - len(times)), (0, 0))).reshape(len(paths), -1)
    context = np.concatenate((now["ego"][:8], now["ego"][15:20], now["stop"],
                              now["light"][0], now["light_mask"][:1], [len(times) / GRID.steps],
                              now["obj_pts"][:8, 0, :5].ravel(), now["obj_mask"][:8, 0]))
    context = np.broadcast_to(context, (len(paths), len(context)))
    features = np.column_stack((points, live, context)).astype(np.float32)
    return paths, now, features, live


def model(width, outputs):
    return nn.Sequential(nn.Linear(width, 96), nn.SiLU(), nn.Linear(96, 64), nn.SiLU(), nn.Linear(64, outputs))


def choose(ranking, rule_compliant):
    return int(np.argmax(np.where(rule_compliant, ranking, -np.inf)))


def load_net(path):
    data = torch.load(path, map_location="cpu", weights_only=True)
    net = model(data["features"], len(METRICS))
    net.load_state_dict(data["weights"])
    return net.eval()


def load(path):
    """Load a CPU trajectory policy. Outputs [x, y, yaw, v] at 0.5 s intervals from t=0.5 s."""
    net = load_net(path)
    cfg = Config()

    @torch.inference_mode()
    def policy(current):
        obs = observation(current, cfg)
        if obs is None:
            return np.empty((0, 4), dtype=np.float64)
        paths, _, features, live = obs
        rank = value(net(torch.from_numpy(features)).sigmoid().numpy())
        return paths[choose(rank, live[:, 1] > 0)]

    return policy


def examples(path):
    cfg = Config()
    features, labels, live_scores, distances, steps = [], [], [], [], []
    total = 0
    with path.open(encoding="utf-8") as source:
        for raw in map(json.loads, source):
            total += 1
            current = scene.finite_scene({k: raw[k] for k in CURRENT_FIELDS if k in raw})
            obs = observation(current, cfg)
            tracks = raw["objects_future"]
            if obs is None or not all(tracks.values()):
                continue
            paths, now, x, live = obs
            replay = dict(objects=current.get("objects") or [], objects_future=tracks,
                          objects_future_info=raw["objects_future_info"])
            world, _ = interactive.traffic(replay, paths, GRID, now)
            times = GRID.times[:paths.shape[1]]
            costs, details = scorer.costs(paths, np.zeros(len(paths)), times, now, world=world)
            features.append(x)
            labels.append(scores(costs, details))
            live_scores.append(live)
            distances.append(details["progress_m"])
            steps.append(len(times))
    print(f"{path.parent.name}: {len(features)}/{total} scenes, {sum(map(len, features))} proposals", flush=True)
    return features, labels, live_scores, distances, steps, total


def fit(features, targets, epochs):
    x = torch.from_numpy(np.concatenate(features))
    y = torch.from_numpy(np.concatenate(targets).astype(np.float32))
    net = model(x.shape[1], y.shape[1])
    optimizer = torch.optim.AdamW(net.parameters(), lr=1e-3)
    loss_fn = nn.BCEWithLogitsLoss()
    for _ in range(epochs):
        for batch in torch.randperm(len(x)).split(256):
            loss = loss_fn(net(x[batch]), y[batch])
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
    return net.eval()


def recording(path):
    metadata = scene.read_meta(path.parent)
    if metadata["stats"]["missing_future_snapshots"] or not np.isclose(metadata["future_obj_step_s"], GRID.step):
        raise ValueError(f"Traffic recordings must cover the {GRID.step} s teacher grid: {path}")
    if metadata["future_obj_s"] < GRID.horizon:
        raise ValueError(f"Traffic recording horizon is shorter than {GRID.horizon} s: {path}")
    return metadata["recording"]


@torch.inference_mode()
def evaluate(net, scalar, val):
    features, labels, live_scores, distances, steps, total = val
    x = torch.from_numpy(np.concatenate(features))
    heads = net(x).sigmoid().numpy()
    direct = scalar(x).sigmoid().numpy().ravel() if scalar is not None else None
    indices = np.cumsum(list(map(len, features)))[:-1]
    selections = {key: [] for key in ("oracle", "current", "hydra", "hydra_ungated")}
    if direct is not None:
        selections["scalar"] = []
    feasible = 0
    scalar_scores = np.split(direct, indices) if direct is not None else [None] * len(labels)
    for truth, live, meters, pred, scalar_pred in zip(labels, live_scores, distances, np.split(heads, indices), scalar_scores):
        actual = value(truth)
        rules = live[:, 1] > 0
        feasible += int((truth[:, 0] * truth[:, 1]).any())
        picks = dict(oracle=int(actual.argmax()), current=choose(value(live), rules), hydra=choose(value(pred), rules),
                     hydra_ungated=int(value(pred).argmax()))
        if scalar_pred is not None:
            picks["scalar"] = choose(scalar_pred, rules)
        for name, i in picks.items():
            selections[name].append((actual[i], meters[i], 1. - truth[i, 0], 1. - truth[i, 1],
                                     truth[i, 3], truth[i, 4]))
    result = {"scenes": len(labels), "total": total, "feasible_scenes": feasible,
              "candidates": len(x), "full_horizon_scenes": steps.count(GRID.steps),
              "teacher_mean": dict(zip(METRICS, np.concatenate(labels).mean(axis=0).astype(float))),
              "hydra_mae": dict(zip(METRICS, np.abs(heads - np.concatenate(labels)).mean(axis=0).astype(float)))}
    result["policy"] = {}
    keys = ("value", "progress_m", "contact_rate", "rule_violation_rate", "headway", "comfort")
    for name, rows in selections.items():
        result["policy"][name] = dict(zip(keys, np.mean(rows, axis=0)))
    return result


def run(args):
    if args.train.samefile(args.val) or recording(args.train) == recording(args.val):
        raise ValueError("Use separate full recordings for training and validation")
    torch.manual_seed(args.seed)
    torch.set_num_threads(2)
    x, labels, _, _, steps, total = examples(args.train)
    val = examples(args.val)
    net = fit(x, labels, args.epochs)
    scalar = fit(x, [value(subscores)[:, None] for subscores in labels], args.epochs)
    report = evaluate(net, scalar, val)
    report["train"] = {"scenes": len(x), "total": total, "full_horizon_scenes": steps.count(GRID.steps),
                       "candidates": sum(map(len, x)), "teacher_mean": dict(zip(
                           METRICS, np.concatenate(labels).mean(axis=0).astype(float)))}
    args.out.mkdir(parents=True, exist_ok=True)
    torch.save(dict(features=x[0].shape[1], weights=net.state_dict()), args.out / "hydra.pt")
    result = json.dumps(report, indent=2)
    (args.out / "metrics.json").write_text(result + "\n", encoding="utf-8")
    print(result)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--train", type=Path)
    mode.add_argument("--evaluate", type=Path, help="evaluate an existing Hydra checkpoint without fitting either network")
    parser.add_argument("--val", type=Path, required=True)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--epochs", type=int, default=32)
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()
    if args.evaluate:
        torch.set_num_threads(2)
        name = recording(args.val)
        print(json.dumps(dict(recording=name, **evaluate(load_net(args.evaluate), None, examples(args.val))), indent=2))
    elif not args.out:
        parser.error("--train requires --out")
    else:
        run(args)
