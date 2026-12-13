"""Train a multi-mode MPPI prior from whole, separate C7 recordings."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path

import numpy as np
import torch

from . import scene as S, nets as N


def observation(d, grid):
    ego = d["ego"]
    current = dict(v=2, ego={k: ego[k] for k in ("v", "a", "yaw_rate", "steer", "hitch", "speed_limit", "trailer") if k in ego},
                   objects=d.get("objects"), objects_past=d.get("objects_past"), goal=d.get("goal"),
                   lanes=[{k: l[k] for k in ("pts", "width_m", "kind", "speed_limit") if k in l}
                          for l in d.get("lanes") or []])
    a = S.tensorize(current, grid)
    return tuple(a[k] for k in S.INPUT_NAMES)


def predict(net, inputs, times):
    delta, logits = net(*inputs)
    v = inputs[S.INPUT_NAMES.index("ego")][:, None, :1] * S.SPEED
    x, y, yaw, dv = delta.unbind(-1)
    speed = (dv+v).clamp_min(0)
    return torch.stack((x + times*v, y, yaw, speed), -1), logits


def examples(path, grid):
    from .interactive import candidates, evaluate
    from mppi.planner import Config
    cfg = Config()
    scenes, targets = [], []
    total = changed = 0
    with path.open(encoding="utf-8") as f:
        for line in f:
            d = json.loads(line)
            total += 1
            d.pop("future", None)
            if len(d["route"]) < 2 or d["ego"].get("v") is None or not all(d["objects_future"].values()):
                continue
            paths = candidates(d, grid.times, cfg.accel_min, cfg.accel_max)
            if paths is None:
                continue
            valid, scores, reaction = evaluate(d, paths, grid)
            if not valid.any():
                continue
            if reaction > 0:
                changed += 1
            scenes.append(d)
            targets.append(paths[np.where(valid, scores, -np.inf).argmax()])
    print(path.parent.name, "used", len(scenes), "of", total, "with different follower positions", changed, flush=True)
    if not scenes:
        raise ValueError(f"No feasible teacher paths in {path}")
    mask = np.arange(grid.steps) < np.array([len(y) for y in targets])[:, None]
    padded = [np.pad(y, ((0, grid.steps-len(y)), (0, 0))) for y in targets]
    return scenes, np.stack(padded), mask


def recording(path):
    meta = json.loads(path.with_name("samples.meta.json").read_text(encoding="utf-8"))
    if meta["stats"]["missing_future_snapshots"]:
        raise ValueError(f"{path} has missing traffic snapshots")
    return meta["recording"]


@torch.inference_mode()
def evaluate_frozen(path, checkpoints):
    """Compare frozen proposals to the offline teacher, once per drive, without fitting weights."""
    name = recording(path)
    torch.set_num_threads(2)
    grid = S.Grid(horizon=6.)
    times = torch.tensor(grid.times, dtype=torch.float32)
    scenes, y, mask = examples(path, grid)
    doubles = np.array([bool((s["ego"].get("trailer") or {}).get("second")) for s in scenes])
    obs = [observation(s, grid) for s in scenes]
    x = [torch.as_tensor(np.stack(b), dtype=torch.float32) for b in zip(*obs)]
    for ckpt in checkpoints:
        data = torch.load(ckpt, map_location="cpu", weights_only=True)
        if S.Grid(**data["grid"]) != grid:
            raise ValueError(f"{ckpt} uses a different time grid")
        net = N.from_arch(data["arch"])
        net.load_state_dict(data["weights"])
        net.eval()
        distances, best = [], []
        for ix in torch.arange(len(y)).split(128):
            pred, logits = predict(net, [a[ix] for a in x], times)
            errors = np.linalg.norm(pred.numpy()[..., :2] - y[ix.numpy(), None, :, :2], axis=-1)
            support = mask[ix.numpy()]
            choices = (errors * support[:, None]).sum(-1).argmin(1)
            distances.append(errors[np.arange(len(ix)), logits.argmax(1).numpy()])
            best.append(errors[np.arange(len(ix)), choices])
        distance = np.concatenate(distances)
        first = mask & (grid.times <= 1.)
        report = dict(recording=name, checkpoint=str(ckpt), scenes=len(scenes), steps=int(mask.sum()),
                      full_horizon=int(mask.all(1).sum()), double_scenes=int(doubles.sum()),
                      ade_m=distance[mask].mean(), first_s_m=distance[first].mean(),
                      best_mode_ade_m=np.concatenate(best)[mask].mean())
        if doubles.any():
            report["double_ade_m"] = distance[mask & doubles[:, None]].mean()
        print(json.dumps(report), flush=True)


def run(args):
    from .interactive import evaluate
    if args.train.samefile(args.val) or recording(args.train) == recording(args.val):
        raise ValueError("Use separate drives for training and validation")
    torch.manual_seed(args.seed)
    torch.set_num_threads(1)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    grid = S.Grid(horizon=6.)
    times = torch.tensor(grid.times, dtype=torch.float32, device=device)
    net = N.build("100k", "multi", modes=3, steps=grid.steps).to(device)

    def pack(path):
        scenes, y, mask = examples(path, grid)
        obs = [observation(d, grid) for d in scenes]
        x = [torch.as_tensor(np.stack(b), device=device, dtype=torch.float32) for b in zip(*obs)]
        return x, torch.tensor(y, dtype=torch.float32, device=device), torch.as_tensor(mask, device=device), scenes

    train, target, mask, scenes = pack(args.train)
    val, truth, valid_times, _ = pack(args.val)
    opt = torch.optim.AdamW(net.parameters(), lr=args.lr)
    for epoch in range(args.epochs):
        for ix in torch.randperm(len(target), device=device).split(64):
            paths, logits = predict(net, [x[ix] for x in train], times)
            loss, _ = N.loss_terms(paths, logits, target[ix], mask[ix].float())
            opt.zero_grad()
            loss.backward()
            opt.step()
    net.eval()

    @torch.no_grad()
    def save(stage):
        errors = []
        for ix in torch.arange(len(truth), device=device).split(128):
            pred, logits = predict(net, [x[ix] for x in val], times)
            chosen = pred[torch.arange(len(ix)), logits.argmax(1)]
            errors.append((chosen[..., :2]-truth[ix, :, :2]).norm(dim=-1))
        distance = torch.cat(errors)
        print(stage, "val ADE m", distance[valid_times].mean().item(), "first s", distance[:, :2][valid_times[:, :2]].mean().item(), flush=True)
        args.out.mkdir(exist_ok=True, parents=True)
        torch.save(dict(grid=asdict(grid), arch=net.arch, weights=net.state_dict()), args.out / (stage+".pt"))

    save("imitation")
    if args.bandit_epochs:
        lengths = mask.sum(1).tolist()
        with torch.no_grad():
            rewards, features = [], []
            for ix in torch.arange(len(target), device=device).split(128):
                inputs = [x[ix] for x in train]
                paths, _ = predict(net, inputs, times)
                features.append(net.encode(*inputs))
                for i, p in zip(ix.tolist(), paths.cpu().numpy()):
                    valid, score, _ = evaluate(scenes[i], p[:, :lengths[i]], grid)
                    rewards.append(np.where(valid, score, np.minimum(score, 0.)))
            h = torch.cat(features)
            returns = torch.tensor(np.stack(rewards), device=device, dtype=torch.float32)
            advantage = returns - returns.mean(1, keepdim=True)
        opt = torch.optim.AdamW(net.mode_head.parameters(), lr=args.lr)
        for _ in range(args.bandit_epochs):
            for ix in torch.randperm(len(target), device=device).split(64):
                prob = net.mode_head(h[ix]).softmax(-1)
                loss = -(prob * advantage[ix]).sum(1).mean()
                opt.zero_grad()
                loss.backward()
                opt.step()
        save("bandit")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--train", type=Path)
    mode.add_argument("--evaluate", type=Path, nargs="+", metavar="CHECKPOINT",
                      help="Score existing checkpoints on --val without training or writing weights")
    parser.add_argument("--val", type=Path, required=True)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--epochs", type=int, default=30)
    parser.add_argument("--bandit-epochs", type=int, default=0)
    parser.add_argument("--lr", type=float, default=1e-3)
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()
    if args.evaluate:
        evaluate_frozen(args.val, args.evaluate)
    elif args.out is None:
        parser.error("--train requires --out")
    else:
        run(args)
